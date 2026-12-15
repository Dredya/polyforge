//! The scene: named objects with transforms, materials and modifier stacks, plus undo history.

use polyforge_mesh::{M3, M4, Material, Mesh, Quat, Sel, V3};
use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};

use crate::args::Res;

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Scene {
    pub objects: Vec<Object>,
    pub materials: Vec<Material>,
    /// Object that ops act on when they name none (the last one added or touched).
    pub active: Option<String>,
    /// Blender's 3D cursor: a point some ops use as pivot or target.
    pub cursor: V3,
    /// Camera that `look` uses for its camera view.
    pub camera: Option<String>,
    /// World colour (linear RGB): the background and the soft all-round light of rendered
    /// previews. None is Blender's default, 0.05 grey.
    pub world: Option<[f64; 3]>,
    pub timeline: crate::anim::Timeline,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Data {
    Mesh(Mesh),
    /// Lens in mm; the view's height spans 24 mm (Blender's sensor height, which is how
    /// glTF's vertical field of view comes back into Blender).
    Camera { lens: f64 },
    /// As Blender's lights: `power` in watts (point, spot) or W/m² (sun), linear RGB `color`,
    /// the spot's full cone angle `spot_size` in degrees and its edge softness `spot_blend`.
    Light { kind: LightKind, color: [f64; 3], power: f64, spot_size: f64, spot_blend: f64 },
    /// Bones in the armature's own space, with their pose.
    Armature { bones: Vec<crate::rig::Bone> },
    Empty,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LightKind {
    Point,
    Sun,
    Spot,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Object {
    pub name: String,
    pub data: Data,
    pub location: V3,
    /// Euler XYZ in degrees (Blender's default rotation mode).
    pub rotation: V3,
    pub scale: V3,
    pub parent: Option<String>,
    /// The parent armature's bone this object hangs from (Blender's bone parenting); the
    /// object's channels are then relative to the bone's posed frame at its head.
    pub parent_bone: Option<String>,
    /// Material slots: names in `Scene::materials`; `Face::mat` indexes this list.
    pub materials: Vec<String>,
    pub modifiers: Vec<Modifier>,
    pub visible: bool,
    pub collection: Option<String>,
    /// Edit-mode selection of the mesh.
    pub sel: Sel,
    /// Keyframes; the channels above hold their values at the scene's current frame.
    pub anim: Vec<crate::anim::Track>,
    /// Blender's relative shape keys on the mesh (the mesh itself is the basis).
    pub shape_keys: Vec<crate::rig::ShapeKey>,
}

impl Default for Object {
    fn default() -> Self {
        Object {
            name: String::new(),
            data: Data::Empty,
            location: V3::ZERO,
            rotation: V3::ZERO,
            scale: V3::ONE,
            parent: None,
            parent_bone: None,
            materials: vec![],
            modifiers: vec![],
            visible: true,
            collection: None,
            sel: Sel::default(),
            anim: vec![],
            shape_keys: vec![],
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Modifier {
    pub name: String,
    #[serde(rename = "type")]
    pub kind: String,
    #[serde(default)]
    pub params: Map<String, Value>,
    #[serde(default = "yes")]
    pub enabled: bool,
}

fn yes() -> bool {
    true
}

/// Blender's XYZ Euler: rotate about X, then Y, then Z (world axes), so R = Rz·Ry·Rx.
pub fn euler_matrix(deg: V3) -> M3 {
    let r = deg * (std::f64::consts::PI / 180.0);
    M3::from_rotation_z(r.z) * M3::from_rotation_y(r.y) * M3::from_rotation_x(r.x)
}

/// Euler XYZ degrees of a rotation (the inverse of [`euler_matrix`]).
pub fn matrix_euler(q: Quat) -> V3 {
    let (z, y, x) = q.to_euler(polyforge_mesh::EulerRot::ZYX);
    V3::new(x, y, z) * (180.0 / std::f64::consts::PI)
}

impl Object {
    pub fn local_matrix(&self) -> M4 {
        M4::from_translation(self.location) * M4::from_mat3(euler_matrix(self.rotation)) * M4::from_scale(self.scale)
    }

    pub fn mesh(&self) -> Option<&Mesh> {
        match &self.data {
            Data::Mesh(m) => Some(m),
            _ => None,
        }
    }

    pub fn kind(&self) -> &'static str {
        match self.data {
            Data::Mesh(_) => "mesh",
            Data::Camera { .. } => "camera",
            Data::Light { .. } => "light",
            Data::Armature { .. } => "armature",
            Data::Empty => "empty",
        }
    }

    /// Sets location, rotation and scale from an affine matrix (shear is dropped).
    pub fn set_matrix(&mut self, m: &M4) {
        let (s, q, t) = m.to_scale_rotation_translation();
        self.location = t;
        if q.is_finite() {
            // a zero scale has no rotation to read; keep the old one
            self.rotation = matrix_euler(q);
        }
        self.scale = s;
    }
}

impl Scene {
    pub fn index(&self, name: &str) -> Option<usize> {
        self.objects.iter().position(|o| o.name == name)
    }

    /// The named object, or the active one when `name` is None.
    pub fn find(&self, name: Option<&str>) -> Res<usize> {
        let name = match name {
            Some(n) => n.to_string(),
            None => self.active.clone().ok_or("no object given and none is active: pass 'object'")?,
        };
        self.index(&name).ok_or_else(|| {
            let names: Vec<&str> = self.objects.iter().map(|o| o.name.as_str()).take(30).collect();
            format!("no object named '{name}'. Objects: {}", if names.is_empty() { "(none)".into() } else { names.join(", ") })
        })
    }

    /// `base`, or `base.001`, `base.002`… if taken (Blender's naming).
    pub fn unique_name(&self, base: &str) -> String {
        if self.index(base).is_none() {
            return base.to_string();
        }
        let stem = match base.rsplit_once('.') {
            Some((s, n)) if n.len() == 3 && n.chars().all(|c| c.is_ascii_digit()) => s,
            _ => base,
        };
        (1..).map(|i| format!("{stem}.{i:03}")).find(|n| self.index(n).is_none()).unwrap()
    }

    /// Adds an object under a unique name, makes it active and returns its index.
    pub fn add(&mut self, mut o: Object) -> usize {
        o.name = self.unique_name(&o.name);
        self.active = Some(o.name.clone());
        self.objects.push(o);
        self.objects.len() - 1
    }

    pub fn world_matrix(&self, i: usize) -> M4 {
        self.chain_matrix(i, None)
    }

    /// Object to world at frame `at` (None: as the scene stands).
    pub fn chain_matrix(&self, i: usize, at: Option<f64>) -> M4 {
        let local = at.map_or_else(|| self.objects[i].local_matrix(), |f| crate::anim::Animated::local_matrix_at(&self.objects[i], f));
        self.parent_matrix(i, at) * local
    }

    /// The frame object `i`'s channels are relative to: its parent's world matrix, through
    /// the posed bone it hangs from if it has one (identity without a parent).
    pub fn parent_matrix(&self, i: usize, at: Option<f64>) -> M4 {
        let mut m = M4::IDENTITY;
        let mut cur = i;
        for _ in 0..64 {
            let o = &self.objects[cur];
            let Some(p) = o.parent.as_ref().and_then(|n| self.index(n)) else { break };
            if let (Some(b), Data::Armature { bones }) = (&o.parent_bone, &self.objects[p].data)
                && let Some(k) = crate::rig::bone_index(bones, b)
            {
                m = crate::rig::pose_matrix(bones, k, at) * m;
            }
            let po = &self.objects[p];
            m = at.map_or_else(|| po.local_matrix(), |f| crate::anim::Animated::local_matrix_at(po, f)) * m;
            cur = p;
        }
        m
    }

    pub fn material_index(&self, name: &str) -> Option<usize> {
        self.materials.iter().position(|m| m.name == name)
    }

    /// Display colour per material slot of an object (light grey for empty slots).
    pub fn slot_colors(&self, i: usize) -> Vec<[f32; 4]> {
        self.objects[i]
            .materials
            .iter()
            .map(|n| {
                self.material_index(n)
                    .map(|k| self.materials[k].base_color.map(|c| c as f32))
                    .unwrap_or([0.8, 0.8, 0.8, 1.0])
            })
            .collect()
    }

    /// The mesh as it looks with its shape keys and modifiers applied, in object space.
    pub fn evaluated(&self, i: usize) -> Res<Mesh> {
        self.evaluated_with(i, &Eval::default())
    }

    pub fn evaluated_with(&self, i: usize, e: &Eval) -> Res<Mesh> {
        self.evaluated_depth(i, e, 0)
    }

    pub fn evaluated_depth(&self, i: usize, e: &Eval, depth: usize) -> Res<Mesh> {
        let o = &self.objects[i];
        let Some(base) = o.mesh() else { return Err(format!("'{}' is not a mesh (type: {})", o.name, o.kind())) };
        if depth > 8 {
            return Err(format!("modifiers on '{}' reference each other in a loop", o.name));
        }
        let mut m = base.clone();
        let values = e.shapes.clone().unwrap_or_else(|| o.shape_keys.iter().map(|k| k.value_at(e.at)).collect());
        crate::rig::mix(&mut m, &o.shape_keys, &values);
        for md in o.modifiers.iter().filter(|m| m.enabled && !(e.rest && m.kind == "armature")) {
            crate::modifiers::apply(self, i, md, &mut m, depth, e.at).map_err(|e| format!("modifier '{}' on '{}': {e}", md.name, o.name))?;
            m.fill_missing_uvs();
        }
        Ok(m)
    }

    /// Whether the evaluated mesh changes over time: animated shape keys, an armature with
    /// moving bones, or a boolean with a moving cutter.
    pub fn deforms(&self, i: usize) -> bool {
        self.deforms_depth(i, 0)
    }

    fn deforms_depth(&self, i: usize, depth: usize) -> bool {
        let o = &self.objects[i];
        let other = |m: &Modifier, key: &str| m.params.get(key).and_then(Value::as_str).and_then(|n| self.index(n));
        depth < 8
            && (o.shape_keys.iter().any(|k| !k.keys.is_empty())
                || o.modifiers.iter().filter(|m| m.enabled).any(|m| match m.kind.as_str() {
                    "armature" => other(m, "armature").is_some_and(|j| self.objects[j].has_keys() || self.moves(j) || self.moves(i)),
                    "boolean" => other(m, "with").is_some_and(|j| self.moves(j) || self.moves(i) || self.deforms_depth(j, depth + 1)),
                    _ => false,
                }))
    }

    /// The object and its parents, nearest first.
    pub fn lineage(&self, i: usize) -> Vec<usize> {
        let mut out = vec![i];
        while let Some(p) = self.objects[*out.last().unwrap()].parent.as_ref().and_then(|n| self.index(n)) {
            if out.contains(&p) || out.len() > 64 {
                break;
            }
            out.push(p);
        }
        out
    }

    /// The direct children of `name`.
    pub fn children(&self, name: &str) -> Vec<usize> {
        (0..self.objects.len()).filter(|&i| self.objects[i].parent.as_deref() == Some(name)).collect()
    }
}

/// How to evaluate a mesh: at a frame, with chosen shape key values, or in its rest pose
/// (armature modifiers skipped).
#[derive(Clone, Debug, Default)]
pub struct Eval {
    pub at: Option<f64>,
    pub shapes: Option<Vec<f64>>,
    pub rest: bool,
}

/// Snapshot undo: every `run` call is one step.
#[derive(Default)]
pub struct History {
    undo: Vec<Scene>,
    redo: Vec<Scene>,
}

const MAX_UNDO: usize = 64;

impl History {
    pub fn push(&mut self, before: Scene) {
        self.undo.push(before);
        if self.undo.len() > MAX_UNDO {
            self.undo.remove(0);
        }
        self.redo.clear();
    }

    pub fn undo(&mut self, scene: &mut Scene) -> bool {
        let Some(prev) = self.undo.pop() else { return false };
        self.redo.push(std::mem::replace(scene, prev));
        true
    }

    pub fn redo(&mut self, scene: &mut Scene) -> bool {
        let Some(next) = self.redo.pop() else { return false };
        self.undo.push(std::mem::replace(scene, next));
        true
    }

    pub fn depth(&self) -> (usize, usize) {
        (self.undo.len(), self.redo.len())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn euler_round_trips_like_blender() {
        let deg = V3::new(30.0, -20.0, 75.0);
        // Blender: R = Rz·Ry·Rx, so rotating +X by 90° about Z gives +Y.
        let r = euler_matrix(V3::new(0.0, 0.0, 90.0));
        assert!((r * V3::X - V3::Y).length() < 1e-12);
        let q = Quat::from_mat3(&euler_matrix(deg));
        assert!((matrix_euler(q) - deg).length() < 1e-9);
    }

    #[test]
    fn names_get_numbered() {
        let mut s = Scene::default();
        for _ in 0..3 {
            s.add(Object { name: "Cube".into(), ..Default::default() });
        }
        let names: Vec<_> = s.objects.iter().map(|o| o.name.as_str()).collect();
        assert_eq!(names, ["Cube", "Cube.001", "Cube.002"]);
        assert_eq!(s.unique_name("Cube.001"), "Cube.003");
    }
}
