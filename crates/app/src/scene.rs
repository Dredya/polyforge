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
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Data {
    Mesh(Mesh),
    /// Lens in mm on Blender's default 36 mm sensor.
    Camera { lens: f64 },
    Empty,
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
    /// Material slots: names in `Scene::materials`; `Face::mat` indexes this list.
    pub materials: Vec<String>,
    pub modifiers: Vec<Modifier>,
    pub visible: bool,
    pub collection: Option<String>,
    /// Edit-mode selection of the mesh.
    pub sel: Sel,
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
            materials: vec![],
            modifiers: vec![],
            visible: true,
            collection: None,
            sel: Sel::default(),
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
            Data::Empty => "empty",
        }
    }

    /// Sets location, rotation and scale from an affine matrix (shear is dropped).
    pub fn set_matrix(&mut self, m: &M4) {
        let (s, q, t) = m.to_scale_rotation_translation();
        self.location = t;
        self.rotation = matrix_euler(q);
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
        let mut m = self.objects[i].local_matrix();
        let mut cur = self.objects[i].parent.clone();
        let mut guard = 0;
        while let Some(p) = cur.and_then(|n| self.index(&n)) {
            m = self.objects[p].local_matrix() * m;
            cur = self.objects[p].parent.clone();
            guard += 1;
            if guard > 64 {
                break;
            }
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

    /// The mesh as it looks with its modifiers applied, in object space.
    pub fn evaluated(&self, i: usize) -> Res<Mesh> {
        self.evaluated_depth(i, 0)
    }

    pub fn evaluated_depth(&self, i: usize, depth: usize) -> Res<Mesh> {
        let o = &self.objects[i];
        let Some(base) = o.mesh() else { return Err(format!("'{}' is not a mesh (type: {})", o.name, o.kind())) };
        if depth > 8 {
            return Err(format!("modifiers on '{}' reference each other in a loop", o.name));
        }
        let mut m = base.clone();
        for md in o.modifiers.iter().filter(|m| m.enabled) {
            crate::modifiers::apply(self, i, md, &mut m, depth).map_err(|e| format!("modifier '{}' on '{}': {e}", md.name, o.name))?;
            m.fill_missing_uvs();
        }
        Ok(m)
    }

    /// Objects whose parent chain includes `name`.
    pub fn children(&self, name: &str) -> Vec<usize> {
        (0..self.objects.len()).filter(|&i| self.objects[i].parent.as_deref() == Some(name)).collect()
    }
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
