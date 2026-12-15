//! Armatures and shape keys: what bends and morphs a mesh over time.
//!
//! Bones follow Blender's conventions. A bone's rest frame has its Y axis along the bone (head
//! to tail), turned about that axis by `roll`. Pose location, rotation and scale are relative
//! to the rest frame, and a child bone carries its parent's pose. Skinning is linear blend:
//! each vertex follows its bones' motion by weight. Shape keys are Blender's relative keys:
//! offsets from the mesh (the basis), mixed in by their values.

use std::collections::HashMap;
use std::hash::{Hash, Hasher};
use std::sync::{Arc, LazyLock, Mutex};

use polyforge_mesh::{M4, Mesh, Quat, V3};
use serde::{Deserialize, Serialize};

use crate::anim::{Animated, Key, Track, eval_keys};
use crate::args::Res;
use crate::scene::{Data, Eval, Scene};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Bone {
    pub name: String,
    pub parent: Option<String>,
    /// Rest position in the armature's own space (Blender's edit bone).
    pub head: V3,
    pub tail: V3,
    /// Degrees about the bone's own axis.
    pub roll: f64,
    /// Pose relative to the rest frame (Blender's pose bone); rotation is Euler XYZ degrees.
    pub location: V3,
    pub rotation: V3,
    pub scale: V3,
    /// Keyframes; the pose above holds their values at the scene's current frame.
    pub anim: Vec<Track>,
}

impl Default for Bone {
    fn default() -> Self {
        Bone {
            name: String::new(),
            parent: None,
            head: V3::ZERO,
            tail: V3::Z,
            roll: 0.0,
            location: V3::ZERO,
            rotation: V3::ZERO,
            scale: V3::ONE,
            anim: vec![],
        }
    }
}

impl Animated for Bone {
    fn trs(&self) -> [V3; 3] {
        [self.location, self.rotation, self.scale]
    }

    fn trs_mut(&mut self) -> [&mut V3; 3] {
        [&mut self.location, &mut self.rotation, &mut self.scale]
    }

    fn tracks(&self) -> &[Track] {
        &self.anim
    }

    fn tracks_mut(&mut self) -> &mut Vec<Track> {
        &mut self.anim
    }
}

impl Bone {
    /// The rest frame in armature space: +Y from head to tail by the shortest turn, then
    /// `roll` about the bone (a bone pointing straight down -Y is turned half way about Z).
    pub fn rest(&self) -> M4 {
        let y = (self.tail - self.head).normalize_or(V3::Y);
        let align = if y.x.hypot(y.z) < 1e-12 && y.y < 0.0 { Quat::from_rotation_z(std::f64::consts::PI) } else { Quat::from_rotation_arc(V3::Y, y) };
        M4::from_rotation_translation(align * Quat::from_rotation_y(self.roll.to_radians()), self.head)
    }

    pub fn length(&self) -> f64 {
        (self.tail - self.head).length()
    }
}

pub fn bone_index(bones: &[Bone], name: &str) -> Option<usize> {
    bones.iter().position(|b| b.name == name)
}

/// The bone's parent index, if it has one that exists.
pub fn parent_of(bones: &[Bone], b: usize) -> Option<usize> {
    bones[b].parent.as_deref().and_then(|p| bone_index(bones, p))
}

/// Every bone's posed frame in armature space at `at` (None: as posed now).
pub fn pose_matrices(bones: &[Bone], at: Option<f64>) -> Vec<M4> {
    let mut memo = vec![None; bones.len()];
    (0..bones.len()).map(|b| pose_of(bones, b, at, &mut memo, 0)).collect()
}

/// One bone's posed frame in armature space.
pub fn pose_matrix(bones: &[Bone], b: usize, at: Option<f64>) -> M4 {
    pose_of(bones, b, at, &mut vec![None; bones.len()], 0)
}

fn pose_of(bones: &[Bone], b: usize, at: Option<f64>, memo: &mut Vec<Option<M4>>, depth: usize) -> M4 {
    if let Some(m) = memo[b] {
        return m;
    }
    let bone = &bones[b];
    let local = bone.rest() * bone.trs_matrix(at);
    let m = match parent_of(bones, b).filter(|_| depth < bones.len()) {
        // the child keeps its rest offset from the parent, carried by the parent's pose
        Some(p) => pose_of(bones, p, at, memo, depth + 1) * bones[p].rest().inverse() * local,
        None => local,
    };
    memo[b] = Some(m);
    m
}

/// Rest-to-pose motion of every bone in armature space: what skinning applies.
pub fn skin_matrices(bones: &[Bone], at: Option<f64>) -> Vec<M4> {
    bones.iter().zip(pose_matrices(bones, at)).map(|(b, p)| p * b.rest().inverse()).collect()
}

/// Bends `m` by the bones' motion; `to_arm` maps the mesh's space into the armature's.
pub fn deform(m: &mut Mesh, weights: &[Vec<(usize, f32)>], skin: &[M4], to_arm: M4) {
    let back = to_arm.inverse();
    for (p, w) in m.verts.iter_mut().zip(weights) {
        let q = to_arm.transform_point3(*p);
        let (mut acc, mut total) = (V3::ZERO, 0.0);
        for &(b, wt) in w {
            if let Some(s) = skin.get(b) {
                acc += s.transform_point3(q) * wt as f64;
                total += wt as f64;
            }
        }
        if total > 0.0 {
            *p = back.transform_point3(acc / total);
        }
    }
}

pub type Weights = Arc<Vec<Vec<(usize, f32)>>>;

static WEIGHTS: LazyLock<Mutex<HashMap<u64, Weights>>> = LazyLock::new(Default::default);

/// Automatic weights of `m` for bones `segs` (head, tail in the mesh's space): bone heat as
/// Blender's, or `rigid` (each vertex to its nearest bone). Solving is the slow part, so
/// results are kept for as long as the mesh and the bones' rest don't change.
pub fn weights(m: &Mesh, segs: &[(V3, V3)], rigid: bool) -> Res<Weights> {
    let mut h = std::hash::DefaultHasher::new();
    m.verts.iter().for_each(|p| p.to_array().map(f64::to_bits).hash(&mut h));
    m.faces.iter().for_each(|f| f.verts.hash(&mut h));
    segs.iter().for_each(|(a, b)| [a.to_array(), b.to_array()].map(|v| v.map(f64::to_bits)).hash(&mut h));
    rigid.hash(&mut h);
    let key = h.finish();
    let cache = || WEIGHTS.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(w) = cache().get(&key) {
        return Ok(w.clone());
    }
    let binding = if rigid { polyforge_shape::Binding::Nearest } else { polyforge_shape::Binding::Heat };
    let w: Weights = Arc::new(polyforge_shape::skin_weights(m, segs, binding)?);
    let mut c = cache();
    if c.len() >= 64 {
        // drop one, not all: a scene with more skinned meshes than this still hits mostly
        let old = *c.keys().next().unwrap();
        c.remove(&old);
    }
    c.insert(key, w.clone());
    Ok(w)
}

/// A shape key value, held to Blender's 0..1 (its glTF importer clamps to that).
pub fn key_value(v: f64) -> Res<f64> {
    if (0.0..=1.0).contains(&v) { Ok(v) } else { Err(format!("a shape key's value goes from 0 to 1, got {v}")) }
}

/// Mesh object `i`'s weights for armature `a`, as its Armature modifier uses them, from the
/// bones' rest as the scene stands: worked out on the base mesh when `input` (what reaches the
/// modifier) has its vertices, else on `input` with the shape keys off, so they hold still
/// while keys play.
pub fn mesh_weights(s: &Scene, i: usize, a: usize, input: &Mesh, at: Option<f64>, rigid: bool) -> Res<Weights> {
    let o = &s.objects[i];
    let Data::Armature { bones } = &s.objects[a].data else { return Err(format!("'{}' is not an armature", s.objects[a].name)) };
    let rest = s.world_matrix(i).inverse() * s.world_matrix(a);
    if !rest.is_finite() {
        return Err(format!("'{}' is scaled to zero on an axis, so its bones can't be placed in it; fix its scale first", o.name));
    }
    let segs: Vec<(V3, V3)> = bones.iter().map(|b| (rest.transform_point3(b.head), rest.transform_point3(b.tail))).collect();
    let fits = |m: &Mesh| m.verts.len() == input.verts.len() && m.faces.len() == input.faces.len();
    if let Some(b) = o.mesh().filter(|b| fits(b)) {
        return weights(b, &segs, rigid);
    }
    if o.shape_keys.iter().any(|k| k.value_at(at) != 0.0) {
        let off = s.evaluated_with(i, &Eval { at, shapes: Some(vec![0.0; o.shape_keys.len()]), rest: true })?;
        if fits(&off) {
            return weights(&off, &segs, rigid);
        }
    }
    weights(input, &segs, rigid)
}

/// Blender's octahedral bone display, posed, in armature space: one mesh for every bone.
pub fn bone_mesh(bones: &[Bone], poses: &[M4]) -> Mesh {
    let (mut verts, mut faces) = (vec![], vec![]);
    for (b, pose) in bones.iter().zip(poses) {
        let (l, w) = (b.length(), b.length() * 0.1);
        let o = verts.len();
        let local = [V3::ZERO, V3::new(0.0, l, 0.0), V3::new(w, w, 0.0), V3::new(0.0, w, w), V3::new(-w, w, 0.0), V3::new(0.0, w, -w)];
        verts.extend(local.iter().map(|&p| pose.transform_point3(p)));
        for k in 0..4 {
            let (a, c) = (o + 2 + k, o + 2 + (k + 1) % 4);
            faces.push(vec![o, c, a]);
            faces.push(vec![o + 1, a, c]);
        }
    }
    Mesh::from_faces(verts, faces)
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ShapeKey {
    pub name: String,
    /// Each vertex's offset from the basis, in the object's space.
    pub offsets: Vec<V3>,
    /// How much of the offsets is mixed in now (0..1 by Blender's default range).
    pub value: f64,
    /// Keyframes on the value (in `Key::value.x`).
    pub keys: Vec<Key>,
}

impl ShapeKey {
    /// The value at `at` (from its keys when it has some), or as it stands.
    pub fn value_at(&self, at: Option<f64>) -> f64 {
        match at {
            Some(f) if !self.keys.is_empty() => eval_keys(&self.keys, f).x,
            _ => self.value,
        }
    }
}

/// Mixes shape keys into `m` at `values`; a key whose vertex count no longer matches is skipped.
pub fn mix(m: &mut Mesh, keys: &[ShapeKey], values: &[f64]) {
    for (k, &v) in keys.iter().zip(values) {
        if v != 0.0 && k.offsets.len() == m.verts.len() {
            m.verts.iter_mut().zip(&k.offsets).for_each(|(p, d)| *p += *d * v);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bone(name: &str, head: [f64; 3], tail: [f64; 3], roll: f64, parent: Option<&str>) -> Bone {
        Bone { name: name.into(), head: V3::from(head), tail: V3::from(tail), roll, parent: parent.map(String::from), ..Default::default() }
    }

    // Rest (matrix_local) and pose (pose bone matrix) frames sampled from Blender 5.3, rows;
    // measured values, not approximated constants.
    #[allow(clippy::approx_constant)]
    const BLENDER: [(&str, &str, [[f64; 4]; 4]); 10] = [
        ("up", "rest", [[1.000000, 0.000000, 0.000000, 0.000000], [0.000000, 0.000000, -1.000000, 0.000000], [0.000000, 1.000000, 0.000000, 0.000000], [0.0, 0.0, 0.0, 1.0]]),
        ("up", "pose", [[0.813798, -0.661454, 0.378522, 0.100000], [0.342020, -0.244764, -0.925417, -0.300000], [0.469846, 1.323846, 0.018028, 0.200000], [0.0, 0.0, 0.0, 1.0]]),
        ("tip", "rest", [[0.702423, 0.707107, 0.081250, 0.000000], [-0.329530, 0.424264, -0.843451, 0.000000], [-0.630882, 0.565685, 0.531026, 1.000000], [0.0, 0.0, 0.0, 1.0]]),
        ("tip", "pose", [[1.632480, -1.517438, 0.068274, -0.561454], [0.828325, 0.574593, -1.765461, -0.544764], [0.812105, 2.224107, 1.512755, 1.523846], [0.0, 0.0, 0.0, 1.0]]),
        ("side", "rest", [[-0.102860, -0.993884, 0.040187, 0.200000], [0.363905, -0.000000, 0.931436, 0.100000], [-0.925739, 0.110432, 0.361679, 0.500000], [0.0, 0.0, 0.0, 1.0]]),
        ("side", "pose", [[1.655431, 0.381689, -1.444345, 0.319249], [1.102985, -1.602000, 0.591736, 0.412441], [-2.013456, -1.431267, -1.338680, 1.048228], [0.0, 0.0, 0.0, 1.0]]),
        ("back", "rest", [[-1.000000, 0.000000, 0.000000, 0.000000], [0.000000, -1.000000, 0.000000, 0.000000], [0.000000, 0.000000, 1.000000, 0.000000], [0.0, 0.0, 0.0, 1.0]]),
        ("back", "pose", [[-1.000000, 0.000000, 0.000000, 0.000000], [0.000000, 0.000000, 1.000000, -0.500000], [0.000000, 1.000000, -0.000000, 0.000000], [0.0, 0.0, 0.0, 1.0]]),
        ("fwd", "rest", [[0.707107, 0.000000, -0.707107, 1.000000], [0.000000, 1.000000, 0.000000, 1.000000], [0.707107, 0.000000, 0.707107, 0.000000], [0.0, 0.0, 0.0, 1.0]]),
        ("fwd", "pose", [[0.707107, 0.000000, -0.707107, 1.000000], [0.000000, 1.000000, 0.000000, 1.000000], [0.707107, 0.000000, 0.707107, 0.000000], [0.0, 0.0, 0.0, 1.0]]),
    ];

    #[test]
    fn rest_and_pose_frames_match_blender() {
        let mut bones = vec![
            bone("up", [0., 0., 0.], [0., 0., 1.], 0.0, None),
            bone("tip", [0., 0., 1.], [0.5, 0.3, 1.4], 30.0, Some("up")),
            bone("back", [0., 0., 0.], [0., -1., 0.], 0.0, None),
            bone("fwd", [1., 1., 0.], [1., 2., 0.], -45.0, None),
            bone("side", [0.2, 0.1, 0.5], [-0.7, 0.1, 0.6], 75.0, Some("tip")),
        ];
        let pose = |b: &mut Bone, l: [f64; 3], r: [f64; 3], s: [f64; 3]| (b.location, b.rotation, b.scale) = (V3::from(l), V3::from(r), V3::from(s));
        pose(&mut bones[0], [0.1, 0.2, 0.3], [10., 20., 30.], [1., 1.5, 1.]);
        pose(&mut bones[1], [0., 0., 0.], [0., 0., 45.], [2., 2., 2.]);
        pose(&mut bones[4], [0.05, 0., 0.], [-30., 15., 5.], [1., 1., 1.]);
        pose(&mut bones[2], [0., 0.5, 0.], [90., 0., 0.], [1., 1., 1.]);
        let poses = pose_matrices(&bones, None);
        for (name, kind, rows) in BLENDER {
            let b = bone_index(&bones, name).unwrap();
            let got = if kind == "rest" { bones[b].rest() } else { poses[b] };
            let want = M4::from_cols_array_2d(&rows).transpose();
            assert!(got.abs_diff_eq(want, 2e-6), "{name} {kind}: got {got}, Blender {want}");
        }
    }

    #[test]
    fn skinning_follows_the_bones() {
        let mut bones = vec![bone("a", [0., 0., 0.], [0., 0., 1.], 0.0, None), bone("b", [0., 0., 1.], [0., 0., 2.], 0.0, Some("a"))];
        bones[1].rotation = V3::new(90.0, 0.0, 0.0);
        let mut m = Mesh::from_faces(vec![V3::new(0., 0., 0.5), V3::new(0., 0., 2.)], vec![]);
        deform(&mut m, &[vec![(0, 1.0)], vec![(1, 1.0)]], &skin_matrices(&bones, None), M4::IDENTITY);
        assert!((m.verts[0] - V3::new(0., 0., 0.5)).length() < 1e-12, "a's vertex stays");
        // b bends 90° about its own X; an upright bone's Z axis is world -Y, so its tip swings forward
        assert!((m.verts[1] - V3::new(0., -1., 1.)).length() < 1e-12, "{}", m.verts[1]);
        // half and half lands midway, as linear blend skinning does
        let mut h = Mesh::from_faces(vec![V3::new(0., 0., 2.)], vec![]);
        deform(&mut h, &[vec![(0, 0.5), (1, 0.5)]], &skin_matrices(&bones, None), M4::IDENTITY);
        assert!((h.verts[0] - V3::new(0., -0.5, 1.5)).length() < 1e-12, "{}", h.verts[0]);
    }

    #[test]
    fn shape_keys_mix_by_value() {
        let mut m = Mesh::from_faces(vec![V3::ZERO, V3::X], vec![]);
        let keys = [ShapeKey { name: "up".into(), offsets: vec![V3::Z, V3::ZERO], ..Default::default() }, ShapeKey { name: "stale".into(), offsets: vec![V3::Z], ..Default::default() }];
        mix(&mut m, &keys, &[0.5, 1.0]);
        assert_eq!(m.verts, vec![V3::new(0., 0., 0.5), V3::X], "a key of the wrong length is skipped");
    }
}
