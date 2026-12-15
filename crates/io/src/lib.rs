//! Import and export: OBJ (+MTL), STL, PLY and glTF 2.0 binary (GLB).
//!
//! Scene space is Blender's: Z up, -Y front, metres. glTF and OBJ are Y up, so they are
//! converted on the way out and back in (x, y, z) ↔ (x, z, -y), as Blender's exporters do by
//! default. STL and PLY stay Z up.

use polyforge_mesh::{M4, Material, Mesh, V3};

mod gltf;
mod obj;
mod ply;
mod stl;

pub use gltf::{read_gltf, write_glb};
pub use obj::{read_obj, write_obj};
pub use ply::{read_ply, write_ply};
pub use stl::{read_stl, write_stl};

/// Errors are messages for the agent, naming what is wrong in the file.
pub type Result<T> = std::result::Result<T, String>;

/// One node of the file: a mesh (an empty one for a bare transform such as a group or a
/// bone), a camera or a light, placed relative to its parent.
#[derive(Default)]
pub struct Object {
    pub name: String,
    /// Final geometry in the object's own space (modifiers already applied).
    pub mesh: Mesh,
    /// Object to its parent's space (to the world when it has none).
    pub matrix: M4,
    /// Material slot → index into `Doc::materials` (`Face::mat` indexes the slots).
    pub materials: Vec<usize>,
    /// Index in `Doc::objects` of the object this one hangs from, which must come before it.
    /// Only glTF keeps the tree; the other formats bake it into world positions.
    pub parent: Option<usize>,
    /// The camera or light this node is (glTF only).
    pub kind: Option<NodeKind>,
    /// Joints that bend the mesh (glTF only). glTF ignores a skinned mesh's own transform, so
    /// give it world-space vertices, no parent and an identity matrix.
    pub skin: Option<Skin>,
    /// Shape keys, written as glTF morph targets.
    pub morphs: Vec<Morph>,
}

/// Everything a file holds: objects and the materials they use.
#[derive(Default)]
pub struct Doc {
    pub objects: Vec<Object>,
    pub materials: Vec<Material>,
    /// Sampled motion; only glTF writes it.
    pub anim: Option<Anim>,
}

impl Doc {
    /// Object `k` to world: its matrix carried through its parents'.
    pub fn world(&self, mut k: usize) -> M4 {
        let mut m = self.objects[k].matrix;
        while let Some(p) = self.objects[k].parent.filter(|&p| p < k) {
            m = self.objects[p].matrix * m;
            k = p;
        }
        m
    }
}

/// Cameras and lights both look down their local -Z, as in Blender.
pub enum NodeKind {
    /// Vertical field of view in radians.
    Camera { yfov: f64 },
    /// A KHR_lights_punctual light: `kind` point, spot or directional; `intensity` in candela
    /// (lux for directional); `cone` the spot's inner and outer half-angles in radians.
    Light { kind: &'static str, color: [f64; 3], intensity: f64, cone: Option<(f64, f64)> },
}

/// Joints bending a mesh, as glTF skins hold them.
pub struct Skin {
    /// Joint objects (indices into `Doc::objects`) with their inverse bind matrices: world to
    /// the joint's frame in the pose the vertices are given in.
    pub joints: Vec<(usize, M4)>,
    /// Per vertex: (index into `joints`, weight). The four largest are kept, scaled to sum to
    /// 1; a vertex without any follows the first joint.
    pub weights: Vec<Vec<(usize, f32)>>,
}

/// A shape key as a morph target.
pub struct Morph {
    pub name: String,
    /// Each vertex's offset in the mesh's space when the key is fully on.
    pub offsets: Vec<V3>,
    /// How much of it is mixed in when nothing animates it.
    pub weight: f64,
}

/// Motion sampled at every frame, `1 / fps` seconds apart from time 0.
pub struct Anim {
    pub fps: f64,
    /// Parallel to `Doc::objects`: each frame's `matrix`, empty for objects that don't move.
    pub objects: Vec<Vec<M4>>,
    /// Parallel to `Doc::objects`: each frame's morph weights, empty when they don't change.
    pub weights: Vec<Vec<Vec<f64>>>,
}

/// Scene (Z up) to Y-up file space: (x, y, z) → (x, z, -y).
const TO_Y_UP: M4 = M4::from_cols_array(&[1., 0., 0., 0., 0., 0., -1., 0., 0., 1., 0., 0., 0., 0., 0., 1.]);
/// Y-up file space back to the scene: (x, y, z) → (x, -z, y).
const FROM_Y_UP: M4 = M4::from_cols_array(&[1., 0., 0., 0., 0., 0., 1., 0., 0., -1., 0., 0., 0., 0., 0., 1.]);

/// Object `k`'s mesh in world space, then `to_file` (faces flip if it mirrors).
fn baked(doc: &Doc, k: usize, to_file: &M4) -> Mesh {
    let mut m = doc.objects[k].mesh.clone();
    m.transform(&(*to_file * doc.world(k)));
    m
}

/// The material of an object's slot, if the slot has one.
fn slot_material(doc: &Doc, o: &Object, slot: usize) -> Option<usize> {
    o.materials.get(slot).copied().filter(|&i| i < doc.materials.len())
}

/// Faces cleaned for a mesh: consecutive repeats dropped; None when fewer than 3 distinct
/// corners remain or a corner repeats (a pinched ring).
fn clean_ring(mut ring: Vec<(usize, polyforge_mesh::V2)>) -> Option<Vec<(usize, polyforge_mesh::V2)>> {
    ring.dedup_by_key(|c| c.0);
    while ring.len() > 1 && ring[0].0 == ring[ring.len() - 1].0 {
        ring.pop();
    }
    let mut seen: Vec<usize> = ring.iter().map(|c| c.0).collect();
    seen.sort_unstable();
    seen.dedup();
    (ring.len() >= 3 && seen.len() == ring.len()).then_some(ring)
}

#[cfg(test)]
mod tests {
    use super::*;
    use polyforge_mesh::{V2, V3};

    #[test]
    fn y_up_conversion_round_trips() {
        let p = V3::new(1.0, 2.0, 3.0);
        assert_eq!(TO_Y_UP.transform_point3(p), V3::new(1.0, 3.0, -2.0));
        assert_eq!(FROM_Y_UP.transform_point3(TO_Y_UP.transform_point3(p)), p);
        assert_eq!(TO_Y_UP.determinant(), 1.0);
    }

    #[test]
    fn rings_are_cleaned() {
        let r = |v: &[usize]| v.iter().map(|&v| (v, V2::ZERO)).collect::<Vec<_>>();
        let ids = |c: Option<Vec<(usize, V2)>>| c.map(|c| c.into_iter().map(|c| c.0).collect::<Vec<_>>());
        assert_eq!(ids(clean_ring(r(&[0, 1, 1, 2, 0]))), Some(vec![0, 1, 2]));
        assert_eq!(ids(clean_ring(r(&[0, 1, 0]))), None);
        assert_eq!(ids(clean_ring(r(&[0, 1, 2, 0, 3, 4]))), None);
    }
}
