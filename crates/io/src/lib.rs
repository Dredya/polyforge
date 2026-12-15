//! Import and export: OBJ (+MTL), STL, PLY and glTF 2.0 binary (GLB).
//!
//! Scene space is Blender's: Z up, -Y front, metres. glTF and OBJ are Y up, so they are
//! converted on the way out and back in (x, y, z) ↔ (x, z, -y), as Blender's exporters do by
//! default. STL and PLY stay Z up.

use polyforge_mesh::{M4, Material, Mesh};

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

/// One mesh object with its transform and material slots.
pub struct Object {
    pub name: String,
    /// Final geometry in the object's own space (modifiers already applied).
    pub mesh: Mesh,
    /// Object to world.
    pub matrix: M4,
    /// Material slot → index into `Doc::materials` (`Face::mat` indexes the slots).
    pub materials: Vec<usize>,
}

/// Everything a file holds: objects and the materials they use.
#[derive(Default)]
pub struct Doc {
    pub objects: Vec<Object>,
    pub materials: Vec<Material>,
}

/// Scene (Z up) to Y-up file space: (x, y, z) → (x, z, -y).
const TO_Y_UP: M4 = M4::from_cols_array(&[1., 0., 0., 0., 0., 0., -1., 0., 0., 1., 0., 0., 0., 0., 0., 1.]);
/// Y-up file space back to the scene: (x, y, z) → (x, -z, y).
const FROM_Y_UP: M4 = M4::from_cols_array(&[1., 0., 0., 0., 0., 0., 1., 0., 0., -1., 0., 0., 0., 0., 0., 1.]);

/// The object's mesh with its transform, then `to_file`, applied (faces flip if it mirrors).
fn baked(o: &Object, to_file: &M4) -> Mesh {
    let mut m = o.mesh.clone();
    m.transform(&(*to_file * o.matrix));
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
