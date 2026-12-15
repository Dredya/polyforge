//! Topology and cleanup operators: delete, dissolve, merge, split, separate, triangulate,
//! normals, smoothing, bisect, mirror, symmetrize, convex hull, fill holes, booleans.
//!
//! Every operator takes the mesh plus explicit element lists (in mesh space), edits the mesh
//! in place, and returns the selection it leaves behind, or an error message written for the
//! agent that called it.

mod csg;
mod cut;
mod delete;
mod dissolve;
mod fill;
mod hull;
mod normals;
mod poly2d;
mod smooth;
mod split;
mod tri;
mod util;

pub use csg::boolean;
pub use cut::{bisect, mirror, symmetrize};
pub use delete::{collapse_edges, delete_edges, delete_faces, delete_verts, merge_at};
pub use dissolve::{dissolve_edges, dissolve_faces, dissolve_verts, limited_dissolve};
pub use fill::{connect_verts, fill_holes};
pub use hull::convex_hull;
pub use normals::{flip_normals, recalc_normals};
pub use smooth::smooth_verts;
pub use split::{edge_split, loose_parts, separate_faces, split_faces};
pub use tri::{triangulate, tris_to_quads};

/// An operator's outcome; the error is a message for the calling agent saying what to pass instead.
pub type Result<T> = std::result::Result<T, String>;

/// Which boolean [`boolean`] takes of meshes `a` and `b`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoolOp {
    /// Everything inside either mesh.
    Union,
    /// What of `a` lies outside `b`.
    Difference,
    /// What lies inside both.
    Intersect,
}
