//! Construction operators of edit mode: extrude, inset, bevel, subdivide, loop cut, bridge,
//! spin, solidify, wireframe, poke, duplicate.
//!
//! Every operator takes the mesh plus explicit element lists (in mesh space), edits the mesh
//! in place, and returns the selection it leaves behind — the new geometry, as Blender does —
//! or an error message written for the agent that called it.

use polyforge_mesh::V3;

mod bevel;
mod bridge;
mod cut;
mod extrude;
mod inset;
mod patch;
mod shell;
mod spin;
mod util;

pub use bevel::{bevel_edges, bevel_verts};
pub use bridge::{bridge_edge_loops, bridge_faces};
pub use cut::{loop_cut, subdivide};
pub use extrude::{duplicate, extrude_edges, extrude_individual, extrude_region, extrude_verts};
pub use inset::{inset, poke};
pub use shell::{solidify, wireframe};
pub use spin::spin;

pub type Result<T> = std::result::Result<T, String>;

/// How far extruded geometry moves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Offset {
    /// Along the region's average normal (each face's own normal for individual extrusion).
    Normal(f64),
    /// By a fixed vector, in mesh space.
    Vector(V3),
    /// Each vertex along its own normal, scaled so the moved surface stays parallel to the
    /// original at this distance (Blender's "Extrude Along Normals" with even thickness).
    Shell(f64),
}
