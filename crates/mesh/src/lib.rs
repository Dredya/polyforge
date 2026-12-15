//! Core polygon mesh for polyforge.
//!
//! Storage is deliberately plain: a vertex array, a face list (each face an ordered ring of
//! vertex indices, counter-clockwise seen from outside) and the few wire edges no face uses.
//! Adjacency is not stored: build a [`Topology`] when an operation needs it. Nothing has to be
//! kept in sync, so any operation that leaves `verts`/`faces` consistent leaves a valid mesh.
//!
//! Conventions (same as Blender): Z up, -Y is the front, metres, right-handed.

pub mod geom;
pub mod material;
pub mod mesh;
pub mod prim;
pub mod select;
pub mod topo;

pub use glam::{DMat3 as M3, DMat4 as M4, DQuat as Quat, DVec2 as V2, DVec3 as V3, EulerRot};
pub use material::Material;
pub use mesh::{Edge, Face, Mesh, Stats, ek};
pub use select::Sel;
pub use topo::Topology;

/// Distances below this are treated as zero by geometric predicates.
pub const EPS: f64 = 1e-9;
