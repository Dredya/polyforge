//! Shaping tools: UV projection, deformers, and sweeping profiles along paths (pipes, rails,
//! cables).

mod deform;
mod skin;
mod sweep;
mod uv;

use polyforge_mesh::{Mesh, Sel, V2, V3};

pub type Result<T> = std::result::Result<T, String>;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Uv {
    /// Cuts the faces into islands along seams (`Mesh::seams`) and open borders, flattens each
    /// island with least-squares conformal mapping (keeps angles, like Blender's Unwrap), and
    /// packs the islands into 0..1 with `margin` between them.
    Unwrap { margin: f64 },
    /// Each face projected along its dominant axis; `size` metres of surface per UV unit
    /// (box mapping: textures keep real-world scale).
    Cube { size: f64 },
    /// Projection along one axis (0 = X, 1 = Y, 2 = Z), fitted to 0..1.
    Planar { axis: usize },
    /// Around the Z axis through the faces' centre; u = angle, v = height.
    Cylinder,
    /// Latitude-longitude around the faces' centre.
    Sphere,
    /// Groups faces into islands whose normals stay within `angle_limit` radians of each
    /// other, flattens each, and packs them into 0..1 with `margin` between islands.
    Smart { angle_limit: f64, margin: f64 },
}

/// Writes per-corner UVs on the faces. Returns the faces.
pub fn uv_project(m: &mut Mesh, faces: &[usize], method: Uv) -> Result<Sel> {
    uv::uv_project(m, faces, method)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Deform {
    /// Rotates about the axis by `angle` radians in total along the vertices' extent on it.
    Twist { angle: f64 },
    /// Curls the mesh around the axis by `angle` radians in total, as Blender's Simple Deform ›
    /// Bend: for Z the length runs along X and curls toward +Y; for X and Y the length runs
    /// along Z and curls toward +Y and +X. The plane through the origin stays put.
    Bend { angle: f64 },
    /// Scales across the axis linearly along it: 1 at the lowest vertex, 1 + factor at the
    /// highest. Blender counts from the origin instead, so the two agree when the mesh starts
    /// at its origin.
    Taper { factor: f64 },
    /// Stretches along the axis by 1 + factor, thinning across it to keep the volume.
    Stretch { factor: f64 },
}

/// Simple Deform on the vertices, along `axis` (0 = X, 1 = Y, 2 = Z) through `origin`.
pub fn simple_deform(m: &mut Mesh, verts: &[usize], deform: Deform, axis: usize, origin: V3) -> Result<Sel> {
    deform::simple_deform(m, verts, deform, axis, origin)
}

/// Moves vertices along their normals by fractal noise: `strength` metres, features about
/// `scale` metres wide, deterministic per `seed`.
pub fn displace(m: &mut Mesh, verts: &[usize], strength: f64, scale: f64, seed: u64) -> Result<Sel> {
    deform::displace(m, verts, strength, scale, seed)
}

/// Sweeps a closed 2D `profile` (in metres, x right, y up) along `path`, keeping it
/// perpendicular to the path with minimal twist. `closed` joins the path's ends; otherwise
/// `caps` closes the two ends. A profile of one circle makes a pipe. Seen looking along the
/// path, profile x points right and y up (world up for paths that start level). Faces point
/// outwards either way the profile winds; they come path segment by segment, then the start
/// and end caps. UVs: u around the profile, v along the path.
pub fn sweep(profile: &[V2], path: &[V3], closed: bool, caps: bool) -> Result<Mesh> {
    sweep::sweep(profile, path, closed, caps)
}

/// Points on a smooth curve through `points` (Catmull-Rom), `resolution` per segment, for
/// sweeping cables and handles along a few control points.
pub fn smooth_path(points: &[V3], resolution: usize, closed: bool) -> Vec<V3> {
    sweep::smooth_path(points, resolution, closed)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Binding {
    /// Bone heat diffusion, as Blender's With Automatic Weights: weights blend smoothly across
    /// joints and follow the surface, so a bone hidden behind another part doesn't reach it.
    Heat,
    /// Every vertex wholly to the bone whose segment is closest (rigid mechanical parts).
    Nearest,
}

/// Automatic skin weights for `m` from bone segments `(head, tail)` in the mesh's own space.
/// Per vertex: up to 4 `(bone index, weight)` pairs, heaviest first, summing to 1. Loose
/// vertices, and parts that see no bone, fall back to the nearest bone.
pub fn skin_weights(m: &Mesh, bones: &[(V3, V3)], binding: Binding) -> Result<Vec<Vec<(usize, f32)>>> {
    skin::skin_weights(m, bones, binding)
}
