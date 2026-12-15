//! Whole-surface rebuilds: subdivision surface, decimation and voxel remeshing.

use polyforge_mesh::Mesh;

mod decimate;
mod remesh;
mod subsurf;

pub type Result<T> = std::result::Result<T, String>;

/// Catmull-Clark subdivision, `levels` times, like Blender's Subdivision Surface modifier with
/// its defaults: the result is placed on the limit surface (positions match Blender's).
/// Any polygons work (level 1 turns every face corner into a quad); `levels` 0 returns the
/// mesh unchanged. Edges in `Mesh::creases`, open boundaries and non-manifold edges stay
/// sharp; both halves of a split edge keep its sharp/seam/crease marks. Faces keep material
/// and smoothing and UVs are interpolated linearly. Wire edges are split and, as in Blender,
/// a chain of them bends like a crease while its ends (and any face vertex a wire touches)
/// stay put; loose vertices are kept. Errors when the result would exceed 2,000,000 faces.
pub fn subdivision_surface(m: &Mesh, levels: usize) -> Result<Mesh> {
    subsurf::subdivide(m, levels, true)
}

/// Blender's Decimate › Collapse: triangulates, then collapses the edges whose removal changes
/// the shape least (quadric error metrics) until about `ratio` of the triangles remain
/// (`ratio` ≤ 0: as few as topology allows, ≥ 1: unchanged). Open borders, material edges and
/// UV seams keep their outline; collapses that would fold a face or break the manifold are
/// skipped. Faces keep material, smoothing and UVs; edge marks and wire edges follow their
/// vertices. The result is triangles.
pub fn decimate(m: &Mesh, ratio: f64) -> Result<Mesh> {
    decimate::decimate(m, ratio)
}

/// Blender's Remesh › Voxel: rebuilds the mesh as one watertight, manifold surface of quads
/// about `voxel_size` apart, normals out. Inside is decided by winding along three axes
/// (overlapping parts unite, small holes close). Vertices are averaged from where grid lines
/// cross the original surface, so flat and curved areas keep their place while sharp edges
/// round off within a voxel and parts thinner than one vanish. Faces take material and
/// smoothing from the face they cross; UVs, edge marks, wire edges and loose vertices are
/// dropped. Errors for a bad size, a mesh without faces, nothing enclosed, or a grid over 16
/// million cells (naming the smallest size that fits).
pub fn voxel_remesh(m: &Mesh, voxel_size: f64) -> Result<Mesh> {
    remesh::voxel_remesh(m, voxel_size)
}
