---
title: Cleanup
summary: Diagnosing and fixing mesh problems - scene_info health, doubles, flipped normals, holes, non-manifold edges, n-gons, remesh and decimate, and preparing imported or boolean results.
---

# Cleanup

## Diagnose

`scene_info` with `fields: ["health"]` reports per mesh: triangles, quads, n-gons, whether it is
closed, boundary (open) edges, non-manifold edges (shared by 3+ faces), wire edges, loose
vertices, zero-area faces, inconsistently wound faces, poles of 6+ edges, inward normals and UVs.
`look` with `shading: "normals"` shows flipped faces in red; `"wireframe"` shows topology.

## Fix, in this order

```json
[{"op": "merge_by_distance", "distance": 0.0001},
 {"op": "delete_geometry", "verts": "loose"},
 {"op": "recalc_normals"},
 {"op": "fill_holes", "max_sides": 8}]
```

1. `merge_by_distance` welds duplicate vertices (STL imports, joins, copies placed edge to edge).
   Raise the distance only as far as the gaps you see.
2. Remove what is not part of the surface: loose vertices and stray wire edges.
3. `recalc_normals` makes winding consistent and outward per connected part. Use
   `flip_normals` on specific faces only when a part is intentionally inside-out.
4. `fill_holes` closes open boundaries (needed for 3D printing and solid booleans). Inspect
   big holes first: `look` with `edges: "boundary"` selected (`select`, then `look` with
   `selection: true`).
5. Select `"non_manifold"` edges to find fins and internal faces; delete the extra faces.

## Reduce

- `limited_dissolve` (angle 5°) merges flat areas into n-gons without changing the shape: good
  for boolean results and scans of hard-surface objects.
- `tris_to_quads` turns triangulated imports back into quads where flat enough, which brings back
  edge loops for `loop_cut` and `bevel`.
- `triangulate` for engines or exports that need triangles (glTF triangulates anyway).

## Rebuild

- `remesh` modifier (`voxel_size` ≈ 1/50 of the object's size) rebuilds a messy mesh — overlapping
  parts, many booleans, imported scans — as one closed surface of even quads. It loses sharp edges
  and UVs, so use it before detailing, then `decimate` or keep it as is.
- `decimate` modifier with `ratio` 0.1–0.5 cuts the triangle count of dense meshes (remeshed,
  subdivided, scanned) while keeping the silhouette.

## After booleans

Booleans leave long thin triangles and coplanar splits. Run `merge_by_distance`, then
`limited_dissolve`, and `look` with `shading: "wireframe"`. Bevel after the boolean, not before.
