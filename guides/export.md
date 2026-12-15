---
title: Export
summary: Getting models out - glTF for engines and the web, OBJ, STL for 3D printing, PLY, plus transforms, origins, naming, triangle budgets and units.
---

# Export

`{"op": "export", "path": "out/chair.glb"}` writes every visible mesh with modifiers applied
(and, for .glb, the empties and armatures). Pass `objects` to export a subset; a named empty or
armature brings everything under it. The format follows the extension.

| Format | Use | Notes |
|---|---|---|
| `.glb` | Godot, Unity, Unreal, three.js, Blender | materials, the object hierarchy, skins and shape keys, Y-up conversion done for you, animation, and the cameras and lights named in `objects` |
| `.obj` + `.mtl` | universal interchange | polygons kept, materials as MTL, Y up |
| `.stl` | 3D printing | triangles only, no materials, Z up, no units |
| `.ply` | scanning and point tools | positions and faces, Z up |

## Before exporting for an engine

- `apply_transform` (rotation and scale) on every mesh, so the engine sees scale 1.
- Origins where the engine expects them: `set_origin` with `to: "bottom"` for props that stand on
  the floor; doors pivot at the hinge (`to: "point"`).
- Names follow the engine: Unreal `SM_Name` meshes and `UCX_Name` convex collision; Godot `-col`
  and `-colonly` suffixes. Collision meshes are simple boxes and convex hulls (`convex_hull`).
- Budgets: hero character 15–50k triangles, prop 500–5k, background 50–500. `scene_info` and
  the export result report triangle counts. `limited_dissolve` cuts flat-area triangles first;
  the `decimate` modifier handles dense curved meshes.
- Textures need UVs: `uv_unwrap` (see the materials guide). OBJ and glTF export them.

## 3D printing

- The mesh must be closed with outward normals: `scene_info(fields=["health"])` should say
  `closed` with no flipped or non-manifold edges (see `get_guide("cleanup")`).
- Walls at least 1–2 mm thick (`solidify` sheet parts).
- STL has no units and slicers read millimetres. polyforge works in metres, so a 50 mm part
  modeled as 0.05 m needs `"scale": 1000` on the export.

## Animation, rigs, cameras and lights

GLB keeps the scene's tree: every object is a node under its parent, empties too, with its own
keyed motion sampled once per frame of the range. Armatures become glTF skins with a node per
bone; the skinned mesh sits at the root, as glTF expects. Shape keys become morph targets with
their animated values. Blender imports both back as an armature and shape keys; an armature
that skins no exported mesh comes in as empties, with the same motion. Cameras and
lights go in when `objects` names them or a group they are under:
`{"op": "export", "path": "out/scene.glb", "objects": ["House", "Cam", "Sun"]}`. A camera's lens
comes back into Blender as the same mm value. The result's `notes` name what glTF can't hold,
such as an animated boolean cutter. The other formats write the current frame only, with
bones and shape keys applied. See `get_guide("animation")`.

## Importing

`import` reads .glb/.gltf, .obj (+ .mtl beside it), .stl and .ply. Results report each object's
`world_bounding_box`; scale and ground imports from it (`get_guide("scene")`). Run
`merge_by_distance` on STL and OBJ imports that come in as separate triangles.
