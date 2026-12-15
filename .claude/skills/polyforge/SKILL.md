---
name: polyforge
description: Model, animate and export 3D assets with polyforge, the headless Blender-style modeler (MCP tools run, look, scene_info, inspect, ops_help, get_guide, undo; or the `polyforge run` CLI). Use for any request to build or change a 3D model, prop, blockout or scene with polyforge, to bevel/extrude/boolean/lathe geometry, to keyframe objects, cameras or lights, or to export GLB (animated), OBJ, STL or PLY from it.
---

# polyforge

polyforge is a headless 3D modeler: Blender's modeling tools behind an MCP server, no GUI. Units
are metres, Z is up, -Y is the front.

## Setup (once)

```sh
cargo build --release                  # in the polyforge repo
claude mcp add polyforge -- "$PWD/target/release/polyforge" mcp
```

Inside the repo, `.mcp.json` already registers it. Without MCP, the same ops run as files:
`polyforge run ops.json --save scene.json` (see `polyforge guide pipeline`).

## The loop

1. `scene_info` — what exists, sizes, ground contact. Add `fields: ["health"]` before export.
2. `run` with a small batch of ops: `{"ops": [{"op": "add_cube", "dimensions": [1, 0.5, 0.3]}, ...]}`.
   Read each result line; it gives counts and the current selection.
3. `look` — check visually after every few batches. `views: ["front", "right", "top", "three_quarter"]`
   for proportions, `labels: "faces"` to read indices, `shading: "normals"` for flipped faces (red).
   Use `max_size: 384` for routine checks; images stay in context.
4. `inspect` when you need exact indices or coordinates.
5. `undo` reverts a whole `run` call.

## What to know before the first op

- Mesh ops act on the active object's edit selection and leave the result selected (extrude
  selects the new cap), so `select → inset → extrude → scale` chains work like Blender keystrokes.
- Prefer selectors to indices: `faces: {"normal": [0, 0, 1]}`, `edges: {"sharp": 30}`,
  `verts: {"where": "z > 0.5"}`, `edge: {"nearest": [x, y, z]}` for `loop_cut`.
- Build at real size with `dimensions`/`radius`, keep scale 1; `apply_transform` if you scale.
- Unknown parameters are errors with a "did you mean"; `ops_help` (no args) lists every op,
  `ops_help(op="bevel")` gives one op's parameters, also for modifier types.
- Modifiers (`modifier_add` with `type`: mirror, array, bevel, solidify, boolean, screw,
  subdivision, simple_deform, displace, decimate, remesh, …) keep work editable;
  `modifier_apply` bakes them.
- Rounded clean shapes: a coarse quad cage plus the `subdivision` modifier. Pipes, cables and
  handles: `add_sweep` along a path. Textures: `uv_unwrap` before export.
- Animation: `keyframe` location/rotation/scale (or `look_at` for cameras) at a frame,
  `set_scene` for frame/fps/range, rigid moving parts parented under keyed empties. Bodies that
  bend get an armature: `add_armature` with bones, `skin` the mesh, `keyframe` with `bone`.
  Blinks and squashes are `shape_key`s keyed by value. Check motion with
  `look(frames=[1, 12, 24])`; `render` with `animation: true` writes an animated PNG, and `.glb`
  export carries the hierarchy, skins, shape keys and motion.

## Guides

Load the one that fits the task before starting it (`get_guide(topic)`, or `polyforge guide <topic>`):

| Topic | When |
|---|---|
| modeling | any modeling: chains, hard surface, subdivision, sweeps, deformers, symmetry, lathe, arrays, topology |
| selection | choosing faces/edges/verts; every selector |
| materials | colours and PBR values, per-face assignment, UV unwrapping |
| scene | layout, grounding, cameras, lights, organising, checking with look |
| animation | keyframes, easing, pivots and parented rigs, camera moves, frame strips, animated PNG and GLB |
| cleanup | doubles, normals, holes, non-manifold, boolean leftovers, remesh, decimate |
| export | engines (GLB), 3D printing (STL units, closed meshes), OBJ, PLY |
| pipeline | running ops from files, scripts and CI |

## Finish

Check `scene_info(fields=["health"])` (closed, no flipped edges; in a CLI op file use
`{"op": "scene_info", "fields": ["health"]}` and a `render` op), `look` once more from the
three-quarter view, then `{"op": "export", "path": "out/model.glb"}`. Tell the user where the
file is and what the model contains.
