# polyforge

A headless 3D modeler for AI agents. It has no GUI: agents drive it through
[MCP](https://modelcontextprotocol.io) or batch JSON op files, and look at their work through
rendered previews. Its tools are modeled on Blender's (primitives, edit-mode operators,
modifiers, booleans, materials, export) but written from scratch in Rust; no Blender code is used.

## Build

```sh
cargo build --release          # → target/release/polyforge
cargo test --workspace
```

## Use it from an agent (MCP)

polyforge speaks MCP over stdio (`polyforge mcp`). This repo has a `.mcp.json`, so Claude Code
started in this folder picks it up after a release build. Elsewhere:

```sh
claude mcp add polyforge -- /path/to/polyforge mcp
```

Other MCP clients: command `/path/to/polyforge`, args `["mcp"]`. Add `--scene file.json` to
open a saved scene at start.

| Tool | What it does |
|------|--------------|
| `scene_info` | Objects, placement, health (holes, flipped normals, floating objects), selection |
| `run` | A list of ops, `[{"op": "add_cube", "size": 2}, ...]`. Each call is one undo step |
| `look` | A PNG preview: shaded, wireframe, x-ray or normals, from named views or the camera, with optional index labels |
| `inspect` | Numbers for one object: bounds, counts, materials, modifiers, element positions |
| `ops_help` | Every op and modifier, or one op's parameters |
| `get_guide` | How-to guides for agents (modeling, selection, materials, scene, animation, cleanup, export, pipeline) |
| `undo` | Steps back (or forward with `redo: true`) |

The guides are also served as `guide://<topic>` resources, and Claude Code users get the
`polyforge` skill in `.claude/skills/polyforge/`.

## Use it from a script (pipeline)

```sh
polyforge run model.json --save scene.json   # ops file: a list, or {"ops": [...]}
echo '[{"op":"add_cube"},{"op":"export","path":"cube.glb"}]' | polyforge run -
polyforge ops                                 # list ops; `polyforge ops bevel` for one
polyforge guide modeling                      # print a guide
```

`run` stops at the first failing op and exits 1. Ops before it stay applied.

`examples/` has complete op files: a mug, a vase, a katana, an animated windmill (spinning
rotor, camera move, sun), and a tentacle rig (four bones waving it, plus a keyed shape key). The
animated ones write a frame strip, an animated PNG and an animated GLB. `examples/katana_vs_blender.py`
builds the same katana with Blender's own operators and measures the two against each other
(`blender -b --factory-startup --python examples/katana_vs_blender.py -- <folder with katana_polyforge.glb>`):
every part but the guard lands within a micrometre of Blender's, and the guard, cut by each
tool's own boolean and bevel, within 0.04 mm.

## What's in it

- **Create**: plane, grid, cube, circle, UV/ico sphere, cylinder, cone, torus, raw mesh data,
  profile sweeps (pipes, cables), empties, cameras, lights (point, sun, spot)
- **Object**: transform (with look-at), apply transform, origin, parenting, join, separate,
  shading, duplicate, delete
- **Edit mode**: selection by world-space rules (normal direction, box, sphere, nearest,
  extreme, loops, rings, linked, material, sharp edges…); move/rotate/scale with pivots;
  extrude, inset, bevel, subdivide, loop cut, bridge, fill, spin, solidify, wireframe, poke,
  bisect, mirror, symmetrize, convex hull, connect vertices, boolean, edge marks
- **Cleanup**: delete, dissolve (verts/edges/faces/limited), merge, merge by distance,
  split, triangulate, tris to quads, normals, smoothing, fill holes
- **Modifiers** (non-destructive, applied on export): array, mirror, solidify, bevel,
  boolean, screw, subdivision, decimate, remesh, simple deform, displace, triangulate,
  weld, smooth, wireframe, edge split
- **Materials**: PBR base color, metallic, roughness, emission, alpha; UV unwrap (smart,
  seams, cube, planar, cylinder, sphere)
- **Animation**: location/rotation/scale keyframes on any object (cameras and lights too) with
  Bezier, linear or constant interpolation, look-at keys for cameras, a timeline (frame, range,
  fps), frame strips in `look`, animated PNG renders, and animated GLB export that keeps the
  hierarchy, with cameras and lights. Bezier curves follow Blender's default auto-clamped,
  continuous-acceleration curves: sampled values match Blender 5.3 to within 2.4e-6, its float
  precision. The windmill's GLB, imported into Blender, follows Blender's own evaluation of the
  same keys to within 2 µm.
- **Rigging**: armatures with bones (edit, pose, keyframe), skinning with automatic bone-heat or
  rigid weights, bone parenting, and shape keys with animated values. The GLB carries them as
  skins and morph targets. Rest and pose frames match Blender 5.3 to within 2e-6, and automatic
  weights match Blender's bone heat to a mean of 0.019 or better on the test meshes. A rigged,
  shape-keyed GLB imported into Blender deforms like polyforge's own evaluation to within
  float precision (about 1e-6 m) on every frame checked.
- **Files**: scene save/load (JSON), import and export OBJ+MTL, STL, PLY, glTF binary (GLB),
  PNG renders
- **Previews**: `look` and `render` draw solid, wireframe, x-ray, normals or rendered shading.
  Rendered lights the scene with its point, sun and spot lights, shadows included, plus the
  world colour. Its diffuse light matches Blender 5.3 Cycles to within 1% (3% on the sharpest
  spot-cone edge).

Units are metres, Z is up and -Y is the front, as in Blender.

## Layout

| Crate | Role |
|-------|------|
| `crates/mesh` | Mesh data (vertex rings), primitives, geometry and topology helpers, selections |
| `crates/edit` | Construction operators: extrude, inset, bevel, loop cut, bridge, spin… |
| `crates/topo` | Booleans, delete/dissolve/merge, normals, bisect, mirror, cleanup |
| `crates/surface` | Subdivision surface, decimation, voxel remesh |
| `crates/shape` | UV projection and unwrap, deformers, profile sweeps |
| `crates/render` | Software rasterizer for `look` and `render` |
| `crates/io` | OBJ, STL, PLY, glTF readers and writers |
| `crates/app` | The `polyforge` binary: scene, op registry, selectors, modifiers, MCP server, guides |

The agent guides live in `guides/*.md` and are compiled into the binary.

## Limits

No weight painting, sculpting, physics, constraints or IK, node systems, text or curve
objects, or photoreal rendering. Previews are a software render, in studio shading or lit by
the scene's lights with hard shadows (diffuse only: no reflections, soft shadows or ambient
occlusion). They are good for checking shape, motion and lighting, not for final images.
Export to Blender or a game engine for those.

## License

MIT
