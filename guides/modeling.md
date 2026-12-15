---
title: Modeling
summary: Box modeling with polyforge - the op loop, extrude/inset/bevel chains, real sizes, hard surface, subdivision surfaces, sweeps (pipes, cables), bend/twist/noise deformers, symmetry, lathing, repetition and topology habits.
---

# Modeling

## The loop

1. `scene_info` — what exists, where, how big.
2. `run` a few ops. Read every result line: it reports the mesh counts and what is selected now.
3. `look` — from more than one side when the shape matters:
   `views: ["front", "right", "top", "three_quarter"]`.
4. Repeat. Small batches with one idea each make a failure cheap to fix (the ops before a failing
   one stay applied; `undo` reverts the whole call).

## Selection drives everything

Mesh ops work on the active object's edit selection and leave their result selected, exactly like
Blender: `extrude` selects the new cap, `inset` the inner faces, `bevel` the new faces, `loop_cut`
the new loops. So a chain reads like keystrokes:

```json
[{"op": "add_cube", "name": "Body", "dimensions": [1, 0.6, 0.4], "location": [0, 0, 0.2]},
 {"op": "select", "faces": {"normal": [0, 0, 1]}},
 {"op": "inset", "thickness": 0.08},
 {"op": "extrude", "distance": 0.3},
 {"op": "scale", "factor": [0.8, 0.8, 1]}]
```

When unsure what is selected, start the step with an explicit `select`, or pass the elements
straight to the op (`"faces": {"normal": [0, 0, 1]}`). Selectors are in `get_guide("selection")`.

## Real sizes

Build in metres with `dimensions`, `radius`, `depth`, and keep object scale at 1. Edit distances
(extrude distance, inset thickness, bevel width) are in the object's own units, so an object scaled
2× doubles them. If you scaled an object, `apply_transform` before detailing it.

| Thing | Size |
|---|---|
| Door | 0.9 × 2.1 m |
| Table top | 0.75 m high |
| Chair seat | 0.45 m high |
| Person | 1.7–1.8 m |
| Stair step | 0.18 m rise, 0.28–0.3 m run |
| Wall | 0.1–0.2 m thick, 2.5–3 m high |

## Hard surface

- Block out with boxes and cylinders, placed with `transform`.
- Panels and recesses: `inset`, then `extrude` with a negative distance (or `inset` with
  `depth` < 0). Raised bosses: `inset` then a positive `extrude`.
- Real objects have no razor edges: `bevel` with `edges: {"sharp": 30}`, 2–3 segments, a width of
  1–3 % of the object's size. Bevel last; it multiplies faces.
- Keep it editable with modifiers: `{"op": "modifier_add", "type": "bevel", "width": 0.02, "segments": 3}`,
  plus `mirror`, `array`, `solidify`, `boolean`. Apply one (`modifier_apply`) only when a later
  edit needs its result.
- Holes: a cylinder cutter and the `boolean` op (destructive; removes the cutter), or
  `{"op": "modifier_add", "type": "boolean", "with": "Cutter"}` (keeps the cutter, hidden, so you
  can still move it).

## Smooth and organic shapes

- Start coarse, add edge loops where the curvature changes:
  `{"op": "loop_cut", "edge": {"nearest": [0.5, 0, 0.3]}, "cuts": 2}`.
- `{"op": "shade", "mode": "auto"}` smooths shading but keeps edges sharper than 30° crisp.
- `proportional` on `move`, `rotate` and `scale` pulls nearby vertices along with a smooth falloff,
  for hills, bulges and soft shapes: `{"op": "move", "verts": {"nearest": [0, 0, 0]}, "by": [0, 0, 0.5],
  "proportional": 0.6}` raises a smooth bump on a grid.
- `smooth` relaxes lumpy vertices, `to_sphere` rounds a selection, `randomize` with a tiny amount
  breaks the perfect-CG look on rocks and props.

## Subdivision surface

For anything rounded but clean (product shells, furniture cushions, cars, characters) model a
coarse cage of quads and let the `subdivision` modifier round it:

```json
[{"op": "add_cube", "name": "Cushion", "dimensions": [0.6, 0.6, 0.12]},
 {"op": "modifier_add", "type": "subdivision", "levels": 2},
 {"op": "shade", "mode": "smooth"}]
```

- The cage shrinks: corners pull in a lot, flat middles barely move. Edges stay crisper where loops
  sit close together, so add `loop_cut`s (or a small `bevel` with 2 segments) near edges that must
  stay hard, or mark just those edges as creases, e.g. the top rim of a 0.12 m high cushion:
  `{"op": "mark", "edges": {"and": [{"sharp": 60}, {"where": "z > 0.11"}]}, "mark": "crease"}`.
  Creasing every sharp edge of a box gives the box back.
- Quads only for clean results; triangles and n-gons make pinches. `levels` 2 is plenty to look at;
  each level is 4× the faces, so apply it only when the export needs the dense mesh.
- Stack order matters: `mirror` before `subdivision`, and `solidify` before it for thin shells.

## Pipes, cables, handles, frames

`add_sweep` runs a profile along a path. A round profile is the default:

```json
{"op": "add_sweep", "name": "Cable", "path": [[0, 0, 0.02], [0.3, 0.1, 0.02], [0.5, 0.4, 0.3]],
 "radius": 0.006, "resolution": 8}
```

`resolution` 0 keeps sharp mitred corners (pipes, window frames); 4–12 makes a smooth curve
through the points (cables, hoses, a mug handle). The curve can bulge a few millimetres past the
points on tight bends, so keep a cable's floor points a little above the floor. `profile` takes any closed outline, e.g. a
moulding or a rail cross-section, and `closed: true` makes rings and frames.

## Bending, twisting, noise

Modifiers that reshape the whole mesh around its origin (they need enough edge loops to bend
smoothly, so `loop_cut` with several `cuts` first):

- `simple_deform` with `mode` twist (drill bits, twisted columns), bend (arches, curved
  benches), taper (tapered legs, horns) or stretch.
- `displace` for rocks, terrain and organic wobble: `{"op": "modifier_add", "type": "displace",
  "strength": 0.1, "scale": 0.3}` on a subdivided ico sphere makes a stone.

## Symmetry

Model one half (x ≥ 0) and add `{"op": "modifier_add", "type": "mirror"}`; it welds the seam.
Keep seam vertices exactly on x = 0: select them and flatten them with
`{"op": "scale", "factor": [0, 1, 1], "pivot": [0, 0, 0]}`. `symmetrize` fixes a model whose sides
drifted apart.

## Lathe: vases, bottles, wheels, columns

Draw the half-profile as wire edges in the XZ plane, then spin it around Z:

```json
[{"op": "add_mesh", "name": "Vase", "verts": [[0, 0, 0], [0.3, 0, 0], [0.35, 0, 0.2], [0.2, 0, 0.6], [0.25, 0, 0.8]],
  "edges": [[0, 1], [1, 2], [2, 3], [3, 4]]},
 {"op": "spin", "edges": "all", "angle": 360, "steps": 32},
 {"op": "shade", "mode": "auto"}]
```

`spin` turns around the object's origin unless you pass `center` (a world point), so draw the
profile relative to the origin. A profile point on the axis (x = 0) closes the bottom without a hole. `solidify` gives the walls a
thickness. The `screw` modifier does the same non-destructively, and with `advance` makes threads
and springs.

## Repetition

- `array` modifier for fences, shelves, chains and stairs:
  `{"op": "modifier_add", "type": "array", "count": 10, "relative_offset": [0, 0, 0], "constant_offset": [0, 0.3, 0.18]}`
  on a 1 × 0.3 × 0.18 m step makes open stairs: the steps touch only along their edges. For a
  solid staircase, draw its side profile as one face with `add_mesh` and `extrude` it to the
  width. `merge: true` welds touching copies but keeps the faces between them; `remesh` makes one
  closed solid.
- `duplicate` with an `offset` for a few independent copies.

## Topology habits

- Prefer quads; triangles and n-gons are fine on flat areas that won't deform or be beveled.
- `loop_cut` and `bevel` follow rings of quads; an n-gon stops a loop.
- After `boolean`, `join` or an import: `merge_by_distance`, `recalc_normals`, then
  `look(shading="normals")` — red means a face points inwards.
- `scene_info(fields=["health"])` counts open edges, flipped normals, n-gons and poles.
