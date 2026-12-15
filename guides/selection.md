---
title: Selection
summary: Every selector for verts/edges/faces parameters, how selections flow between ops, and how to find indices with look labels and inspect.
---

# Selection

Mesh ops read the object's edit selection unless you pass `faces`, `edges` or `verts`. Each op
leaves its result selected. Selections always hold all three kinds, flushed like Blender's: a face
selection includes its edges and vertices; a vertex selection includes the edges and faces whose
vertices are all selected.

## Selectors

Positions, directions and boxes are in world space. Angles are degrees.

| Selector | Picks |
|---|---|
| `"all"`, `"none"`, `"selected"` | everything, nothing, the current selection |
| `[3, 4, 5]` | indices of the kind the parameter wants |
| `[[0, 1], [1, 2]]` | edges as vertex pairs |
| `{"normal": [0, 0, 1], "angle": 10}` | faces facing that way (default 10°) |
| `{"where": "z > 0.5 and x < 0"}` | elements whose centre passes (`< <= > >=` on x, y, z) |
| `{"box": [[x0, y0, z0], [x1, y1, z1]]}` | centres inside the box (`null` = unbounded) |
| `{"sphere": [[x, y, z], r]}` | centres within r |
| `{"nearest": [x, y, z], "count": 1}` | the closest elements |
| `{"extreme": "+z", "tolerance": 0.0001}` | elements at the far end of an axis (the top ring of a cylinder) |
| `{"material": "Glass"}` | faces using a material of the object |
| `{"sharp": 30}` | edges whose faces meet sharper than 30° |
| `"boundary"`, `"non_manifold"` | open edges; edges not shared by exactly two faces |
| `"loose"` | vertices no face uses, and wire edges |
| `"marked_sharp"`, `"seams"`, `"creases"` | edges marked with `mark` |
| `{"loop": <edges>}`, `{"ring": <edges>}` | edge loops / rings through those edges |
| `{"linked": <sel>}` | everything connected to it |
| `{"grow": <sel>, "steps": 1}` | one ring more (negative: less) |
| `{"region_boundary": <faces>}` | the outline edges of a face region |
| `{"faces": <sel>}`, `{"edges": <sel>}`, `{"verts": <sel>}` | resolve as that kind, then convert |
| `{"and": [...]}`, `{"or": [...]}`, `{"not": <sel>}` | combine |

Examples:

- Top face of a box: `"faces": {"normal": [0, 0, 1]}`.
- Its rim, to bevel: `"edges": {"faces": {"normal": [0, 0, 1]}}`.
- Every hard edge: `"edges": {"sharp": 30}`.
- Front faces except the bottom row: `{"and": [{"normal": [0, -1, 0]}, {"where": "z > 0.1"}]}`.
- A cylinder's top rim: `{"loop": {"nearest": [1, 0, 1]}}` (with edges). A plain cylinder has no
  loop around its middle: `loop_cut` one first, then pick it the same way.
- Seam vertices of a mirrored half: `"verts": {"where": "x < 0.001 and x > -0.001"}`.

## Building a selection step by step

```json
[{"op": "select", "faces": {"normal": [0, 0, 1]}},
 {"op": "select", "faces": {"normal": [0, -1, 0]}, "mode": "add"},
 {"op": "select", "faces": {"where": "x < 0"}, "mode": "remove"}]
```

`select` lists the chosen indices when there are 24 or fewer, so you can reuse them.

## Finding indices

- `look` with `labels: "faces"` (or `"verts"`, `"edges"`) prints the indices of the selected elements,
  or of all of them when nothing is selected, on visible elements only. Combine with a view that
  faces the part, e.g. `views: ["top"]`.
- `inspect` lists elements with world centres, normals and areas; filter with `select` and page
  with `offset`.

Indices change when an op adds or removes geometry; re-read them after topology changes rather
than reusing old numbers. Geometric selectors survive topology changes, which is why they are
the better default.
