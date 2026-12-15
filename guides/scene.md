---
title: Scene
summary: Building a believable scene - scale, grounding, naming and grouping, composition, cameras, and judging the result with look.
---

# Scene

## Workflow

1. `scene_info` — know what is there and its scale before adding anything.
2. Block out the big shapes at real size first, then the camera. Check proportions with
   `look` before detailing anything.
3. Detail the biggest and most visible things first; small props last.
4. Judge the image, not the plan: is anything floating, sinking, clipping, the wrong size, or
   hidden from the camera?

## Grounding

`scene_info` reports each object's ground state (`on ground`, `floating 0.2 m`,
`below ground by 0.1 m`). To stand a prop on the floor, put its origin at the base and the base
at z = 0:

```json
[{"op": "set_origin", "object": "Chair", "to": "bottom"},
 {"op": "transform", "object": "Chair", "location": [1.2, 0.5, 0]}]
```

Imported models arrive at arbitrary scale: read `world_bounding_box` from the import result,
then `transform` with a `resize` that brings the largest dimension to its real size, then ground
it as above and `apply_transform`.

## Organising

- Name everything you create (`name`); later ops and the user refer to objects by name.
- Group with `collection` names, or parent parts to an empty
  (`{"op": "add_empty", "name": "Desk"}`, then `parent: "Desk"`) so the group moves as one.
- Repeated props: `duplicate` with an `offset`, varying rotation slightly; perfect grids read as
  fake.

## Composition and camera

```json
[{"op": "add_camera", "name": "Cam", "location": [6, -6, 3.5], "look_at": [0, 0, 0.8], "lens": 50}]
```

- The first camera becomes the scene camera; `look(views=["camera"])` shows its framing.
- Lens: 24 mm or wider for interiors, 35–50 mm for natural views, 85 mm+ for products.
- Lights (`add_light`: point, sun, spot, with `look_at`) use Blender's units: watts for point
  and spot (1000 is Blender's default), W/m² for a sun (3 to 5 is bright daylight). They travel
  to engines in GLB exports. `look(shading="rendered")` shows them with their shadows, and
  `render` uses that shading by default when the scene has lights. `set_scene` with `world`
  sets the background and soft all-round light (Blender's 0.05 grey by default).
- Keep the subject off-centre (rule of thirds), with foreground, middle ground and background.
- Small things cluster against larger ones; props rest on surfaces, not near them.

## Looking

- `look` defaults to one three-quarter view. `views: ["front", "right", "top", "three_quarter"]`
  checks proportions from all sides; `["top"]` checks layout and spacing.
- `target: ["Chair"]` frames one object; `isolate: true` hides the rest.
- `shading: "wireframe"` shows topology, `"xray"` hidden parts, `"normals"` flipped faces (red),
  `"rendered"` the scene's own lights and shadows.
- Images stay in the conversation: `max_size: 384` is enough for routine checks.
