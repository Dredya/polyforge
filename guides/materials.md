---
title: Materials
summary: PBR materials that export cleanly to glTF/OBJ - creating them, believable values, per-face assignment, glass and emission, UV unwrapping for textures, and what look shows.
---

# Materials

A material is the glTF / Principled BSDF subset: base colour, metallic, roughness, alpha,
emission. Create it once, assign it to objects or to some of their faces.

```json
[{"op": "material", "name": "Brushed Steel", "base_color": [0.6, 0.6, 0.62], "metallic": 1, "roughness": 0.35},
 {"op": "assign_material", "object": "Body", "material": "Brushed Steel"},
 {"op": "material", "name": "Rubber", "base_color": "#1a1a1a", "roughness": 0.85},
 {"op": "assign_material", "object": "Body", "material": "Rubber", "faces": {"normal": [0, 0, -1]}}]
```

- Colour lists are linear 0..1; `"#rrggbb"` strings are sRGB (what colour pickers show) and are
  converted for you. A hex colour looks the way you expect; the same numbers as a list look
  lighter.
- `material` updates only the values you pass, so you can tweak roughness without resetting
  the colour.
- Add ops take `material` directly: `{"op": "add_cylinder", "material": "Rubber"}`.
- Each object has material slots; `assign_material` adds one when needed. Faces created by later
  ops inherit the material of the face they grew from.

## Believable values

| Material | Base colour (linear) | Metallic | Roughness |
|---|---|---|---|
| Painted wall | 0.5–0.7 grey | 0 | 0.8–0.9 |
| Wood, varnished | 0.3, 0.15, 0.06 | 0 | 0.3–0.5 |
| Plastic | any | 0 | 0.3–0.6 |
| Rubber | 0.02–0.05 | 0 | 0.8–0.9 |
| Polished metal | 0.9 | 1 | 0.05–0.2 |
| Brushed metal | 0.6 | 1 | 0.3–0.45 |
| Gold | 1.0, 0.77, 0.34 | 1 | 0.2–0.3 |
| Copper | 0.95, 0.64, 0.54 | 1 | 0.25 |
| Concrete | 0.4–0.5 grey | 0 | 0.9 |
| Glass | 0.9 white | 0 | 0.05, alpha 0.2–0.4 |

Nothing real is pure black or pure white: keep base colours between about 0.02 and 0.9.
Metallic is 0 or 1 for real materials; values in between are for dirt and transitions.

## Glass and lights

- Glass: `alpha` 0.2–0.4 with low roughness; glTF exports it with alpha blending.
- Glowing parts (screens, LEDs, lamps): `emission` colour plus `emission_strength` 1–10.

## UVs for textures

Image textures need UV coordinates, made with `uv_unwrap` (the faces you pass or the selection):

- `method: "smart"` (default): automatic islands; good for props and hard-surface parts.
- `method: "unwrap"`: least stretching, cut where you marked seams. Mark seams along hidden edges
  first: `{"op": "mark", "edges": {"loop": {"nearest": [0.5, 0, 1]}}, "mark": "seam"}`.
- `method: "cube"` with `size` in metres: box mapping at real scale for tiling materials (walls,
  floors, wood, concrete), so 1 m of brick is 1 m everywhere.
- `planar`, `cylinder`, `sphere` for labels, cans and balls.

Unwrap after the shape is final; later edits stretch the UVs.

## Checking

`look` in solid shading shows base colours (lit by a fixed studio light), and
`shading: "rendered"` lights them with the scene's lights. Neither shows metal reflections or
roughness; those appear in the engine or renderer you export to. Use distinct base colours
to check which faces got which material, then set the final values.
