---
title: Animation
summary: Keyframing objects, cameras and lights - the timeline, easing, pivots, parented rigs, bones and skinning, shape keys, camera moves, checking motion with frame strips, animated previews and animated GLB export.
---

# Animation

polyforge animates as Blender does: location, rotation and scale keyframes on objects, bones
that bend a skinned mesh, and shape keys. Rigid moving parts are separate objects parented into a
hierarchy (a windmill's rotor, a robot's arm, a car's wheels); bodies that bend get an armature
(a character, a tail, a cable); a face's blink or smile is a shape key.

## The timeline

```json
{"op": "set_scene", "fps": 24, "frame_start": 1, "frame_end": 96}
```

- `frame_end` defaults to the last keyframe. 24 fps × 4 s = 96 frames.
- `{"op": "set_scene", "frame": 48}` goes to a frame: every animated object takes its pose
  there, and `look`, `scene_info` and `export` show that frame.

## Keyframes

```json
[{"op": "keyframe", "object": "Ball", "frame": 1, "location": [0, 0, 2]},
 {"op": "keyframe", "object": "Ball", "frame": 12, "location": [0, 0, 0.25]},
 {"op": "keyframe", "object": "Ball", "frame": 24, "location": [0, 0, 2]}]
```

- `keyframe` keys the values you give at `frame` (default: the current one), like Blender's I
  key. `channels` (location, rotation, scale) also keys those as they stand on that frame, so
  `location` plus `channels: ["scale"]` keys both. A key on the same frame replaces the old one.
- Keying another frame goes there first: the object and its parents take their pose on that
  frame, then your values apply. The scene itself stays on its current frame.
- Values are the object's own channels. For a parented object they are relative to the
  parent, so a child keyed at rotation 0 keeps following its parent.
- Rotation is Euler XYZ degrees, interpolated per axis: `[0, 0, 0]` to `[0, 0, 360]` is a full
  turn, and `[0, 0, 720]` is two.
- The keyframe op leaves the scene on its current frame. A plain `transform` of a keyed
  channel only lasts until the frame changes (the result warns you). Key it to keep it.
- A channel with a single key holds that value on every frame. To move from one pose to
  another, key the channel at both frames, start included.
- `keyframe_delete` removes one frame's keys, or all of an object's keys.

## Easing

`interpolation` shapes the motion from that key to the next:

| Value | Motion | Use for |
|---|---|---|
| `bezier` (default) | eases out of the key and into the next, as Blender's default curves | most moves, cameras |
| `linear` | constant speed | spinning wheels, rotors, turntables, conveyor belts |
| `constant` | holds, then jumps at the next key | blinking lights, stepped or stop-motion moves |

A key between a higher and a lower neighbour passes through smoothly. A peak, a dip, and the
first and last keys come to a stop. So a ball keyed only at its top and floor heights also
slows down as it lands. For a hard bounce, key the frames just before and after the contact
too, and make the frame before and the contact itself `linear`:

```json
[{"op": "keyframe", "object": "Ball", "frame": 1, "location": [0, 0, 2.25]},
 {"op": "keyframe", "object": "Ball", "frame": 11, "location": [0, 0, 0.85], "interpolation": "linear"},
 {"op": "keyframe", "object": "Ball", "frame": 12, "location": [0, 0, 0.25], "interpolation": "linear"},
 {"op": "keyframe", "object": "Ball", "frame": 13, "location": [0, 0, 0.85]},
 {"op": "keyframe", "object": "Ball", "frame": 24, "location": [0, 0, 2.25]}]
```

## Pivots and rigs

An object rotates about its origin. Put the origin where the hinge is first:

```json
[{"op": "set_origin", "object": "Door", "to": "point", "point": [-0.45, 0, 0]},
 {"op": "keyframe", "object": "Door", "frame": 1, "rotation": [0, 0, 0]},
 {"op": "keyframe", "object": "Door", "frame": 30, "rotation": [0, 0, -100]}]
```

- `set_origin` and `apply_transform` refuse objects whose keys they would fight, and
  `apply_transform` refuses a parent whose children are keyed. Set origins and apply scale
  before animating. Moving a parent's origin leaves its children where they are, keyed paths
  included.
- Several parts that turn together go under an empty: `add_empty`, then `parent` on each part's
  add op (or `set_object` with `parent`). Key the empty. Limbs chain the same way: upper arm →
  forearm → hand, each with its origin at its joint.
- Parent before animating. Keys are relative to the parent, so `set_object` won't move a keyed
  object to a new parent while keeping its place; `keep_transform: false` plays its keys
  relative to the new parent instead.
- Loops: make the last key's pose equal the first's, one frame past `frame_end`. For example, a
  rotor keyed `[0, 0, 0]` on frame 1 and `[0, 360, 0]` on frame 97 with `linear`, with
  `frame_end` 96, repeats seamlessly.
- `duplicate` copies the keys, and with an `offset` the copy's whole path shifts.

## Bones and skinning

An armature is a skeleton whose bones bend a mesh:

```json
[{"op": "add_armature", "name": "Rig", "bones": [
   {"name": "spine", "head": [0, 0, 0.9], "tail": [0, 0, 1.4]},
   {"name": "arm.L", "head": [0.2, 0, 1.35], "tail": [0.7, 0, 1.35], "parent": "spine"}]},
 {"op": "skin", "object": "Body", "armature": "Rig"},
 {"op": "keyframe", "object": "Rig", "bone": "arm.L", "frame": 1, "rotation": [0, 0, 0]},
 {"op": "keyframe", "object": "Rig", "bone": "arm.L", "frame": 24, "rotation": [0, 0, 70]}]
```

- Bones are given in the armature's own space: the world when it sits at the origin unrotated.
  A bone's Y axis runs from head to tail and `roll` turns it about that axis. A child bone
  follows its parent's pose.
- `pose` sets a bone's location, rotation and scale relative to its rest, in the bone's own axes:
  X and Z rotations bend it, Y twists it. `keyframe` with `bone` keys it. `edit_bones` adds,
  moves, re-parents or deletes bones.
- `skin` binds a mesh with automatic weights. `weights: "auto"` (bone heat) bends bodies and
  cloth smoothly; `"rigid"` puts each vertex on its nearest bone, for mechanical parts. It adds
  an Armature modifier and parents the mesh to the armature. The Armature modifier stays last
  in the stack (modifiers added later go before it), so mirror and subdivision come first and
  each side follows its own bones, in previews and the GLB alike. Its result counts the
  vertices each bone moves, so a bone that moves nothing shows up.
- Put the bones inside the mesh along the limbs, with a head at every joint that should bend,
  and model before skinning. There is no weight painting: weights are worked out from the mesh
  and the bones' rest, so editing either re-weights it.
- To carry a rigid prop (a sword in a hand), parent it to a bone: `"parent": "Rig",
  "parent_bone": "hand.R"` on the add op or on `set_object`.
- `look` draws bones as blue-grey octahedra. `shading: "xray"` shows them inside the mesh, and
  `bones: false` hides them. `render` leaves them out unless `bones: true`, and rendered
  shading never shows them.
- Deleting a bone or object that keyed objects hang from leaves their keys as they were, so
  they now play relative to the new parent; the result's note names them so you can re-key.

## Shape keys

A shape key stores another shape of the same mesh (a blink, a smile, a squash), mixed in by a
value from 0 to 1:

```json
[{"op": "shape_key", "object": "Head", "name": "blink", "ops": [{"op": "move", "verts": {"where": "z > 1.62"}, "by": [0, 0, -0.02]}]},
 {"op": "keyframe", "object": "Head", "shape_key": "blink", "frame": 1, "value": 0},
 {"op": "keyframe", "object": "Head", "shape_key": "blink", "frame": 4, "value": 1}]
```

- `ops` are edit ops that only move vertices, run on the mesh with the key fully on. `from`
  takes the shape from another mesh with the same vertices. `value` sets how much shows now.
- Add shape keys after modeling: ops that add or remove vertices refuse a mesh with shape keys,
  as Blender does. `delete: true` removes one.
- Shape keys apply before modifiers, so they work under mirror, subdivision and an armature.
  The GLB mixes them in a straight line, so under modifiers that don't (twist, solidify) only
  values 0 and 1 match the preview; the export notes say how far off the values between are.

## Cameras and lights

```json
[{"op": "add_camera", "name": "Cam", "location": [9, -11, 3], "lens": 27},
 {"op": "keyframe", "object": "Cam", "frame": 1, "location": [9, -11, 3], "look_at": [0, 0, 4]},
 {"op": "keyframe", "object": "Cam", "frame": 96, "location": [2, -9, 6.5], "look_at": [0, 0, 5]}]
```

- `look_at` in a keyframe keys the rotation that aims the camera at a point, from where the
  camera is on that frame. Between keys the aim is interpolated, so a target that leaves the
  frame mid-move needs a key in between. Give `look_at` or `rotation`, not both.
- An orbit is an empty at the centre, keyed `linear` from `[0, 0, 0]` to `[0, 0, 360]`, with the
  camera parented to it.
- `add_light` (point, sun, spot) adds lights that animate the same way. `render` (and `look`
  with `shading: "rendered"`) lights each frame with them, shadows included, and they go into
  the GLB.

## Checking motion

- `look` with `frames: [1, 24, 48, 72]` draws one tile per frame from one view. The view holds
  still over all of them, so motion reads as change between tiles. Use `views: ["camera"]` to
  check a camera move.
- Symmetric parts hide motion. A four-blade rotor looks the same every 90°, so pick frames
  that aren't a quarter turn apart.
- Keyframe results list each channel's key count, and `scene_info` lists keys per object
  (`keys: rotation 2 on 1..97`), bone keys, shape keys and the timeline.

## Output

- `{"op": "render", "path": "out/anim.png", "animation": true}` writes an animated PNG of the
  whole range. It loops at the scene's fps and plays in browsers. It defaults to 384 px;
  `step: 2` halves the frames.
- `{"op": "export", "path": "out/anim.glb", "objects": ["Windmill", "Cam", "Sun"]}`: glTF carries
  the animation, sampled every frame from `frame_start` (time 0) to the end, and the cameras
  and lights named in `objects`. Engines and Blender play it as one clip; Blender's importer
  starts it on frame 0. OBJ, STL and PLY have no animation and get the current frame.
- The GLB keeps the hierarchy: every object is a node under its parent, empties included, with
  its own motion. Armatures become skins with a node per bone, and shape keys become morph
  targets; Blender and engines import them as armatures and shape keys. An armature that skins
  no exported mesh (one that only carries parts hung on its bones) comes in as a tree of
  empties instead, with the same motion.
