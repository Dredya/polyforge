---
title: Pipeline
summary: Running polyforge without MCP - JSON op files, stdin, saved scenes, rendering previews and exporting from scripts and CI.
---

# Pipeline

The same ops run from the command line, for scripts, build steps and agents that prefer files.

```sh
polyforge run chair.json --save chair.scene.json   # run ops, keep the scene
polyforge run more.json --scene chair.scene.json --save chair.scene.json
echo '[{"op": "add_cube"}]' | polyforge run -       # ops on stdin
polyforge ops                                       # every op; `polyforge ops bevel` for one
polyforge guide modeling                            # these guides
```

An op file is a JSON list (or `{"ops": [...]}`), the same objects the MCP `run` tool takes:

```json
[{"op": "add_cylinder", "name": "Mug", "radius": 0.04, "depth": 0.1, "location": [0, 0, 0.05]},
 {"op": "select", "faces": {"normal": [0, 0, 1]}},
 {"op": "inset", "thickness": 0.005},
 {"op": "extrude", "distance": -0.09},
 {"op": "modifier_add", "type": "bevel", "width": 0.002, "segments": 2},
 {"op": "render", "path": "mug.png", "views": ["front", "three_quarter"], "max_size": 512},
 {"op": "export", "path": "mug.glb"}]
```

- Output is one line per op with its result; the exit code is 1 if an op failed (the ops before
  it were applied, and `--save` still writes the scene).
- `render` writes what the `look` tool would show, so a pipeline can keep visual checks.
  With `"animation": true` it writes an animated PNG of the frame range instead.
- `scene_info` and `inspect` are ops too: `{"op": "scene_info", "fields": ["health"]}` before
  `export` prints each mesh's problems (open edges, flipped faces) into the output.
- Scenes saved with `save` or `--save` are JSON and load with `load` or `--scene`.
- Paths are relative to the working directory.
- `examples/` in the polyforge repo has complete op files (mug, vase, katana, and an animated windmill) to start from.
