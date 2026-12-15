//! MCP server over stdio: newline-delimited JSON-RPC 2.0 (initialize, tools, resources).

use std::io::{self, BufRead, Write};

use serde_json::{Map, Value, json};

use crate::args::parse_spec;
use crate::ops::{self, CATEGORIES};
use crate::scene::{History, Scene};
use crate::{guides, info, look};

const INSTRUCTIONS: &str = "polyforge is a headless 3D modeler with Blender's modeling tools (Z up, metres, -Y is the front).
Loop: scene_info (what's there, sizes) → run (a batch of ops) → look (see it; use it often, with a small max_size for quick checks) → inspect (exact indices and positions when you need them).
Ops work on the active object (the last one added or edited) and its edit selection. Every mesh op leaves its result selected, so chains like extrude → scale → extrude act on the new cap, as in Blender.
Pick geometry with selectors instead of guessing indices: faces {\"normal\": [0,0,1]}, edges {\"sharp\": 30}, verts {\"where\": \"z > 0.5\"}, {\"nearest\": [x,y,z]}; look(labels=\"faces\") prints indices on the image.
Animate with keyframe ops (location, rotation, scale per frame; bones of an armature that skins a mesh; shape key values); look with frames: [1, 12, 24] shows motion as a strip.
Each run call is one undo step. Craft guides cost nothing until loaded: get_guide(topic) with modeling, selection, materials, scene, animation, cleanup, export, pipeline.";

pub struct Server {
    pub scene: Scene,
    history: History,
}

impl Server {
    pub fn new(scene: Scene) -> Self {
        Server { scene, history: History::default() }
    }

    /// Handles one JSON-RPC message; None for notifications and responses.
    pub fn handle(&mut self, msg: &Value) -> Option<Value> {
        let method = msg.get("method")?.as_str()?;
        let id = msg.get("id").cloned();
        let params = msg.get("params").cloned().unwrap_or(json!({}));
        let result: Result<Value, (i64, String)> = match method {
            "initialize" => Ok(json!({
                "protocolVersion": params.get("protocolVersion").and_then(Value::as_str).unwrap_or("2025-06-18"),
                "capabilities": { "tools": { "listChanged": false }, "resources": { "listChanged": false } },
                "serverInfo": { "name": "polyforge", "version": env!("CARGO_PKG_VERSION") },
                "instructions": INSTRUCTIONS,
            })),
            "ping" => Ok(json!({})),
            "tools/list" => Ok(json!({ "tools": tools() })),
            "tools/call" => Ok(self.call(&params)),
            "resources/list" => Ok(json!({ "resources": guides::all().iter().map(|g| json!({
                "uri": format!("guide://{}", g.topic), "name": g.topic, "title": g.title, "description": g.summary, "mimeType": "text/markdown"
            })).collect::<Vec<_>>() })),
            "resources/read" => {
                let uri = params.get("uri").and_then(Value::as_str).unwrap_or("");
                match guides::get(uri.trim_start_matches("guide://")) {
                    Some(g) => Ok(json!({ "contents": [{ "uri": uri, "mimeType": "text/markdown", "text": g.body }] })),
                    None => Err((-32002, format!("resource not found: {uri}"))),
                }
            }
            "prompts/list" => Ok(json!({ "prompts": [] })),
            m if m.starts_with("notifications/") => return None,
            _ => Err((-32601, format!("method not found: {method}"))),
        };
        let id = id?;
        Some(match result {
            Ok(r) => json!({ "jsonrpc": "2.0", "id": id, "result": r }),
            Err((code, message)) => json!({ "jsonrpc": "2.0", "id": id, "error": { "code": code, "message": message } }),
        })
    }

    fn call(&mut self, params: &Value) -> Value {
        let name = params.get("name").and_then(Value::as_str).unwrap_or("");
        let empty = Map::new();
        let args = params.get("arguments").and_then(Value::as_object).unwrap_or(&empty);
        let text = |t: String, err: bool| json!({ "content": [{ "type": "text", "text": t }], "isError": err });
        match name {
            "run" => {
                let (t, err) = self.run(args);
                text(t, err)
            }
            "scene_info" => match info::scene_info(&self.scene, args) {
                Ok(t) => text(t, false),
                Err(e) => text(e, true),
            },
            "inspect" => match info::inspect(&self.scene, args) {
                Ok(t) => text(t, false),
                Err(e) => text(e, true),
            },
            "look" => match look::look(&self.scene, args) {
                Ok((png, caption)) => json!({ "content": [
                    { "type": "image", "data": base64(&png), "mimeType": "image/png" },
                    { "type": "text", "text": caption },
                ], "isError": false }),
                Err(e) => text(e, true),
            },
            "ops_help" => match ops::help(args.get("op").and_then(Value::as_str)) {
                Ok(t) => text(t, false),
                Err(e) => text(e, true),
            },
            "get_guide" => {
                let topic = args.get("topic").and_then(Value::as_str).unwrap_or("");
                match guides::get(topic) {
                    Some(g) => text(g.body.to_string(), false),
                    None => text(format!("No guide called '{topic}'. Guides:\n{}", guides::index()), true),
                }
            }
            "undo" => {
                let steps = args.get("steps").and_then(Value::as_u64).unwrap_or(1).max(1);
                let redo = args.get("redo").and_then(Value::as_bool).unwrap_or(false);
                let mut done = 0;
                for _ in 0..steps {
                    let ok = if redo { self.history.redo(&mut self.scene) } else { self.history.undo(&mut self.scene) };
                    if !ok {
                        break;
                    }
                    done += 1;
                }
                let (u, r) = self.history.depth();
                text(format!("{} {done} step(s). {u} undo and {r} redo steps left. {} objects now.", if redo { "Redid" } else { "Undid" }, self.scene.objects.len()), done == 0)
            }
            _ => text(format!("unknown tool '{name}'"), true),
        }
    }

    /// Runs a batch; ops before a failing one stay applied. One undo step per call.
    pub fn run(&mut self, args: &Map<String, Value>) -> (String, bool) {
        let ops: Vec<Value> = match args.get("ops") {
            Some(Value::Array(v)) => v.clone(),
            Some(Value::String(s)) => match serde_json::from_str::<Value>(s) {
                // Some clients send the list as a JSON string.
                Ok(Value::Array(v)) => v,
                _ => return ("run: ops must be a list of {\"op\": ...} objects".into(), true),
            },
            Some(v @ Value::Object(_)) => vec![v.clone()],
            None if args.contains_key("op") => vec![Value::Object(args.clone())],
            _ => return ("run: pass ops: [{\"op\": \"add_cube\"}, ...]".into(), true),
        };
        let (out, failed) = run_batch(&mut self.scene, &mut self.history, &ops);
        (out, failed)
    }
}

/// Runs ops in order and reports one line per op. Shared by MCP and the CLI.
pub fn run_batch(scene: &mut Scene, history: &mut History, ops: &[Value]) -> (String, bool) {
    let before = scene.clone();
    let mut lines = vec![];
    let mut failed = false;
    for (k, op) in ops.iter().enumerate() {
        let name = op.get("op").and_then(Value::as_str).unwrap_or("?");
        let snap = scene.clone();
        match ops::run_op(scene, op) {
            Ok(Value::String(t)) => lines.push(format!("#{k} {name}:\n{t}")),
            Ok(v) => lines.push(format!("#{k} {name}: {v}")),
            Err(e) => {
                // an op that fails partway changes nothing
                *scene = snap;
                lines.push(format!("#{k} {name} FAILED: {e}"));
                let rest = ops.len() - k - 1;
                lines.push(match (k, rest) {
                    (0, 0) => "Nothing was changed.".to_string(),
                    (0, _) => format!("Nothing was changed; the {rest} op(s) after it were not run."),
                    (_, 0) => format!("Ops #0-#{} were applied (undo reverts the whole call).", k - 1),
                    _ => format!("Ops #0-#{} were applied (undo reverts the whole call); the {rest} op(s) after it were not run.", k - 1),
                });
                failed = true;
                break;
            }
        }
    }
    if lines.len() > (failed as usize) * 2 || !failed {
        history.push(before);
    }
    (lines.join("\n"), failed)
}

fn schema(spec: &'static str) -> Value {
    let mut props = Map::new();
    let mut open = false;
    for p in parse_spec(spec) {
        if p.name == "*" {
            open = true;
            continue;
        }
        let desc = match p.default {
            Some(d) => format!("{} (default {d})", p.doc),
            None => p.doc.to_string(),
        };
        let mut s = match p.ty {
            "num" => json!({ "type": "number" }),
            "int" => json!({ "type": "integer" }),
            "bool" => json!({ "type": "boolean" }),
            "str" => json!({ "type": "string" }),
            "list" => json!({ "type": ["array", "string"], "items": { "type": "string" } }),
            "vec3" => json!({ "type": ["array", "number"], "items": { "type": "number" } }),
            t if t.starts_with("enum(") => json!({ "type": "string", "enum": t[5..t.len() - 1].split('|').collect::<Vec<_>>() }),
            _ => json!({}),
        };
        s["description"] = json!(desc);
        props.insert(p.name.to_string(), s);
    }
    json!({ "type": "object", "properties": props, "additionalProperties": open })
}

fn tools() -> Vec<Value> {
    let mut by_cat = String::new();
    for (cat, _) in CATEGORIES {
        let names: Vec<&str> = ops::ops().iter().filter(|d| d.cat == *cat).map(|d| d.name).collect();
        by_cat += &format!("\n- {cat}: {}", names.join(", "));
    }
    let run_doc = format!(
        "Run modeling ops in order. Each op is an object {{\"op\": name, ...params}}; omitted params use defaults, unknown ones are errors. \
Mesh ops act on the active object's edit selection (pass object to target another) and leave their result selected. \
Selectors for faces/edges/verts params: \"all\", \"selected\", indices, {{\"normal\": [0,0,1]}}, {{\"where\": \"z > 0\"}}, {{\"nearest\": [x,y,z]}}, {{\"sharp\": 30}}, {{\"loop\": ...}}, {{\"not\": ...}} (get_guide(\"selection\")). \
Distances are metres in the object's own space; angles are degrees. Returns one line per op; if one fails, the ones before it stay applied. Call ops_help(op) for an op's parameters.\nOps:{by_cat}\n- modifier types: {}",
        crate::modifiers::MODIFIERS.iter().map(|d| d.kind).collect::<Vec<_>>().join(", ")
    );
    vec![
        json!({
            "name": "scene_info",
            "description": "Facts about the scene as text: objects, where they are, how big, materials, modifiers, and mesh health (fields=[\"health\"]: open edges, flipped normals, ngons…). No image; to see it, use look.",
            "inputSchema": schema(info::INFO_SPEC),
        }),
        json!({
            "name": "run",
            "description": run_doc,
            "inputSchema": { "type": "object", "properties": { "ops": { "type": "array", "items": { "type": "object", "properties": { "op": { "type": "string" } }, "required": ["op"] }, "description": "the ops, in order" } }, "required": ["ops"] },
        }),
        json!({
            "name": "look",
            "description": "See the scene as one image (a software render, instant). Views are tiled; axis views are orthographic, three_quarter perspective. labels=\"faces\" prints face indices on the edited object so you can pick them; shading=\"normals\" shows flipped faces in red, shading=\"rendered\" the scene's lights and shadows; frames=[1, 12, 24] shows animation frames side by side. Images stay in the conversation, so keep max_size small for routine checks.",
            "inputSchema": schema(look::LOOK_SPEC),
        }),
        json!({
            "name": "inspect",
            "description": "Lists a mesh's faces, vertices or edges with indices and world positions (filter with a selector, page with offset). Use it when you need exact indices or coordinates.",
            "inputSchema": schema(info::INSPECT_SPEC),
        }),
        json!({
            "name": "ops_help",
            "description": "Parameters of an op or modifier type (name, type, default, meaning). Without op: every op by category.",
            "inputSchema": { "type": "object", "properties": { "op": { "type": "string", "description": "op or modifier type" } } },
        }),
        json!({
            "name": "get_guide",
            "description": format!("Craft guide for modeling with polyforge, loaded only when needed. Topics:\n{}", guides::index()),
            "inputSchema": { "type": "object", "properties": { "topic": { "type": "string" } }, "required": ["topic"] },
        }),
        json!({
            "name": "undo",
            "description": "Reverts the last run call(s) (each run is one step), or redoes them with redo=true.",
            "inputSchema": { "type": "object", "properties": { "steps": { "type": "integer", "description": "how many (default 1)" }, "redo": { "type": "boolean" } } },
        }),
    ]
}

pub fn serve(scene: Scene) -> io::Result<()> {
    let mut server = Server::new(scene);
    let stdin = io::stdin();
    let mut stdout = io::stdout().lock();
    for line in stdin.lock().lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        let reply = match serde_json::from_str::<Value>(&line) {
            Ok(Value::Array(batch)) => {
                let out: Vec<Value> = batch.iter().filter_map(|m| server.handle(m)).collect();
                (!out.is_empty()).then(|| Value::Array(out))
            }
            Ok(msg) => server.handle(&msg),
            Err(e) => Some(json!({ "jsonrpc": "2.0", "id": null, "error": { "code": -32700, "message": format!("parse error: {e}") } })),
        };
        if let Some(r) = reply {
            writeln!(stdout, "{r}")?;
            stdout.flush()?;
        }
    }
    Ok(())
}

fn base64(bytes: &[u8]) -> String {
    const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for c in bytes.chunks(3) {
        let n = (c[0] as u32) << 16 | (*c.get(1).unwrap_or(&0) as u32) << 8 | *c.get(2).unwrap_or(&0) as u32;
        for k in 0..4 {
            if k <= c.len() {
                out.push(T[(n >> (18 - 6 * k) & 63) as usize] as char);
            } else {
                out.push('=');
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn base64_matches_rfc4648() {
        assert_eq!(base64(b""), "");
        assert_eq!(base64(b"f"), "Zg==");
        assert_eq!(base64(b"fo"), "Zm8=");
        assert_eq!(base64(b"foobar"), "Zm9vYmFy");
    }

    #[test]
    fn handshake_tools_and_a_failing_batch() {
        let mut s = Server::new(Scene::default());
        let init = s.handle(&json!({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2025-06-18"}})).unwrap();
        assert_eq!(init["result"]["protocolVersion"], "2025-06-18");
        assert!(s.handle(&json!({"jsonrpc": "2.0", "method": "notifications/initialized"})).is_none());
        let list = s.handle(&json!({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})).unwrap();
        assert_eq!(list["result"]["tools"].as_array().unwrap().len(), 7);
        let call = |s: &mut Server, args: Value| s.handle(&json!({"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": "run", "arguments": args}})).unwrap();
        // the second op fails after adding its cube: the failed op leaves nothing behind
        let r = call(&mut s, json!({"ops": [{"op": "add_cube"}, {"op": "add_cube", "material": "Nope"}, {"op": "add_plane"}]}));
        let text = r["result"]["content"][0]["text"].as_str().unwrap();
        assert!(text.contains("#1 add_cube FAILED") && text.contains("#0-#0 were applied"), "{text}");
        assert_eq!(r["result"]["isError"], true);
        assert_eq!(s.scene.objects.len(), 1);
        let u = s.handle(&json!({"jsonrpc": "2.0", "id": 4, "method": "tools/call", "params": {"name": "undo", "arguments": {}}})).unwrap();
        assert_eq!(u["result"]["isError"], false);
        assert!(s.scene.objects.is_empty());
    }

    #[test]
    fn examples_run_cleanly() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
        for entry in std::fs::read_dir(dir).unwrap() {
            let path = entry.unwrap().path();
            if path.extension().is_none_or(|e| e != "json") {
                continue;
            }
            let ops: Vec<Value> = serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
            // only the modeling has to work here; writing files is the pipeline's business
            let ops: Vec<Value> = ops.into_iter().filter(|o| !matches!(o["op"].as_str(), Some("render" | "export" | "save"))).collect();
            let (mut s, mut h) = (Scene::default(), History::default());
            let (out, failed) = run_batch(&mut s, &mut h, &ops);
            assert!(!failed, "{}: {out}", path.display());
            for i in (0..s.objects.len()).filter(|&i| s.objects[i].mesh().is_some()) {
                let m = s.evaluated(i).unwrap();
                m.validate().unwrap();
                let health = crate::info::health(&m);
                let good = health.contains(", closed") && !health.contains("inconsistently") && !health.contains("inwards");
                assert!(good, "{} {}: {health}", path.display(), s.objects[i].name);
            }
        }
    }
}
