//! polyforge: headless 3D modeling for AI agents.
//!
//!   polyforge mcp [--scene FILE]                      MCP server on stdio
//!   polyforge run [FILE|-] [--scene FILE] [--save FILE]   run a JSON op list
//!   polyforge ops [NAME]                              op reference
//!   polyforge guide [TOPIC]                           agent guides

mod anim;
mod args;
mod edit_ops;
mod export;
mod guides;
mod info;
mod look;
mod mcp;
mod modifiers;
mod rig;
mod rig_ops;
mod ops;
mod scene;
mod selector;

use std::io::{IsTerminal, Read};
use std::process::ExitCode;

use scene::{History, Scene};

const USAGE: &str = "polyforge — headless 3D modeling for AI agents

Usage:
  polyforge mcp [--scene FILE]                           serve MCP over stdio (add this to your agent's MCP config)
  polyforge run [FILE|-] [--scene FILE] [--save FILE]    run ops from a JSON file or stdin: [{\"op\": ...}, ...]
  polyforge ops [NAME]                                   list ops, or one op's parameters
  polyforge guide [TOPIC]                                print a guide (no topic: list them)";

fn flag(args: &[String], name: &str) -> Option<String> {
    args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).cloned()
}

fn load_scene(path: Option<String>) -> Result<Scene, String> {
    let Some(p) = path else { return Ok(Scene::default()) };
    let text = std::fs::read_to_string(&p).map_err(|e| format!("can't read {p}: {e}"))?;
    serde_json::from_str(&text).map_err(|e| format!("{p} is not a polyforge scene: {e}"))
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let result = match args.first().map(String::as_str) {
        _ if args.iter().any(|a| a == "--help" || a == "-h") => Ok(USAGE.to_string()),
        Some("mcp") => load_scene(flag(&args, "--scene")).and_then(|s| mcp::serve(s).map_err(|e| e.to_string())).map(|_| String::new()),
        Some("run") => run(&args),
        Some("ops") => ops::help(args.get(1).map(String::as_str)),
        Some("guide") => match args.get(1) {
            Some(t) => guides::get(t).map(|g| g.body.to_string()).ok_or_else(|| format!("no guide '{t}'. Guides:\n{}", guides::index())),
            None => Ok(guides::index()),
        },
        _ => Ok(USAGE.to_string()),
    };
    match result {
        Ok(out) => {
            if !out.is_empty() {
                println!("{out}");
            }
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

fn run(args: &[String]) -> Result<String, String> {
    let src = args.get(1).filter(|a| !a.starts_with("--")).map(String::as_str).unwrap_or("-");
    let text = if src == "-" {
        if std::io::stdin().is_terminal() {
            return Err(format!("run: give a JSON file, or pipe ops in on stdin\n\n{USAGE}"));
        }
        let mut t = String::new();
        std::io::stdin().read_to_string(&mut t).map_err(|e| e.to_string())?;
        t
    } else {
        std::fs::read_to_string(src).map_err(|e| format!("can't read {src}: {e}"))?
    };
    let v: serde_json::Value = serde_json::from_str(&text).map_err(|e| format!("{src}: not JSON: {e}"))?;
    let list = match v {
        serde_json::Value::Array(a) => a,
        serde_json::Value::Object(ref o) if o.get("ops").is_some_and(|x| x.is_array()) => o["ops"].as_array().unwrap().clone(),
        _ => return Err(format!("{src}: expected a list of ops or {{\"ops\": [...]}}")),
    };
    let mut scene = load_scene(flag(args, "--scene"))?;
    let (out, failed) = mcp::run_batch(&mut scene, &mut History::default(), &list);
    if let Some(p) = flag(args, "--save") {
        let json = serde_json::to_string(&scene).map_err(|e| e.to_string())?;
        std::fs::write(&p, json).map_err(|e| format!("can't write {p}: {e}"))?;
    }
    if failed { Err(out) } else { Ok(out) }
}
