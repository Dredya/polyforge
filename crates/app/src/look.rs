//! `look`: renders the scene to a PNG so an agent can see what it built.

use polyforge_mesh::{M4, Mesh, V3};
use polyforge_render::{self as render, Eye, Item, Labels, Shading, View};
use serde_json::{Map, Value};

use crate::args::{Args, Res, round};
use crate::scene::{Data, Scene};

pub const LOOK_SPEC: &str = "
    target: list -- objects to frame (default: every visible object)
    views: json = [\"three_quarter\"] -- up to 6, tiled: front, back, left, right, top, bottom, three_quarter, \"camera\", or [x, y, z] directions from the target towards the eye
    shading: enum(solid|wireframe|xray|normals) = solid -- normals shows back-facing (flipped) faces in red
    labels: enum(none|verts|edges|faces) = none -- print element indices of the edited object (its selection, or all)
    object: str -- object whose edit selection and labels are shown (default: the active object)
    selection: bool = false -- highlight the edit selection in orange
    isolate: bool = false -- draw only the targets
    distance: num -- eye distance from the target centre in metres
    grid: bool = true -- ground grid and axes
    max_size: int = 768 -- longest image side in pixels; images cost context, go smaller for quick checks
    path: str -- also write the PNG to this file";

/// Renders according to `params` (LOOK_SPEC); returns the PNG and a caption.
pub fn look(s: &Scene, params: &Map<String, Value>) -> Res<(Vec<u8>, String)> {
    let a = Args::new("look", params, LOOK_SPEC)?;
    let targets: Vec<usize> = match a.value("target") {
        Some(_) => a.names("target")?.iter().map(|n| s.find(Some(n))).collect::<Res<_>>()?,
        None => (0..s.objects.len()).filter(|&i| s.objects[i].visible).collect(),
    };
    let isolate = a.bool("isolate")?;
    let labels = match a.choice("labels")?.as_str() {
        "verts" => Some(Labels::Verts),
        "edges" => Some(Labels::Edges),
        "faces" => Some(Labels::Faces),
        _ => None,
    };
    let show_sel = a.bool("selection")? || labels.is_some();
    let edited = if show_sel {
        let name = a.opt_str("object")?;
        if name.is_none() && s.active.is_none() {
            return Err("look: no active object to show the selection of; pass object".into());
        }
        Some(s.find(name.as_deref())?)
    } else {
        None
    };

    // Evaluate first: items borrow these meshes.
    let drawn: Vec<usize> = (0..s.objects.len())
        .filter(|&i| s.objects[i].mesh().is_some())
        .filter(|&i| if isolate { targets.contains(&i) } else { s.objects[i].visible || targets.contains(&i) })
        .collect();
    let meshes: Vec<Mesh> = drawn.iter().map(|&i| s.evaluated(i)).collect::<Res<_>>()?;
    let mut items: Vec<Item> = vec![];
    for (k, &i) in drawn.iter().enumerate() {
        // The edited object shows its base mesh, so labels and selection match the indices ops take.
        let mesh = if Some(i) == edited { s.objects[i].mesh().unwrap() } else { &meshes[k] };
        items.push(Item { mesh, matrix: s.world_matrix(i), colors: s.slot_colors(i), sel: (Some(i) == edited).then_some(&s.objects[i].sel) });
    }

    let mut frame: Option<(V3, V3)> = None;
    for &i in &targets {
        let Some(k) = drawn.iter().position(|&d| d == i) else { continue };
        let mut m = if Some(i) == edited { s.objects[i].mesh().unwrap().clone() } else { meshes[k].clone() };
        m.transform(&s.world_matrix(i));
        if let Some((lo, hi)) = m.bbox() {
            frame = Some(frame.map_or((lo, hi), |(a, b)| (a.min(lo), b.max(hi))));
        }
    }

    let distance = a.opt_f64("distance")?;
    let view_values: Vec<Value> = match a.value("views") {
        Some(Value::Array(v)) if v.len() == 3 && v.iter().all(Value::is_number) => vec![Value::Array(v)],
        Some(Value::Array(v)) => v,
        Some(v @ Value::String(_)) => vec![v],
        other => return Err(format!("look: views must be a list, got {other:?}")),
    };
    if view_values.is_empty() || view_values.len() > 6 {
        return Err("look: give 1 to 6 views".into());
    }
    let mut views = vec![];
    for v in &view_values {
        let view = match v {
            Value::String(name) if name == "camera" => {
                let cam = s.camera.as_ref().and_then(|c| s.index(c)).ok_or("look: no scene camera; add_camera first (or set_scene camera=...)")?;
                let Data::Camera { lens } = s.objects[cam].data else { unreachable!() };
                let (_, rot, pos) = s.world_matrix(cam).to_scale_rotation_translation();
                let fov_deg = 2.0 * (18.0 / lens).atan().to_degrees();
                View { name: format!("camera {}", s.objects[cam].name), eye: Eye::Camera { matrix: M4::from_rotation_translation(rot, pos), fov_deg }, ortho: false, distance: None }
            }
            Value::String(name) => {
                View::named(name).ok_or_else(|| format!("look: unknown view '{name}'. Use front, back, left, right, top, bottom, three_quarter, camera, or [x, y, z]"))?
            }
            other => {
                let d = crate::args::to_vec3(other).filter(|d| d.length() > 0.0).ok_or_else(|| format!("look: a view direction is [x, y, z], not all zero; got {other}"))?;
                View { name: format!("[{}, {}, {}]", round(d.x), round(d.y), round(d.z)), eye: Eye::Dir(d), ortho: false, distance: None }
            }
        };
        views.push(View { distance: distance.or(view.distance), ..view });
    }

    let n = views.len();
    let cols = (n as f64).sqrt().ceil() as u32;
    let rows = (n as u32).div_ceil(cols);
    let size = a.count("max_size", 2048)?.clamp(128, 2048) as u32;
    let tile = size / cols.max(rows);
    let opts = render::Options {
        width: tile * cols,
        height: tile * rows,
        shading: match a.choice("shading")?.as_str() {
            "wireframe" => Shading::Wireframe,
            "xray" => Shading::Xray,
            "normals" => Shading::Normals,
            _ => Shading::Solid,
        },
        views,
        frame,
        grid: a.bool("grid")?,
        labels,
    };
    let img = render::render(&items, &opts);
    let png = render::encode_png(&img);
    if let Some(p) = a.opt_str("path")? {
        std::fs::write(&p, &png).map_err(|e| format!("look: can't write {p}: {e}"))?;
    }

    let names: Vec<&str> = targets.iter().map(|&i| s.objects[i].name.as_str()).collect();
    let mut caption = format!(
        "{}×{} px, {} view(s): {}. Framed: {}",
        img.width,
        img.height,
        n,
        view_values.iter().map(|v| v.as_str().map(String::from).unwrap_or_else(|| v.to_string())).collect::<Vec<_>>().join(", "),
        if names.is_empty() { "(nothing)".to_string() } else { names.join(", ") }
    );
    if let Some((lo, hi)) = frame {
        let d = hi - lo;
        caption += &format!(" — box {}..{} m, size {} × {} × {} m", fmt(lo), fmt(hi), round(d.x), round(d.y), round(d.z));
    }
    let hidden: Vec<&str> = s.objects.iter().filter(|o| !o.visible && o.mesh().is_some()).map(|o| o.name.as_str()).collect();
    if !hidden.is_empty() && !isolate {
        caption += &format!(". Hidden: {}", hidden.join(", "));
    }
    if let Some(i) = edited {
        let sel = &s.objects[i].sel;
        caption += &format!(". '{}' selection: {} verts, {} edges, {} faces (orange)", s.objects[i].name, sel.verts.len(), sel.edges.len(), sel.faces.len());
    }
    Ok((png, caption))
}

fn fmt(p: V3) -> String {
    format!("({}, {}, {})", round(p.x), round(p.y), round(p.z))
}
