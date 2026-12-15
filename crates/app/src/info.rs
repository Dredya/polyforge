//! Scene facts as text: `scene_info` (what's there, where, how big, how healthy) and
//! `inspect` (exact indices and positions of one mesh's elements).

use std::collections::BTreeSet;

use polyforge_mesh::{Mesh, Topology, V3, select};
use serde_json::{Map, Value};

use crate::args::{Args, Res, round};
use crate::scene::{Data, Scene};
use crate::selector::Want;

pub const INFO_SPEC: &str = "
    query: str -- only objects whose name contains this (case-insensitive)
    fields: json = [\"placement\", \"contents\"] -- any of placement (location, size, rotation, scale, ground), contents (counts, materials, modifiers, parent), health (topology problems), selection
    limit: int = 50 -- maximum object lines";

pub fn scene_info(s: &Scene, params: &Map<String, Value>) -> Res<String> {
    let a = Args::new("scene_info", params, INFO_SPEC)?;
    let fields: BTreeSet<String> = match a.value("fields") {
        Some(Value::Array(v)) => v.iter().filter_map(|f| f.as_str().map(String::from)).collect(),
        Some(Value::String(f)) => [f].into(),
        _ => BTreeSet::new(),
    };
    if let Some(bad) = fields.iter().find(|f| !["placement", "contents", "health", "selection"].contains(&f.as_str())) {
        return Err(format!("scene_info: unknown field '{bad}'. Use placement, contents, health, selection"));
    }
    let query = a.opt_str("query")?.map(|q| q.to_lowercase());
    let limit = a.count("limit", 10_000)?;

    let meshes = s.objects.iter().filter(|o| matches!(o.data, Data::Mesh(_))).count();
    let mut out = format!(
        "{} objects ({} meshes), active: {}, camera: {}, materials: [{}], cursor: {}",
        s.objects.len(),
        meshes,
        s.active.as_deref().unwrap_or("none"),
        s.camera.as_deref().unwrap_or("none"),
        s.materials.iter().map(|m| m.name.as_str()).collect::<Vec<_>>().join(", "),
        p(s.cursor),
    );
    if s.objects.iter().any(|o| !o.anim.is_empty()) {
        let (a, b) = s.frame_range();
        out += &format!(", frame {} of {a}..{b} at {} fps", s.timeline.frame, s.timeline.fps);
    }
    let shown: Vec<usize> = (0..s.objects.len()).filter(|&i| query.as_ref().is_none_or(|q| s.objects[i].name.to_lowercase().contains(q))).collect();
    let boxes: Vec<_> = if fields.contains("placement") { (0..s.objects.len()).map(|i| crate::ops::world_bbox(s, i)).collect() } else { vec![] };
    for &i in shown.iter().take(limit) {
        out += "\n";
        out += &object_line(s, i, &fields, &boxes);
    }
    if shown.len() > limit {
        out += &format!("\n… {} more (raise limit or use query)", shown.len() - limit);
    }
    if s.objects.is_empty() {
        out += "\nThe scene is empty. Add objects with run, e.g. {\"op\": \"add_cube\"}.";
    }
    Ok(out)
}

fn p(v: V3) -> String {
    format!("[{}, {}, {}]", round(v.x), round(v.y), round(v.z))
}

/// `boxes`: every object's world bounding box, when placement is asked for.
fn object_line(s: &Scene, i: usize, fields: &BTreeSet<String>, boxes: &[Option<(V3, V3)>]) -> String {
    let o = &s.objects[i];
    let w = s.world_matrix(i);
    let mut parts = vec![format!("{} ({})", o.name, o.kind())];
    if !o.visible {
        parts.push("hidden".into());
    }
    let eval = o.mesh().and_then(|_| s.evaluated(i).ok());
    if fields.contains("placement") {
        parts.push(format!("at {}", p(w.transform_point3(V3::ZERO))));
        if let Some((lo, hi)) = boxes[i] {
            parts.push(format!("size {}", p(hi - lo)));
            // A box whose top meets this one's bottom and overlaps it in x and y holds it up.
            let under = (0..boxes.len()).find(|&j| {
                j != i && s.objects[j].visible && boxes[j].is_some_and(|(l, h)| (h.z - lo.z).abs() < 1e-3 && l.x < hi.x && h.x > lo.x && l.y < hi.y && h.y > lo.y)
            });
            let ground = match under {
                _ if lo.z.abs() < 1e-3 => "on ground".to_string(),
                Some(j) => format!("resting on {}", s.objects[j].name),
                None if lo.z > 0.0 => format!("floating {} m", round(lo.z)),
                None => format!("below ground by {} m", round(-lo.z)),
            };
            parts.push(ground);
        }
        let local = if o.parent.is_some() { " (relative to parent)" } else { "" };
        if o.rotation != V3::ZERO {
            parts.push(format!("rotation {}°{local}", p(o.rotation)));
        }
        if (o.scale - V3::ONE).abs().max_element() > 1e-9 {
            parts.push(format!("scale {} (not applied)", p(o.scale)));
        }
    }
    if fields.contains("contents") {
        if let (Some(base), Some(m)) = (o.mesh(), &eval) {
            let st = base.stats();
            let mut c = format!("{} verts, {} faces", st.verts, st.faces);
            if !o.modifiers.is_empty() {
                c += &format!(" ({} faces with modifiers)", m.faces.len());
            }
            parts.push(c);
        }
        if let Data::Camera { lens } = o.data {
            parts.push(format!("lens {lens} mm{}", if s.camera.as_deref() == Some(&o.name) { ", scene camera" } else { "" }));
        }
        if let Data::Light { kind, color, power, spot_size, .. } = o.data {
            let unit = if kind == crate::scene::LightKind::Sun { "W/m²" } else { "W" };
            let cone = if kind == crate::scene::LightKind::Spot { format!(", cone {spot_size}°") } else { String::new() };
            parts.push(format!("{} light {power} {unit}, color {}{cone}", format!("{kind:?}").to_lowercase(), p(V3::from_array(color))));
        }
        // "name N on a..b" for keyframes, the frames of the first and last key
        let span = |keys: &[crate::anim::Key]| format!("{} on {}..{}", keys.len(), keys[0].frame, keys[keys.len() - 1].frame);
        if let Data::Armature { bones } = &o.data {
            let list: Vec<String> = bones.iter().map(|b| b.parent.as_ref().map_or(b.name.clone(), |p| format!("{} (in {p})", b.name))).collect();
            parts.push(format!("{} bones: {}", bones.len(), list.join(", ")));
            let keyed: Vec<String> = bones
                .iter()
                .filter_map(|b| {
                    let mut keys: Vec<crate::anim::Key> = b.anim.iter().flat_map(|t| t.keys.iter().cloned()).collect();
                    keys.sort_by(|x, y| x.frame.total_cmp(&y.frame));
                    (!keys.is_empty()).then(|| format!("{} {}", b.name, span(&keys)))
                })
                .collect();
            if !keyed.is_empty() {
                parts.push(format!("bone keys: {}", keyed.join(", ")));
            }
        }
        if !o.shape_keys.is_empty() {
            let keys: Vec<String> = o
                .shape_keys
                .iter()
                .map(|k| format!("{} {}{}", k.name, round(k.value), if k.keys.is_empty() { String::new() } else { format!(" (keys {})", span(&k.keys)) }))
                .collect();
            parts.push(format!("shape keys: {}", keys.join(", ")));
        }
        if !o.anim.is_empty() {
            let keys: Vec<String> = o
                .anim
                .iter()
                .filter(|t| !t.keys.is_empty())
                .map(|t| format!("{} {} on {}..{}", t.channel.name(), t.keys.len(), t.keys[0].frame, t.keys[t.keys.len() - 1].frame))
                .collect();
            parts.push(format!("keys: {}", keys.join(", ")));
        }
        if !o.materials.is_empty() {
            parts.push(format!("materials [{}]", o.materials.join(", ")));
        }
        if !o.modifiers.is_empty() {
            let mods: Vec<String> = o.modifiers.iter().map(|m| format!("{}{}", m.name, if m.enabled { "" } else { " (off)" })).collect();
            parts.push(format!("modifiers [{}]", mods.join(", ")));
        }
        if let Some(par) = &o.parent {
            parts.push(format!("parent {par}{}", o.parent_bone.as_ref().map_or(String::new(), |b| format!(" bone {b}"))));
        }
        if let Some(c) = &o.collection {
            parts.push(format!("collection {c}"));
        }
        let kids = s.children(&o.name).len();
        if kids > 0 {
            parts.push(format!("{kids} children"));
        }
    }
    if fields.contains("selection") && o.mesh().is_some() {
        parts.push(format!("selected {} verts / {} edges / {} faces", o.sel.verts.len(), o.sel.edges.len(), o.sel.faces.len()));
    }
    if fields.contains("health")
        && let Some(m) = o.mesh()
    {
        parts.push(health(m));
        // what export sees, when modifiers change it (a mirrored half is open until mirrored)
        if o.modifiers.iter().any(|md| md.enabled)
            && let Some(e) = &eval
        {
            parts.push(format!("with modifiers: {}", health(e)));
        }
    }
    parts.join(" | ")
}

/// Topology report: what would bite at export, 3D printing or the next modeling op.
pub fn health(m: &Mesh) -> String {
    let st = m.stats();
    let t = Topology::new(m);
    let boundary = select::boundary_edges(&t).len();
    let non_manifold = (0..t.edges.len()).filter(|&e| t.edge_faces[e].len() > 2).count();
    let wire = (0..t.edges.len()).filter(|&e| t.is_wire(e)).count();
    let loose = (0..m.verts.len()).filter(|&v| t.vert_edges[v].is_empty()).count();
    let degenerate = (0..m.faces.len()).filter(|&f| m.face_area(f) < 1e-12).count();
    // A manifold edge whose two faces run it the same way means one of them is flipped.
    let flipped = (0..t.edges.len())
        .filter(|&e| t.is_manifold(e))
        .filter(|&e| {
            let [a, b] = t.edges[e];
            let dir = |f: usize| m.faces[f].edges().any(|d| d == (a, b));
            dir(t.edge_faces[e][0]) == dir(t.edge_faces[e][1])
        })
        .count();
    // Poles matter for subdivision flow, so only on mostly-quad meshes (triangles make many).
    let quads = m.faces.iter().filter(|f| f.verts.len() == 4).count();
    let poles = if quads * 2 > m.faces.len() { (0..m.verts.len()).filter(|&v| t.vert_edges[v].len() > 5).count() } else { 0 };
    let mut s = format!("{} tris, {} quads, {} ngons", st.tris, st.quads, st.ngons);
    let closed = boundary == 0 && non_manifold == 0 && !m.faces.is_empty();
    s += if closed { ", closed" } else { ", open" };
    for (n, what) in [(boundary, "boundary edges"), (non_manifold, "non-manifold edges"), (wire, "wire edges"), (loose, "loose verts"), (degenerate, "zero-area faces"), (flipped, "edges between inconsistently wound faces (run recalc_normals)"), (poles, "poles of 6+ edges")] {
        if n > 0 {
            s += &format!(", {n} {what}");
        }
    }
    if closed && flipped == 0 && m.signed_volume() < 0.0 {
        s += ", normals point inwards (run recalc_normals)";
    }
    s += if m.has_uvs() { ", has UVs" } else { ", no UVs" };
    s
}

pub const INSPECT_SPEC: &str = "
    object: str -- the mesh object (default: the active one)
    what: enum(faces|verts|edges) = faces -- which elements to list
    select: json = \"all\" -- a selector to filter them, e.g. \"selected\" or {\"normal\": [0, 0, 1]}
    offset: int = 0 -- skip this many (paging)
    limit: int = 40 -- list at most this many";

/// Lists elements with world positions so an agent can pick exact indices.
pub fn inspect(s: &Scene, params: &Map<String, Value>) -> Res<String> {
    let a = Args::new("inspect", params, INSPECT_SPEC)?;
    let i = s.find(a.opt_str("object")?.as_deref())?;
    let m = crate::ops::mesh_of(s, i)?;
    let w = s.world_matrix(i);
    let what = a.choice("what")?;
    let want = match what.as_str() {
        "verts" => Want::Verts,
        "edges" => Want::Edges,
        _ => Want::Faces,
    };
    let sel = crate::ops::ctx_resolve(s, i, &a.value("select").unwrap_or(Value::from("all")), want)?;
    let (offset, limit) = (a.count("offset", usize::MAX)?, a.count("limit", 2000)?);
    let wp = |v: usize| w.transform_point3(m.verts[v]);
    let mut lines = vec![];
    let total = match want {
        Want::Faces => {
            let mut wm = m.clone();
            wm.transform(&w);
            for &f in sel.faces.iter().skip(offset).take(limit) {
                let face = &m.faces[f];
                let slot = o_slot(s, i, face.mat);
                lines.push(format!(
                    "face {f}: verts {:?} center {} normal {} area {}{}{}",
                    face.verts,
                    p(wm.face_center(f)),
                    p(wm.face_normal(f)),
                    round(wm.face_area(f)),
                    slot.map(|n| format!(" material {n}")).unwrap_or_default(),
                    if face.smooth { " smooth" } else { "" }
                ));
            }
            sel.faces.len()
        }
        Want::Verts => {
            for &v in sel.verts.iter().skip(offset).take(limit) {
                lines.push(format!("vert {v}: {}", p(wp(v))));
            }
            sel.verts.len()
        }
        Want::Edges => {
            for e in sel.edges.iter().skip(offset).take(limit) {
                let marks: Vec<&str> = [(m.sharp.contains(e), "sharp"), (m.seams.contains(e), "seam"), (m.creases.contains(e), "crease")].into_iter().filter(|x| x.0).map(|x| x.1).collect();
                lines.push(format!("edge [{}, {}]: {} → {} length {}{}", e[0], e[1], p(wp(e[0])), p(wp(e[1])), round(wp(e[0]).distance(wp(e[1]))), if marks.is_empty() { String::new() } else { format!(" ({})", marks.join(", ")) }));
            }
            sel.edges.len()
        }
    };
    let mut out = format!("'{}': {} of {} {} (world space)", s.objects[i].name, lines.len(), total, what);
    if offset + lines.len() < total {
        out += &format!(", next offset {}", offset + lines.len());
    }
    for l in lines {
        out += "\n";
        out += &l;
    }
    Ok(out)
}

fn o_slot(s: &Scene, i: usize, mat: usize) -> Option<&str> {
    s.objects[i].materials.get(mat).map(String::as_str)
}
