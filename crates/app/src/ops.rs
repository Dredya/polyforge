//! The op registry: every modeling operation an agent can run, with its parameter spec.
//! `run` (MCP) and `polyforge run` (CLI) both execute lists of `{"op": name, ...params}`.

use std::panic::{AssertUnwindSafe, catch_unwind};

use polyforge_mesh::{M3, M4, Material, Mesh, Sel, V2, V3, ek, prim};
use polyforge_shape as shape;
use serde_json::{Map, Value, json};

use crate::anim::{Animated, CHANNELS, Channel, Interp, Key, insert_key, remove_keys};
use crate::args::{Args, Res, parse_spec, round, vec3_json};
use crate::edit_ops;
use crate::scene::{Data, LightKind, Modifier, Object, Scene};
use crate::selector::{Ctx, Want};

pub struct OpDef {
    pub name: &'static str,
    pub cat: &'static str,
    pub doc: &'static str,
    pub params: &'static str,
    pub run: fn(&mut Scene, &Args) -> Res,
}

macro_rules! obj {
    () => {
        "object: str -- object to work on (default: the active object, i.e. the last one added or edited)\n"
    };
}
/// Placement params shared by every add op; meshes also take `material` (`add!`).
macro_rules! place {
    () => {
        "name: str -- object name (numbered if taken)
        location: vec3 = [0, 0, 0] -- world position of the origin
        rotation: vec3 = [0, 0, 0] -- Euler XYZ in degrees
        scale: vec3 = [1, 1, 1] -- object scale (prefer real sizes in the mesh and scale 1)
        collection: str -- group name, for organising
        parent: str -- parent object (location, rotation and scale stay world values)
        parent_bone: str -- with an armature parent: the bone to follow (Blender's bone parenting)\n"
    };
}
macro_rules! add {
    () => {
        concat!(place!(), "material: str -- material to assign to every face\n")
    };
}

pub const CATEGORIES: &[(&str, &str)] = &[
    ("create", "add objects"),
    ("object", "whole objects: transform, parent, join, separate, shading"),
    ("material", "materials and assignment"),
    ("select", "edit selection: which vertices, edges or faces mesh ops work on"),
    ("transform", "move, rotate and scale selected elements"),
    ("mesh", "edit-mode modeling: extrude, inset, bevel, loop cut, bridge, spin…"),
    ("cleanup", "delete, dissolve, merge, triangulate, normals, smoothing"),
    ("modifier", "non-destructive modifier stack"),
    ("animation", "keyframes on objects, bones and shape keys; set_scene sets the frame, range and fps; look/render frames to check"),
    ("rig", "armatures and bones, posing, skinning meshes to bones, shape keys"),
    ("file", "save, load, import, export, render to file"),
    ("info", "the scene_info and inspect tools as ops, to check a pipeline file before export"),
];

pub fn ops() -> Vec<&'static OpDef> {
    OBJECT_OPS.iter().chain(edit_ops::EDIT_OPS).chain(crate::rig_ops::RIG_OPS).collect()
}

pub fn find(name: &str) -> Option<&'static OpDef> {
    ops().into_iter().find(|d| d.name == name)
}

/// Runs one `{"op": ..., ...}`.
pub fn run_op(s: &mut Scene, op: &Value) -> Res {
    let map = op.as_object().ok_or_else(|| format!("each op must be an object like {{\"op\": \"add_cube\"}}, got {op}"))?;
    let name = map.get("op").and_then(Value::as_str).ok_or("each op needs an \"op\" field naming the operation")?;
    let def = find(name).ok_or_else(|| {
        let all: Vec<&str> = ops().iter().map(|d| d.name).collect();
        let close: Vec<&str> = all.iter().copied().filter(|n| n.contains(name) || name.contains(n)).take(5).collect();
        if close.is_empty() {
            format!("unknown op '{name}'. Call ops_help for the list")
        } else {
            format!("unknown op '{name}'. Did you mean {}? Call ops_help for the list", close.join(", "))
        }
    })?;
    let a = Args::new(name, map, def.params)?;
    catch_unwind(AssertUnwindSafe(|| (def.run)(s, &a))).unwrap_or_else(|p| {
        let msg = p.downcast_ref::<String>().cloned().or_else(|| p.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default();
        Err(format!("{name} hit an internal error ({msg}); please report it"))
    })
}

/// Help text for one op (params with types, defaults, docs), or the list of all of them.
pub fn help(name: Option<&str>) -> Res<String> {
    let Some(name) = name.filter(|n| !n.is_empty()) else {
        let mut out = String::from("Ops by category (ops_help with op=<name> for parameters):\n");
        for (cat, doc) in CATEGORIES {
            let names: Vec<&str> = ops().iter().filter(|d| d.cat == *cat).map(|d| d.name).collect();
            out += &format!("- {cat} ({doc}): {}\n", names.join(", "));
        }
        out += &format!("Modifier types (modifier_add type=...): {}\n", crate::modifiers::MODIFIERS.iter().map(|d| d.kind).collect::<Vec<_>>().join(", "));
        out += "Selectors for verts/edges/faces parameters: see get_guide(\"selection\").";
        return Ok(out);
    };
    if name == "look" {
        return Ok(format!("look (the look tool; also the render op's options): renders the scene to an image.\n{}", params_text(crate::look::LOOK_SPEC)));
    }
    let op = find(name).map(|d| format!("{} ({}): {}\n{}", d.name, d.cat, d.doc, params_text(d.params)));
    let md = crate::modifiers::def(name).ok().map(|md| format!("modifier {} (modifier_add type={}): {}\n{}", md.kind, md.kind, md.doc, params_text(md.params)));
    match (op, md) {
        (Some(o), Some(m)) => Ok(format!("{o}\n\nAlso a {m}")),
        (Some(t), None) | (None, Some(t)) => Ok(t),
        _ => Err(format!("no op or modifier called '{name}'. Call ops_help with no arguments for the list")),
    }
}

fn params_text(spec: &'static str) -> String {
    let ps = parse_spec(spec);
    if ps.is_empty() {
        return "No parameters.".into();
    }
    ps.iter()
        .map(|p| match p.name {
            "*" => format!("- other keys: {}", p.doc),
            _ => format!("- {}: {}{} — {}", p.name, p.ty, p.default.map(|d| format!(" = {d}")).unwrap_or_default(), p.doc),
        })
        .collect::<Vec<_>>()
        .join("\n")
}

// ---------- shared helpers ----------

pub fn target(s: &Scene, a: &Args) -> Res<usize> {
    s.find(a.opt_str("object")?.as_deref())
}

pub fn mesh_of(s: &Scene, i: usize) -> Res<&Mesh> {
    s.objects[i].mesh().ok_or_else(|| format!("'{}' is not a mesh (type: {})", s.objects[i].name, s.objects[i].kind()))
}

/// Short report of a mesh object after an edit.
pub fn mesh_summary(s: &Scene, i: usize) -> Value {
    let o = &s.objects[i];
    let mut v = json!({ "object": o.name });
    if let Some(m) = o.mesh() {
        v["mesh"] = json!({ "verts": m.verts.len(), "edges": m.edge_list().len(), "faces": m.faces.len() });
        v["selected"] = json!({ "verts": o.sel.verts.len(), "edges": o.sel.edges.len(), "faces": o.sel.faces.len() });
    }
    v
}

/// Resolves the selector in parameter `key` (default: current selection) as `want`.
pub fn sel_param(s: &Scene, i: usize, a: &Args, key: &str, want: Want) -> Res<Sel> {
    let o = &s.objects[i];
    let m = mesh_of(s, i)?;
    let ctx = Ctx::new(m, &s.world_matrix(i), &o.sel, &o.materials);
    ctx.resolve(&a.value(key).unwrap_or(json!("selected")), want)
}

pub fn ctx_resolve(s: &Scene, i: usize, v: &Value, want: Want) -> Res<Sel> {
    let o = &s.objects[i];
    let ctx = Ctx::new(mesh_of(s, i)?, &s.world_matrix(i), &o.sel, &o.materials);
    ctx.resolve(v, want)
}

/// Edits object `i`'s mesh; on error (or an invalid result) the mesh is left untouched.
/// The returned selection becomes the object's edit selection.
pub fn mutate(s: &mut Scene, i: usize, f: impl FnOnce(&mut Mesh) -> Res<Sel>) -> Res {
    let name = s.objects[i].name.clone();
    let shaped = !s.objects[i].shape_keys.is_empty();
    let Data::Mesh(m) = &mut s.objects[i].data else { return Err(format!("'{name}' is not a mesh")) };
    let backup = m.clone();
    // Edits build faces without UVs; borrowing them from neighbours keeps the map exportable.
    let out = catch_unwind(AssertUnwindSafe(|| f(m).inspect(|_| _ = m.fill_missing_uvs()))).unwrap_or_else(|p| {
        let msg = p.downcast_ref::<String>().cloned().or_else(|| p.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default();
        Err(format!("internal error ({msg}); nothing changed, please report it"))
    });
    let out = out.and_then(|sel| m.validate().map(|_| sel).map_err(|e| format!("internal error: the result was invalid ({e}); nothing changed, please report it")));
    let out = out.and_then(|sel| match m.verts.len() {
        n if shaped && n != backup.verts.len() => Err(format!(
            "'{name}' has shape keys, which hold an offset for every vertex, and this op {} vertices; nothing changed. Model first, then add shape keys (or delete them: shape_key delete=true)",
            if n > backup.verts.len() { "adds" } else { "removes" }
        )),
        _ => Ok(sel),
    });
    match out {
        Ok(sel) => {
            let sel = sel.clamp(m);
            s.objects[i].sel = sel;
            s.active = Some(name);
            Ok(mesh_summary(s, i))
        }
        Err(e) => {
            *m = backup;
            Err(e)
        }
    }
}

pub fn to_local_point(w: &M4, p: V3) -> V3 {
    w.inverse().transform_point3(p)
}

pub fn to_local_dir(w: &M4, d: V3) -> V3 {
    w.inverse().transform_vector3(d)
}

pub fn to_local_normal(w: &M4, n: V3) -> V3 {
    (M3::from_mat4(*w).transpose() * n).normalize_or_zero()
}

pub fn world_bbox(s: &Scene, i: usize) -> Option<(V3, V3)> {
    let mut m = s.evaluated(i).ok()?;
    m.transform(&s.world_matrix(i));
    m.bbox()
}

// ---------- create ----------

fn finish_add(s: &mut Scene, a: &Args, default_name: &str, data: Data) -> Res {
    let mut o = Object {
        name: a.opt_str("name")?.unwrap_or_else(|| default_name.to_string()),
        location: a.vec3("location")?,
        rotation: a.vec3("rotation")?,
        scale: a.vec3("scale")?,
        collection: a.opt_str("collection")?,
        data,
        ..Default::default()
    };
    let parent = match a.opt_str("parent")? {
        Some(p) => Some(s.find(Some(&p))?),
        None => None,
    };
    let bone = a.opt_str("parent_bone")?.filter(|b| !b.is_empty());
    match (parent, &bone) {
        (Some(p), Some(b)) => _ = crate::rig_ops::bone_of(s, p, b)?,
        (None, Some(_)) => return Err("parent_bone needs parent: the armature the bone belongs to".into()),
        _ => {}
    }
    if let Some(m) = o.mesh() {
        o.sel = Sel::all(m);
    }
    let i = s.add(o);
    if let Some(p) = parent {
        let world = s.objects[i].local_matrix();
        s.objects[i].parent = Some(s.objects[p].name.clone());
        s.objects[i].parent_bone = bone;
        set_world(s, i, &world)?;
    }
    if let Some(mat) = a.opt_str("material")? {
        assign(s, i, &mat, None)?;
    }
    let o = &s.objects[i];
    let mut v = json!({ "object": o.name, "type": o.kind(), "location": vec3_json(world_trs(s, i)[0]) });
    if let Some(m) = o.mesh() {
        v["verts"] = json!(m.verts.len());
        v["faces"] = json!(m.faces.len());
        if let Some((lo, hi)) = world_bbox(s, i) {
            v["dimensions"] = vec3_json(hi - lo);
        }
    }
    Ok(v)
}

fn fill_of(a: &Args, key: &str) -> Res<prim::Fill> {
    Ok(match a.choice(key)?.as_str() {
        "ngon" => prim::Fill::Ngon,
        "trifan" => prim::Fill::TriFan,
        _ => prim::Fill::None,
    })
}

fn pos(a: &Args, key: &str) -> Res<f64> {
    let x = a.f64(key)?;
    if x > 0.0 { Ok(x) } else { Err(format!("'{key}' must be greater than 0, got {x}")) }
}

fn add_cube(s: &mut Scene, a: &Args) -> Res {
    let m = match a.opt_vec3("dimensions")? {
        Some(d) if d.min_element() > 0.0 => prim::box_mesh(d),
        Some(d) => return Err(format!("dimensions must all be > 0, got {d}")),
        None => prim::cube(pos(a, "size")?),
    };
    finish_add(s, a, "Cube", Data::Mesh(m))
}

fn add_plane(s: &mut Scene, a: &Args) -> Res {
    finish_add(s, a, "Plane", Data::Mesh(prim::plane(pos(a, "size")?)))
}

fn add_grid(s: &mut Scene, a: &Args) -> Res {
    let m = prim::grid(a.count("x_segments", 4096)?.max(1), a.count("y_segments", 4096)?.max(1), pos(a, "size")?);
    finish_add(s, a, "Grid", Data::Mesh(m))
}

fn add_circle(s: &mut Scene, a: &Args) -> Res {
    let m = prim::circle(pos(a, "radius")?, a.count("vertices", 100_000)?.max(3), fill_of(a, "fill")?);
    finish_add(s, a, "Circle", Data::Mesh(m))
}

fn add_uv_sphere(s: &mut Scene, a: &Args) -> Res {
    let m = prim::uv_sphere(pos(a, "radius")?, a.count("segments", 4096)?.max(3), a.count("rings", 4096)?.max(2));
    finish_add(s, a, "Sphere", Data::Mesh(m))
}

fn add_ico_sphere(s: &mut Scene, a: &Args) -> Res {
    let m = prim::ico_sphere(pos(a, "radius")?, a.count("subdivisions", 8)?.max(1));
    finish_add(s, a, "Icosphere", Data::Mesh(m))
}

fn add_cylinder(s: &mut Scene, a: &Args) -> Res {
    let m = prim::cylinder(pos(a, "radius")?, pos(a, "depth")?, a.count("vertices", 100_000)?.max(3), fill_of(a, "cap")?);
    finish_add(s, a, "Cylinder", Data::Mesh(m))
}

fn add_cone(s: &mut Scene, a: &Args) -> Res {
    let (r1, r2) = (a.f64("radius1")?, a.f64("radius2")?);
    if r1 < 0.0 || r2 < 0.0 || (r1 == 0.0 && r2 == 0.0) {
        return Err("cone radii must be ≥ 0 and not both 0".into());
    }
    let m = prim::cone(r1, r2, pos(a, "depth")?, a.count("vertices", 100_000)?.max(3), fill_of(a, "cap")?);
    finish_add(s, a, "Cone", Data::Mesh(m))
}

fn add_torus(s: &mut Scene, a: &Args) -> Res {
    let m = prim::torus(pos(a, "major_radius")?, pos(a, "minor_radius")?, a.count("major_segments", 4096)?.max(3), a.count("minor_segments", 4096)?.max(3));
    finish_add(s, a, "Torus", Data::Mesh(m))
}

fn add_mesh(s: &mut Scene, a: &Args) -> Res {
    let verts: Vec<V3> = match a.value("verts") {
        Some(Value::Array(vs)) => vs.iter().map(crate::args::to_vec3).collect::<Option<_>>().ok_or("verts must be a list of [x, y, z]")?,
        _ => return Err("add_mesh needs verts: [[x, y, z], ...]".into()),
    };
    let list = |key: &str| -> Res<Vec<Vec<usize>>> {
        match a.value(key) {
            None => Ok(vec![]),
            Some(Value::Array(fs)) => fs
                .iter()
                .map(|f| f.as_array().and_then(|f| f.iter().map(|i| i.as_u64().map(|i| i as usize)).collect::<Option<Vec<_>>>()))
                .collect::<Option<_>>()
                .ok_or_else(|| format!("{key} must be lists of vertex indices")),
            Some(v) => Err(format!("{key} must be a list, got {v}")),
        }
    };
    let faces = list("faces")?;
    let edges = list("edges")?;
    let mut m = Mesh::from_faces(verts, faces);
    for e in &edges {
        if e.len() != 2 {
            return Err(format!("each edge is a pair of vertex indices, got {e:?}"));
        }
        m.edges.push(ek(e[0], e[1]));
    }
    m.validate().map_err(|e| format!("add_mesh: {e}"))?;
    m.tidy_wire_edges();
    finish_add(s, a, "Mesh", Data::Mesh(m))
}

fn add_sweep(s: &mut Scene, a: &Args) -> Res {
    let points = |key: &str| -> Res<Vec<Value>> {
        match a.value(key) {
            Some(Value::Array(v)) => Ok(v),
            _ => Err(format!("add_sweep needs {key} as a list of points")),
        }
    };
    let path: Vec<V3> = points("path")?.iter().map(crate::args::to_vec3).collect::<Option<_>>().ok_or("path must be a list of [x, y, z]")?;
    let profile: Vec<V2> = if a.has("profile") {
        points("profile")?
            .iter()
            .map(|p| match p.as_array().map(|p| p.iter().filter_map(Value::as_f64).collect::<Vec<_>>()) {
                Some(c) if c.len() == 2 => Some(V2::new(c[0], c[1])),
                _ => None,
            })
            .collect::<Option<_>>()
            .ok_or("profile must be a list of [x, y]")?
    } else {
        let (r, n) = (pos(a, "radius")?, a.count("segments", 1024)?.max(3));
        (0..n).map(|k| V2::from_angle(std::f64::consts::TAU * k as f64 / n as f64) * r).collect()
    };
    let closed = a.bool("closed")?;
    let res = a.count("resolution", 256)?;
    let path = if res > 0 { shape::smooth_path(&path, res, closed) } else { path };
    let mut m = shape::sweep(&profile, &path, closed, a.bool("caps")?)?;
    if !a.has("profile") {
        // round tube: smooth sides, flat caps (the last two faces)
        let sides = m.faces.len() - if a.bool("caps")? && !closed { 2 } else { 0 };
        m.faces[..sides].iter_mut().for_each(|f| f.smooth = true);
    }
    finish_add(s, a, "Sweep", Data::Mesh(m))
}

fn add_empty(s: &mut Scene, a: &Args) -> Res {
    finish_add(s, a, "Empty", Data::Empty)
}

fn add_armature(s: &mut Scene, a: &Args) -> Res {
    let mut bones = vec![];
    let specs = a.value("bones").unwrap_or_else(|| json!([{"name": "Bone", "head": [0, 0, 0], "tail": [0, 0, 1]}]));
    crate::rig_ops::apply_bone_specs(&mut bones, &specs)?;
    let names: Vec<String> = bones.iter().map(|b| b.name.clone()).collect();
    let out = finish_add(s, a, "Armature", Data::Armature { bones })?;
    Ok(json!({ "object": out["object"], "type": "armature", "location": out["location"], "bones": names }))
}

fn add_camera(s: &mut Scene, a: &Args) -> Res {
    let lens = pos(a, "lens")?;
    let out = finish_add(s, a, "Camera", Data::Camera { lens })?;
    let i = s.find(None)?;
    if let Some(t) = a.opt_vec3("look_at")? {
        look_at(s, i, t)?;
    }
    if s.camera.as_ref().and_then(|c| s.index(c)).is_none() {
        s.camera = Some(s.objects[i].name.clone());
    }
    let [loc, rot, _] = world_trs(s, i);
    Ok(json!({ "object": out["object"], "location": vec3_json(loc), "rotation": vec3_json(rot), "scene_camera": s.camera }))
}

fn add_light(s: &mut Scene, a: &Args) -> Res {
    let kind = match a.choice("type")?.as_str() {
        "sun" => LightKind::Sun,
        "spot" => LightKind::Spot,
        _ => LightKind::Point,
    };
    let power = a.opt_f64("power")?.unwrap_or(if kind == LightKind::Sun { 1.0 } else { 1000.0 });
    let spot_size = a.f64("spot_size")?;
    if power < 0.0 || !(1.0..=180.0).contains(&spot_size) {
        return Err("add_light: power must be ≥ 0 and spot_size between 1 and 180 degrees".into());
    }
    let c = a.color("color")?;
    let data = Data::Light { kind, color: [c[0], c[1], c[2]], power, spot_size, spot_blend: a.f64("spot_blend")?.clamp(0.0, 1.0) };
    let name = match kind {
        LightKind::Point => "Point",
        LightKind::Sun => "Sun",
        LightKind::Spot => "Spot",
    };
    let mut out = finish_add(s, a, name, data)?;
    let i = s.find(None)?;
    if let Some(t) = a.opt_vec3("look_at")? {
        look_at(s, i, t)?;
        out["rotation"] = vec3_json(s.objects[i].rotation);
    }
    out["power"] = json!(power);
    Ok(out)
}

/// Points the object's -Z axis at `t` with +Y up (camera convention), in world space.
fn look_at(s: &mut Scene, i: usize, t: V3) -> Res<()> {
    let w = s.world_matrix(i);
    let eye = w.transform_point3(V3::ZERO);
    let fwd = (t - eye).normalize_or_zero();
    if fwd == V3::ZERO {
        return Err("look_at point is the object's own position".into());
    }
    let up0 = if fwd.cross(V3::Z).length() < 1e-6 { V3::Y } else { V3::Z };
    let right = fwd.cross(up0).normalize();
    let up = right.cross(fwd);
    let rot = M3::from_cols(right, up, -fwd);
    let scale = s.objects[i].scale;
    let world = M4::from_translation(eye) * M4::from_mat3(rot) * M4::from_scale(scale);
    set_world(s, i, &world)?;
    Ok(())
}

/// World location, rotation and scale (the stored values when there is no parent).
fn world_trs(s: &Scene, i: usize) -> [V3; 3] {
    let o = &s.objects[i];
    if o.parent.is_none() {
        return [o.location, o.rotation, o.scale];
    }
    let (sc, q, t) = s.world_matrix(i).to_scale_rotation_translation();
    [t, crate::scene::matrix_euler(q), sc]
}

pub fn set_world(s: &mut Scene, i: usize, world: &M4) -> Res<()> {
    let local = s.parent_matrix(i, None).inverse() * *world;
    if !local.is_finite() {
        let o = &s.objects[i];
        let p = o.parent.clone().unwrap_or_default();
        let by = o.parent_bone.as_ref().map(|b| format!(" bone '{b}'")).unwrap_or_default();
        return Err(format!("'{p}'{by} is scaled to zero on this frame, so '{}' can't be placed under it; do it on a frame where it isn't", o.name));
    }
    s.objects[i].set_matrix(&local);
    Ok(())
}

// ---------- object ----------

fn op_delete(s: &mut Scene, a: &Args) -> Res {
    let names = match a.value("objects") {
        Some(_) => a.names("objects")?,
        None => vec![s.objects[target(s, a)?].name.clone()],
    };
    for n in &names {
        s.find(Some(n))?;
    }
    let mut keyed = vec![];
    for n in &names {
        for c in s.children(n) {
            let w = s.world_matrix(c);
            s.objects[c].parent = None;
            s.objects[c].parent_bone = None;
            s.objects[c].set_matrix(&w);
            if !s.objects[c].anim.is_empty() {
                keyed.push(s.objects[c].name.clone());
            }
        }
        let i = s.find(Some(n))?;
        s.objects.remove(i);
    }
    if s.active.as_ref().is_some_and(|n| names.contains(n)) {
        s.active = s.objects.last().map(|o| o.name.clone());
    }
    if s.camera.as_ref().is_some_and(|n| names.contains(n)) {
        s.camera = None;
    }
    let mut v = json!({ "deleted": names, "objects_left": s.objects.len() });
    let dropped = drop_uses(s, &names);
    if !dropped.is_empty() {
        v["modifiers_removed"] = json!(dropped);
    }
    if !keyed.is_empty() {
        v["note"] = json!(rekey_note(&keyed, "the world"));
    }
    Ok(v)
}

/// Removes modifiers that use objects `gone` (a boolean's cutter, an armature), as Blender
/// leaves them with no object; returns "object: modifier" for each.
fn drop_uses(s: &mut Scene, gone: &[String]) -> Vec<String> {
    let mut out = vec![];
    for o in &mut s.objects {
        o.modifiers.retain(|m| {
            let uses = ["with", "armature"].iter().any(|k| m.params.get(*k).and_then(Value::as_str).is_some_and(|n| gone.iter().any(|g| g == n)));
            if uses {
                out.push(format!("{}: {}", o.name, m.name));
            }
            !uses
        });
    }
    out
}

/// What to tell when keyed objects lose the parent their keys were made under.
pub fn rekey_note(names: &[String], now: &str) -> String {
    format!(
        "{} kept keyframes made under the parent that is gone; they now play relative to {now}, so the motion changes: re-key them",
        names.iter().map(|n| format!("'{n}'")).collect::<Vec<_>>().join(", ")
    )
}

fn op_duplicate(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let mut o = s.objects[i].clone();
    o.name = a.opt_str("name")?.unwrap_or_else(|| o.name.clone());
    // the offset is in world axes; location is in the parent's
    let offset = s.parent_matrix(i, None).inverse().transform_vector3(a.vec3("offset")?);
    if !offset.is_finite() {
        return Err(format!("duplicate: the parent of '{}' is scaled to zero on this frame, so the offset can't be placed", o.name));
    }
    o.location += offset;
    // an animated copy moves along the same path, shifted
    o.anim.iter_mut().filter(|t| t.channel == Channel::Location).flat_map(|t| &mut t.keys).for_each(|k| k.value += offset);
    let j = s.add(o);
    Ok(json!({ "object": s.objects[j].name, "location": vec3_json(world_trs(s, j)[0]) }))
}

fn op_transform(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    // Values are world-space: edit a parented object's world transform, then re-express it.
    let parented = s.objects[i].parent.is_some();
    if parented {
        let w = s.world_matrix(i);
        s.objects[i].set_matrix(&w);
    }
    {
        let o = &mut s.objects[i];
        if let Some(v) = a.opt_vec3("location")? {
            o.location = v;
        }
        if let Some(v) = a.opt_vec3("rotation")? {
            o.rotation = v;
        }
        if let Some(v) = a.opt_vec3("scale")? {
            o.scale = v;
        }
        if let Some(v) = a.opt_vec3("translate")? {
            o.location += v;
        }
        if let Some(v) = a.opt_vec3("rotate")? {
            // Compose in world axes, like Blender's R in object mode.
            let r = crate::scene::euler_matrix(v) * crate::scene::euler_matrix(o.rotation);
            o.rotation = crate::scene::matrix_euler(polyforge_mesh::Quat::from_mat3(&r));
        }
        if let Some(v) = a.opt_vec3("resize")? {
            o.scale *= v;
        }
    }
    if parented {
        let w = s.objects[i].local_matrix();
        set_world(s, i, &w)?;
    }
    if let Some(t) = a.opt_vec3("look_at")? {
        look_at(s, i, t)?;
    }
    s.active = Some(s.objects[i].name.clone());
    let [loc, rot, scale] = world_trs(s, i);
    let mut v = json!({ "object": s.objects[i].name, "location": vec3_json(loc), "rotation": vec3_json(rot), "scale": vec3_json(scale) });
    if let Some((lo, hi)) = world_bbox(s, i) {
        v["dimensions"] = vec3_json(hi - lo);
        v["bottom_z"] = json!(round(lo.z));
    }
    let touched = [(Channel::Location, ["location", "translate", "look_at"]), (Channel::Rotation, ["rotation", "rotate", "look_at"]), (Channel::Scale, ["scale", "resize", "scale"])];
    let animated: Vec<&str> = touched.iter().filter(|(c, keys)| s.objects[i].track(*c).is_some() && keys.iter().any(|k| a.has(k))).map(|(c, _)| c.name()).collect();
    if !animated.is_empty() {
        v["note"] = json!(format!("{} has keyframes: this change is replaced by the animation when the frame changes; keyframe it to keep it", animated.join(" and ")));
    }
    Ok(v)
}

/// Refuses an op that rewrites a channel the object animates.
fn no_shape_keys(s: &Scene, i: usize, op: &str) -> Res<()> {
    match s.objects[i].shape_keys.is_empty() {
        true => Ok(()),
        false => Err(format!(
            "{op}: '{}' has shape keys, which hold an offset for every vertex (Blender refuses this too). Do it before adding shape keys, or delete them (shape_key delete=true)",
            s.objects[i].name
        )),
    }
}

fn not_animated(s: &Scene, i: usize, channels: &[Channel], op: &str) -> Res<()> {
    match channels.iter().find(|&&c| s.objects[i].track(c).is_some()) {
        Some(c) => Err(format!(
            "{op}: '{}' has {} keyframes, which would undo it on the next frame. Do it before animating, or keyframe_delete those keys first",
            s.objects[i].name,
            c.name()
        )),
        None => Ok(()),
    }
}

fn op_apply_transform(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    mesh_of(s, i)?;
    let (loc, rot, scl) = (a.bool("location")?, a.bool("rotation")?, a.bool("scale")?);
    let applied: Vec<Channel> = CHANNELS.into_iter().zip([loc, rot, scl]).filter(|c| c.1).map(|c| c.0).collect();
    not_animated(s, i, &applied, "apply_transform")?;
    let kids: Vec<(usize, M4)> = s.children(&s.objects[i].name).into_iter().map(|c| (c, s.world_matrix(c))).collect();
    if let Some(&(c, _)) = kids.iter().find(|(c, _)| !s.objects[*c].anim.is_empty()) {
        return Err(format!("apply_transform: '{}' has keyframes relative to '{}'; apply before animating its children", s.objects[c].name, s.objects[i].name));
    }
    let o = &mut s.objects[i];
    let local = o.local_matrix();
    if loc {
        o.location = V3::ZERO;
    }
    if rot {
        o.rotation = V3::ZERO;
    }
    if scl {
        o.scale = V3::ONE;
    }
    // The mesh absorbs exactly what the object no longer carries (shear included), so the
    // world shape is unchanged whatever combination is applied.
    let keep = o.local_matrix();
    let baked = keep.inverse() * local;
    if let Data::Mesh(m) = &mut o.data {
        m.transform(&baked);
    }
    for k in &mut o.shape_keys {
        k.offsets.iter_mut().for_each(|d| *d = baked.transform_vector3(*d));
    }
    for (c, w) in kids {
        set_world(s, c, &w)?;
    }
    let o = &s.objects[i];
    Ok(json!({ "object": o.name, "location": vec3_json(o.location), "rotation": vec3_json(o.rotation), "scale": vec3_json(o.scale) }))
}

fn op_set_origin(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    not_animated(s, i, &[Channel::Location], "set_origin")?;
    let w = s.world_matrix(i);
    let m = mesh_of(s, i)?.clone();
    let mut wm = m.clone();
    wm.transform(&w);
    let (lo, hi) = wm.bbox().ok_or("the mesh is empty")?;
    let p = match a.choice("to")?.as_str() {
        "geometry" => polyforge_mesh::geom::centroid(&wm.verts),
        "bounds_center" => (lo + hi) / 2.0,
        "bottom" => V3::new((lo.x + hi.x) / 2.0, (lo.y + hi.y) / 2.0, lo.z),
        "cursor" => s.cursor,
        "world" => V3::ZERO,
        _ => a.opt_vec3("point")?.ok_or("to=point needs point: [x, y, z]")?,
    };
    let d_local = w.inverse().transform_point3(p);
    if let Data::Mesh(mm) = &mut s.objects[i].data {
        mm.translate(-d_local);
    }
    // The children stay put: the origin moves by d_local in this object's space, so theirs (and
    // their location keys, which live in that space) move back by as much.
    for c in s.children(&s.objects[i].name) {
        let o = &mut s.objects[c];
        o.location -= d_local;
        o.anim.iter_mut().filter(|t| t.channel == Channel::Location).flat_map(|t| &mut t.keys).for_each(|k| k.value -= d_local);
    }
    let new_world = w * M4::from_translation(d_local);
    set_world(s, i, &new_world)?;
    Ok(json!({ "object": s.objects[i].name, "origin": vec3_json(p), "location": vec3_json(s.objects[i].location) }))
}

fn rename(s: &mut Scene, i: usize, new: &str) -> Res<String> {
    let old = s.objects[i].name.clone();
    if new == old {
        return Ok(old);
    }
    let new = s.unique_name(new);
    for o in &mut s.objects {
        if o.parent.as_deref() == Some(&old) {
            o.parent = Some(new.clone());
        }
        for md in &mut o.modifiers {
            for key in ["with", "armature"] {
                if md.params.get(key).and_then(Value::as_str) == Some(&old) {
                    md.params.insert(key.into(), json!(new));
                }
            }
        }
    }
    for r in [&mut s.active, &mut s.camera] {
        if r.as_deref() == Some(&old) {
            *r = Some(new.clone());
        }
    }
    s.objects[i].name = new.clone();
    Ok(new)
}

fn op_set_object(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    if a.has("visible") {
        s.objects[i].visible = a.bool("visible")?;
    }
    if let Some(c) = a.opt_str("collection")? {
        s.objects[i].collection = (!c.is_empty()).then_some(c);
    }
    let bone = a.opt_str("parent_bone")?;
    if a.has("parent") || bone.is_some() {
        let p = match a.opt_str("parent")? {
            Some(p) => p,
            None => s.objects[i].parent.clone().ok_or("set_object: parent_bone needs parent: the armature the bone belongs to")?,
        };
        let keep = a.bool("keep_transform")?;
        if keep && !s.objects[i].anim.is_empty() {
            return Err(format!(
                "set_object: '{}' has keyframes, made relative to its current parent; keeping its place under a new one would make it jump on the next frame. \
                 Parent before animating, or pass keep_transform: false to play the keys relative to the new parent",
                s.objects[i].name
            ));
        }
        let w = s.world_matrix(i);
        if p.is_empty() {
            s.objects[i].parent = None;
        } else {
            let pi = s.find(Some(&p))?;
            // Refuse cycles: the new parent must not be this object or below it.
            let mut cur = Some(pi);
            while let Some(c) = cur {
                if c == i {
                    return Err(format!("can't parent '{}' to its own descendant '{p}'", s.objects[i].name));
                }
                cur = s.objects[c].parent.as_ref().and_then(|n| s.index(n));
            }
            if let Some(b) = bone.as_deref().filter(|b| !b.is_empty()) {
                crate::rig_ops::bone_of(s, pi, b)?;
            }
            s.objects[i].parent = Some(s.objects[pi].name.clone());
        }
        s.objects[i].parent_bone = bone.filter(|b| !b.is_empty() && !p.is_empty());
        if keep {
            set_world(s, i, &w)?;
        }
    }
    // last, so errors above name the objects as they still are
    if let Some(n) = a.opt_str("name")? {
        rename(s, i, &n)?;
    }
    let o = &s.objects[i];
    s.active = Some(o.name.clone());
    Ok(json!({ "object": o.name, "visible": o.visible, "parent": o.parent, "parent_bone": o.parent_bone, "collection": o.collection, "location": vec3_json(world_trs(s, i)[0]) }))
}

/// Appends material slot `name` to object `i` if missing; returns the slot.
fn ensure_slot(s: &mut Scene, i: usize, name: &str) -> Res<usize> {
    if s.material_index(name).is_none() {
        return Err(format!(
            "no material named '{name}'. Create it first with {{\"op\": \"material\", \"name\": \"{name}\", \"base_color\": [r, g, b]}}. Materials: {}",
            s.materials.iter().map(|m| m.name.as_str()).collect::<Vec<_>>().join(", ")
        ));
    }
    let o = &mut s.objects[i];
    Ok(match o.materials.iter().position(|m| m == name) {
        Some(k) => k,
        None => {
            o.materials.push(name.to_string());
            o.materials.len() - 1
        }
    })
}

fn assign(s: &mut Scene, i: usize, mat: &str, faces: Option<Vec<usize>>) -> Res<usize> {
    // Faces all start on slot 0: the first material given to only some of them must not take
    // the rest too, so those get Blender's grey default slot first.
    let total = s.objects[i].mesh().map_or(0, |m| m.faces.len());
    if s.objects[i].materials.is_empty() && faces.as_ref().is_some_and(|f| f.len() < total) && s.material_index(mat).is_some() {
        if s.material_index("Material").is_none() {
            s.materials.push(Material::default());
        }
        ensure_slot(s, i, "Material")?;
    }
    let slot = ensure_slot(s, i, mat)?;
    let Data::Mesh(m) = &mut s.objects[i].data else { return Err("only meshes take materials".into()) };
    let faces = faces.unwrap_or_else(|| (0..m.faces.len()).collect());
    for &f in &faces {
        m.faces[f].mat = slot;
    }
    Ok(faces.len())
}

fn op_join(s: &mut Scene, a: &Args) -> Res {
    let names = a.names("objects")?;
    let into = match a.opt_str("into")? {
        Some(n) => n,
        None => names.first().cloned().ok_or("join needs objects: [names]")?,
    };
    let t = s.find(Some(&into))?;
    mesh_of(s, t)?;
    let tw_inv = s.world_matrix(t).inverse();
    let (mut joined, mut dropped) = (vec![], vec![]);
    // Shape keys merge by name, each part's offsets on its own vertices (zero elsewhere).
    let mut parts: Vec<(usize, Vec<crate::rig::ShapeKey>)> = vec![(0, s.objects[t].shape_keys.clone())];
    for n in names.iter().filter(|n| **n != into) {
        let j = s.find(Some(n))?;
        if !s.objects[j].anim.is_empty() {
            dropped.push(n.clone());
        }
        let mut m = mesh_of(s, j)?.clone();
        let to_t = tw_inv * s.world_matrix(j);
        m.transform(&to_t);
        let mut keys = s.objects[j].shape_keys.clone();
        keys.iter_mut().for_each(|k| k.offsets.iter_mut().for_each(|d| *d = to_t.transform_vector3(*d)));
        parts.push((mesh_of(s, t)?.verts.len(), keys));
        let slots = s.objects[j].materials.clone();
        let remap: Vec<usize> = slots.iter().map(|sl| ensure_slot(s, t, sl)).collect::<Res<_>>()?;
        for f in &mut m.faces {
            f.mat = remap.get(f.mat).copied().unwrap_or(0);
        }
        if let Data::Mesh(tm) = &mut s.objects[t].data {
            tm.append(&m);
        }
        joined.push(n.clone());
    }
    for n in &joined {
        for c in s.children(n) {
            let w = s.world_matrix(c);
            s.objects[c].parent = None;
            s.objects[c].set_matrix(&w);
        }
        let j = s.find(Some(n))?;
        s.objects.remove(j);
    }
    let unhooked = drop_uses(s, &joined);
    let t = s.find(Some(&into))?;
    let total = mesh_of(s, t)?.verts.len();
    let mut merged: Vec<crate::rig::ShapeKey> = vec![];
    for (start, keys) in &parts {
        for k in keys {
            let mk = match merged.iter().position(|m| m.name == k.name) {
                Some(p) => &mut merged[p],
                None => {
                    merged.push(crate::rig::ShapeKey { offsets: vec![V3::ZERO; total], ..k.clone() });
                    merged.last_mut().unwrap()
                }
            };
            mk.offsets.iter_mut().skip(*start).zip(&k.offsets).for_each(|(d, o)| *d = *o);
        }
    }
    s.objects[t].shape_keys = merged;
    let m = mesh_of(s, t)?;
    s.objects[t].sel = Sel::all(m);
    s.active = Some(into);
    let mut v = mesh_summary(s, t);
    v["joined"] = json!(joined);
    if !unhooked.is_empty() {
        v["modifiers_removed"] = json!(unhooked);
    }
    if !dropped.is_empty() {
        v["note"] = json!(format!("the keyframes of {} went with them", dropped.join(", ")));
    }
    Ok(v)
}

fn op_separate(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    no_shape_keys(s, i, "separate")?;
    let mode = a.choice("mode")?;
    let mut parts: Vec<Mesh> = vec![];
    match mode.as_str() {
        "selected" => {
            let sel = sel_param(s, i, a, "faces", Want::Faces)?;
            if sel.faces.is_empty() {
                return Err("separate: no faces selected; pass faces or use mode=loose".into());
            }
            let Data::Mesh(m) = &mut s.objects[i].data else { unreachable!() };
            parts.push(polyforge_topo::separate_faces(m, &sel.faces)?);
        }
        "loose" => {
            let m = mesh_of(s, i)?;
            let mut pieces = polyforge_topo::loose_parts(m);
            if pieces.len() > 1 {
                let first = pieces.remove(0);
                s.objects[i].data = Data::Mesh(first);
                parts = pieces;
            }
        }
        _ => {
            let m = mesh_of(s, i)?.clone();
            let mats: std::collections::BTreeSet<usize> = m.faces.iter().map(|f| f.mat).collect();
            let Data::Mesh(mm) = &mut s.objects[i].data else { unreachable!() };
            for mat in mats.into_iter().skip(1) {
                let faces: Vec<usize> = (0..mm.faces.len()).filter(|&f| mm.faces[f].mat == mat).collect();
                parts.push(polyforge_topo::separate_faces(mm, &faces)?);
            }
        }
    }
    let base = s.objects[i].clone();
    let mut names = vec![];
    for p in parts {
        let sel = Sel::all(&p);
        let j = s.add(Object { data: Data::Mesh(p), sel, ..base.clone() });
        names.push(s.objects[j].name.clone());
    }
    let m = mesh_of(s, i)?;
    s.objects[i].sel = Sel::all(m);
    s.active = Some(base.name.clone());
    Ok(json!({ "object": base.name, "new_objects": names }))
}

fn op_shade(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let mode = a.choice("mode")?;
    let faces = sel_param(s, i, a, "faces", Want::Faces)?.faces;
    let angle = a.f64("angle")?.to_radians();
    if faces.is_empty() {
        let o = &s.objects[i];
        let hint = if o.modifiers.iter().any(|m| m.kind == "screw") { "; its faces come from the screw modifier: set smooth: true there with modifier_set" } else { "" };
        return Err(format!("shade: no faces of '{}' to shade{hint}", o.name));
    }
    let Data::Mesh(m) = &mut s.objects[i].data else { return Err("only meshes can be shaded".into()) };
    for &f in &faces {
        m.faces[f].smooth = mode != "flat";
    }
    if mode == "auto" {
        let t = polyforge_mesh::Topology::new(m);
        m.sharp.extend(polyforge_mesh::select::sharp_edges(m, &t, angle));
    }
    Ok(json!({ "object": s.objects[i].name, "faces": faces.len(), "shading": mode }))
}

fn op_set_scene(s: &mut Scene, a: &Args) -> Res {
    let world = if a.has("world") { Some(a.color("world")?) } else { None };
    if let Some(c) = a.opt_str("camera")? {
        let i = s.find(Some(&c))?;
        if !matches!(s.objects[i].data, Data::Camera { .. }) {
            return Err(format!("'{c}' is not a camera"));
        }
        s.camera = Some(c);
    }
    if let Some(p) = a.opt_vec3("cursor")? {
        s.cursor = p;
    }
    let t = &mut s.timeline;
    if let Some(f) = a.opt_f64("fps")? {
        t.fps = if f > 0.0 { f } else { return Err(format!("set_scene: fps must be greater than 0, got {f}")) };
    }
    if let Some(f) = a.opt_f64("frame_start")? {
        t.frame_start = f;
    }
    if let Some(f) = a.opt_f64("frame_end")? {
        t.frame_end = Some(f);
    }
    if t.frame_end.is_some_and(|e| e < t.frame_start) {
        return Err(format!("set_scene: frame_end ({}) is before frame_start ({})", t.frame_end.unwrap_or_default(), t.frame_start));
    }
    if let Some(f) = a.opt_f64("frame")? {
        s.set_frame(f);
    }
    if let Some([r, g, b, _]) = world {
        s.world = Some([r, g, b]);
    }
    let (start, end) = s.frame_range();
    let world = s.world.unwrap_or([0.05; 3]).map(round);
    Ok(json!({ "camera": s.camera, "cursor": vec3_json(s.cursor), "frame": s.timeline.frame, "frame_range": [start, end], "fps": s.timeline.fps, "world": world }))
}

// ---------- animation ----------

fn channel_list(a: &Args, key: &str) -> Res<Vec<Channel>> {
    a.names(key)?.iter().map(|n| Channel::parse(n)).collect()
}

fn op_keyframe(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let now = s.timeline.frame;
    let frame = a.opt_f64("frame")?.unwrap_or(now);
    let interp = match a.choice("interpolation")?.as_str() {
        "linear" => Interp::Linear,
        "constant" => Interp::Constant,
        _ => Interp::Bezier,
    };
    if let Some(name) = a.opt_str("shape_key")? {
        return key_shape(s, a, i, &name, frame, interp);
    }
    if a.has("value") {
        return Err("keyframe: value goes with shape_key; objects and bones key location, rotation and scale".into());
    }
    let bone = a.opt_str("bone")?.map(|b| crate::rig_ops::bone_of(s, i, &b)).transpose()?;
    if a.has("rotation") && a.has("look_at") {
        return Err("keyframe: give rotation or look_at, not both".into());
    }
    if bone.is_some() && a.has("look_at") {
        return Err("keyframe: look_at aims objects; pose a bone with rotation".into());
    }
    let mut given = vec![];
    for c in CHANNELS {
        if let Some(v) = a.opt_vec3(c.name())? {
            given.push((c, v));
        }
    }
    let aim = a.opt_vec3("look_at")?;
    let mut keyed: Vec<Channel> = given.iter().map(|g| g.0).chain(aim.map(|_| Channel::Rotation)).collect();
    for c in if a.has("channels") { channel_list(a, "channels")? } else { vec![] } {
        if !keyed.contains(&c) {
            keyed.push(c);
        }
    }
    if keyed.is_empty() {
        keyed = CHANNELS.to_vec();
    }
    // Keying another frame is going there first (as in Blender's timeline): the object, its
    // parents and its bones take their pose on it, so unlisted channels and look_at start there.
    let lineage = s.lineage(i);
    let poses: Vec<_> = lineage.iter().map(|&k| s.objects[k].pose_state()).collect();
    let unpose = |s: &mut Scene| lineage.iter().zip(&poses).for_each(|(&k, p)| s.objects[k].restore_pose(p));
    if frame != now {
        lineage.iter().for_each(|&k| s.objects[k].go_to(frame));
    }
    let values: Vec<(Channel, V3)> = match bone {
        Some(b) => {
            let Data::Armature { bones } = &mut s.objects[i].data else { unreachable!("bone_of checked it") };
            given.iter().for_each(|&(c, v)| bones[b].set_channel(c, v));
            keyed.iter().map(|&c| (c, bones[b].channel(c))).collect()
        }
        None => {
            given.iter().for_each(|&(c, v)| s.objects[i].set_channel(c, v));
            if let Some(t) = aim {
                if let Err(e) = look_at(s, i, t) {
                    unpose(s);
                    return Err(e);
                }
                // A matrix gives angles in -180..180; take the turn nearest the key before, so the
                // object doesn't swing the long way round between keys.
                let o = &mut s.objects[i];
                let near = o.track(Channel::Rotation).and_then(|t| t.keys.iter().rev().find(|k| k.frame < frame).or(t.keys.first())).map(|k| k.value);
                if let Some(p) = near {
                    o.rotation += ((p - o.rotation) / 360.0).round() * 360.0;
                }
            }
            keyed.iter().map(|&c| (c, s.objects[i].channel(c))).collect()
        }
    };
    unpose(s);
    let o = &mut s.objects[i];
    let name = o.name.clone();
    let t: &mut dyn Animated = match (bone, &mut o.data) {
        (Some(b), Data::Armature { bones }) => &mut bones[b],
        _ => o,
    };
    let mut out = Map::new();
    for &(c, value) in &values {
        t.insert_key(c, Key { frame, value, interp });
        out.insert(c.name().into(), vec3_json(value));
    }
    t.show_frame(now);
    let keys: Map<String, Value> = t.tracks().iter().map(|t| (t.channel.name().to_string(), json!(t.keys.len()))).collect();
    s.active = Some(name.clone());
    let mut v = json!({ "object": name, "frame": frame, "keyed": out, "keys": keys, "range": s.frame_range() });
    if let Some(b) = bone {
        v["bone"] = json!(crate::rig_ops::bones_of(s, i)?[b].name);
    }
    Ok(v)
}

/// Keys a shape key's value (the given one, or its value on that frame).
fn key_shape(s: &mut Scene, a: &Args, i: usize, name: &str, frame: f64, interp: Interp) -> Res {
    if CHANNELS.iter().any(|c| a.has(c.name())) || a.has("look_at") || a.has("bone") {
        return Err("keyframe: shape_key keys a value; location, rotation and scale key the object (or a bone)".into());
    }
    let now = s.timeline.frame;
    let o = &mut s.objects[i];
    let names: Vec<String> = o.shape_keys.iter().map(|k| k.name.clone()).collect();
    let sk = o.shape_keys.iter_mut().find(|k| k.name == name).ok_or_else(|| format!("keyframe: '{}' has no shape key '{name}'. Shape keys: {}", o.name, names.join(", ")))?;
    let value = match a.opt_f64("value")? {
        Some(v) => crate::rig::key_value(v)?,
        None => sk.value_at(Some(frame)),
    };
    insert_key(&mut sk.keys, Key { frame, value: V3::new(value, 0.0, 0.0), interp });
    sk.value = sk.value_at(Some(now));
    let n = sk.keys.len();
    let obj = o.name.clone();
    s.active = Some(obj.clone());
    Ok(json!({ "object": obj, "shape_key": name, "frame": frame, "value": round(value), "keys": n, "range": s.frame_range() }))
}

fn op_keyframe_delete(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let frame = a.opt_f64("frame")?;
    let now = s.timeline.frame;
    let missing = |name: &str, at: Vec<f64>| -> String {
        let mut at = at;
        at.sort_by(f64::total_cmp);
        at.dedup();
        match at.is_empty() {
            true => format!("keyframe_delete: {name} has no keyframes"),
            false => format!("keyframe_delete: no such keys on {name}; it has keys on frames {at:?}"),
        }
    };
    if let Some(name) = a.opt_str("shape_key")? {
        let o = &mut s.objects[i];
        let label = format!("shape key '{name}' of '{}'", o.name);
        let sk = o.shape_keys.iter_mut().find(|k| k.name == name).ok_or_else(|| format!("keyframe_delete: '{}' has no shape key '{name}'", o.name))?;
        let gone = remove_keys(&mut sk.keys, frame);
        if gone == 0 && frame.is_some() {
            return Err(missing(&label, sk.keys.iter().map(|k| k.frame).collect()));
        }
        sk.value = sk.value_at(Some(now));
        return Ok(json!({ "object": o.name, "shape_key": name, "deleted": gone, "keys_left": sk.keys.len() }));
    }
    let bone = a.opt_str("bone")?.map(|b| crate::rig_ops::bone_of(s, i, &b)).transpose()?;
    let channels = if a.has("channels") { channel_list(a, "channels")? } else { CHANNELS.to_vec() };
    let o = &mut s.objects[i];
    let name = o.name.clone();
    let (label, t): (String, &mut dyn Animated) = match (bone, &mut o.data) {
        (Some(b), Data::Armature { bones }) => (format!("bone '{}' of '{name}'", bones[b].name), &mut bones[b]),
        _ => (format!("'{name}'"), o),
    };
    let gone: usize = t.tracks_mut().iter_mut().filter(|tr| channels.contains(&tr.channel)).map(|tr| tr.remove(frame)).sum();
    if gone == 0 && frame.is_some() {
        return Err(missing(&label, t.tracks().iter().flat_map(|tr| tr.keys.iter().map(|k| k.frame)).collect()));
    }
    t.tracks_mut().retain(|tr| !tr.keys.is_empty());
    t.show_frame(now);
    let left: usize = t.tracks().iter().map(|tr| tr.keys.len()).sum();
    Ok(json!({ "object": name, "deleted": gone, "keys_left": left }))
}

// ---------- material ----------

fn op_material(s: &mut Scene, a: &Args) -> Res {
    let name = a.str("name")?;
    let k = match s.material_index(&name) {
        Some(k) => k,
        None => {
            s.materials.push(Material { name: name.clone(), ..Default::default() });
            s.materials.len() - 1
        }
    };
    let m = &mut s.materials[k];
    if a.has("base_color") {
        m.base_color = a.color("base_color")?;
    }
    if a.has("alpha") {
        m.base_color[3] = a.f64("alpha")?.clamp(0.0, 1.0);
    }
    if a.has("metallic") {
        m.metallic = a.f64("metallic")?.clamp(0.0, 1.0);
    }
    if a.has("roughness") {
        m.roughness = a.f64("roughness")?.clamp(0.0, 1.0);
    }
    if a.has("emission") {
        let c = a.color("emission")?;
        m.emission = [c[0], c[1], c[2]];
        if m.emission_strength == 0.0 {
            m.emission_strength = 1.0;
        }
    }
    if a.has("emission_strength") {
        m.emission_strength = a.f64("emission_strength")?.max(0.0);
    }
    let r = |c: &[f64]| c.iter().map(|&x| round(x)).collect::<Vec<_>>();
    Ok(json!({ "material": m.name, "base_color": r(&m.base_color), "metallic": m.metallic, "roughness": m.roughness, "emission": r(&m.emission), "emission_strength": m.emission_strength }))
}

fn op_assign_material(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let mat = a.str("material")?;
    let faces = if a.has("faces") { Some(sel_param(s, i, a, "faces", Want::Faces)?.faces) } else { None };
    let n = assign(s, i, &mat, faces)?;
    Ok(json!({ "object": s.objects[i].name, "material": mat, "faces": n, "slots": s.objects[i].materials }))
}

// ---------- modifiers ----------

/// Splits an op's arguments into the op's own keys and the modifier parameters.
fn modifier_params(map: &Map<String, Value>, own: &[&str]) -> Map<String, Value> {
    map.iter().filter(|(k, _)| k.as_str() != "op" && !own.contains(&k.as_str())).map(|(k, v)| (k.clone(), v.clone())).collect()
}

fn op_modifier_add(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    mesh_of(s, i)?;
    let kind = a.str("type")?;
    let def = crate::modifiers::def(&kind)?;
    let params = modifier_params(a.raw(), &["object", "type", "name"]);
    Args::new(&kind, &params, def.params)?;
    let o = &s.objects[i];
    let base = a.opt_str("name")?.unwrap_or_else(|| kind.clone());
    let mut name = base.clone();
    let mut k = 1;
    while o.modifiers.iter().any(|m| m.name == name) {
        name = format!("{base}.{k:03}");
        k += 1;
    }
    let cutter = (kind == "boolean").then(|| params.get("with").and_then(Value::as_str).map(String::from)).flatten();
    if kind == "boolean" {
        let c = cutter.clone().ok_or("boolean modifier needs with: the cutter's name")?;
        s.find(Some(&c))?;
    }
    // a skinned mesh's Armature modifier stays last, so previews bend what the GLB bends
    let at = s.objects[i].modifiers.iter().position(|m| m.kind == "armature" && kind != "armature").unwrap_or(s.objects[i].modifiers.len());
    s.objects[i].modifiers.insert(at, Modifier { name: name.clone(), kind, params, enabled: true });
    let mut hidden = None;
    if let Some(c) = cutter {
        let j = s.find(Some(&c))?;
        s.objects[j].visible = false;
        hidden = Some(c);
    }
    match s.evaluated(i) {
        Ok(m) => {
            s.active = Some(s.objects[i].name.clone());
            Ok(json!({ "object": s.objects[i].name, "modifier": name, "evaluated": { "verts": m.verts.len(), "faces": m.faces.len() }, "hidden_cutter": hidden }))
        }
        Err(e) => {
            s.objects[i].modifiers.remove(at);
            Err(e)
        }
    }
}

fn find_modifier(s: &Scene, i: usize, name: &str) -> Res<usize> {
    let o = &s.objects[i];
    o.modifiers.iter().position(|m| m.name == name).ok_or_else(|| {
        format!("'{}' has no modifier '{name}'. Modifiers: {}", o.name, o.modifiers.iter().map(|m| m.name.as_str()).collect::<Vec<_>>().join(", "))
    })
}

fn op_modifier_set(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let k = find_modifier(s, i, &a.str("modifier")?)?;
    let before = s.objects[i].modifiers[k].clone();
    let def = crate::modifiers::def(&before.kind)?;
    let updates = modifier_params(a.raw(), &["object", "modifier", "enabled"]);
    let mut params = before.params.clone();
    params.extend(updates);
    Args::new(&before.kind, &params, def.params)?;
    {
        let md = &mut s.objects[i].modifiers[k];
        md.params = params;
        if a.has("enabled") {
            md.enabled = a.bool("enabled")?;
        }
    }
    match s.evaluated(i) {
        Ok(m) => Ok(json!({ "object": s.objects[i].name, "modifier": before.name, "evaluated": { "verts": m.verts.len(), "faces": m.faces.len() } })),
        Err(e) => {
            s.objects[i].modifiers[k] = before;
            Err(e)
        }
    }
}

fn op_modifier_remove(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let name = a.str("modifier")?;
    if name == "all" {
        s.objects[i].modifiers.clear();
    } else {
        let k = find_modifier(s, i, &name)?;
        s.objects[i].modifiers.remove(k);
    }
    Ok(json!({ "object": s.objects[i].name, "modifiers": s.objects[i].modifiers.iter().map(|m| &m.name).collect::<Vec<_>>() }))
}

fn op_modifier_apply(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    no_shape_keys(s, i, "modifier_apply")?;
    let upto = match a.opt_str("modifier")? {
        Some(n) if n != "all" => find_modifier(s, i, &n)? + 1,
        _ => s.objects[i].modifiers.len(),
    };
    let rest = s.objects[i].modifiers.split_off(upto);
    let m = match s.evaluated(i) {
        Ok(m) => m,
        Err(e) => {
            s.objects[i].modifiers.extend(rest);
            return Err(e);
        }
    };
    let applied: Vec<String> = s.objects[i].modifiers.iter().map(|m| m.name.clone()).collect();
    s.objects[i].sel = Sel::all(&m);
    s.objects[i].data = Data::Mesh(m);
    s.objects[i].modifiers = rest;
    let mut v = mesh_summary(s, i);
    v["applied"] = json!(applied);
    Ok(v)
}

// ---------- files ----------

fn op_save(s: &mut Scene, a: &Args) -> Res {
    let path = a.str("path")?;
    let text = serde_json::to_string(&*s).map_err(|e| e.to_string())?;
    std::fs::write(&path, text).map_err(|e| format!("can't write {path}: {e}"))?;
    Ok(json!({ "saved": path, "objects": s.objects.len() }))
}

fn op_load(s: &mut Scene, a: &Args) -> Res {
    let path = a.str("path")?;
    let text = std::fs::read_to_string(&path).map_err(|e| format!("can't read {path}: {e}"))?;
    *s = serde_json::from_str(&text).map_err(|e| format!("{path} is not a polyforge scene: {e}"))?;
    Ok(json!({ "loaded": path, "objects": s.objects.len() }))
}

fn op_new_scene(s: &mut Scene, _: &Args) -> Res {
    *s = Scene::default();
    Ok(json!({ "objects": 0 }))
}

fn ext(path: &str) -> String {
    std::path::Path::new(path).extension().and_then(|e| e.to_str()).unwrap_or("").to_lowercase()
}

fn op_export(s: &mut Scene, a: &Args) -> Res {
    let path = a.str("path")?;
    let unit = a.f64("scale")?;
    if unit <= 0.0 {
        return Err("export: scale must be greater than 0".into());
    }
    let fmt = match a.opt_str("format")? {
        Some(f) => f.to_lowercase(),
        None => ext(&path),
    };
    let gltf = matches!(fmt.as_str(), "glb" | "gltf");
    // A named group (an empty or armature) brings every visible object under it; named cameras
    // and lights go into glTF files. By default every visible mesh goes, and for glTF every
    // visible empty and armature too.
    let named = a.value("objects").is_some();
    let mut stack: Vec<(usize, bool)> = match named {
        true => a.names("objects")?.iter().rev().map(|n| s.find(Some(n)).map(|i| (i, false))).collect::<Res<_>>()?,
        false => (0..s.objects.len()).rev().filter(|&i| s.objects[i].visible).map(|i| (i, false)).collect(),
    };
    let mut picked: Vec<usize> = vec![];
    while let Some((i, in_group)) = stack.pop() {
        if picked.contains(&i) {
            continue;
        }
        let group = matches!(s.objects[i].data, Data::Empty | Data::Armature { .. });
        if s.objects[i].mesh().is_some() || (gltf && (group || named)) {
            picked.push(i);
        }
        if named && (group || in_group) {
            stack.extend(s.children(&s.objects[i].name).into_iter().filter(|&c| s.objects[c].visible).rev().map(|c| (c, true)));
        }
    }
    let write = |p: &str, bytes: &[u8]| std::fs::write(p, bytes).map_err(|e| format!("can't write {p}: {e}"));
    if gltf {
        let (doc, mut v) = crate::export::gltf(s, &picked, unit)?;
        if doc.objects.is_empty() {
            return Err("nothing to export: no visible objects (pass objects: [names])".into());
        }
        write(&path, &polyforge_io::write_glb(&doc))?;
        (v["exported"], v["format"]) = (json!(path), json!(fmt));
        return Ok(v);
    }
    let picked: Vec<usize> = picked.into_iter().filter(|&i| s.objects[i].mesh().is_some()).collect();
    let mut doc = polyforge_io::Doc { materials: s.materials.clone(), ..Default::default() };
    for &i in &picked {
        let o = &s.objects[i];
        let materials = o.materials.iter().filter_map(|m| s.material_index(m)).collect();
        let matrix = M4::from_scale(V3::splat(unit)) * s.world_matrix(i);
        doc.objects.push(polyforge_io::Object { name: o.name.clone(), mesh: s.evaluated(i)?, matrix, materials, ..Default::default() });
    }
    if doc.objects.is_empty() {
        return Err("nothing to export: no visible mesh objects (pass objects: [names])".into());
    }
    match fmt.as_str() {
        "stl" => write(&path, &polyforge_io::write_stl(&doc))?,
        "ply" => write(&path, &polyforge_io::write_ply(&doc))?,
        "obj" => {
            let mtl_path = std::path::Path::new(&path).with_extension("mtl");
            let mtl_name = mtl_path.file_name().and_then(|n| n.to_str()).unwrap_or("materials.mtl").to_string();
            let (obj, mtl) = polyforge_io::write_obj(&doc, &mtl_name);
            write(&path, obj.as_bytes())?;
            write(mtl_path.to_str().unwrap_or("materials.mtl"), mtl.as_bytes())?;
        }
        f => return Err(format!("can't export '{f}': use a path ending in .glb, .obj, .stl or .ply (or pass format)")),
    }
    let names: Vec<&str> = doc.objects.iter().map(|o| o.name.as_str()).collect();
    let tris: usize = doc.objects.iter().map(|o| o.mesh.stats().triangles).sum();
    let mut v = json!({ "exported": path, "format": fmt, "objects": names, "triangles": tris });
    if picked.iter().any(|&i| s.moves(i) || s.deforms(i)) {
        v["animation"] = json!(format!("{fmt} has no animation: frame {} was exported; use .glb to keep the motion", s.timeline.frame));
    }
    Ok(v)
}

fn op_import(s: &mut Scene, a: &Args) -> Res {
    let path = a.str("path")?;
    let bytes = std::fs::read(&path).map_err(|e| format!("can't read {path}: {e}"))?;
    let doc = match ext(&path).as_str() {
        "glb" | "gltf" => polyforge_io::read_gltf(&bytes)?,
        "stl" => polyforge_io::read_stl(&bytes)?,
        "ply" => polyforge_io::read_ply(&bytes)?,
        "obj" => {
            let text = String::from_utf8_lossy(&bytes);
            let mtl = text
                .lines()
                .find_map(|l| l.trim().strip_prefix("mtllib ").map(|n| std::path::Path::new(&path).with_file_name(n.trim())))
                .and_then(|p| std::fs::read_to_string(p).ok());
            polyforge_io::read_obj(&text, mtl.as_deref())?
        }
        e => return Err(format!("can't import '.{e}' files: use .glb, .gltf, .obj, .stl or .ply")),
    };
    // Materials keep their names unless a different one already uses it.
    let mut mat_names = vec![];
    for m in &doc.materials {
        let name = match s.material_index(&m.name) {
            Some(k) if s.materials[k] == *m => m.name.clone(),
            Some(_) => (1..).map(|k| format!("{}.{k:03}", m.name)).find(|n| s.material_index(n).is_none()).unwrap(),
            None => m.name.clone(),
        };
        if s.material_index(&name).is_none() {
            s.materials.push(Material { name: name.clone(), ..m.clone() });
        }
        mat_names.push(name);
    }
    let offset = a.vec3("location")?;
    let prefix = a.opt_str("name")?;
    let mut out = vec![];
    for (k, o) in doc.objects.into_iter().enumerate() {
        let name = match &prefix {
            Some(p) if k == 0 => p.clone(),
            Some(p) => format!("{p}.{k:03}"),
            None => o.name.clone(),
        };
        let mut obj = Object { name, data: Data::Mesh(o.mesh), ..Default::default() };
        obj.set_matrix(&(M4::from_translation(offset) * o.matrix));
        obj.materials = o.materials.iter().filter_map(|&m| mat_names.get(m).cloned()).collect();
        if let Some(m) = obj.mesh() {
            obj.sel = Sel::all(m);
        }
        let i = s.add(obj);
        let mut v = json!({ "object": s.objects[i].name });
        if let Some((lo, hi)) = world_bbox(s, i) {
            v["world_bounding_box"] = json!([vec3_json(lo), vec3_json(hi)]);
            v["dimensions"] = vec3_json(hi - lo);
        }
        if let Some(m) = s.objects[i].mesh() {
            v["faces"] = json!(m.faces.len());
        }
        out.push(v);
    }
    Ok(json!({ "imported": path, "objects": out, "materials": mat_names }))
}

fn op_render(s: &mut Scene, a: &Args) -> Res {
    let path = a.str("path")?;
    let mut look: Map<String, Value> = a.raw().iter().filter(|(k, _)| !["animation", "step", "path"].contains(&k.as_str())).map(|(k, v)| (k.clone(), v.clone())).collect();
    look.remove("op");
    // a render is the finished picture: lit by the scene's lights when it has some, and bones
    // only when asked, as Blender never renders them
    let lit = s.objects.iter().any(|o| o.visible && matches!(o.data, Data::Light { .. }));
    look.entry("shading").or_insert(json!(if lit { "rendered" } else { "solid" }));
    look.entry("bones").or_insert(json!(false));
    let (png, caption) = if a.bool("animation")? { crate::look::animation(s, &look, a.count("step", 10_000)?.max(1))? } else { crate::look::look(s, &look)? };
    std::fs::write(&path, png).map_err(|e| format!("can't write {path}: {e}"))?;
    Ok(json!({ "rendered": path, "info": caption }))
}

pub const OBJECT_OPS: &[OpDef] = &[
    OpDef {
        name: "add_cube",
        cat: "create",
        doc: "Adds a cube, or a box with dimensions.",
        params: concat!(add!(), "size: num = 2 -- edge length\ndimensions: vec3 -- box size [x, y, z] (overrides size)"),
        run: add_cube,
    },
    OpDef { name: "add_plane", cat: "create", doc: "Adds a square plane facing +Z.", params: concat!(add!(), "size: num = 2 -- edge length"), run: add_plane },
    OpDef {
        name: "add_grid",
        cat: "create",
        doc: "Adds a flat grid of quads facing +Z (terrain, cloth, floors to deform).",
        params: concat!(add!(), "x_segments: int = 10 -- quads along X\ny_segments: int = 10 -- quads along Y\nsize: num = 2 -- edge length"),
        run: add_grid,
    },
    OpDef {
        name: "add_circle",
        cat: "create",
        doc: "Adds a circle in the XY plane: a ring of edges (fill none) or a disc.",
        params: concat!(add!(), "radius: num = 1\nvertices: int = 32\nfill: enum(none|ngon|trifan) = none -- how to close it"),
        run: add_circle,
    },
    OpDef {
        name: "add_uv_sphere",
        cat: "create",
        doc: "Adds a latitude-longitude sphere.",
        params: concat!(add!(), "radius: num = 1\nsegments: int = 32 -- around\nrings: int = 16 -- pole to pole"),
        run: add_uv_sphere,
    },
    OpDef {
        name: "add_ico_sphere",
        cat: "create",
        doc: "Adds a geodesic sphere of triangles (even detail, no poles).",
        params: concat!(add!(), "radius: num = 1\nsubdivisions: int = 2 -- 1 = icosahedron; each level ×4 faces"),
        run: add_ico_sphere,
    },
    OpDef {
        name: "add_cylinder",
        cat: "create",
        doc: "Adds a cylinder along Z, centred on its origin.",
        params: concat!(add!(), "radius: num = 1\ndepth: num = 2 -- height\nvertices: int = 32\ncap: enum(ngon|trifan|none) = ngon"),
        run: add_cylinder,
    },
    OpDef {
        name: "add_cone",
        cat: "create",
        doc: "Adds a cone or frustum along Z, centred on its origin.",
        params: concat!(add!(), "radius1: num = 1 -- bottom radius\nradius2: num = 0 -- top radius (0 = a point)\ndepth: num = 2 -- height\nvertices: int = 32\ncap: enum(ngon|trifan|none) = ngon"),
        run: add_cone,
    },
    OpDef {
        name: "add_torus",
        cat: "create",
        doc: "Adds a torus (ring) around Z.",
        params: concat!(add!(), "major_radius: num = 1\nminor_radius: num = 0.25 -- tube radius\nmajor_segments: int = 48\nminor_segments: int = 12"),
        run: add_torus,
    },
    OpDef {
        name: "add_mesh",
        cat: "create",
        doc: "Adds a mesh from raw data (Blender's from_pydata). Faces list vertex indices counter-clockwise seen from outside.",
        params: concat!(add!(), "verts: json -- [[x, y, z], ...] (required)\nfaces: json -- [[0, 1, 2, 3], ...]\nedges: json -- [[0, 1], ...] wire edges"),
        run: add_mesh,
    },
    OpDef {
        name: "add_sweep",
        cat: "create",
        doc: "Sweeps a profile along a path: pipes, cables, handles, rails, frames, mouldings (Blender's curve bevel). \
              Path points are relative to location.",
        params: concat!(
            add!(),
            "path: json -- [[x, y, z], ...] points the profile travels through (required, 2 or more)
            radius: num = 0.05 -- round profile radius
            segments: int = 12 -- round profile sides
            profile: json -- or a closed 2D outline [[x, y], ...] in metres (x sideways, y up from the path)
            resolution: int = 0 -- 0: straight between points (sharp corners); n: smooth curve through the points, n steps each
            closed: bool = false -- join the path's ends into a ring
            caps: bool = true -- close the ends of an open path"
        ),
        run: add_sweep,
    },
    OpDef { name: "add_empty", cat: "create", doc: "Adds an empty: a transform to parent and group objects under.", params: place!(), run: add_empty },
    OpDef {
        name: "add_armature",
        cat: "create",
        doc: "Adds an armature: a skeleton of bones that pose and bend meshes (skin), like Blender's. Bones are given in the armature's own \
              space, which is the world when it sits at the origin unrotated (the default). Each bone's Y axis runs from head to tail; \
              a child bone follows its parent. Default: one bone from the origin 1 m up.",
        params: concat!(
            place!(),
            "bones: json -- [{\"name\": \"spine\", \"head\": [0, 0, 1], \"tail\": [0, 0, 1.5]}, {\"name\": \"neck\", \"head\": [0, 0, 1.5], \"tail\": [0, 0, 1.65], \"parent\": \"spine\"}]; roll (degrees) turns a bone about its axis"
        ),
        run: add_armature,
    },
    OpDef {
        name: "add_camera",
        cat: "create",
        doc: "Adds a camera (looks down its -Z). The first camera becomes the scene camera used by look(views=[\"camera\"]).",
        params: concat!(place!(), "lens: num = 50 -- focal length in mm; the view's height spans 24 mm, so Blender reads the same lens from the GLB\nlook_at: vec3 -- point the camera at this world position"),
        run: add_camera,
    },
    OpDef {
        name: "add_light",
        cat: "create",
        doc: "Adds a light (Blender's point, sun or spot), in Blender's units. It lights render (and look with shading rendered), shadows included, and goes into glTF exports when named in export objects.",
        params: concat!(
            place!(),
            "type: enum(point|sun|spot) = point -- point shines all round; sun is parallel light from its rotation (position doesn't matter); spot is a cone
            color: color = [1, 1, 1] -- light colour
            power: num -- watts for point and spot (default 1000, as Blender), W/m² for sun (default 1; 3 to 5 is bright daylight)
            spot_size: num = 45 -- spot cone angle in degrees
            spot_blend: num = 0.15 -- softness of the spot's edge, 0..1
            look_at: vec3 -- aim the light (its -Z axis) at this world position"
        ),
        run: add_light,
    },
    OpDef {
        name: "keyframe",
        cat: "animation",
        doc: "Inserts keyframes (Blender's I) at a frame: the given values, or the pose on that frame. Keys an object's channels (relative to its parent, if it has one), \
              a bone's pose (bone=...: relative to its rest, as the pose op sets it) or a shape key's value (shape_key=..., value=...). The scene stays on its current frame.",
        params: concat!(
            obj!(),
            "frame: num -- frame to key (default: the current frame)
            bone: str -- key this bone of the armature instead of the object
            shape_key: str -- key this shape key's value instead (with value)
            value: num -- the shape key's value to key, 0..1 (default: its value on that frame)
            location: vec3 -- key this location
            rotation: vec3 -- key this rotation (Euler XYZ degrees; 0 to 360 keys a full turn)
            scale: vec3 -- key this scale
            look_at: vec3 -- key the rotation that points the object's -Z at this world position (cameras, lights)
            channels: list -- also key these channels as they stand on that frame: location, rotation, scale (with no values and no channels: all three)
            interpolation: enum(bezier|linear|constant) = bezier -- shape of the motion from this key to the next: bezier eases in and out, linear is steady, constant jumps"
        ),
        run: op_keyframe,
    },
    OpDef {
        name: "keyframe_delete",
        cat: "animation",
        doc: "Deletes keyframes of an object, a bone or a shape key: those on one frame, or all of them. It keeps the pose it has now.",
        params: concat!(
            obj!(),
            "frame: num -- the frame whose keys go (default: every key)\nchannels: list -- location, rotation, scale (default: all)\n",
            "bone: str -- a bone's keys instead of the object's\nshape_key: str -- a shape key's keys instead"
        ),
        run: op_keyframe_delete,
    },
    OpDef {
        name: "delete",
        cat: "object",
        doc: "Deletes objects (children are kept, unparented in place).",
        params: concat!(obj!(), "objects: list -- names to delete (default: the object)"),
        run: op_delete,
    },
    OpDef {
        name: "duplicate",
        cat: "object",
        doc: "Copies an object (mesh, materials, modifiers).",
        params: concat!(obj!(), "name: str -- name of the copy\noffset: vec3 = [0, 0, 0] -- move the copy by this"),
        run: op_duplicate,
    },
    OpDef {
        name: "transform",
        cat: "object",
        doc: "Sets or changes an object's location, rotation (degrees) and scale.",
        params: concat!(
            obj!(),
            "location: vec3 -- set world position\nrotation: vec3 -- set Euler XYZ degrees\nscale: vec3 -- set scale\n",
            "translate: vec3 -- move by\nrotate: vec3 -- rotate by (degrees, world axes)\nresize: vec3 -- multiply scale by\n",
            "look_at: vec3 -- point the object's -Z axis at this world position (cameras)"
        ),
        run: op_transform,
    },
    OpDef {
        name: "apply_transform",
        cat: "object",
        doc: "Bakes rotation and scale (and optionally location) into the mesh, like Ctrl+A. Do it before export and before ops whose sizes should be in metres.",
        params: concat!(obj!(), "location: bool = false\nrotation: bool = true\nscale: bool = true"),
        run: op_apply_transform,
    },
    OpDef {
        name: "set_origin",
        cat: "object",
        doc: "Moves the object's origin without moving its geometry (bottom = centre of the base, handy for props that sit on the floor).",
        params: concat!(obj!(), "to: enum(geometry|bounds_center|bottom|cursor|world|point) = geometry\npoint: vec3 -- world position for to=point"),
        run: op_set_origin,
    },
    OpDef {
        name: "set_object",
        cat: "object",
        doc: "Renames, hides/shows, regroups or parents an object.",
        params: concat!(
            obj!(),
            "name: str -- new name\nvisible: bool -- shown in look and export\ncollection: str -- group name (\"\" clears)\n",
            "parent: str -- new parent (\"\" clears)\nparent_bone: str -- follow this bone of the (armature) parent; \"\" follows the armature itself\n",
            "keep_transform: bool = true -- keep the world position when parenting"
        ),
        run: op_set_object,
    },
    OpDef {
        name: "join",
        cat: "object",
        doc: "Merges mesh objects into one (Ctrl+J). Modifiers of the merged-in objects are dropped; apply them first if needed.",
        params: "objects: list -- the objects to join (required)\ninto: str -- the object that remains (default: the first)",
        run: op_join,
    },
    OpDef {
        name: "separate",
        cat: "object",
        doc: "Splits a mesh into new objects (P).",
        params: concat!(obj!(), "mode: enum(selected|loose|material) = selected -- the selected faces, each loose part, or each material\nfaces: sel -- faces for mode=selected"),
        run: op_separate,
    },
    OpDef {
        name: "shade",
        cat: "object",
        doc: "Smooth or flat shading. auto = smooth, but edges sharper than angle stay crisp.",
        params: concat!(obj!(), "mode: enum(smooth|flat|auto) = smooth\nangle: num = 30 -- for auto, degrees\nfaces: sel = all"),
        run: op_shade,
    },
    OpDef {
        name: "set_scene",
        cat: "object",
        doc: "Scene settings: the camera look uses, the 3D cursor, the world colour, and the timeline (current frame, range, fps).",
        params: "camera: str -- camera object for look(views=[\"camera\"])\ncursor: vec3 -- 3D cursor position (pivot=cursor, set_origin to=cursor, merge at=cursor)
            world: color -- world colour: the background and soft all-round light of rendered previews (default 0.05 grey, as Blender)
            frame: num -- go to this frame: animated objects take their pose there
            frame_start: num -- first frame of the animation (default 1)
            frame_end: num -- last frame (default: the last keyframe)
            fps: num -- frames per second (default 24)",
        run: op_set_scene,
    },
    OpDef {
        name: "material",
        cat: "material",
        doc: "Creates a material or changes one (only the given values change). Colours are linear 0..1 or \"#rrggbb\".",
        params: "name: str -- (required)\nbase_color: color\nmetallic: num -- 0 dielectric, 1 metal\nroughness: num -- 0 mirror, 1 matte\nalpha: num -- 1 opaque\nemission: color -- glow colour\nemission_strength: num",
        run: op_material,
    },
    OpDef {
        name: "assign_material",
        cat: "material",
        doc: "Assigns a material to faces of an object (all faces by default), adding a slot if needed.",
        params: concat!(obj!(), "material: str -- (required)\nfaces: sel -- which faces (default: all)"),
        run: op_assign_material,
    },
    OpDef {
        name: "modifier_add",
        cat: "modifier",
        doc: "Adds a modifier to the end of an object's stack, with its parameters inline: {\"op\": \"modifier_add\", \"type\": \"array\", \"count\": 5}. ops_help(op=<type>) lists a type's parameters.",
        params: concat!(obj!(), "type: str -- modifier type (required)\nname: str -- defaults to the type\n*: json -- the type's parameters"),
        run: op_modifier_add,
    },
    OpDef {
        name: "modifier_set",
        cat: "modifier",
        doc: "Changes a modifier's parameters (inline, like modifier_add) or enables/disables it.",
        params: concat!(obj!(), "modifier: str -- the modifier's name (required)\nenabled: bool\n*: json -- parameters to change"),
        run: op_modifier_set,
    },
    OpDef { name: "modifier_remove", cat: "modifier", doc: "Removes a modifier (\"all\" clears the stack).", params: concat!(obj!(), "modifier: str -- its name (required)"), run: op_modifier_remove },
    OpDef {
        name: "modifier_apply",
        cat: "modifier",
        doc: "Bakes modifiers into the mesh: the stack from the top down to and including this one (default: all).",
        params: concat!(obj!(), "modifier: str -- name of the last modifier to apply"),
        run: op_modifier_apply,
    },
    OpDef { name: "save", cat: "file", doc: "Saves the scene as polyforge JSON.", params: "path: str -- (required)", run: op_save },
    OpDef { name: "load", cat: "file", doc: "Replaces the scene with a saved one.", params: "path: str -- (required)", run: op_load },
    OpDef { name: "new_scene", cat: "file", doc: "Clears everything (no default cube).", params: "", run: op_new_scene },
    OpDef {
        name: "import",
        cat: "file",
        doc: "Imports .glb/.gltf, .obj (+.mtl), .stl or .ply. Imported models come at arbitrary scale: read the reported world_bounding_box.",
        params: "path: str -- (required)\nname: str -- name for the imported object(s)\nlocation: vec3 = [0, 0, 0] -- move them by this",
        run: op_import,
    },
    OpDef {
        name: "scene_info",
        cat: "info",
        doc: "What's in the scene, as text (same as the scene_info tool); fields [\"health\"] checks topology before export.",
        params: crate::info::INFO_SPEC,
        run: |s, a| crate::info::scene_info(s, a.map()).map(Value::String),
    },
    OpDef {
        name: "inspect",
        cat: "info",
        doc: "Exact indices and positions of one mesh's elements, as text (same as the inspect tool).",
        params: crate::info::INSPECT_SPEC,
        run: |s, a| crate::info::inspect(s, a.map()).map(Value::String),
    },
    OpDef {
        name: "export",
        cat: "file",
        doc: "Exports visible meshes with modifiers applied. Format from the extension: .glb (engines, web), .obj, .stl (3D printing), .ply. \
              .glb also carries the animation (sampled every frame of the range) and any cameras and lights named in objects.",
        params: "path: str -- (required)\nobjects: list -- which objects (default: all visible meshes); groups stand for the meshes under them\nformat: enum(glb|obj|stl|ply) -- override the extension\nscale: num = 1 -- multiply all coordinates (1000 turns metres into the millimetres slicers expect)",
        run: op_export,
    },
    OpDef {
        name: "render",
        cat: "file",
        doc: "Writes a preview PNG, with the same options as the look tool (for pipelines without MCP); with animation, an animated PNG of the frame range that browsers play.",
        params: "path: str -- (required)
            animation: bool = false -- render every frame of the range into one animated PNG (default size 384 px)
            step: int = 1 -- with animation: render every n-th frame
            *: json -- look options: target, views, shading (default here: rendered when the scene has lights), labels, object, selection, isolate, distance, grid, bones (default false here), max_size, frames",
        run: op_render,
    },
];

#[cfg(test)]
mod tests {
    use super::*;

    fn run(s: &mut Scene, op: Value) -> Value {
        run_op(s, &op).unwrap_or_else(|e| panic!("{op} failed: {e}"))
    }

    #[test]
    fn boolean_modifier_cuts_and_follows_renames() {
        let mut s = Scene::default();
        run(&mut s, json!({"op": "add_cube", "name": "Block", "size": 1}));
        run(&mut s, json!({"op": "add_cylinder", "name": "Hole", "radius": 0.25, "depth": 2}));
        let r = run(&mut s, json!({"op": "modifier_add", "object": "Block", "type": "boolean", "with": "Hole"}));
        assert_eq!(r["hidden_cutter"], "Hole");
        let v = s.evaluated(0).unwrap().signed_volume();
        assert!(v < 1.0 - 0.15 && v > 0.5, "cube minus a 0.25 m radius hole: {v}");
        run(&mut s, json!({"op": "set_object", "object": "Hole", "name": "Drill"}));
        assert_eq!(s.objects[0].modifiers[0].params["with"], "Drill");
        assert!(s.evaluated(0).is_ok());
    }

    #[test]
    fn every_spec_parses_and_documents() {
        for d in ops() {
            for p in parse_spec(d.params) {
                assert!(!p.name.is_empty(), "{}", d.name);
                if p.ty.starts_with("enum(") {
                    assert!(p.default.is_none_or(|v| p.ty.contains(v)), "{}.{} default {:?} not in {}", d.name, p.name, p.default, p.ty);
                }
            }
            assert!(CATEGORIES.iter().any(|(c, _)| *c == d.cat), "{} has unknown category {}", d.name, d.cat);
        }
        let names: std::collections::BTreeSet<_> = ops().iter().map(|d| d.name).collect();
        assert_eq!(names.len(), ops().len(), "op names are unique");
    }

    #[test]
    fn objects_materials_and_parenting() {
        let mut s = Scene::default();
        run(&mut s, json!({"op": "add_cube", "name": "Box", "dimensions": [2, 1, 0.5], "location": [0, 0, 0.25]}));
        run(&mut s, json!({"op": "material", "name": "Red", "base_color": "#ff0000"}));
        run(&mut s, json!({"op": "assign_material", "material": "Red"}));
        assert_eq!(s.objects[0].materials, ["Red"]);
        run(&mut s, json!({"op": "add_cube", "name": "Dice"}));
        run(&mut s, json!({"op": "assign_material", "material": "Red", "faces": {"normal": [0, 0, 1]}}));
        assert_eq!(s.objects[1].materials, ["Material", "Red"], "the other faces keep a default slot");
        assert_eq!(s.objects[1].mesh().unwrap().faces.iter().filter(|f| f.mat == 1).count(), 1);
        run(&mut s, json!({"op": "delete", "objects": ["Dice"]}));
        run(&mut s, json!({"op": "add_empty", "name": "Group", "location": [5, 0, 0]}));
        run(&mut s, json!({"op": "set_object", "object": "Box", "parent": "Group"}));
        let w = s.world_matrix(0).transform_point3(V3::ZERO);
        assert!((w - V3::new(0.0, 0.0, 0.25)).length() < 1e-9, "parenting keeps the world position: {w}");
        run(&mut s, json!({"op": "set_object", "object": "Box", "name": "Crate"}));
        assert_eq!(s.objects[0].parent.as_deref(), Some("Group"));
        // location stays world-space under a parent, for add and transform alike
        run(&mut s, json!({"op": "add_cube", "name": "Kid", "parent": "Group", "location": [1, 0, 0]}));
        let at = |s: &Scene| s.world_matrix(s.objects.len() - 1).transform_point3(V3::ZERO);
        assert!((at(&s) - V3::X).length() < 1e-9, "{}", at(&s));
        let out = run(&mut s, json!({"op": "transform", "location": [2, 0, 1]}));
        assert!((at(&s) - V3::new(2.0, 0.0, 1.0)).length() < 1e-9, "{}", at(&s));
        assert_eq!(out["location"], json!([2.0, 0.0, 1.0]));
        let err = run_op(&mut s, &json!({"op": "add_cube", "sise": 2})).unwrap_err();
        assert!(err.contains("did you mean 'size'"), "{err}");
    }

    #[test]
    fn keyframes_pose_objects_and_children() {
        let mut s = Scene::default();
        run(&mut s, json!({"op": "add_empty", "name": "Arm", "location": [0, 0, 1]}));
        run(&mut s, json!({"op": "add_cube", "name": "Hand", "size": 0.2, "location": [1, 0, 1], "parent": "Arm"}));
        run(&mut s, json!({"op": "keyframe", "object": "Arm", "frame": 1, "rotation": [0, 0, 0], "interpolation": "linear"}));
        let r = run(&mut s, json!({"op": "keyframe", "object": "Arm", "frame": 25, "rotation": [0, 0, 90]}));
        assert_eq!((r["keys"]["rotation"].as_u64(), r["range"][1].as_f64()), (Some(2), Some(25.0)));
        assert_eq!(s.objects[0].rotation, V3::ZERO, "keying frame 25 leaves the scene on frame 1");
        run(&mut s, json!({"op": "set_scene", "frame": 13}));
        assert!((s.objects[0].rotation.z - 45.0).abs() < 1e-9, "linear: halfway at frame 13");
        run(&mut s, json!({"op": "set_scene", "frame": 25}));
        let hand = s.world_matrix(1).transform_point3(V3::ZERO);
        assert!((hand - V3::new(0.0, 1.0, 1.0)).length() < 1e-9, "the child swings with its parent: {hand}");
        assert!((s.world_matrix_at(1, 25.0).transform_point3(V3::ZERO) - hand).length() < 1e-12);
        let t = run(&mut s, json!({"op": "transform", "object": "Arm", "rotate": [0, 0, 10]}));
        assert!(t["note"].as_str().unwrap().starts_with("rotation has keyframes"), "{t}");
        // a keyed mesh refuses to bake the transform its keys drive
        run(&mut s, json!({"op": "keyframe", "object": "Hand", "frame": 1, "scale": [1, 1, 1]}));
        let e = run_op(&mut s, &json!({"op": "apply_transform", "object": "Hand"})).unwrap_err();
        assert!(e.contains("scale keyframes"), "{e}");
        // an animated copy follows the same motion, shifted
        run(&mut s, json!({"op": "keyframe", "object": "Hand", "frame": 1, "location": [1, 0, 0]}));
        run(&mut s, json!({"op": "duplicate", "object": "Hand", "name": "Hand2", "offset": [0, 0, 2]}));
        run(&mut s, json!({"op": "set_scene", "frame": 1}));
        assert_eq!(s.objects[2].location, V3::new(1.0, 0.0, 2.0));
        let d = run(&mut s, json!({"op": "keyframe_delete", "object": "Arm", "frame": 25}));
        assert_eq!(d["keys_left"], 1);
        let e = run_op(&mut s, &json!({"op": "keyframe_delete", "object": "Arm", "frame": 7})).unwrap_err();
        assert!(e.contains("frames [1.0]"), "{e}");
        // cameras key the rotation that looks at a point, unwound to the nearest turn
        run(&mut s, json!({"op": "add_camera", "name": "Cam", "location": [0.1, 5, 1], "look_at": [0, 0, 1]}));
        let k = run(&mut s, json!({"op": "keyframe", "frame": 1, "look_at": [0, 0, 1]}));
        assert!((k["keyed"]["rotation"][2].as_f64().unwrap() - 178.8542).abs() < 1e-3, "{k}");
        // just past due south the matrix says -178.85°; the key continues from 178.85° instead
        let k = run(&mut s, json!({"op": "keyframe", "frame": 25, "location": [-0.1, 5, 1], "look_at": [0, 0, 1]}));
        let z = k["keyed"]["rotation"][2].as_f64().unwrap();
        assert!((z - 181.1458).abs() < 1e-3, "a small step on, not a turn back round: {z}");
    }

    #[test]
    fn edits_around_keyframes_keep_the_motion() {
        let mut s = Scene::default();
        run(&mut s, json!({"op": "add_empty", "name": "Rig"}));
        run(&mut s, json!({"op": "keyframe", "frame": 1, "location": [0, 0, 0], "interpolation": "linear"}));
        run(&mut s, json!({"op": "keyframe", "frame": 25, "location": [10, 0, 0]}));
        run(&mut s, json!({"op": "add_camera", "name": "Cam", "location": [0, -5, 0], "parent": "Rig"}));
        // keying frame 25 aims from where the rig has carried the camera by then
        let k = run(&mut s, json!({"op": "keyframe", "frame": 25, "look_at": [10, 0, 0]}));
        let r: Vec<f64> = k["keyed"]["rotation"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
        assert!((V3::from_slice(&r) - V3::new(90.0, 0.0, 0.0)).length() < 1e-9, "{k}");
        assert_eq!(s.objects[0].location, V3::ZERO, "the rig is back on frame 1");
        let e = run_op(&mut s, &json!({"op": "keyframe", "rotation": [0, 0, 0], "look_at": [0, 0, 0]})).unwrap_err();
        assert!(e.contains("not both"), "{e}");
        let e = run_op(&mut s, &json!({"op": "keyframe", "frame": 25, "location": [1, 2, 3], "look_at": [11, 2, 3]})).unwrap_err();
        assert!(e.contains("own position"), "{e}");
        assert_eq!((s.objects[0].location, s.objects[1].location), (V3::ZERO, V3::new(0.0, -5.0, 0.0)), "a failed key changes nothing");
        // values and channels add up
        let k = run(&mut s, json!({"op": "keyframe", "frame": 5, "location": [0, -5, 0], "channels": ["scale"]}));
        assert_eq!(k["keyed"].as_object().unwrap().len(), 2, "{k}");
        // a keyed object can't keep its place under a new parent, but can take the new one's space
        run(&mut s, json!({"op": "add_empty", "name": "Other", "location": [0, 0, 3]}));
        let e = run_op(&mut s, &json!({"op": "set_object", "object": "Cam", "parent": "Other"})).unwrap_err();
        assert!(e.contains("keep_transform: false"), "{e}");
        run(&mut s, json!({"op": "set_object", "object": "Cam", "parent": "Other", "keep_transform": false}));
        // clearing keys that aren't there is fine; deleting a missing frame says what exists
        run(&mut s, json!({"op": "keyframe_delete", "object": "Other"}));
        assert!(run_op(&mut s, &json!({"op": "keyframe_delete", "object": "Other", "frame": 3})).is_err());
        // moving a parent's origin leaves its children where they were, on every frame
        run(&mut s, json!({"op": "add_cube", "name": "Base", "size": 2}));
        run(&mut s, json!({"op": "add_cube", "name": "Kid", "size": 0.5, "location": [3, 0, 0], "parent": "Base"}));
        run(&mut s, json!({"op": "keyframe", "frame": 1, "location": [3, 0, 0]}));
        run(&mut s, json!({"op": "keyframe", "frame": 10, "location": [3, 0, 2]}));
        let kid = s.index("Kid").unwrap();
        let path = |s: &Scene| [1.0, 5.0, 10.0].map(|f| s.world_matrix_at(kid, f).transform_point3(V3::ZERO));
        let before = path(&s);
        run(&mut s, json!({"op": "set_origin", "object": "Base", "to": "point", "point": [1, 0, 0]}));
        assert_eq!(s.objects[s.index("Base").unwrap()].location, V3::new(1.0, 0.0, 0.0));
        assert!(before.iter().zip(path(&s)).all(|(a, b)| (*a - b).length() < 1e-9), "{before:?} vs {:?}", path(&s));
        let e = run_op(&mut s, &json!({"op": "apply_transform", "object": "Base"})).unwrap_err();
        assert!(e.contains("'Kid' has keyframes"), "{e}");
    }

    #[test]
    fn animated_glb_and_previews() {
        let mut s = Scene::default();
        run(&mut s, json!({"op": "add_cube", "name": "Box"}));
        run(&mut s, json!({"op": "add_light", "type": "spot", "location": [0, -4, 4], "look_at": [0, 0, 0]}));
        run(&mut s, json!({"op": "keyframe", "object": "Box", "frame": 1, "location": [0, 0, 0]}));
        run(&mut s, json!({"op": "keyframe", "object": "Box", "frame": 12, "location": [0, 0, 3]}));
        let dir = std::env::temp_dir().join(format!("polyforge-anim-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = |n: &str| dir.join(n).to_string_lossy().into_owned();
        let out = run(&mut s, json!({"op": "export", "path": p("a.glb"), "objects": ["Box", "Spot"]}));
        assert_eq!(out["animation"]["moving"], json!(["Box"]));
        assert_eq!(out["cameras_and_lights"], json!(["Spot"]));
        let bytes = std::fs::read(p("a.glb")).unwrap();
        let text = String::from_utf8_lossy(&bytes);
        assert!(text.contains("\"animations\"") && text.contains("KHR_lights_punctual"), "animation and light in the file");
        let obj = run(&mut s, json!({"op": "export", "path": p("a.obj")}));
        assert!(obj["animation"].as_str().unwrap().contains("frame 1 was exported"), "{obj}");
        let (png, caption) = crate::look::look(&s, json!({"frames": [1, 6, 12], "max_size": 256}).as_object().unwrap()).unwrap();
        assert!(png.starts_with(b"\x89PNG") && caption.contains("3 frames (1, 6, 12)"), "{caption}");
        assert!(crate::look::look(&s, json!({"frames": [1], "views": ["front", "top"]}).as_object().unwrap()).is_err());
        let r = run(&mut s, json!({"op": "render", "path": p("a.png"), "animation": true, "step": 3, "max_size": 128}));
        assert!(r["info"].as_str().unwrap().contains("4 frames (1 to 10, every 3)"), "{r}");
        let apng = std::fs::read(p("a.png")).unwrap();
        assert!(apng.windows(4).any(|w| w == b"acTL"), "an animated PNG");
        let lit = |s: &Scene| crate::look::look(s, json!({"shading": "rendered", "frames": [1, 12], "max_size": 128}).as_object().unwrap()).unwrap().1;
        assert!(!lit(&s).contains("No visible lights"), "the spot lights it");
        let mut dark = Scene::default();
        run(&mut dark, json!({"op": "add_cube"}));
        assert!(lit(&dark).contains("No visible lights"));
        assert_eq!(run(&mut dark, json!({"op": "set_scene", "world": [0.2, 0.3, 0.4]}))["world"], json!([0.2, 0.3, 0.4]));
        assert_eq!(dark.world, Some([0.2, 0.3, 0.4]));
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn rigs_shape_keys_and_their_glb() {
        let mut s = Scene::default();
        let bones = json!([{"name": "low", "head": [0, 0, 0], "tail": [0, 0, 1]}, {"name": "up", "head": [0, 0, 1], "tail": [0, 0, 2], "parent": "low"}]);
        run(&mut s, json!({"op": "add_armature", "name": "Rig", "bones": bones}));
        run(&mut s, json!({"op": "add_cube", "name": "Body", "dimensions": [0.4, 0.4, 2], "location": [0, 0, 1]}));
        run(&mut s, json!({"op": "subdivide", "cuts": 3}));
        let out = run(&mut s, json!({"op": "skin", "armature": "Rig", "weights": "rigid"}));
        assert!(out["verts_per_bone"].as_object().unwrap().values().all(|n| n.as_u64() > Some(0)), "{out}");
        let body = s.index("Body").unwrap();
        assert_eq!((s.objects[body].modifiers[0].kind.as_str(), s.objects[body].parent.as_deref()), ("armature", Some("Rig")));
        run(&mut s, json!({"op": "keyframe", "object": "Rig", "bone": "up", "frame": 1, "rotation": [0, 0, 0]}));
        run(&mut s, json!({"op": "keyframe", "object": "Rig", "bone": "up", "frame": 10, "rotation": [90, 0, 0]}));
        let top = |at: f64| {
            let m = s.evaluated_with(body, &crate::scene::Eval { at: Some(at), ..Default::default() }).unwrap();
            m.verts.iter().map(|p| p.z).fold(f64::MIN, f64::max)
        };
        // object space, origin at the middle: the top at z 1 folds down to the bend's height
        assert!(top(1.0) > 0.99 && top(10.0) < 0.5, "the upper bone bends the top over: {} {}", top(1.0), top(10.0));
        let k = run(&mut s, json!({"op": "shape_key", "object": "Body", "name": "Bulge", "ops": [{"op": "move", "verts": {"where": "z > 1.9"}, "by": [0.5, 0, 0]}]}));
        assert!(k["moved_verts"].as_u64() > Some(0), "{k}");
        let before = serde_json::to_string(&s).unwrap();
        let e = run_op(&mut s, &json!({"op": "subdivide", "object": "Body", "cuts": 1})).unwrap_err();
        assert!(e.contains("shape keys"), "{e}");
        assert_eq!(serde_json::to_string(&s).unwrap(), before, "a refused op changes nothing");
        run(&mut s, json!({"op": "keyframe", "object": "Body", "shape_key": "Bulge", "frame": 1, "value": 0}));
        run(&mut s, json!({"op": "keyframe", "object": "Body", "shape_key": "Bulge", "frame": 10, "value": 1}));
        let path = std::env::temp_dir().join(format!("polyforge-rig-{}.glb", std::process::id())).to_string_lossy().into_owned();
        let out = run(&mut s, json!({"op": "export", "path": path}));
        assert_eq!((&out["skinned"], &out["shape_keys"], &out["bones"]), (&json!(["Body"]), &json!(["Body"]), &json!(2)), "{out}");
        assert_eq!(out["animation"]["moving"], json!(["Rig", "Body"]));
        let bytes = std::fs::read(&path).unwrap();
        std::fs::remove_file(&path).ok();
        let len = u32::from_le_bytes(bytes[12..16].try_into().unwrap()) as usize;
        let j: Value = serde_json::from_slice(&bytes[20..20 + len]).unwrap();
        assert_eq!((j["skins"][0]["joints"].as_array().map(Vec::len), &j["meshes"][0]["extras"]["targetNames"]), (Some(2), &json!(["Bulge"])));
        let paths: Vec<&str> = j["animations"][0]["channels"].as_array().unwrap().iter().filter_map(|c| c["target"]["path"].as_str()).collect();
        assert!(paths.contains(&"weights") && paths.contains(&"rotation"), "{paths:?}");
        run(&mut s, json!({"op": "add_cube", "name": "Hat", "size": 0.2, "location": [0, 0, 2.2], "parent": "Rig", "parent_bone": "up"}));
        let hat = s.index("Hat").unwrap();
        let w = s.world_matrix(hat);
        run(&mut s, json!({"op": "edit_bones", "object": "Rig", "delete": ["up"]}));
        assert!(s.objects[hat].parent_bone.is_none() && s.world_matrix(hat).abs_diff_eq(w, 1e-9), "re-hung on the armature in place");
    }

    #[test]
    fn rig_edge_cases() {
        let mut s = Scene::default();
        let bones = json!([{"name": "arm.L", "head": [0, 0, 1], "tail": [1, 0, 1]}, {"name": "arm.R", "head": [0, 0, 1], "tail": [-1, 0, 1]}]);
        run(&mut s, json!({"op": "add_armature", "name": "Rig", "bones": bones}));
        run(&mut s, json!({"op": "add_cube", "name": "Body", "dimensions": [1, 0.3, 0.3], "location": [0.5, 0, 1]}));
        run(&mut s, json!({"op": "subdivide", "cuts": 3}));
        run(&mut s, json!({"op": "set_origin", "to": "cursor"}));
        run(&mut s, json!({"op": "modifier_add", "type": "mirror"}));
        // the armature goes after the mirror, so the mirrored half follows its own bone
        let out = run(&mut s, json!({"op": "skin", "armature": "Rig"}));
        assert!(out["verts_per_bone"].as_object().unwrap().values().all(|n| n.as_u64() > Some(0)), "{out}");
        run(&mut s, json!({"op": "modifier_add", "type": "subdivision"}));
        let body = s.index("Body").unwrap();
        let kinds: Vec<&str> = s.objects[body].modifiers.iter().map(|m| m.kind.as_str()).collect();
        assert_eq!(kinds, ["mirror", "subdivision", "armature"]);
        // a bone scaled to zero can't take a child, and nothing turns NaN
        run(&mut s, json!({"op": "pose", "object": "Rig", "bone": "arm.L", "scale": [0, 0, 0]}));
        let e = run_op(&mut s, &json!({"op": "add_cube", "name": "Pop", "parent": "Rig", "parent_bone": "arm.L"})).unwrap_err();
        assert!(e.contains("scaled to zero"), "{e}");
        let e = run_op(&mut s, &json!({"op": "shape_key", "object": "Body", "name": "k", "value": 2})).unwrap_err();
        assert!(e.contains("from 0 to 1"), "{e}");
        // deleting the armature drops its modifier instead of breaking the mesh
        let out = run(&mut s, json!({"op": "delete", "object": "Rig"}));
        assert_eq!(out["modifiers_removed"], json!(["Body: Armature"]));
        assert!(s.evaluated(body).is_ok());
    }

    #[test]
    fn set_origin_bottom_keeps_geometry_in_place() {
        let mut s = Scene::default();
        run(&mut s, json!({"op": "add_cube", "location": [1, 2, 3]}));
        let before = world_bbox(&s, 0).unwrap();
        let r = run(&mut s, json!({"op": "set_origin", "to": "bottom"}));
        assert_eq!(r["location"], json!([1.0, 2.0, 2.0]));
        let after = world_bbox(&s, 0).unwrap();
        assert!((before.0 - after.0).length() < 1e-9 && (before.1 - after.1).length() < 1e-9);
    }

    #[test]
    fn apply_transform_bakes_scale_and_rotation() {
        let mut s = Scene::default();
        run(&mut s, json!({"op": "add_cube", "scale": [2, 1, 1], "rotation": [0, 0, 90]}));
        let before = world_bbox(&s, 0).unwrap();
        run(&mut s, json!({"op": "apply_transform"}));
        assert_eq!(s.objects[0].scale, V3::ONE);
        assert_eq!(s.objects[0].rotation, V3::ZERO);
        let after = world_bbox(&s, 0).unwrap();
        assert!((before.0 - after.0).length() < 1e-9 && (before.1 - after.1).length() < 1e-9, "{before:?} vs {after:?}");
    }
}
