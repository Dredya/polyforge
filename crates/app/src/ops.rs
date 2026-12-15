//! The op registry: every modeling operation an agent can run, with its parameter spec.
//! `run` (MCP) and `polyforge run` (CLI) both execute lists of `{"op": name, ...params}`.

use std::panic::{AssertUnwindSafe, catch_unwind};

use polyforge_mesh::{M3, M4, Material, Mesh, Sel, V2, V3, ek, prim};
use polyforge_shape as shape;
use serde_json::{Map, Value, json};

use crate::args::{Args, Res, parse_spec, round, vec3_json};
use crate::edit_ops;
use crate::scene::{Data, Modifier, Object, Scene};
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
        parent: str -- parent object (location, rotation and scale stay world values)\n"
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
    ("file", "save, load, import, export, render to file"),
    ("info", "the scene_info and inspect tools as ops, to check a pipeline file before export"),
];

pub fn ops() -> Vec<&'static OpDef> {
    OBJECT_OPS.iter().chain(edit_ops::EDIT_OPS).collect()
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
        Err(format!("{name} hit an internal error ({msg}); please report it. The scene may be partly changed: undo restores it"))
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
    let Data::Mesh(m) = &mut s.objects[i].data else { return Err(format!("'{name}' is not a mesh")) };
    let backup = m.clone();
    // Edits build faces without UVs; borrowing them from neighbours keeps the map exportable.
    let out = catch_unwind(AssertUnwindSafe(|| f(m).inspect(|_| _ = m.fill_missing_uvs()))).unwrap_or_else(|p| {
        let msg = p.downcast_ref::<String>().cloned().or_else(|| p.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default();
        Err(format!("internal error ({msg}); nothing changed, please report it"))
    });
    let out = out.and_then(|sel| m.validate().map(|_| sel).map_err(|e| format!("internal error: the result was invalid ({e}); nothing changed, please report it")));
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
        Some(p) => Some(s.objects[s.find(Some(&p))?].name.clone()),
        None => None,
    };
    if let Some(m) = o.mesh() {
        o.sel = Sel::all(m);
    }
    let i = s.add(o);
    if let Some(p) = parent {
        let world = s.objects[i].local_matrix();
        s.objects[i].parent = Some(p);
        set_world(s, i, &world);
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
    Ok(json!({ "object": out["object"], "location": vec3_json(s.objects[i].location), "rotation": vec3_json(s.objects[i].rotation), "scene_camera": s.camera }))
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
    set_world(s, i, &world);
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

fn set_world(s: &mut Scene, i: usize, world: &M4) {
    let parent = s.objects[i].parent.clone().and_then(|p| s.index(&p)).map(|p| s.world_matrix(p)).unwrap_or(M4::IDENTITY);
    s.objects[i].set_matrix(&(parent.inverse() * *world));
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
    for n in &names {
        for c in s.children(n) {
            let w = s.world_matrix(c);
            s.objects[c].parent = None;
            s.objects[c].set_matrix(&w);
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
    Ok(json!({ "deleted": names, "objects_left": s.objects.len() }))
}

fn op_duplicate(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let mut o = s.objects[i].clone();
    o.name = a.opt_str("name")?.unwrap_or_else(|| o.name.clone());
    o.location += a.vec3("offset")?;
    let j = s.add(o);
    Ok(json!({ "object": s.objects[j].name, "location": vec3_json(s.objects[j].location) }))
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
        set_world(s, i, &w);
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
    Ok(v)
}

fn op_apply_transform(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    mesh_of(s, i)?;
    let (loc, rot, scl) = (a.bool("location")?, a.bool("rotation")?, a.bool("scale")?);
    let kids: Vec<(usize, M4)> = s.children(&s.objects[i].name).into_iter().map(|c| (c, s.world_matrix(c))).collect();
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
    if let Data::Mesh(m) = &mut o.data {
        m.transform(&(keep.inverse() * local));
    }
    for (c, w) in kids {
        set_world(s, c, &w);
    }
    let o = &s.objects[i];
    Ok(json!({ "object": o.name, "location": vec3_json(o.location), "rotation": vec3_json(o.rotation), "scale": vec3_json(o.scale) }))
}

fn op_set_origin(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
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
    let new_world = w * M4::from_translation(d_local);
    set_world(s, i, &new_world);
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
            if md.params.get("with").and_then(Value::as_str) == Some(&old) {
                md.params.insert("with".into(), json!(new));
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
    if let Some(n) = a.opt_str("name")? {
        rename(s, i, &n)?;
    }
    if a.has("visible") {
        s.objects[i].visible = a.bool("visible")?;
    }
    if let Some(c) = a.opt_str("collection")? {
        s.objects[i].collection = (!c.is_empty()).then_some(c);
    }
    if let Some(p) = a.opt_str("parent")? {
        let keep = a.bool("keep_transform")?;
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
            s.objects[i].parent = Some(s.objects[pi].name.clone());
        }
        if keep {
            set_world(s, i, &w);
        }
    }
    let o = &s.objects[i];
    s.active = Some(o.name.clone());
    Ok(json!({ "object": o.name, "visible": o.visible, "parent": o.parent, "collection": o.collection, "location": vec3_json(world_trs(s, i)[0]) }))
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
    let mut joined = vec![];
    for n in names.iter().filter(|n| **n != into) {
        let j = s.find(Some(n))?;
        let mut m = mesh_of(s, j)?.clone();
        m.transform(&(tw_inv * s.world_matrix(j)));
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
    let t = s.find(Some(&into))?;
    let m = mesh_of(s, t)?;
    s.objects[t].sel = Sel::all(m);
    s.active = Some(into);
    let mut v = mesh_summary(s, t);
    v["joined"] = json!(joined);
    Ok(v)
}

fn op_separate(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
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
    Ok(json!({ "camera": s.camera, "cursor": vec3_json(s.cursor) }))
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
    s.objects[i].modifiers.push(Modifier { name: name.clone(), kind, params, enabled: true });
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
            s.objects[i].modifiers.pop();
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
    let names = match a.value("objects") {
        Some(_) => a.names("objects")?,
        None => s.objects.iter().filter(|o| o.visible && o.mesh().is_some()).map(|o| o.name.clone()).collect(),
    };
    let unit = a.f64("scale")?;
    if unit <= 0.0 {
        return Err("export: scale must be greater than 0".into());
    }
    // A named empty (a group) stands for the visible meshes under it.
    let mut picked: Vec<usize> = vec![];
    let mut stack: Vec<usize> = names.iter().rev().map(|n| s.find(Some(n))).collect::<Res<_>>()?;
    while let Some(i) = stack.pop() {
        if s.objects[i].mesh().is_some() {
            if !picked.contains(&i) {
                picked.push(i);
            }
        } else {
            stack.extend(s.children(&s.objects[i].name).into_iter().filter(|&c| s.objects[c].visible).rev());
        }
    }
    let names: Vec<String> = picked.iter().map(|&i| s.objects[i].name.clone()).collect();
    let mut doc = polyforge_io::Doc { objects: vec![], materials: s.materials.clone() };
    for (&i, n) in picked.iter().zip(&names) {
        let mesh = s.evaluated(i)?;
        let materials = s.objects[i].materials.iter().filter_map(|m| s.material_index(m)).collect();
        let matrix = M4::from_scale(V3::splat(unit)) * s.world_matrix(i);
        doc.objects.push(polyforge_io::Object { name: n.clone(), mesh, matrix, materials });
    }
    if doc.objects.is_empty() {
        return Err("nothing to export: no visible mesh objects (pass objects: [names])".into());
    }
    let fmt = match a.opt_str("format")? {
        Some(f) => f.to_lowercase(),
        None => ext(&path),
    };
    let write = |p: &str, bytes: &[u8]| std::fs::write(p, bytes).map_err(|e| format!("can't write {p}: {e}"));
    match fmt.as_str() {
        "glb" | "gltf" => write(&path, &polyforge_io::write_glb(&doc))?,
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
    let tris: usize = doc.objects.iter().map(|o| o.mesh.stats().triangles).sum();
    Ok(json!({ "exported": path, "format": fmt, "objects": names, "triangles": tris }))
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
    let (png, caption) = crate::look::look(s, a.raw())?;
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
        name: "add_camera",
        cat: "create",
        doc: "Adds a camera (looks down its -Z). The first camera becomes the scene camera used by look(views=[\"camera\"]).",
        params: concat!(place!(), "lens: num = 50 -- focal length in mm (36 mm sensor)\nlook_at: vec3 -- point the camera at this world position"),
        run: add_camera,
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
            "parent: str -- new parent (\"\" clears)\nkeep_transform: bool = true -- keep the world position when parenting"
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
        doc: "Scene settings: the camera look uses, and the 3D cursor.",
        params: "camera: str -- camera object for look(views=[\"camera\"])\ncursor: vec3 -- 3D cursor position (pivot=cursor, set_origin to=cursor, merge at=cursor)",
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
        doc: "Exports visible meshes with modifiers applied. Format from the extension: .glb (engines, web), .obj, .stl (3D printing), .ply.",
        params: "path: str -- (required)\nobjects: list -- which objects (default: all visible meshes)\nformat: enum(glb|obj|stl|ply) -- override the extension\nscale: num = 1 -- multiply all coordinates (1000 turns metres into the millimetres slicers expect)",
        run: op_export,
    },
    OpDef {
        name: "render",
        cat: "file",
        doc: "Writes a preview PNG, with the same options as the look tool (for pipelines without MCP).",
        params: "path: str -- (required)\n*: json -- look options: target, views, shading, labels, object, selection, isolate, distance, grid, max_size",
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
