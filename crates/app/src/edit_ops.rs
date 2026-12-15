//! Edit-mode ops: selection, component transforms and mesh modeling tools. Each works on the
//! object's current edit selection unless a verts/edges/faces selector is passed, and leaves
//! its result selected for the next op (as Blender does).

use std::collections::BTreeSet;

use polyforge_edit::{self as edit, Offset};
use polyforge_mesh::{Mesh, Sel, V3, ek, topo as mtopo};
use polyforge_shape as shape;
use polyforge_topo as topo;
use serde_json::{Value, json};

use crate::args::{Args, Res, to_vec3};
use crate::ops::{OpDef, mesh_of, mesh_summary, mutate, sel_param, target, to_local_dir, to_local_normal, to_local_point};
use crate::scene::Scene;
use crate::selector::{Want, median};

macro_rules! obj {
    () => {
        "object: str -- object to edit (default: the active object)\n"
    };
}
macro_rules! sel3 {
    () => {
        "faces: sel -- faces to work on (default: the current selection)
        edges: sel -- or edges
        verts: sel -- or vertices\n"
    };
}
macro_rules! prop {
    () => {
        "proportional: num = 0 -- proportional editing (O): unselected vertices within this many metres of the selection follow, fading smoothly\n"
    };
}
macro_rules! pivot {
    () => {
        "pivot: json = \"median\" -- median, bounds, cursor, origin, individual (each connected face group about its own centre), or a world point [x, y, z]\n"
    };
}

fn part(s: &Sel, k: Want) -> bool {
    match k {
        Want::Verts => !s.verts.is_empty(),
        Want::Edges => !s.edges.is_empty(),
        Want::Faces => !s.faces.is_empty(),
    }
}

/// The elements an op works on: the first of `kinds` passed as a parameter, otherwise the
/// first kind present in the current selection.
fn pick(s: &Scene, i: usize, a: &Args, kinds: &[Want], op: &str) -> Res<(Want, Sel)> {
    for &k in kinds {
        if a.has(k.name()) {
            let sel = sel_param(s, i, a, k.name(), k)?;
            if !part(&sel, k) {
                return Err(format!("{op}: the {} selector matched nothing", k.name()));
            }
            return Ok((k, sel));
        }
    }
    let cur = s.objects[i].sel.clamp(mesh_of(s, i)?);
    for &k in kinds {
        if part(&cur, k) {
            return Ok((k, cur));
        }
    }
    let names: Vec<&str> = kinds.iter().map(|k| k.name()).collect();
    Err(format!("{op}: nothing selected on '{}'. Pass {} (e.g. {}: \"all\" or {{\"normal\": [0, 0, 1]}}), or run select first", s.objects[i].name, names.join(" or "), names[0]))
}

/// Selector parameter that must match something.
fn need(s: &Scene, i: usize, a: &Args, key: &str, want: Want, op: &str) -> Res<Sel> {
    let sel = sel_param(s, i, a, key, want)?;
    if !part(&sel, want) {
        return Err(format!("{op}: no {} to work on; pass {key} (e.g. \"all\") or select some first", want.name()));
    }
    Ok(sel)
}

fn listing(sel: &Sel) -> Value {
    let short = |n: usize| n <= 24;
    let mut v = json!({});
    if short(sel.faces.len()) && !sel.faces.is_empty() {
        v["face_ids"] = json!(sel.faces);
    }
    if short(sel.edges.len()) && !sel.edges.is_empty() {
        v["edge_ids"] = json!(sel.edges);
    }
    if short(sel.verts.len()) && !sel.verts.is_empty() {
        v["vert_ids"] = json!(sel.verts);
    }
    v
}

// ---------- select ----------

fn op_select(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let given: Vec<Want> = [Want::Faces, Want::Edges, Want::Verts].into_iter().filter(|k| a.has(k.name())).collect();
    let k = match given[..] {
        [k] => k,
        [] => return Err("select: pass one of faces, edges or verts (e.g. faces: \"all\")".into()),
        _ => return Err("select: pass only one of faces, edges or verts".into()),
    };
    let new = sel_param(s, i, a, k.name(), k)?;
    let m = mesh_of(s, i)?;
    let cur = s.objects[i].sel.clamp(m);
    let mode = a.choice("mode")?;
    let combine = |a: &[usize], b: &[usize]| -> Vec<usize> {
        let (sa, sb): (BTreeSet<usize>, BTreeSet<usize>) = (a.iter().copied().collect(), b.iter().copied().collect());
        match mode.as_str() {
            "add" => sa.union(&sb).copied().collect(),
            "remove" => sa.difference(&sb).copied().collect(),
            "intersect" => sa.intersection(&sb).copied().collect(),
            _ => sb.into_iter().collect(),
        }
    };
    let sel = match k {
        Want::Faces => Sel::from_faces(m, combine(&cur.faces, &new.faces)),
        Want::Verts => Sel::from_verts(m, combine(&cur.verts, &new.verts)),
        Want::Edges => {
            let all = m.edge_list();
            let idx = |es: &[polyforge_mesh::Edge]| -> Vec<usize> { es.iter().filter_map(|e| all.binary_search(e).ok()).collect() };
            Sel::from_edges(m, combine(&idx(&cur.edges), &idx(&new.edges)).into_iter().map(|e| all[e]))
        }
    };
    let extra = listing(&sel);
    s.objects[i].sel = sel;
    s.active = Some(s.objects[i].name.clone());
    let mut v = mesh_summary(s, i);
    if let (Some(o), Some(e)) = (v.as_object_mut(), extra.as_object()) {
        o.extend(e.clone());
    }
    Ok(v)
}

// ---------- transform ----------

/// World-space pivot for each selected vertex.
fn pivots(s: &Scene, i: usize, a: &Args, sel: &Sel) -> Res<Vec<V3>> {
    let m = mesh_of(s, i)?;
    let w = s.world_matrix(i);
    let one = |p: V3| Ok(vec![p; sel.verts.len()]);
    let pv = a.value("pivot").unwrap_or(json!("median"));
    if let Some(p) = to_vec3(&pv) {
        return one(p);
    }
    match pv.as_str().unwrap_or("") {
        "median" => one(median(m, &w, &sel.verts)),
        "bounds" => {
            let pts: Vec<V3> = sel.verts.iter().map(|&v| w.transform_point3(m.verts[v])).collect();
            let lo = pts.iter().copied().reduce(V3::min).unwrap_or_default();
            let hi = pts.iter().copied().reduce(V3::max).unwrap_or_default();
            one((lo + hi) / 2.0)
        }
        "cursor" => one(s.cursor),
        "origin" => one(w.transform_point3(V3::ZERO)),
        "individual" => {
            // Group selected faces into connected regions (sharing a vertex); each pivots on its centre.
            let mut group: std::collections::HashMap<usize, usize> = Default::default();
            let mut parent: Vec<usize> = (0..sel.faces.len()).collect();
            fn root(p: &mut [usize], mut x: usize) -> usize {
                while p[x] != x {
                    p[x] = p[p[x]];
                    x = p[x];
                }
                x
            }
            for (k, &f) in sel.faces.iter().enumerate() {
                for &v in &m.faces[f].verts {
                    match group.get(&v) {
                        Some(&g) => {
                            let (a, b) = (root(&mut parent, g), root(&mut parent, k));
                            parent[a] = b;
                        }
                        None => {
                            group.insert(v, k);
                        }
                    }
                }
            }
            let mut sums: std::collections::HashMap<usize, (V3, f64)> = Default::default();
            for (&v, &g) in &group {
                let r = root(&mut parent, g);
                let e = sums.entry(r).or_default();
                e.0 += w.transform_point3(m.verts[v]);
                e.1 += 1.0;
            }
            Ok(sel
                .verts
                .iter()
                .map(|&v| match group.get(&v) {
                    Some(&g) => {
                        let (sum, n) = sums[&root(&mut parent, g)];
                        sum / n
                    }
                    None => w.transform_point3(m.verts[v]),
                })
                .collect())
        }
        other => Err(format!("pivot must be median, bounds, cursor, origin, individual or [x, y, z], got {other:?}")),
    }
}

/// Moves selected vertices by a world-space function of (position, pivot).
/// Applies `f(world point, pivot)` to the selected vertices. With `radius` > 0 (proportional
/// editing) unselected vertices within that distance of the selection follow, fading smoothly
/// with distance; each follows the pivot of its nearest selected vertex.
fn transform_verts(s: &mut Scene, i: usize, sel: Sel, piv: Vec<V3>, radius: f64, f: impl Fn(V3, V3) -> V3) -> Res {
    let w = s.world_matrix(i);
    let inv = w.inverse();
    let keep = sel.clone();
    mutate(s, i, move |m| {
        let world: Vec<V3> = m.verts.iter().map(|p| w.transform_point3(*p)).collect();
        let chosen: Vec<usize> = sel.verts.iter().copied().collect();
        if radius > 0.0 && !chosen.is_empty() {
            // shortcut: nearest selected vertex by brute force, O(verts × selected); fine below ~10⁸ pairs
            for v in (0..m.verts.len()).filter(|v| !sel.verts.contains(v)) {
                let (k, d) = chosen.iter().enumerate().map(|(k, &c)| (k, world[c].distance(world[v]))).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
                if d < radius {
                    let x = 1.0 - d / radius;
                    m.verts[v] = inv.transform_point3(world[v].lerp(f(world[v], piv[k]), x * x * (3.0 - 2.0 * x)));
                }
            }
        }
        for (k, &v) in chosen.iter().enumerate() {
            m.verts[v] = inv.transform_point3(f(world[v], piv[k]));
        }
        Ok(keep)
    })
}

fn op_move(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (_, sel) = pick(s, i, a, &[Want::Faces, Want::Edges, Want::Verts], "move")?;
    let by = a.vec3("by")?;
    let by = if a.choice("space")? == "local" { s.world_matrix(i).transform_vector3(by) } else { by };
    let n = sel.verts.len();
    transform_verts(s, i, sel, vec![V3::ZERO; n], a.f64("proportional")?, move |p, _| p + by)
}

fn op_rotate(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (_, sel) = pick(s, i, a, &[Want::Faces, Want::Edges, Want::Verts], "rotate")?;
    let r = crate::scene::euler_matrix(a.vec3("angles")?);
    let piv = pivots(s, i, a, &sel)?;
    transform_verts(s, i, sel, piv, a.f64("proportional")?, move |p, c| c + r * (p - c))
}

fn op_scale(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (_, sel) = pick(s, i, a, &[Want::Faces, Want::Edges, Want::Verts], "scale")?;
    let f = a.vec3("factor")?;
    let piv = pivots(s, i, a, &sel)?;
    transform_verts(s, i, sel, piv, a.f64("proportional")?, move |p, c| c + (p - c) * f)
}

fn op_shrink_fatten(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (_, sel) = pick(s, i, a, &[Want::Faces, Want::Edges, Want::Verts], "shrink_fatten")?;
    let d = a.f64("distance")?;
    let keep = sel.clone();
    mutate(s, i, move |m| {
        let n = m.vertex_normals();
        sel.verts.iter().for_each(|&v| m.verts[v] += n[v] * d);
        Ok(keep)
    })
}

fn op_randomize(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (_, sel) = pick(s, i, a, &[Want::Faces, Want::Edges, Want::Verts], "randomize")?;
    let (amount, seed) = (a.f64("amount")?, a.int("seed")? as u64);
    let keep = sel.clone();
    mutate(s, i, move |m| {
        // xorshift: deterministic per seed, so a pipeline gives the same result every run.
        let mut x = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
        let mut rnd = || {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            (x >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
        };
        for &v in &sel.verts {
            m.verts[v] += V3::new(rnd(), rnd(), rnd()) * amount;
        }
        Ok(keep)
    })
}

fn op_to_sphere(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (_, sel) = pick(s, i, a, &[Want::Faces, Want::Edges, Want::Verts], "to_sphere")?;
    let f = a.f64("factor")?;
    let keep = sel.clone();
    mutate(s, i, move |m| {
        let pts: Vec<V3> = sel.verts.iter().map(|&v| m.verts[v]).collect();
        let c = polyforge_mesh::geom::centroid(&pts);
        let r = pts.iter().map(|p| p.distance(c)).sum::<f64>() / pts.len().max(1) as f64;
        for &v in &sel.verts {
            let p = m.verts[v];
            let target = c + (p - c).normalize_or_zero() * r;
            m.verts[v] = p.lerp(target, f);
        }
        Ok(keep)
    })
}

// ---------- modeling ----------

fn op_extrude(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (k, sel) = pick(s, i, a, &[Want::Faces, Want::Edges, Want::Verts], "extrude")?;
    let w = s.world_matrix(i);
    let vector = a.opt_vec3("vector")?.map(|v| to_local_dir(&w, v));
    let d = a.f64("distance")?;
    let mode = a.choice("mode")?;
    let need_vec = || vector.ok_or_else(|| format!("extruding {} needs a direction: pass vector: [x, y, z]", k.name()));
    match k {
        Want::Faces => {
            let off = match (vector, mode.as_str()) {
                (Some(v), _) => Offset::Vector(v),
                (None, "shell") => Offset::Shell(d),
                _ => Offset::Normal(d),
            };
            if mode == "individual" {
                mutate(s, i, |m| edit::extrude_individual(m, &sel.faces, off))
            } else {
                mutate(s, i, |m| edit::extrude_region(m, &sel.faces, off))
            }
        }
        Want::Edges => {
            let v = need_vec()?;
            mutate(s, i, |m| edit::extrude_edges(m, &sel.edges, v))
        }
        Want::Verts => {
            let v = need_vec()?;
            mutate(s, i, |m| edit::extrude_verts(m, &sel.verts, v))
        }
    }
}

fn op_inset(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "faces", Want::Faces, "inset")?;
    let (t, d, ind) = (a.f64("thickness")?, a.f64("depth")?, a.bool("individual")?);
    mutate(s, i, |m| edit::inset(m, &sel.faces, t, d, ind))
}

fn op_bevel(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (k, sel) = pick(s, i, a, &[Want::Edges, Want::Verts], "bevel")?;
    let (w, seg, prof) = (a.f64("width")?, a.count("segments", 64)?.max(1), a.f64("profile")?);
    if w <= 0.0 {
        return Err("bevel: width must be greater than 0".into());
    }
    match k {
        Want::Verts => mutate(s, i, |m| edit::bevel_verts(m, &sel.verts, w, seg)),
        _ => mutate(s, i, |m| edit::bevel_edges(m, &sel.edges, w, seg, prof)),
    }
}

fn op_subdivide(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "faces", Want::Faces, "subdivide")?;
    let cuts = a.count("cuts", 100)?.max(1);
    mutate(s, i, |m| edit::subdivide(m, &sel.faces, cuts))
}

fn op_loop_cut(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let v = a.value("edge").ok_or("loop_cut needs edge: a vertex pair [a, b] or a selector like {\"nearest\": [x, y, z]}")?;
    let v = if v.as_array().is_some_and(|p| p.len() == 2 && p.iter().all(Value::is_u64)) { json!([v]) } else { v };
    let sel = crate::ops::ctx_resolve(s, i, &v, Want::Edges)?;
    let e = match sel.edges[..] {
        [e] => e,
        [] => return Err("loop_cut: the edge selector matched no edge".into()),
        _ => return Err(format!("loop_cut needs exactly one edge; the selector matched {}. Use {{\"nearest\": [x, y, z]}} to pick one", sel.edges.len())),
    };
    let (cuts, slide) = (a.count("cuts", 100)?.max(1), a.f64("slide")?);
    mutate(s, i, |m| edit::loop_cut(m, e, cuts, slide.clamp(-1.0, 1.0)))
}

fn op_bridge(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (k, sel) = pick(s, i, a, &[Want::Faces, Want::Edges], "bridge")?;
    let (seg, twist) = (a.count("segments", 256)?.max(1), a.int("twist")? as i32);
    match k {
        Want::Faces => mutate(s, i, |m| edit::bridge_faces(m, &sel.faces, seg, twist)),
        _ => mutate(s, i, |m| edit::bridge_edge_loops(m, &sel.edges, seg, twist)),
    }
}

fn op_fill(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "edges", Want::Edges, "fill")?;
    mutate(s, i, |m| {
        let faces = mtopo::fill_loops(m, &sel.edges);
        if faces.is_empty() {
            return Err("fill: the edges form no closed loop (select a whole ring of boundary or wire edges)".into());
        }
        Ok(Sel::from_faces(m, faces))
    })
}

fn op_make_face(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let verts: Vec<usize> = match a.value("verts") {
        Some(Value::Array(v)) => v.iter().map(|x| x.as_u64().map(|n| n as usize)).collect::<Option<_>>().ok_or("make_face: verts must be vertex indices")?,
        _ => return Err("make_face needs verts: [a, b, c, ...] in order around the face".into()),
    };
    mutate(s, i, |m| {
        if verts.len() < 3 || verts.iter().collect::<BTreeSet<_>>().len() != verts.len() {
            return Err("make_face: give at least 3 distinct vertices".into());
        }
        if let Some(&bad) = verts.iter().find(|&&v| v >= m.verts.len()) {
            return Err(format!("make_face: vertex {bad} doesn't exist"));
        }
        let key: BTreeSet<usize> = verts.iter().copied().collect();
        if m.faces.iter().any(|f| f.verts.iter().copied().collect::<BTreeSet<_>>() == key) {
            return Err("make_face: that face already exists".into());
        }
        let f = m.add_face(verts.clone());
        mtopo::orient_to_neighbors(m, f);
        m.tidy_wire_edges();
        Ok(Sel::from_faces(m, [f]))
    })
}

fn op_fill_holes(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let n = a.count("max_sides", 1_000_000)?;
    mutate(s, i, |m| topo::fill_holes(m, n))
}

fn op_spin(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (_, sel) = pick(s, i, a, &[Want::Faces, Want::Edges], "spin")?;
    let w = s.world_matrix(i);
    let axis = to_local_dir(&w, a.vec3("axis")?).normalize_or_zero();
    if axis == V3::ZERO {
        return Err("spin: axis can't be zero".into());
    }
    let center = a.opt_vec3("center")?.map_or(V3::ZERO, |c| to_local_point(&w, c));
    let (angle, steps, adv) = (a.f64("angle")?.to_radians(), a.count("steps", 4096)?.max(1), a.f64("advance")?);
    mutate(s, i, |m| edit::spin(m, &sel, center, axis, angle, steps, adv))
}

fn op_solidify(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "faces", Want::Faces, "solidify")?;
    let (t, off, rim) = (a.f64("thickness")?, a.f64("offset")?, a.bool("rim")?);
    mutate(s, i, |m| edit::solidify(m, &sel.faces, t, off, rim))
}

fn op_wireframe(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "faces", Want::Faces, "wireframe")?;
    let t = a.f64("thickness")?;
    mutate(s, i, |m| edit::wireframe(m, &sel.faces, t))
}

fn op_poke(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "faces", Want::Faces, "poke")?;
    let off = a.f64("offset")?;
    mutate(s, i, |m| edit::poke(m, &sel.faces, off))
}

fn op_duplicate_geometry(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (_, sel) = pick(s, i, a, &[Want::Faces, Want::Edges, Want::Verts], "duplicate_geometry")?;
    let off = to_local_dir(&s.world_matrix(i), a.vec3("offset")?);
    mutate(s, i, |m| {
        let out = edit::duplicate(m, &sel)?;
        out.verts.iter().for_each(|&v| m.verts[v] += off);
        Ok(out)
    })
}

fn op_delete_geometry(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    // Deleting nothing is a fine outcome for a cleanup step (e.g. no loose vertices).
    if let Some(k) = [Want::Faces, Want::Edges, Want::Verts].into_iter().find(|k| a.has(k.name()))
        && !part(&sel_param(s, i, a, k.name(), k)?, k)
    {
        let mut v = mesh_summary(s, i);
        v["deleted"] = json!(0);
        return Ok(v);
    }
    let (k, sel) = pick(s, i, a, &[Want::Faces, Want::Edges, Want::Verts], "delete_geometry")?;
    let only = a.bool("only_faces")?;
    match k {
        Want::Faces => mutate(s, i, |m| topo::delete_faces(m, &sel.faces, only)),
        Want::Edges => mutate(s, i, |m| topo::delete_edges(m, &sel.edges)),
        Want::Verts => mutate(s, i, |m| topo::delete_verts(m, &sel.verts)),
    }
}

fn op_dissolve(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (k, sel) = pick(s, i, a, &[Want::Faces, Want::Edges, Want::Verts], "dissolve")?;
    let dv = a.bool("dissolve_verts")?;
    match k {
        Want::Faces => mutate(s, i, |m| topo::dissolve_faces(m, &sel.faces)),
        Want::Edges => mutate(s, i, |m| topo::dissolve_edges(m, &sel.edges, dv)),
        Want::Verts => mutate(s, i, |m| topo::dissolve_verts(m, &sel.verts)),
    }
}

fn op_limited_dissolve(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "faces", Want::Faces, "limited_dissolve")?;
    let ang = a.f64("angle")?.to_radians();
    mutate(s, i, |m| topo::limited_dissolve(m, &sel.faces, ang))
}

fn op_merge(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "verts", Want::Verts, "merge")?;
    let w = s.world_matrix(i);
    let at = a.choice("at")?;
    let point = match at.as_str() {
        "center" => Some(to_local_point(&w, median(mesh_of(s, i)?, &w, &sel.verts))),
        "cursor" => Some(to_local_point(&w, s.cursor)),
        "point" => Some(to_local_point(&w, a.opt_vec3("point")?.ok_or("merge at=point needs point: [x, y, z]")?)),
        _ => None,
    };
    match point {
        Some(p) => mutate(s, i, |m| topo::merge_at(m, &sel.verts, p)),
        None => mutate(s, i, |m| topo::collapse_edges(m, &sel.edges)),
    }
}

fn op_merge_by_distance(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "verts", Want::Verts, "merge_by_distance")?;
    let d = a.f64("distance")?;
    let before = mesh_of(s, i)?.verts.len();
    let mut v = mutate(s, i, |m| {
        m.weld(d, Some(&sel.verts));
        Ok(Sel::default())
    })?;
    v["removed_verts"] = json!(before - mesh_of(s, i)?.verts.len());
    Ok(v)
}

fn op_split(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "faces", Want::Faces, "split")?;
    mutate(s, i, |m| topo::split_faces(m, &sel.faces))
}

fn op_edge_split(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "edges", Want::Edges, "edge_split")?;
    mutate(s, i, |m| topo::edge_split(m, &sel.edges))
}

fn op_triangulate(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "faces", Want::Faces, "triangulate")?;
    mutate(s, i, |m| topo::triangulate(m, &sel.faces))
}

fn op_tris_to_quads(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "faces", Want::Faces, "tris_to_quads")?;
    let ang = a.f64("angle")?.to_radians();
    mutate(s, i, |m| topo::tris_to_quads(m, &sel.faces, ang))
}

fn op_flip_normals(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "faces", Want::Faces, "flip_normals")?;
    mutate(s, i, |m| topo::flip_normals(m, &sel.faces))
}

fn op_recalc_normals(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "faces", Want::Faces, "recalc_normals")?;
    let inside = a.bool("inside")?;
    mutate(s, i, |m| topo::recalc_normals(m, &sel.faces, inside))
}

fn op_smooth(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (_, sel) = pick(s, i, a, &[Want::Verts, Want::Faces, Want::Edges], "smooth")?;
    let (f, it) = (a.f64("factor")?, a.count("iterations", 1000)?);
    mutate(s, i, |m| topo::smooth_verts(m, &sel.verts, f, it))
}

fn op_bisect(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "faces", Want::Faces, "bisect")?;
    let w = s.world_matrix(i);
    let co = to_local_point(&w, a.vec3("point")?);
    let no = to_local_normal(&w, a.vec3("normal")?);
    if no == V3::ZERO {
        return Err("bisect: normal can't be zero".into());
    }
    let (ci, co_, fill) = (a.bool("clear_inner")?, a.bool("clear_outer")?, a.bool("fill")?);
    mutate(s, i, |m| topo::bisect(m, &sel.faces, co, no, ci, co_, fill))
}

fn axis_of(name: &str) -> usize {
    match name.trim_start_matches(['+', '-']) {
        "y" => 1,
        "z" => 2,
        _ => 0,
    }
}

fn op_mirror(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let (k, d) = (axis_of(&a.choice("axis")?), a.f64("merge_distance")?);
    mutate(s, i, |m| topo::mirror(m, k, 0.0, d))
}

fn op_symmetrize(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let from = a.choice("from")?;
    let d = a.f64("merge_distance")?;
    mutate(s, i, |m| topo::symmetrize(m, axis_of(&from), from.starts_with('+'), d))
}

fn op_convex_hull(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "verts", Want::Verts, "convex_hull")?;
    mutate(s, i, |m| topo::convex_hull(m, &sel.verts))
}

fn op_connect(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "verts", Want::Verts, "connect")?;
    mutate(s, i, |m| topo::connect_verts(m, &sel.verts))
}

fn op_uv_unwrap(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "faces", Want::Faces, "uv_unwrap")?;
    let margin = a.f64("margin")?;
    let method = match a.choice("method")?.as_str() {
        "unwrap" => shape::Uv::Unwrap { margin },
        "smart" => shape::Uv::Smart { angle_limit: a.f64("angle_limit")?.to_radians(), margin },
        "cube" => shape::Uv::Cube { size: a.f64("size")? },
        "planar" => shape::Uv::Planar {
            axis: match a.choice("axis")?.as_str() {
                "x" => 0,
                "y" => 1,
                _ => 2,
            },
        },
        "cylinder" => shape::Uv::Cylinder,
        _ => shape::Uv::Sphere,
    };
    mutate(s, i, |m| shape::uv_project(m, &sel.faces, method))
}

fn op_mark(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let sel = need(s, i, a, "edges", Want::Edges, "mark")?;
    let (kind, clear) = (a.choice("mark")?, a.bool("clear")?);
    let keep = sel.clone();
    mutate(s, i, move |m| {
        let set = match kind.as_str() {
            "seam" => &mut m.seams,
            "crease" => &mut m.creases,
            _ => &mut m.sharp,
        };
        for e in &sel.edges {
            let e = ek(e[0], e[1]);
            if clear {
                set.remove(&e);
            } else {
                set.insert(e);
            }
        }
        Ok(keep)
    })
}

fn op_boolean(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    mesh_of(s, i)?;
    let other = a.str("with")?;
    let j = s.find(Some(&other))?;
    if j == i {
        return Err("boolean: 'with' must be another object".into());
    }
    let mut cutter: Mesh = s.evaluated(j)?;
    cutter.transform(&(s.world_matrix(i).inverse() * s.world_matrix(j)));
    // The cutter's materials join this object's slots so its faces keep their look.
    let slots = s.objects[j].materials.clone();
    let mut remap = vec![];
    for sl in &slots {
        let o = &mut s.objects[i];
        remap.push(match o.materials.iter().position(|m| m == sl) {
            Some(k) => k,
            None => {
                o.materials.push(sl.clone());
                o.materials.len() - 1
            }
        });
    }
    for f in &mut cutter.faces {
        f.mat = remap.get(f.mat).copied().unwrap_or(0);
    }
    let op = match a.choice("operation")?.as_str() {
        "union" => topo::BoolOp::Union,
        "intersect" => topo::BoolOp::Intersect,
        _ => topo::BoolOp::Difference,
    };
    let mut v = mutate(s, i, |m| {
        *m = topo::boolean(m, &cutter, op)?;
        Ok(Sel::all(m))
    })?;
    if a.bool("delete_cutter")? {
        let name = s.objects[j].name.clone();
        crate::ops::run_op(s, &json!({"op": "delete", "objects": [name]}))?;
        s.active = v["object"].as_str().map(String::from);
        v["deleted_cutter"] = json!(name);
    }
    Ok(v)
}

pub const EDIT_OPS: &[OpDef] = &[
    OpDef {
        name: "select",
        cat: "select",
        doc: "Sets the edit selection that later mesh ops use. Lists the selected indices when there are few.",
        params: concat!(obj!(), sel3!(), "mode: enum(set|add|remove|intersect) = set -- combine with the current selection"),
        run: op_select,
    },
    OpDef {
        name: "move",
        cat: "transform",
        doc: "Moves selected elements (G). For whole objects use transform.",
        params: concat!(obj!(), sel3!(), "by: vec3 -- offset (required)\nspace: enum(world|local) = world\n", prop!()),
        run: op_move,
    },
    OpDef {
        name: "rotate",
        cat: "transform",
        doc: "Rotates selected elements about a pivot (R).",
        params: concat!(obj!(), sel3!(), "angles: vec3 -- Euler XYZ degrees, world axes (required)\n", pivot!(), prop!()),
        run: op_rotate,
    },
    OpDef {
        name: "scale",
        cat: "transform",
        doc: "Scales selected elements about a pivot (S). factor 0 on one axis flattens them onto a plane.",
        params: concat!(obj!(), sel3!(), "factor: vec3 -- per-axis factor, or one number (required)\n", pivot!(), prop!()),
        run: op_scale,
    },
    OpDef {
        name: "shrink_fatten",
        cat: "transform",
        doc: "Moves selected vertices along their normals (Alt+S): positive inflates.",
        params: concat!(obj!(), sel3!(), "distance: num -- (required)"),
        run: op_shrink_fatten,
    },
    OpDef {
        name: "randomize",
        cat: "transform",
        doc: "Jitters selected vertices randomly (deterministic per seed): breaks up perfect CG shapes.",
        params: concat!(obj!(), sel3!(), "amount: num = 0.1 -- maximum offset per axis\nseed: int = 0"),
        run: op_randomize,
    },
    OpDef {
        name: "to_sphere",
        cat: "transform",
        doc: "Pulls selected vertices onto a sphere around their centre (Shift+Alt+S).",
        params: concat!(obj!(), sel3!(), "factor: num = 1 -- 0 unchanged, 1 fully spherical"),
        run: op_to_sphere,
    },
    OpDef {
        name: "extrude",
        cat: "mesh",
        doc: "Extrudes faces (as one region, individually, or along vertex normals), edges or vertices (E). The new cap is selected.",
        params: concat!(
            obj!(),
            sel3!(),
            "distance: num = 1 -- along the normal (faces)\nvector: vec3 -- move by this world vector instead (required for edges and vertices)\n",
            "mode: enum(region|individual|shell) = region -- shell moves each vertex along its normal (even thickness)"
        ),
        run: op_extrude,
    },
    OpDef {
        name: "inset",
        cat: "mesh",
        doc: "Insets faces (I): a border of faces inside each region, inner faces selected. depth > 0 raises, < 0 sinks them.",
        params: concat!(obj!(), "faces: sel -- (default: selected)\nthickness: num = 0.1 -- border width\ndepth: num = 0 -- move the inner faces along the normal\nindividual: bool = false -- each face separately"),
        run: op_inset,
    },
    OpDef {
        name: "bevel",
        cat: "mesh",
        doc: "Bevels edges (Ctrl+B) or vertices (verts given). Tip: edges {\"sharp\": 30} bevels every hard edge.",
        params: concat!(obj!(), "edges: sel -- (default: selected)\nverts: sel -- bevel these vertices instead\nwidth: num = 0.1 -- offset from the old edge\nsegments: int = 1 -- more = rounder\nprofile: num = 0.5 -- 0.5 round; higher bulges, lower caves"),
        run: op_bevel,
    },
    OpDef {
        name: "subdivide",
        cat: "mesh",
        doc: "Cuts faces into grids (keeps the shape flat; for smoothing use the subdivision modifier).",
        params: concat!(obj!(), "faces: sel -- (default: selected)\ncuts: int = 1"),
        run: op_subdivide,
    },
    OpDef {
        name: "loop_cut",
        cat: "mesh",
        doc: "Adds edge loops across the ring of quads through an edge (Ctrl+R). The new loops are selected.",
        params: concat!(obj!(), "edge: json -- one edge: [a, b] or a selector such as {\"nearest\": [x, y, z]} (required)\ncuts: int = 1\nslide: num = 0 -- -1..1, moves a single cut along the ring edges"),
        run: op_loop_cut,
    },
    OpDef {
        name: "bridge",
        cat: "mesh",
        doc: "Connects two or more edge loops with faces; with faces given, removes them and bridges the holes (tunnels, joining parts).",
        params: concat!(obj!(), "edges: sel -- loops to bridge (default: selected)\nfaces: sel -- or faces to bridge between\nsegments: int = 1\ntwist: int = 0 -- rotate the pairing"),
        run: op_bridge,
    },
    OpDef { name: "fill", cat: "mesh", doc: "Closes each closed loop of edges with an n-gon (F).", params: concat!(obj!(), "edges: sel -- (default: selected)"), run: op_fill },
    OpDef {
        name: "make_face",
        cat: "mesh",
        doc: "Creates one face from vertices given in order around it.",
        params: concat!(obj!(), "verts: json -- [a, b, c, ...] (required)"),
        run: op_make_face,
    },
    OpDef { name: "fill_holes", cat: "mesh", doc: "Closes boundary holes.", params: concat!(obj!(), "max_sides: int = 0 -- only holes with at most this many sides (0 = any)"), run: op_fill_holes },
    OpDef {
        name: "spin",
        cat: "mesh",
        doc: "Lathes the selection around an axis: edges become surfaces, faces become solids. Make a vase: add_mesh with a profile of wire edges, then spin 360.",
        params: concat!(
            obj!(),
            "faces: sel\nedges: sel -- (default: selected)\naxis: vec3 = [0, 0, 1] -- world direction\ncenter: vec3 -- world point on the axis (default: the object's origin)\n",
            "angle: num = 360 -- degrees\nsteps: int = 12\nadvance: num = 0 -- move along the axis per full turn (screw)"
        ),
        run: op_spin,
    },
    OpDef {
        name: "solidify",
        cat: "mesh",
        doc: "Gives faces thickness (walls, sheets, shells).",
        params: concat!(obj!(), "faces: sel -- (default: selected)\nthickness: num = 0.1\noffset: num = -1 -- -1 inwards, 0 centred, 1 outwards\nrim: bool = true -- close open borders"),
        run: op_solidify,
    },
    OpDef { name: "wireframe", cat: "mesh", doc: "Turns faces into a frame of beams along their edges.", params: concat!(obj!(), "faces: sel\nthickness: num = 0.02"), run: op_wireframe },
    OpDef { name: "poke", cat: "mesh", doc: "Adds a vertex in each face centre fanned to its corners.", params: concat!(obj!(), "faces: sel\noffset: num = 0 -- move the centre along the normal"), run: op_poke },
    OpDef {
        name: "duplicate_geometry",
        cat: "mesh",
        doc: "Copies selected elements inside the same mesh (Shift+D); the copy is selected.",
        params: concat!(obj!(), sel3!(), "offset: vec3 = [0, 0, 0] -- world offset for the copy"),
        run: op_duplicate_geometry,
    },
    OpDef {
        name: "delete_geometry",
        cat: "cleanup",
        doc: "Deletes vertices, edges or faces (X).",
        params: concat!(obj!(), sel3!(), "only_faces: bool = false -- for faces: keep their edges and vertices"),
        run: op_delete_geometry,
    },
    OpDef {
        name: "dissolve",
        cat: "cleanup",
        doc: "Removes elements but keeps the surface closed: faces merge into one, edges join their faces, vertices join theirs.",
        params: concat!(obj!(), sel3!(), "dissolve_verts: bool = true -- for edges: also remove vertices left in straight runs"),
        run: op_dissolve,
    },
    OpDef {
        name: "limited_dissolve",
        cat: "cleanup",
        doc: "Merges nearly coplanar faces and straight-run vertices, keeping the shape (planar decimate).",
        params: concat!(obj!(), "faces: sel = all\nangle: num = 5 -- degrees"),
        run: op_limited_dissolve,
    },
    OpDef {
        name: "merge",
        cat: "cleanup",
        doc: "Merges selected vertices into one (M), or collapses each selected edge group.",
        params: concat!(obj!(), "verts: sel -- (default: selected)\nat: enum(center|cursor|point|collapse) = center\npoint: vec3 -- world position for at=point"),
        run: op_merge,
    },
    OpDef {
        name: "merge_by_distance",
        cat: "cleanup",
        doc: "Welds vertices closer than a distance (removes doubles). Run it after imports and joins.",
        params: concat!(obj!(), "verts: sel = all\ndistance: num = 0.0001"),
        run: op_merge_by_distance,
    },
    OpDef { name: "split", cat: "cleanup", doc: "Detaches faces from their neighbours (Y).", params: concat!(obj!(), "faces: sel"), run: op_split },
    OpDef { name: "edge_split", cat: "cleanup", doc: "Splits the mesh along edges so faces no longer share them.", params: concat!(obj!(), "edges: sel"), run: op_edge_split },
    OpDef { name: "triangulate", cat: "cleanup", doc: "Splits faces into triangles.", params: concat!(obj!(), "faces: sel = all"), run: op_triangulate },
    OpDef {
        name: "tris_to_quads",
        cat: "cleanup",
        doc: "Joins pairs of triangles into quads where flat enough (Alt+J).",
        params: concat!(obj!(), "faces: sel = all\nangle: num = 40 -- max angle between the triangles, degrees"),
        run: op_tris_to_quads,
    },
    OpDef { name: "flip_normals", cat: "cleanup", doc: "Reverses face winding.", params: concat!(obj!(), "faces: sel"), run: op_flip_normals },
    OpDef {
        name: "recalc_normals",
        cat: "cleanup",
        doc: "Makes face winding consistent and pointing outwards (Shift+N). Check with look(shading=\"normals\").",
        params: concat!(obj!(), "faces: sel = all\ninside: bool = false -- point them inwards instead"),
        run: op_recalc_normals,
    },
    OpDef {
        name: "smooth",
        cat: "cleanup",
        doc: "Smooths selected vertices towards their neighbours.",
        params: concat!(obj!(), sel3!(), "factor: num = 0.5\niterations: int = 1"),
        run: op_smooth,
    },
    OpDef {
        name: "bisect",
        cat: "mesh",
        doc: "Cuts the mesh with a plane; can delete either side and fill the cut.",
        params: concat!(
            obj!(),
            "faces: sel = all\npoint: vec3 = [0, 0, 0] -- world point on the plane\nnormal: vec3 = [0, 0, 1] -- plane normal (world)\n",
            "clear_inner: bool = false -- delete the side behind the normal\nclear_outer: bool = false -- delete the side the normal points to\nfill: bool = false -- cap the cut"
        ),
        run: op_bisect,
    },
    OpDef {
        name: "mirror",
        cat: "mesh",
        doc: "Destructive mirror: adds a mirrored copy across the object's local axis plane and welds the seam. (For non-destructive, modifier_add type=mirror.)",
        params: concat!(obj!(), "axis: enum(x|y|z) = x\nmerge_distance: num = 0.001"),
        run: op_mirror,
    },
    OpDef {
        name: "symmetrize",
        cat: "mesh",
        doc: "Makes the mesh symmetric: one side (from) replaces the other.",
        params: concat!(obj!(), "from: enum(+x|-x|+y|-y|+z|-z) = +x -- the side that is kept and copied\nmerge_distance: num = 0.001"),
        run: op_symmetrize,
    },
    OpDef { name: "convex_hull", cat: "mesh", doc: "Replaces vertices with their convex hull.", params: concat!(obj!(), "verts: sel = all"), run: op_convex_hull },
    OpDef { name: "connect", cat: "mesh", doc: "Splits faces between selected vertices that share a face (J).", params: concat!(obj!(), "verts: sel"), run: op_connect },
    OpDef {
        name: "uv_unwrap",
        cat: "material",
        doc: "Gives faces UV coordinates so image textures map onto them in other tools (exported with OBJ and glTF).",
        params: concat!(
            obj!(),
            "faces: sel -- faces to unwrap (default: selected)
            method: enum(smart|unwrap|cube|planar|cylinder|sphere) = smart -- smart: automatic islands split where faces bend more \
            than angle_limit; unwrap: islands cut along seams (mark mark=seam first), least distortion; cube: box mapping at real \
            scale, for tiling textures; planar, cylinder, sphere: simple projections
            angle_limit: num = 66 -- smart: degrees
            margin: num = 0.01 -- smart and unwrap: gap between islands in UV units
            size: num = 1 -- cube: metres of surface per texture repeat
            axis: enum(x|y|z) = z -- planar: projection axis in object space (z projects from the top)"
        ),
        run: op_uv_unwrap,
    },
    OpDef {
        name: "mark",
        cat: "mesh",
        doc: "Marks edges as sharp (shading, edge_split), seam (UV unwrap) or crease (subdivision keeps them hard).",
        params: concat!(obj!(), "edges: sel -- (default: selected)\nmark: enum(sharp|seam|crease) = sharp\nclear: bool = false -- remove the mark instead"),
        run: op_mark,
    },
    OpDef {
        name: "boolean",
        cat: "mesh",
        doc: "Destructive boolean with another object (for non-destructive, modifier_add type=boolean).",
        params: concat!(obj!(), "with: str -- the other object (required)\noperation: enum(difference|union|intersect) = difference\ndelete_cutter: bool = true -- remove the other object afterwards"),
        run: op_boolean,
    },
];
