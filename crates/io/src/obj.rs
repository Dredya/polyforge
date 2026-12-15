//! Wavefront OBJ and its MTL material library.

use std::collections::{HashMap, HashSet};
use std::fmt::Write;

use polyforge_mesh::{Face, Material, Mesh, V2, V3, ek};

use crate::{Doc, FROM_Y_UP, Object, Result, TO_Y_UP, baked, clean_ring, slot_material};

/// OBJ text and the MTL text it references as `mtl_file_name`. Transforms are baked in.
pub fn write_obj(doc: &Doc, mtl_file_name: &str) -> (String, String) {
    let mut names = unique_names(doc.materials.iter().map(|m| m.name.as_str()).chain(["Default"]));
    let default = names.pop().unwrap_or_default();
    let mut obj = format!("# polyforge\nmtllib {}\n", one_line(mtl_file_name));
    let (mut vbase, mut tbase, mut nbase, mut need_default) = (1, 1, 1, false);
    for (k, o) in doc.objects.iter().enumerate() {
        let m = baked(doc, k, &TO_Y_UP);
        writeln!(obj, "o {}", one_line(&o.name)).unwrap();
        for p in &m.verts {
            writeln!(obj, "v {} {} {}", num(p.x), num(p.y), num(p.z)).unwrap();
        }
        let mut vt: HashMap<[u64; 2], usize> = HashMap::new();
        let mut uv_ids = vec![];
        if m.has_uvs() {
            for f in &m.faces {
                let ids = f.uv.iter().map(|uv| {
                    let n = vt.len();
                    let id = *vt.entry([uv.x.to_bits(), uv.y.to_bits()]).or_insert(n);
                    if id == n {
                        writeln!(obj, "vt {} {}", num(uv.x), num(uv.y)).unwrap();
                    }
                    id
                });
                uv_ids.push(ids.collect::<Vec<_>>());
            }
        }
        // explicit normals, so hard edges (flat faces, sharp marks) survive any importer
        let mut vn: HashMap<String, usize> = HashMap::new();
        let normal_ids: Vec<Vec<usize>> = m
            .corner_normals()
            .iter()
            .map(|corners| {
                corners
                    .iter()
                    .map(|n| {
                        let key = format!("{} {} {}", num(n.x), num(n.y), num(n.z));
                        let next = vn.len();
                        let id = *vn.entry(key.clone()).or_insert(next);
                        if id == next {
                            writeln!(obj, "vn {key}").unwrap();
                        }
                        id
                    })
                    .collect()
            })
            .collect();
        let (mut mat, mut smooth) = (None, None);
        for (fi, f) in m.faces.iter().enumerate() {
            let slot = slot_material(doc, o, f.mat);
            if mat != Some(slot) {
                need_default |= slot.is_none();
                writeln!(obj, "usemtl {}", slot.map_or(&default, |i| &names[i])).unwrap();
                mat = Some(slot);
            }
            if smooth != Some(f.smooth) {
                writeln!(obj, "s {}", if f.smooth { "1" } else { "off" }).unwrap();
                smooth = Some(f.smooth);
            }
            obj.push('f');
            for (c, &v) in f.verts.iter().enumerate() {
                let n = nbase + normal_ids[fi][c];
                match uv_ids.get(fi) {
                    Some(t) => write!(obj, " {}/{}/{n}", vbase + v, tbase + t[c]),
                    None => write!(obj, " {}//{n}", vbase + v),
                }
                .unwrap();
            }
            obj.push('\n');
        }
        for e in &m.edges {
            writeln!(obj, "l {} {}", vbase + e[0], vbase + e[1]).unwrap();
        }
        vbase += m.verts.len();
        tbase += vt.len();
        nbase += vn.len();
    }
    let mut mtl = String::from("# polyforge\n");
    for (m, name) in doc.materials.iter().zip(&names) {
        write_material(&mut mtl, name, m);
    }
    if need_default {
        write_material(&mut mtl, &default, &Material::default());
    }
    (obj, mtl)
}

fn write_material(out: &mut String, name: &str, m: &Material) {
    let [r, g, b, a] = m.base_color;
    let e = m.emission.map(|c| c * m.emission_strength);
    // Ns and illum 3 (metal) as Blender's exporter writes them; Pr/Pm carry the exact values.
    let ns = 1000.0 * (1.0 - m.roughness).powi(2);
    let illum = if m.metallic > 0.0 { 3 } else { 2 };
    writeln!(
        out,
        "\nnewmtl {name}\nKd {r} {g} {b}\nd {a}\nKe {} {} {}\nNs {ns}\nPr {}\nPm {}\nillum {illum}",
        e[0], e[1], e[2], m.roughness, m.metallic
    )
    .unwrap();
}

/// Names fit for one line and made unique with ".001" suffixes, as Blender does.
fn unique_names<'a>(names: impl Iterator<Item = &'a str>) -> Vec<String> {
    let mut seen = HashSet::new();
    names
        .map(|n| {
            let base = Some(one_line(n)).filter(|n| !n.is_empty()).unwrap_or_else(|| "Material".into());
            let mut name = base.clone();
            for k in 1.. {
                if seen.insert(name.clone()) {
                    break;
                }
                name = format!("{base}.{k:03}");
            }
            name
        })
        .collect()
}

/// Six decimals (micrometres), without float noise like -0.00000000000000005551.
fn num(x: f64) -> String {
    let s = format!("{x:.6}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".into() } else { s.into() }
}

fn one_line(s: &str) -> String {
    s.chars().map(|c| if c.is_control() { '_' } else { c }).collect::<String>().trim().to_string()
}

/// Lines with `\` continuations joined, numbered from 1 by where they start.
fn logical_lines(text: &str) -> Vec<(usize, String)> {
    let mut out: Vec<(usize, String)> = vec![];
    let mut open = false;
    for (i, line) in text.lines().enumerate() {
        let (body, cont) = match line.trim_end().strip_suffix('\\') {
            Some(b) => (b, true),
            None => (line, false),
        };
        match out.last_mut() {
            Some(last) if open => {
                last.1.push(' ');
                last.1.push_str(body);
            }
            _ => out.push((i + 1, body.to_string())),
        }
        open = cont;
    }
    out
}

/// The text after the keyword, trimmed.
fn rest<'a>(line: &'a str, kw: &str) -> &'a str {
    line.trim_start()[kw.len()..].trim()
}

fn nums<const N: usize>(line: &str, kw: &str, at: &dyn Fn(String) -> String) -> Result<[f64; N]> {
    let mut it = rest(line, kw).split_whitespace();
    let mut out = [0.0; N];
    for v in &mut out {
        let tok = it.next().ok_or_else(|| at(format!("'{kw}' needs {N} numbers: '{}'", line.trim())))?;
        *v = tok.parse::<f64>().ok().filter(|v| v.is_finite()).ok_or_else(|| at(format!("bad number '{tok}' in '{}'", line.trim())))?;
    }
    Ok(out)
}

/// An object being read.
struct Part {
    name: String,
    /// Named by `o` (a following `g` then doesn't rename or split it while it's empty).
    by_o: bool,
    mesh: Mesh,
    /// File vertex index → this object's vertex.
    local: HashMap<usize, usize>,
    /// Material slots (doc material indices) and their lookup.
    slots: Vec<usize>,
    slot_of: HashMap<usize, usize>,
}

impl Part {
    fn new(name: &str, by_o: bool) -> Part {
        Part { name: name.into(), by_o, mesh: Mesh::new(), local: HashMap::new(), slots: vec![], slot_of: HashMap::new() }
    }

    fn vert(&mut self, global: usize, pos: &[V3]) -> usize {
        *self.local.entry(global).or_insert_with(|| self.mesh.add_vert(pos[global]))
    }

    fn is_empty(&self) -> bool {
        self.mesh.faces.is_empty() && self.mesh.edges.is_empty()
    }

    /// Into the doc. Faces read before any `usemtl` get Blender's default material, unless
    /// the object has no materials at all.
    fn finish(mut self, doc: &mut Doc, default: &mut Option<usize>) {
        if self.is_empty() {
            return;
        }
        if self.mesh.faces.iter().any(|f| f.mat == usize::MAX) {
            let slot = if self.slots.is_empty() {
                0
            } else {
                let d = *default.get_or_insert_with(|| {
                    doc.materials.push(Material { name: "Default".into(), ..Default::default() });
                    doc.materials.len() - 1
                });
                self.slots.push(d);
                self.slots.len() - 1
            };
            self.mesh.faces.iter_mut().filter(|f| f.mat == usize::MAX).for_each(|f| f.mat = slot);
        }
        let name = if self.name.is_empty() { "Object".into() } else { self.name };
        doc.objects.push(Object { name, mesh: self.mesh, matrix: polyforge_mesh::M4::IDENTITY, materials: self.slots, ..Default::default() });
    }
}

/// One object per `o`/`g` group; `mtl` supplies the materials `usemtl` names.
pub fn read_obj(obj: &str, mtl: Option<&str>) -> Result<Doc> {
    let mut doc = Doc { materials: mtl.map(read_mtl).transpose()?.unwrap_or_default(), ..Default::default() };
    let mut by_name: HashMap<String, usize> = doc.materials.iter().enumerate().map(|(i, m)| (m.name.clone(), i)).collect();
    let (mut pos, mut uvs) = (Vec::<V3>::new(), Vec::<V2>::new());
    let (mut part, mut default) = (Part::new("", false), None);
    let (mut mat, mut smooth): (Option<usize>, bool) = (None, false);
    for (no, line) in logical_lines(obj) {
        let at = |msg: String| format!("OBJ line {no}: {msg}");
        let Some(kw) = line.split_whitespace().next() else { continue };
        match kw {
            "v" => pos.push(FROM_Y_UP.transform_point3(V3::from_array(nums::<3>(&line, kw, &at)?))),
            "vt" => {
                // A lone u is allowed; v defaults to 0.
                let mut t = rest(&line, kw).split_whitespace().map(|s| s.parse::<f64>().ok().filter(|v| v.is_finite()));
                let u = t.next().flatten().ok_or_else(|| at(format!("bad texture coordinate '{}'", line.trim())))?;
                let v = t.next().unwrap_or(Some(0.0)).ok_or_else(|| at(format!("bad texture coordinate '{}'", line.trim())))?;
                uvs.push(V2::new(u, v));
            }
            "f" | "l" => {
                let mut corners = vec![];
                for tok in rest(&line, kw).split_whitespace() {
                    let mut ix = tok.split('/');
                    let index = |s: Option<&str>, len: usize, what: &str| -> Result<Option<usize>> {
                        let Some(s) = s.filter(|s| !s.is_empty()) else { return Ok(None) };
                        let i: i64 = s.parse().map_err(|_| at(format!("bad index '{tok}'")))?;
                        let r = if i > 0 { i - 1 } else { len as i64 + i };
                        if i == 0 || r < 0 || r >= len as i64 {
                            return Err(at(format!("{what} index {i} out of range ({len} defined so far)")));
                        }
                        Ok(Some(r as usize))
                    };
                    let v = index(ix.next(), pos.len(), "vertex")?.ok_or_else(|| at(format!("bad index '{tok}'")))?;
                    let t = index(ix.next(), uvs.len(), "texture")?;
                    corners.push((v, t.map(|t| uvs[t])));
                }
                if kw == "l" {
                    for w in corners.windows(2).filter(|w| w[0].0 != w[1].0) {
                        let e = ek(part.vert(w[0].0, &pos), part.vert(w[1].0, &pos));
                        part.mesh.edges.push(e);
                    }
                    continue;
                }
                let has_uv = corners.iter().all(|c| c.1.is_some());
                let Some(ring) = clean_ring(corners.iter().map(|c| (c.0, c.1.unwrap_or(V2::ZERO))).collect()) else { continue };
                let verts = ring.iter().map(|c| part.vert(c.0, &pos)).collect();
                let slot = mat.map_or(usize::MAX, |m| {
                    *part.slot_of.entry(m).or_insert_with(|| {
                        part.slots.push(m);
                        part.slots.len() - 1
                    })
                });
                let uv = if has_uv { ring.iter().map(|c| c.1).collect() } else { vec![] };
                part.mesh.faces.push(Face { verts, mat: slot, smooth, uv });
            }
            "o" | "g" => {
                let name = rest(&line, kw);
                if !part.is_empty() {
                    std::mem::replace(&mut part, Part::new(name, kw == "o")).finish(&mut doc, &mut default);
                } else if kw == "o" || !part.by_o {
                    (part.name, part.by_o) = (name.into(), kw == "o");
                }
            }
            "usemtl" => {
                let name = rest(&line, kw);
                mat = Some(*by_name.entry(name.into()).or_insert_with(|| {
                    doc.materials.push(Material { name: name.into(), ..Default::default() });
                    doc.materials.len() - 1
                }));
            }
            "s" => smooth = !matches!(rest(&line, kw), "off" | "0" | ""),
            _ => {} // vn, mtllib, comments, curves: not needed
        }
    }
    part.finish(&mut doc, &mut default);
    for o in &mut doc.objects {
        o.mesh.tidy_wire_edges();
    }
    Ok(doc)
}

/// Materials of an MTL file, in order.
fn read_mtl(text: &str) -> Result<Vec<Material>> {
    let mut out: Vec<Material> = vec![];
    let (mut exact_roughness, mut exact_metal) = (false, false);
    for (no, line) in logical_lines(text) {
        let at = |msg: String| format!("MTL line {no}: {msg}");
        let Some(kw) = line.split_whitespace().next() else { continue };
        if kw == "newmtl" {
            out.push(Material { name: rest(&line, kw).into(), ..Default::default() });
            (exact_roughness, exact_metal) = (false, false);
            continue;
        }
        let Some(m) = out.last_mut() else { continue };
        match kw {
            "Kd" => {
                let [r, g, b] = nums::<3>(&line, kw, &at)?;
                m.base_color = [r, g, b, m.base_color[3]];
            }
            "d" => m.base_color[3] = nums::<1>(&line, kw, &at)?[0],
            "Tr" => m.base_color[3] = 1.0 - nums::<1>(&line, kw, &at)?[0],
            "Ke" => {
                // Ke is emission × strength: keep the colour in 0..1 and the rest as strength.
                let e = nums::<3>(&line, kw, &at)?;
                let peak = e.iter().copied().fold(0.0, f64::max);
                let strength = if peak > 1.0 {
                    peak
                } else if peak > 0.0 {
                    1.0
                } else {
                    0.0
                };
                m.emission = e.map(|c| if strength > 0.0 { c / strength } else { 0.0 });
                m.emission_strength = strength;
            }
            // Blender's exporter writes Ns = 1000 (1 - roughness)² and illum 3 for metals.
            "Ns" if !exact_roughness => m.roughness = (1.0 - (nums::<1>(&line, kw, &at)?[0].max(0.0) / 1000.0).sqrt()).clamp(0.0, 1.0),
            "illum" if !exact_metal => m.metallic = if nums::<1>(&line, kw, &at)?[0] == 3.0 { 1.0 } else { 0.0 },
            "Pr" => (m.roughness, exact_roughness) = (nums::<1>(&line, kw, &at)?[0], true),
            "Pm" => (m.metallic, exact_metal) = (nums::<1>(&line, kw, &at)?[0], true),
            _ => {}
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use polyforge_mesh::{M4, prim};

    fn doc() -> Doc {
        let mut cube = prim::cube(2.0);
        cube.faces[1].mat = 1;
        cube.faces[1].smooth = true;
        let mut plane = prim::plane(2.0);
        plane.faces[0].uv = vec![V2::new(0., 0.), V2::new(1., 0.), V2::new(1., 1.), V2::new(0., 1.)];
        plane.edges.push([0, 3]);
        let red = Material {
            name: "Red Paint".into(),
            base_color: [0.8, 0.1, 0.1, 0.5],
            metallic: 0.25,
            roughness: 0.3,
            emission: [1.0, 0.5, 0.0],
            emission_strength: 4.0,
        };
        Doc {
            objects: vec![
                Object { name: "Cube".into(), mesh: cube, matrix: M4::from_translation(V3::new(0., 0., 1.)), materials: vec![0, 1], ..Default::default() },
                Object { name: "Plane".into(), mesh: plane, matrix: M4::from_scale(V3::new(-1., 1., 1.)), materials: vec![], ..Default::default() },
            ],
            materials: vec![red, Material { name: "Red Paint".into(), ..Default::default() }],
            ..Default::default()
        }
    }

    #[test]
    fn round_trip_keeps_objects_positions_materials_uvs() {
        let d = doc();
        let (obj, mtl) = write_obj(&d, "scene.mtl");
        assert!(obj.contains("mtllib scene.mtl\no Cube\n"));
        assert!(obj.contains("usemtl Red Paint.001") && mtl.contains("newmtl Red Paint.001"), "duplicate names made unique");
        assert!(obj.contains("v 1 2 -1\n"), "baked and converted to Y up: {obj}");
        let back = read_obj(&obj, Some(&mtl)).unwrap();
        assert_eq!(back.objects.len(), 2);
        let (c, p) = (&back.objects[0], &back.objects[1]);
        assert_eq!((c.name.as_str(), c.mesh.verts.len(), c.mesh.faces.len()), ("Cube", 8, 6));
        assert_eq!(c.mesh.verts[6], V3::new(1., 1., 2.), "back in Z up with the transform baked");
        assert!(c.mesh.signed_volume() > 0.0, "winding kept");
        assert_eq!(back.materials[c.materials[c.mesh.faces[1].mat]].name, "Red Paint.001");
        assert!(c.mesh.faces[1].smooth && !c.mesh.faces[0].smooth);
        let red = &back.materials[c.materials[c.mesh.faces[0].mat]];
        assert_eq!((red.base_color, red.metallic, red.roughness), ([0.8, 0.1, 0.1, 0.5], 0.25, 0.3));
        assert_eq!((red.emission, red.emission_strength), ([1.0, 0.5, 0.0], 4.0));
        assert_eq!(p.mesh.faces[0].uv.len(), 4);
        assert!(p.mesh.face_normal(0).z > 0.0, "mirrored object flipped back to face up");
        assert_eq!(p.mesh.edges.len(), 1, "wire edge kept");
        assert_eq!(back.materials[p.materials[0]].name, "Default", "slotless faces get the default");
        p.mesh.validate().unwrap();
    }

    #[test]
    fn reads_index_forms_groups_and_messy_text() {
        let text = "# comment\r\nmtllib x.mtl\r\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 \\\n 0\nvt 0 0\nvt 1 0\nvt 1 1\nvn 0 0 1\n\n\
                    o First\ng First_mat\nusemtl Shiny\nf 1/1 2/2/1 3/3/1\ng Second\ns 1\nf -4//1 -2//1 -1//1\nf 1 1 2\n";
        let d = read_obj(text, Some("newmtl Shiny\nNs 90\nKd 0.1 0.2 0.3\nillum 3\n")).unwrap();
        assert_eq!(d.objects.iter().map(|o| o.name.as_str()).collect::<Vec<_>>(), ["First", "Second"]);
        let (a, b) = (&d.objects[0], &d.objects[1]);
        assert_eq!((a.mesh.verts.len(), b.mesh.verts.len()), (3, 3), "each object compacts its vertices");
        assert_eq!(a.mesh.faces[0].uv[2], V2::new(1., 1.));
        assert_eq!(b.mesh.verts[2], V3::new(0., 0., 1.), "Y up (0, 1, 0) is Z up");
        assert!(b.mesh.faces[0].smooth && b.mesh.faces[0].uv.is_empty());
        assert_eq!(b.mesh.faces.len(), 1, "degenerate face dropped");
        let shiny = &d.materials[a.materials[0]];
        assert!((shiny.roughness - 0.7).abs() < 1e-9 && shiny.metallic == 1.0, "Blender's Ns and illum");
        assert_eq!(d.materials[b.materials[0]].base_color, [0.1, 0.2, 0.3, 1.0], "usemtl carries over");
    }

    #[test]
    fn errors_name_the_line() {
        let err = |obj: &str, mtl: Option<&str>| read_obj(obj, mtl).err().expect("should fail");
        let e = err("v 0 0 0\nv 1 0 0\nf 1 2 3\n", None);
        assert!(e.contains("line 3") && e.contains("vertex index 3"), "{e}");
        let e = err("v 0 zero 0\n", None);
        assert!(e.contains("line 1") && e.contains("'zero'"), "{e}");
        let e = err("v 0 0 0\nf 0 1 1\n", None);
        assert!(e.contains("index 0"), "{e}");
        let e = err("", Some("newmtl a\nKd 1 x 1\n"));
        assert!(e.starts_with("MTL line 2"), "{e}");
        assert!(read_obj("", None).unwrap().objects.is_empty());
    }
}
