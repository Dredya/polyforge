//! glTF 2.0: GLB out; GLB or glTF JSON with embedded (data: URI) buffers in.

use std::collections::{BTreeMap, HashMap};

use polyforge_mesh::{Face, M4, Material, Mesh, Quat, V2, V3, geom};
use serde_json::{Value, json};

use crate::{Doc, FROM_Y_UP, Object, Result, TO_Y_UP, clean_ring, slot_material};

const ARRAY_BUFFER: usize = 34962;
const ELEMENT_ARRAY_BUFFER: usize = 34963;
const UNSIGNED_INT: usize = 5125;
const FLOAT: usize = 5126;
const EMISSIVE_STRENGTH: &str = "KHR_materials_emissive_strength";

/// The binary chunk with the buffer views and accessors that describe it.
#[derive(Default)]
struct Bin {
    data: Vec<u8>,
    views: Vec<Value>,
    accessors: Vec<Value>,
}

impl Bin {
    /// Appends `bytes` as a buffer view with one accessor over it; returns the accessor.
    fn push(&mut self, bytes: Vec<u8>, target: usize, mut acc: Value) -> usize {
        self.data.resize(self.data.len().next_multiple_of(4), 0);
        self.views.push(json!({"buffer": 0, "byteOffset": self.data.len(), "byteLength": bytes.len(), "target": target}));
        self.data.extend(bytes);
        acc["bufferView"] = json!(self.views.len() - 1);
        self.accessors.push(acc);
        self.accessors.len() - 1
    }

    fn floats<const N: usize>(&mut self, vals: &[[f32; N]], ty: &str, bounds: bool) -> usize {
        let mut acc = json!({"componentType": FLOAT, "count": vals.len(), "type": ty});
        if bounds {
            let lo: [f32; N] = std::array::from_fn(|i| vals.iter().map(|v| v[i]).fold(f32::INFINITY, f32::min));
            let hi: [f32; N] = std::array::from_fn(|i| vals.iter().map(|v| v[i]).fold(f32::NEG_INFINITY, f32::max));
            (acc["min"], acc["max"]) = (json!(lo.to_vec()), json!(hi.to_vec()));
        }
        self.push(vals.iter().flatten().flat_map(|v| v.to_le_bytes()).collect(), ARRAY_BUFFER, acc)
    }
}

/// One glTF primitive being built: corners deduplicated by (vertex, normal, uv).
#[derive(Default)]
struct Prim {
    pos: Vec<[f32; 3]>,
    nor: Vec<[f32; 3]>,
    uv: Vec<[f32; 2]>,
    indices: Vec<u32>,
    ids: HashMap<(usize, [u64; 3], [u64; 2]), u32>,
}

impl Prim {
    fn corner(&mut self, v: usize, p: V3, n: V3, uv: V2) -> u32 {
        let key = (v, n.to_array().map(f64::to_bits), uv.to_array().map(f64::to_bits));
        *self.ids.entry(key).or_insert_with(|| {
            self.pos.push(TO_Y_UP.transform_point3(p).to_array().map(|c| c as f32));
            self.nor.push(TO_Y_UP.transform_vector3(n).to_array().map(|c| c as f32));
            self.uv.push([uv.x as f32, (1.0 - uv.y) as f32]);
            self.pos.len() as u32 - 1
        })
    }
}

fn material_json(m: &Material) -> Value {
    let unit = |v: f64| v.clamp(0.0, 1.0);
    let e = m.emission.map(|c| c * m.emission_strength);
    let peak = e.iter().copied().fold(0.0, f64::max);
    let mut v = json!({
        "name": m.name,
        "pbrMetallicRoughness": {"baseColorFactor": m.base_color.map(unit), "metallicFactor": unit(m.metallic), "roughnessFactor": unit(m.roughness)},
        "doubleSided": true,
    });
    if peak > 0.0 {
        // Factors stop at 1; the extension carries the rest of a strong emission.
        v["emissiveFactor"] = json!(e.map(|c| unit(c / peak.max(1.0))));
        if peak > 1.0 {
            v["extensions"] = json!({EMISSIVE_STRENGTH: {"emissiveStrength": peak}});
        }
    }
    if m.base_color[3] < 1.0 {
        v["alphaMode"] = json!("BLEND");
    }
    v
}

/// glTF 2.0 binary with PBR materials, one node per object.
pub fn write_glb(doc: &Doc) -> Vec<u8> {
    let mut bin = Bin::default();
    let mut materials: Vec<Value> = doc.materials.iter().map(material_json).collect();
    let mut default = None;
    let (mut nodes, mut meshes) = (vec![], vec![]);
    for o in &doc.objects {
        let m = &o.mesh;
        let face_n: Vec<V3> = (0..m.faces.len()).map(|f| m.face_normal(f)).collect();
        // hard edges (flat faces, sharp marks) split the normals, as Blender exports them
        let corner_n = m.corner_normals();
        let uvs = m.has_uvs();
        let mut prims: BTreeMap<usize, Prim> = BTreeMap::new();
        for (fi, f) in m.faces.iter().enumerate().filter(|(fi, f)| f.len() >= 3 && face_n[*fi] != V3::ZERO) {
            let prim = prims.entry(f.mat).or_default();
            let ids: Vec<u32> = (0..f.len())
                .map(|c| {
                    let v = f.verts[c];
                    prim.corner(v, m.verts[v], corner_n[fi][c], if uvs { f.uv[c] } else { V2::ZERO })
                })
                .collect();
            let tris = geom::triangulate(&f.verts.iter().map(|&v| m.verts[v]).collect::<Vec<_>>());
            prim.indices.extend(tris.iter().flat_map(|t| t.map(|i| ids[i])));
        }
        // shortcut: wire edges are not written (they'd need a LINES primitive); add one when
        // agents export wire-only meshes.
        let mut node = json!({"name": o.name});
        let matrix = TO_Y_UP * o.matrix * FROM_Y_UP;
        if matrix != M4::IDENTITY {
            node["matrix"] = json!(matrix.to_cols_array());
        }
        if !prims.is_empty() {
            let primitives: Vec<Value> = prims
                .into_iter()
                .map(|(slot, p)| {
                    let material = slot_material(doc, o, slot).unwrap_or_else(|| {
                        *default.get_or_insert_with(|| {
                            materials.push(material_json(&Material { name: "Default".into(), ..Default::default() }));
                            materials.len() - 1
                        })
                    });
                    let mut attributes = json!({"POSITION": bin.floats(&p.pos, "VEC3", true), "NORMAL": bin.floats(&p.nor, "VEC3", false)});
                    if uvs {
                        attributes["TEXCOORD_0"] = json!(bin.floats(&p.uv, "VEC2", false));
                    }
                    let idx = json!({"componentType": UNSIGNED_INT, "count": p.indices.len(), "type": "SCALAR"});
                    let indices = bin.push(p.indices.iter().flat_map(|i| i.to_le_bytes()).collect(), ELEMENT_ARRAY_BUFFER, idx);
                    json!({"attributes": attributes, "indices": indices, "material": material})
                })
                .collect();
            node["mesh"] = json!(meshes.len());
            meshes.push(json!({"name": o.name, "primitives": primitives}));
        }
        nodes.push(node);
    }
    let mut root = json!({"asset": {"version": "2.0", "generator": "polyforge"}, "scene": 0, "scenes": [{}]});
    // glTF arrays may not be empty, so absent parts are left out.
    if !nodes.is_empty() {
        root["scenes"][0]["nodes"] = json!((0..nodes.len()).collect::<Vec<_>>());
        root["nodes"] = json!(nodes);
    }
    if !meshes.is_empty() {
        root["meshes"] = json!(meshes);
        root["accessors"] = json!(bin.accessors);
        root["bufferViews"] = json!(bin.views);
        root["buffers"] = json!([{"byteLength": bin.data.len()}]);
    }
    if materials.iter().any(|m| m.get("extensions").is_some()) {
        root["extensionsUsed"] = json!([EMISSIVE_STRENGTH]);
    }
    if !materials.is_empty() {
        root["materials"] = json!(materials);
    }
    glb(root.to_string().into_bytes(), bin.data)
}

/// Packs JSON and binary chunks into a GLB container, each padded to 4 bytes.
fn glb(mut json: Vec<u8>, mut bin: Vec<u8>) -> Vec<u8> {
    json.resize(json.len().next_multiple_of(4), b' ');
    bin.resize(bin.len().next_multiple_of(4), 0);
    let total = 12 + 8 + json.len() + if bin.is_empty() { 0 } else { 8 + bin.len() };
    let mut out = Vec::with_capacity(total);
    for (part, kind) in [(&json, b"JSON"), (&bin, b"BIN\0")] {
        if out.is_empty() {
            out.extend(b"glTF");
            out.extend(2u32.to_le_bytes());
            out.extend((total as u32).to_le_bytes());
        }
        if !part.is_empty() {
            out.extend((part.len() as u32).to_le_bytes());
            out.extend(kind);
            out.extend(part.iter());
        }
    }
    out
}

/// The JSON and BIN chunks of a GLB file.
fn parse_glb(b: &[u8]) -> Result<(&[u8], Option<&[u8]>)> {
    let u32_at = |o: usize| b.get(o..o + 4).map(|s| u32::from_le_bytes([s[0], s[1], s[2], s[3]]) as usize);
    let (Some(version), Some(total)) = (u32_at(4), u32_at(8)) else { return Err("GLB: truncated 12-byte header".into()) };
    if version != 2 {
        return Err(format!("GLB: version {version}; only glTF 2 is supported"));
    }
    if total > b.len() {
        return Err(format!("GLB: header says {total} bytes but the file has {}", b.len()));
    }
    let (mut pos, mut json, mut bin) = (12, None, None);
    while pos + 8 <= total {
        let len = u32_at(pos).unwrap_or(0);
        let body = b.get(pos + 8..pos + 8 + len).ok_or_else(|| format!("GLB: chunk at byte {pos} ({len} bytes) runs past the end"))?;
        match &b[pos + 4..pos + 8] {
            b"JSON" => json = json.or(Some(body)),
            b"BIN\0" => bin = bin.or(Some(body)),
            _ => {} // unknown chunks are skipped, as the spec asks
        }
        pos += 8 + len;
    }
    Ok((json.ok_or("GLB: no JSON chunk")?, bin))
}

/// Standard or URL-safe base64, padding and whitespace allowed.
fn base64(s: &str) -> Option<Vec<u8>> {
    let mut out = Vec::with_capacity(s.len() / 4 * 3);
    let (mut acc, mut bits) = (0u32, 0);
    for c in s.bytes() {
        let v = match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' | b'-' => 62,
            b'/' | b'_' => 63,
            b'=' => break,
            c if c.is_ascii_whitespace() => continue,
            _ => return None,
        };
        acc = (acc << 6 | v as u32) & 0xFFFF;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((acc >> bits) as u8);
        }
    }
    Some(out)
}

/// A parsed glTF document and its buffers.
struct Gltf<'a> {
    root: Value,
    buffers: Vec<std::borrow::Cow<'a, [u8]>>,
}

fn floats<const N: usize>(v: &Value) -> Option<[f64; N]> {
    let a = v.as_array().filter(|a| a.len() == N)?;
    let out: [f64; N] = std::array::from_fn(|i| a[i].as_f64().unwrap_or(f64::NAN));
    out.iter().all(|x| x.is_finite()).then_some(out)
}

fn index(v: &Value) -> Option<usize> {
    v.as_u64().map(|i| i as usize)
}

impl Gltf<'_> {
    /// Values of accessor `a` as `n`-component elements (`n` checked against its type).
    fn accessor(&self, a: usize, n: usize, ctx: &str) -> Result<Vec<f64>> {
        let at = |msg: String| format!("glTF accessor {a} ({ctx}): {msg}");
        let acc = &self.root["accessors"][a];
        if !acc.is_object() {
            return Err(at("doesn't exist".into()));
        }
        if acc.get("sparse").is_some() {
            return Err(at("sparse accessors are not supported".into()));
        }
        let comps = match acc["type"].as_str() {
            Some("SCALAR") => 1,
            Some("VEC2") => 2,
            Some("VEC3") => 3,
            Some("VEC4") => 4,
            t => return Err(at(format!("type {t:?} is not supported here"))),
        };
        if comps != n {
            return Err(at(format!("has {comps} components per element, expected {n}")));
        }
        let norm = acc["normalized"].as_bool().unwrap_or(false);
        type Read = fn(&[u8], bool) -> f64;
        let (size, read): (usize, Read) = match acc["componentType"].as_u64() {
            Some(5120) => (1, |b, nm| b[0] as i8 as f64 / if nm { 127.0 } else { 1.0 }),
            Some(5121) => (1, |b, nm| b[0] as f64 / if nm { 255.0 } else { 1.0 }),
            Some(5122) => (2, |b, nm| i16::from_le_bytes([b[0], b[1]]) as f64 / if nm { 32767.0 } else { 1.0 }),
            Some(5123) => (2, |b, nm| u16::from_le_bytes([b[0], b[1]]) as f64 / if nm { 65535.0 } else { 1.0 }),
            Some(5125) => (4, |b, _| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64),
            Some(5126) => (4, |b, _| f32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64),
            t => return Err(at(format!("component type {t:?} is not supported"))),
        };
        let count = index(&acc["count"]).ok_or_else(|| at("no count".into()))?;
        let Some(view_i) = index(&acc["bufferView"]) else {
            // No buffer view means all zeros.
            return if count <= 1 << 24 { Ok(vec![0.0; count * n]) } else { Err(at(format!("count {count} is too large"))) };
        };
        let view = &self.root["bufferViews"][view_i];
        let buf = index(&view["buffer"])
            .and_then(|b| self.buffers.get(b))
            .ok_or_else(|| at(format!("buffer view {view_i} or its buffer is missing")))?;
        let (vo, vl) = (index(&view["byteOffset"]).unwrap_or(0), index(&view["byteLength"]).unwrap_or(0));
        let data = buf.get(vo..vo.saturating_add(vl)).ok_or_else(|| at(format!("buffer view {view_i} runs past its buffer")))?;
        let elem = size * n;
        let stride = index(&view["byteStride"]).unwrap_or(elem).max(elem);
        let ao = index(&acc["byteOffset"]).unwrap_or(0);
        let need = if count == 0 {
            Some(0)
        } else {
            stride.checked_mul(count - 1).and_then(|x| x.checked_add(ao)).and_then(|x| x.checked_add(elem))
        };
        if need.is_none_or(|need| need > data.len()) {
            return Err(at(format!("{count} elements run past buffer view {view_i} ({} bytes)", data.len())));
        }
        Ok((0..count).flat_map(|i| (0..n).map(move |c| ao + i * stride + c * size)).map(|o| read(&data[o..], norm)).collect())
    }

    fn material(&self, v: &Value) -> Material {
        let pbr = &v["pbrMetallicRoughness"];
        // Missing values take glTF's defaults, not Blender's.
        let mut base = floats::<4>(&pbr["baseColorFactor"]).unwrap_or([1.0; 4]);
        if v["alphaMode"].as_str().unwrap_or("OPAQUE") == "OPAQUE" {
            base[3] = 1.0;
        }
        let emission = floats::<3>(&v["emissiveFactor"]).unwrap_or([0.0; 3]);
        let strength = v["extensions"][EMISSIVE_STRENGTH]["emissiveStrength"].as_f64();
        Material {
            name: v["name"].as_str().unwrap_or("Material").into(),
            base_color: base,
            metallic: pbr["metallicFactor"].as_f64().unwrap_or(1.0),
            roughness: pbr["roughnessFactor"].as_f64().unwrap_or(1.0),
            emission,
            emission_strength: strength.unwrap_or(if emission == [0.0; 3] { 0.0 } else { 1.0 }),
        }
    }

    /// The object for mesh `mi` instanced by a node, its vertices welded by position.
    fn object(&self, mi: usize, name: &str, matrix: M4, doc_mats: usize) -> Result<Object> {
        let mesh = &self.root["meshes"][mi];
        let prims = mesh["primitives"].as_array().ok_or_else(|| format!("glTF mesh {mi} ('{name}') has no primitives"))?;
        let (mut m, mut weld) = (Mesh::new(), HashMap::<[u64; 3], usize>::new());
        let (mut slots, mut slot_of) = (vec![], HashMap::new());
        for (pi, prim) in prims.iter().enumerate() {
            if prim["mode"].as_u64().unwrap_or(4) != 4 {
                continue; // points and lines
            }
            let ctx = format!("mesh '{name}' primitive {pi}");
            let attr = |k: &str| index(&prim["attributes"][k]);
            let pos = self.accessor(attr("POSITION").ok_or_else(|| format!("glTF {ctx}: no POSITION"))?, 3, &format!("{ctx} POSITION"))?;
            let count = pos.len() / 3;
            let uv =
                attr("TEXCOORD_0").map(|a| self.accessor(a, 2, &format!("{ctx} TEXCOORD_0"))).transpose()?.filter(|u| u.len() == count * 2);
            let nor = attr("NORMAL").map(|a| self.accessor(a, 3, &format!("{ctx} NORMAL"))).transpose()?.filter(|n| n.len() == count * 3);
            let idx: Vec<usize> = match index(&prim["indices"]) {
                Some(a) => self.accessor(a, 1, &format!("{ctx} indices"))?.into_iter().map(|i| i as usize).collect(),
                None => (0..count).collect(),
            };
            if let Some(bad) = idx.iter().find(|&&i| i >= count) {
                return Err(format!("glTF {ctx}: index {bad} out of range ({count} vertices)"));
            }
            let mat = index(&prim["material"]);
            if let Some(bad) = mat.filter(|&i| i >= doc_mats) {
                return Err(format!("glTF {ctx}: material {bad} doesn't exist"));
            }
            // Faces without a material point one past the last slot (a missing slot).
            let slot = mat.map_or(usize::MAX, |i| {
                *slot_of.entry(i).or_insert_with(|| {
                    slots.push(i);
                    slots.len() - 1
                })
            });
            for t in idx.as_chunks::<3>().0 {
                let p = |c: usize| FROM_Y_UP.transform_point3(V3::new(pos[3 * c], pos[3 * c + 1], pos[3 * c + 2]));
                let mut vid = |c: usize| *weld.entry((p(c) + V3::ZERO).to_array().map(f64::to_bits)).or_insert_with(|| m.add_vert(p(c)));
                let uv_of = |c: usize| uv.as_ref().map_or(V2::ZERO, |u| V2::new(u[2 * c], 1.0 - u[2 * c + 1]));
                let Some(ring) = clean_ring(t.iter().map(|&c| (vid(c), uv_of(c))).collect()) else { continue };
                let smooth = nor.as_ref().is_some_and(|n| {
                    let nv = |c: usize| V3::new(n[3 * c], n[3 * c + 1], n[3 * c + 2]);
                    !(nv(t[0]).abs_diff_eq(nv(t[1]), 1e-5) && nv(t[0]).abs_diff_eq(nv(t[2]), 1e-5))
                });
                let face_uv = if uv.is_some() { ring.iter().map(|c| c.1).collect() } else { vec![] };
                m.faces.push(Face { verts: ring.iter().map(|c| c.0).collect(), mat: slot, smooth, uv: face_uv });
            }
        }
        let missing = slots.len();
        m.faces.iter_mut().filter(|f| f.mat == usize::MAX).for_each(|f| f.mat = missing);
        Ok(Object { name: name.into(), mesh: m, matrix: FROM_Y_UP * matrix * TO_Y_UP, materials: slots })
    }
}

fn local_matrix(n: &Value) -> M4 {
    if let Some(m) = floats::<16>(&n["matrix"]) {
        return M4::from_cols_array(&m);
    }
    let t = floats::<3>(&n["translation"]).unwrap_or([0.0; 3]);
    let s = floats::<3>(&n["scale"]).unwrap_or([1.0; 3]);
    let [x, y, z, w] = floats::<4>(&n["rotation"]).unwrap_or([0.0, 0.0, 0.0, 1.0]);
    let q = Quat::from_xyzw(x, y, z, w);
    let q = if q.length_squared() > 1e-24 { q.normalize() } else { Quat::IDENTITY };
    M4::from_scale_rotation_translation(V3::from_array(s), q, V3::from_array(t))
}

/// GLB, or glTF JSON whose buffers are embedded data URIs.
pub fn read_gltf(bytes: &[u8]) -> Result<Doc> {
    let (json, bin) = if bytes.starts_with(b"glTF") { parse_glb(bytes)? } else { (bytes, None) };
    let root: Value = serde_json::from_slice(json).map_err(|e| format!("glTF: invalid JSON: {e}"))?;
    let mut buffers = vec![];
    for (i, b) in root["buffers"].as_array().into_iter().flatten().enumerate() {
        buffers.push(match b["uri"].as_str() {
            Some(uri) if uri.starts_with("data:") => {
                let data = uri.split_once(";base64,").map(|(_, d)| d).ok_or_else(|| format!("glTF buffer {i}: data URI is not base64"))?;
                base64(data).ok_or_else(|| format!("glTF buffer {i}: invalid base64"))?.into()
            }
            Some(uri) => {
                return Err(format!("glTF buffer {i} refers to the external file '{uri}'; only GLB or embedded data: URIs can be read"));
            }
            None => bin.filter(|_| i == 0).ok_or_else(|| format!("glTF buffer {i} has no data (no uri and no GLB BIN chunk)"))?.into(),
        });
    }
    let g = Gltf { root, buffers };
    let mut doc = Doc { objects: vec![], materials: g.root["materials"].as_array().into_iter().flatten().map(|m| g.material(m)).collect() };
    let nodes = g.root["nodes"].as_array().map_or(&[][..], |a| a);
    let scene = &g.root["scenes"][index(&g.root["scene"]).unwrap_or(0)];
    let roots: Vec<usize> = match scene["nodes"].as_array() {
        Some(r) => r.iter().filter_map(index).collect(),
        // No scene: every node that is nobody's child.
        None => {
            let mut child = vec![false; nodes.len()];
            for c in nodes.iter().flat_map(|n| n["children"].as_array().into_iter().flatten().filter_map(index)) {
                if let Some(f) = child.get_mut(c) {
                    *f = true;
                }
            }
            (0..nodes.len()).filter(|&i| !child[i]).collect()
        }
    };
    let mut seen = vec![false; nodes.len()];
    let mut stack: Vec<(usize, M4)> = roots.into_iter().rev().map(|n| (n, M4::IDENTITY)).collect();
    while let Some((ni, parent)) = stack.pop() {
        let Some(node) = nodes.get(ni).filter(|_| !std::mem::replace(&mut seen[ni], true)) else { continue };
        let world = parent * local_matrix(node);
        if let Some(mi) = index(&node["mesh"]) {
            let name = node["name"].as_str().or(g.root["meshes"][mi]["name"].as_str()).unwrap_or("Object");
            doc.objects.push(g.object(mi, name, world, doc.materials.len())?);
        }
        stack.extend(node["children"].as_array().into_iter().flatten().rev().filter_map(index).map(|c| (c, world)));
    }
    Ok(doc)
}

#[cfg(test)]
mod tests {
    use super::*;
    use polyforge_mesh::prim;

    fn doc() -> Doc {
        let mut cube = prim::cube(2.0);
        cube.faces[1].mat = 1;
        cube.faces[2].mat = 7; // a slot with no material
        let mut sphere = prim::uv_sphere(1.0, 8, 4);
        sphere.faces.iter_mut().for_each(|f| {
            f.smooth = true;
            f.uv = vec![V2::new(0.25, 0.75); f.len()];
        });
        let glow = Material {
            name: "Glow".into(),
            base_color: [0.2, 0.4, 0.6, 0.5],
            metallic: 1.0,
            roughness: 0.2,
            emission: [1.0, 0.5, 0.0],
            emission_strength: 3.0,
        };
        let rot = M4::from_rotation_translation(Quat::from_rotation_z(0.5), V3::new(1.0, 2.0, 3.0));
        Doc {
            objects: vec![
                Object { name: "Cube".into(), mesh: cube, matrix: rot, materials: vec![0, 1] },
                Object { name: "Ball".into(), mesh: sphere, matrix: M4::from_scale(V3::splat(2.0)), materials: vec![1] },
                Object { name: "Empty".into(), mesh: Mesh::new(), matrix: M4::IDENTITY, materials: vec![] },
            ],
            materials: vec![Material::default(), glow],
        }
    }

    #[test]
    fn glb_round_trip() {
        let d = doc();
        let bytes = write_glb(&d);
        assert_eq!(&bytes[..4], b"glTF");
        assert_eq!(u32::from_le_bytes(bytes[8..12].try_into().unwrap()) as usize, bytes.len());
        assert_eq!(bytes.len() % 4, 0);
        let back = read_gltf(&bytes).unwrap();
        assert_eq!(back.objects.len(), 2, "the empty object has no mesh");
        let (c, b) = (&back.objects[0], &back.objects[1]);
        assert_eq!((c.name.as_str(), c.mesh.verts.len(), c.mesh.faces.len()), ("Cube", 8, 12));
        assert!(c.matrix.abs_diff_eq(d.objects[0].matrix, 1e-12), "transform survives the Y-up round trip");
        assert!(c.mesh.verts.iter().all(|p| d.objects[0].mesh.verts.iter().any(|q| p.abs_diff_eq(*q, 1e-6))));
        assert!(c.mesh.signed_volume() > 7.99, "closed and outward after welding");
        let names: Vec<&str> =
            c.mesh.faces.iter().map(|f| c.materials.get(f.mat).map_or("-", |&i| back.materials[i].name.as_str())).collect();
        assert_eq!(names.iter().filter(|n| **n == "Glow").count(), 2);
        assert_eq!(names.iter().filter(|n| **n == "Default").count(), 2, "slot without material gets the default");
        let glow = &back.materials[b.materials[0]];
        assert_eq!((glow.base_color, glow.metallic, glow.roughness), ([0.2, 0.4, 0.6, 0.5], 1.0, 0.2));
        assert!((glow.emission_strength - 3.0).abs() < 1e-9 && glow.emission == [1.0, 0.5, 0.0]);
        assert!(b.mesh.faces.iter().all(|f| f.smooth && f.uv.iter().all(|uv| uv.abs_diff_eq(V2::new(0.25, 0.75), 1e-6))));
        assert_eq!(b.mesh.verts.len(), 26, "uv sphere welded at the poles' split corners too");
        b.mesh.validate().unwrap();
    }

    #[test]
    fn reads_embedded_json_with_strides_and_short_indices() {
        // Positions interleaved with padding (stride 16), u16 indices, a TRS node with a child.
        let mut data = vec![];
        for p in [[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
            p.iter().for_each(|c| data.extend(c.to_le_bytes()));
            data.extend([0xAB; 4]);
        }
        [0u16, 1, 2, 0].iter().for_each(|i| data.extend(i.to_le_bytes()));
        let b64 = {
            const A: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
            data.chunks(3)
                .flat_map(|c| {
                    let n = c.iter().enumerate().fold(0u32, |n, (i, &b)| n | (b as u32) << (16 - 8 * i));
                    (0..4).map(move |k| if k <= c.len() { A[(n >> (18 - 6 * k) & 63) as usize] as char } else { '=' })
                })
                .collect::<String>()
        };
        let json = json!({
            "asset": {"version": "2.0"},
            "buffers": [{"byteLength": data.len(), "uri": format!("data:application/octet-stream;base64,{b64}")}],
            "bufferViews": [{"buffer": 0, "byteLength": 48, "byteStride": 16}, {"buffer": 0, "byteOffset": 48, "byteLength": 6}],
            "accessors": [{"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"}, {"bufferView": 1, "componentType": 5123, "count": 3, "type": "SCALAR"}],
            "meshes": [{"name": "Tri", "primitives": [{"attributes": {"POSITION": 0}, "indices": 1}, {"attributes": {"POSITION": 0}, "mode": 1}]}],
            "nodes": [{"translation": [0.0, 5.0, 0.0], "children": [1]}, {"mesh": 0, "scale": [2.0, 2.0, 2.0]}],
        });
        let d = read_gltf(json.to_string().as_bytes()).unwrap();
        let o = &d.objects[0];
        assert_eq!((o.name.as_str(), o.mesh.faces.len()), ("Tri", 1));
        assert_eq!(o.mesh.verts[2], V3::new(0.0, 0.0, 1.0), "Y up became Z up");
        let world = o.matrix.transform_point3(o.mesh.verts[1]);
        assert!(world.abs_diff_eq(V3::new(2.0, 0.0, 5.0), 1e-12), "{world}");
        assert_eq!(o.materials.len(), 0);
    }

    #[test]
    fn errors_say_what_is_wrong() {
        let err = |b: &[u8]| read_gltf(b).err().expect("should fail");
        assert!(err(b"glTF\x01\0\0\0").contains("truncated"));
        assert!(err(b"{ nope").contains("invalid JSON"));
        let ext = json!({"asset": {"version": "2.0"}, "buffers": [{"byteLength": 4, "uri": "mesh.bin"}]});
        assert!(err(ext.to_string().as_bytes()).contains("external file 'mesh.bin'"));
        let mut bytes = write_glb(&doc());
        let n = bytes.len();
        bytes[8..12].copy_from_slice(&(n as u32 + 4).to_le_bytes());
        assert!(err(&bytes).contains("header says"));
        let bad =
            json!({"asset": {"version": "2.0"}, "meshes": [{"primitives": [{"attributes": {"POSITION": 3}}]}], "nodes": [{"mesh": 0}]});
        assert!(err(bad.to_string().as_bytes()).contains("accessor 3"));
        assert_eq!(base64("aGk=").unwrap(), b"hi");
        assert!(read_gltf(&write_glb(&Doc::default())).unwrap().objects.is_empty());
    }
}
