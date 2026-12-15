//! PLY: ASCII out; ASCII or binary in, keeping vertex positions and faces.

use std::fmt::Write;

use polyforge_mesh::{M4, Mesh, V3};

use crate::{Doc, Object, Result, baked, clean_ring};

/// ASCII PLY of every object, transforms baked in.
pub fn write_ply(doc: &Doc) -> Vec<u8> {
    let meshes: Vec<Mesh> = (0..doc.objects.len()).map(|k| baked(doc, k, &M4::IDENTITY)).collect();
    let nv: usize = meshes.iter().map(|m| m.verts.len()).sum();
    let nf: usize = meshes.iter().map(|m| m.faces.len()).sum();
    let count = if meshes.iter().flat_map(|m| &m.faces).any(|f| f.len() > 255) { "int" } else { "uchar" };
    let mut s = format!(
        "ply\nformat ascii 1.0\ncomment polyforge\nelement vertex {nv}\nproperty float x\nproperty float y\nproperty float z\n\
         element face {nf}\nproperty list {count} int vertex_indices\nend_header\n"
    );
    for p in meshes.iter().flat_map(|m| &m.verts) {
        writeln!(s, "{} {} {}", p.x, p.y, p.z).unwrap();
    }
    let mut base = 0;
    for m in &meshes {
        for f in &m.faces {
            write!(s, "{}", f.len()).unwrap();
            f.verts.iter().for_each(|v| write!(s, " {}", base + v).unwrap());
            s.push('\n');
        }
        base += m.verts.len();
    }
    s.into_bytes()
}

#[derive(Clone, Copy)]
enum Ty {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    F32,
    F64,
}

impl Ty {
    fn parse(s: &str) -> Option<Ty> {
        Some(match s {
            "char" | "int8" => Ty::I8,
            "uchar" | "uint8" => Ty::U8,
            "short" | "int16" => Ty::I16,
            "ushort" | "uint16" => Ty::U16,
            "int" | "int32" => Ty::I32,
            "uint" | "uint32" => Ty::U32,
            "float" | "float32" => Ty::F32,
            "double" | "float64" => Ty::F64,
            _ => return None,
        })
    }
}

struct Prop {
    name: String,
    ty: Ty,
    /// Type of the item count, for list properties.
    list: Option<Ty>,
}

struct Element {
    name: String,
    count: usize,
    props: Vec<Prop>,
}

/// Where values come from: whitespace-separated text, or packed binary.
enum Src<'a> {
    Text(std::str::SplitAsciiWhitespace<'a>),
    Bin { data: &'a [u8], pos: usize, le: bool },
}

impl Src<'_> {
    fn read(&mut self, ty: Ty) -> Option<f64> {
        match self {
            Src::Text(it) => it.next()?.parse().ok(),
            Src::Bin { data, pos, le } => {
                let n = match ty {
                    Ty::I8 | Ty::U8 => 1,
                    Ty::I16 | Ty::U16 => 2,
                    Ty::I32 | Ty::U32 | Ty::F32 => 4,
                    Ty::F64 => 8,
                };
                let mut b = [0u8; 8];
                b[..n].copy_from_slice(data.get(*pos..*pos + n)?);
                *pos += n;
                if !*le {
                    b[..n].reverse();
                }
                Some(match ty {
                    Ty::I8 => b[0] as i8 as f64,
                    Ty::U8 => b[0] as f64,
                    Ty::I16 => i16::from_le_bytes([b[0], b[1]]) as f64,
                    Ty::U16 => u16::from_le_bytes([b[0], b[1]]) as f64,
                    Ty::I32 => i32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
                    Ty::U32 => u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
                    Ty::F32 => f32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
                    Ty::F64 => f64::from_le_bytes(b),
                })
            }
        }
    }
}

/// ASCII or binary little-endian PLY with vertex positions and face lists.
pub fn read_ply(bytes: &[u8]) -> Result<Doc> {
    let end = bytes.windows(10).position(|w| w == b"end_header").ok_or("PLY: no 'end_header' line")?;
    let header = std::str::from_utf8(&bytes[..end]).map_err(|_| "PLY: header is not text")?;
    let mut data = end + 10;
    data += bytes[data..].iter().take_while(|&&b| b == b'\r').count();
    if bytes.get(data) == Some(&b'\n') {
        data += 1;
    }
    let mut lines = header.lines().map(str::trim);
    if lines.next() != Some("ply") {
        return Err("PLY: file doesn't start with 'ply'".into());
    }
    let (mut format, mut elems) = (None, Vec::<Element>::new());
    for (i, line) in lines.enumerate() {
        let at = |msg: &str| format!("PLY header line {}: {msg}: '{line}'", i + 2);
        let w: Vec<&str> = line.split_whitespace().collect();
        match w[..] {
            ["format", f, _] => format = Some(f),
            ["element", name, n] => {
                elems.push(Element { name: name.into(), count: n.parse().map_err(|_| at("bad count"))?, props: vec![] })
            }
            ["property", "list", c, t, name] => {
                let (Some(c), Some(t)) = (Ty::parse(c), Ty::parse(t)) else { return Err(at("unknown type")) };
                elems.last_mut().ok_or_else(|| at("property before any element"))?.props.push(Prop {
                    name: name.into(),
                    ty: t,
                    list: Some(c),
                });
            }
            ["property", t, name] => {
                let t = Ty::parse(t).ok_or_else(|| at("unknown type"))?;
                elems.last_mut().ok_or_else(|| at("property before any element"))?.props.push(Prop {
                    name: name.into(),
                    ty: t,
                    list: None,
                });
            }
            [] | ["comment", ..] | ["obj_info", ..] => {}
            _ => return Err(at("unexpected header line")),
        }
    }
    let mut src = match format {
        Some("ascii") => {
            Src::Text(std::str::from_utf8(&bytes[data..]).map_err(|_| "PLY: ASCII data is not text")?.split_ascii_whitespace())
        }
        Some("binary_little_endian") => Src::Bin { data: &bytes[data..], pos: 0, le: true },
        Some("binary_big_endian") => Src::Bin { data: &bytes[data..], pos: 0, le: false },
        f => return Err(format!("PLY: unsupported format {f:?} (ascii, binary_little_endian or binary_big_endian)")),
    };
    let mut mesh = Mesh::new();
    let mut faces: Vec<Vec<f64>> = vec![];
    for el in &elems {
        let find = |n: &str| el.props.iter().position(|p| p.name == n);
        let xyz = [find("x"), find("y"), find("z")];
        let list = find("vertex_indices").or_else(|| find("vertex_index"));
        if el.name == "vertex" && xyz.contains(&None) {
            return Err("PLY: element 'vertex' lacks x, y or z".into());
        }
        // An element without properties holds no data, whatever its count.
        for i in (0..el.count).take_while(|_| !el.props.is_empty()) {
            let short = || format!("PLY: data ends early, in element '{}' #{i}", el.name);
            let mut p = [0.0; 3];
            for (k, prop) in el.props.iter().enumerate() {
                let n = match prop.list {
                    Some(c) => src.read(c).ok_or_else(short)?,
                    None => 1.0,
                };
                if n.fract() != 0.0 || !(0.0..=1e7).contains(&n) {
                    return Err(format!("PLY: element '{}' #{i}: bad list length {n}", el.name));
                }
                let vals = (0..n as usize).map(|_| src.read(prop.ty)).collect::<Option<Vec<f64>>>().ok_or_else(short)?;
                match (el.name.as_str(), xyz.iter().position(|&x| x == Some(k))) {
                    ("vertex", Some(axis)) => p[axis] = vals.first().copied().unwrap_or(f64::NAN),
                    ("face", _) if Some(k) == list => faces.push(vals),
                    _ => {}
                }
            }
            if el.name == "vertex" {
                let p = V3::from_array(p);
                if !p.is_finite() {
                    return Err(format!("PLY: vertex {i} is not finite: {p}"));
                }
                mesh.add_vert(p);
            }
        }
    }
    let n = mesh.verts.len();
    for (i, f) in faces.into_iter().enumerate() {
        let bad = f.iter().find(|&&v| v.fract() != 0.0 || v < 0.0 || v >= n as f64);
        if let Some(v) = bad {
            return Err(format!("PLY: face {i} uses vertex {v}, but there are {n} vertices"));
        }
        if let Some(ring) = clean_ring(f.iter().map(|&v| (v as usize, Default::default())).collect()) {
            mesh.add_face(ring.into_iter().map(|c| c.0).collect());
        }
    }
    Ok(Doc { objects: vec![Object { name: "PLY".into(), mesh, matrix: M4::IDENTITY, materials: vec![], ..Default::default() }], ..Default::default() })
}

#[cfg(test)]
mod tests {
    use super::*;
    use polyforge_mesh::prim;

    #[test]
    fn ascii_round_trip_merges_objects_with_transforms() {
        let a = Object { name: "a".into(), mesh: prim::cube(2.0), matrix: M4::IDENTITY, materials: vec![], ..Default::default() };
        let b = Object { name: "b".into(), mesh: prim::plane(1.0), matrix: M4::from_translation(V3::new(5., 0., 0.)), materials: vec![], ..Default::default() };
        let d = read_ply(&write_ply(&Doc { objects: vec![a, b], materials: vec![], ..Default::default() })).unwrap();
        let m = &d.objects[0].mesh;
        assert_eq!((m.verts.len(), m.faces.len()), (12, 7));
        assert_eq!(m.faces[6].verts, vec![8, 9, 11, 10]);
        assert_eq!(m.verts[8], V3::new(4.5, -0.5, 0.0));
        assert_eq!(m.faces[0].verts, prim::cube(2.0).faces[0].verts);
    }

    #[test]
    fn binary_with_extra_properties_and_list_types() {
        let mut b = b"ply\r\nformat binary_little_endian 1.0\r\nelement vertex 3\r\nproperty double x\r\nproperty double y\r\nproperty double z\r\n\
                      property uchar red\r\nelement face 1\r\nproperty uint flags\r\nproperty list int uint vertex_indices\r\nend_header\r\n"
            .to_vec();
        for (i, p) in [[0.0f64, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.5]].iter().enumerate() {
            p.iter().for_each(|c| b.extend(c.to_le_bytes()));
            b.push(i as u8);
        }
        b.extend(7u32.to_le_bytes());
        b.extend(3i32.to_le_bytes());
        [0u32, 1, 2].iter().for_each(|v| b.extend(v.to_le_bytes()));
        let m = &read_ply(&b).unwrap().objects[0].mesh;
        assert_eq!(m.verts[2], V3::new(0.0, 1.0, 0.5));
        assert_eq!(m.faces[0].verts, vec![0, 1, 2]);
        let err = |b: &[u8]| read_ply(b).err().expect("should fail");
        assert!(err(&b[..b.len() - 2]).contains("element 'face' #0"));
        assert!(err(b"ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nend_header\n1\n").contains("lacks"));
        assert!(err(b"ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n0 0 0\n3 0 1 2\n").contains("face 0 uses vertex 1"));
        assert!(err(b"PLY").contains("end_header"));
        let empty = b"ply\nformat ascii 1.0\nelement junk 99999999999999\nelement vertex 0\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
        assert_eq!(read_ply(empty).unwrap().objects[0].mesh.verts.len(), 0, "no data, no spin");
    }
}
