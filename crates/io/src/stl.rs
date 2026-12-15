//! STL: binary out; ASCII or binary in, corners welded back into shared vertices.

use std::collections::HashMap;

use polyforge_mesh::{M4, Mesh, V3, geom};

use crate::{Doc, Object, Result, baked, clean_ring};

/// Binary STL of every object, transforms baked in.
pub fn write_stl(doc: &Doc) -> Vec<u8> {
    let mut tris: Vec<[V3; 3]> = vec![];
    for k in 0..doc.objects.len() {
        let m = baked(doc, k, &M4::IDENTITY);
        tris.extend(m.triangles().into_iter().map(|(t, _)| t.map(|v| m.verts[v])));
    }
    // The header must not start with "solid", or readers take the file for ASCII.
    let mut out = format!("{:<80}", "binary STL from polyforge").into_bytes();
    out.extend((tris.len() as u32).to_le_bytes());
    for t in &tris {
        for v in [geom::polygon_normal(t), t[0], t[1], t[2]] {
            v.to_array().iter().for_each(|&c| out.extend((c as f32).to_le_bytes()));
        }
        out.extend([0, 0]);
    }
    out
}

/// ASCII or binary STL; coincident corners are merged into shared vertices.
pub fn read_stl(bytes: &[u8]) -> Result<Doc> {
    let count = bytes.get(80..84).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as u64);
    // The size test comes first: binary files may start with "solid" too.
    if let Some(n) = count.filter(|&n| bytes.len() as u64 == 84 + 50 * n) {
        let mut w = Welder::new("STL");
        for (i, rec) in bytes[84..].as_chunks::<50>().0.iter().enumerate().take(n as usize) {
            let f = |k: usize| f32::from_le_bytes([rec[k], rec[k + 1], rec[k + 2], rec[k + 3]]) as f64;
            let corner = |c: usize| V3::new(f(12 + 12 * c), f(16 + 12 * c), f(20 + 12 * c));
            w.face(&[corner(0), corner(1), corner(2)]).map_err(|e| format!("STL triangle {i}: {e}"))?;
        }
        return Ok(Doc { objects: vec![w.finish()], materials: vec![], ..Default::default() });
    }
    match std::str::from_utf8(bytes) {
        Ok(text) if text.trim_start().starts_with("solid") => read_ascii(text),
        _ => Err(match count {
            Some(n) => format!(
                "STL: not ASCII, and as binary its header promises {n} triangles ({} bytes) but the file has {} bytes",
                84 + 50 * n,
                bytes.len()
            ),
            None => format!("STL: {} bytes is too short for binary STL (84-byte header) and it doesn't start with 'solid'", bytes.len()),
        }),
    }
}

fn read_ascii(text: &str) -> Result<Doc> {
    let mut doc = Doc::default();
    let (mut cur, mut poly): (Option<Welder>, Vec<V3>) = (None, vec![]);
    for (i, line) in text.lines().enumerate() {
        let at = |msg: &str| format!("STL line {}: {msg}: '{}'", i + 1, line.trim());
        let mut it = line.split_whitespace();
        let Some(kw) = it.next() else { continue };
        match kw {
            "solid" => {
                let name = line.trim_start()[5..].trim();
                if let Some(w) = cur.replace(Welder::new(if name.is_empty() { "STL" } else { name })) {
                    doc.objects.push(w.finish());
                }
            }
            "vertex" => {
                let v: Vec<f64> = it.map(|s| s.parse::<f64>()).collect::<std::result::Result<_, _>>().map_err(|_| at("bad number"))?;
                let [x, y, z] = v[..] else { return Err(at("'vertex' needs 3 numbers")) };
                poly.push(V3::new(x, y, z));
            }
            "endloop" => {
                let w = cur.as_mut().ok_or_else(|| at("facet outside 'solid'"))?;
                w.face(&std::mem::take(&mut poly)).map_err(|e| at(&e))?;
            }
            "endsolid" => doc.objects.extend(cur.take().map(Welder::finish)),
            "facet" | "outer" | "endfacet" => {}
            _ => return Err(at("unexpected keyword")),
        }
    }
    doc.objects.extend(cur.map(Welder::finish));
    Ok(doc)
}

/// Builds a mesh from loose polygons, sharing exactly coincident corners.
struct Welder {
    name: String,
    mesh: Mesh,
    ids: HashMap<[u64; 3], usize>,
}

impl Welder {
    fn new(name: &str) -> Welder {
        Welder { name: name.into(), mesh: Mesh::new(), ids: HashMap::new() }
    }

    /// Adds a polygon; ones that collapse (repeated corners) are dropped.
    fn face(&mut self, pts: &[V3]) -> Result<()> {
        if pts.len() < 3 || pts.iter().any(|p| !p.is_finite()) {
            return Err(format!("a facet needs 3 finite corners, got {pts:?}"));
        }
        let ring = pts.iter().map(|&p| {
            let key = (p + V3::ZERO).to_array().map(f64::to_bits); // + 0 turns -0 into 0
            (*self.ids.entry(key).or_insert_with(|| self.mesh.add_vert(p)), Default::default())
        });
        if let Some(ring) = clean_ring(ring.collect()) {
            self.mesh.add_face(ring.into_iter().map(|c| c.0).collect());
        }
        Ok(())
    }

    fn finish(self) -> Object {
        Object { name: self.name, mesh: self.mesh, matrix: M4::IDENTITY, materials: vec![], ..Default::default() }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use polyforge_mesh::prim;

    fn cube_doc() -> Doc {
        let o = Object { name: "c".into(), mesh: prim::cube(2.0), matrix: M4::from_translation(V3::new(0., 0., 1.)), materials: vec![], ..Default::default() };
        Doc { objects: vec![o], materials: vec![], ..Default::default() }
    }

    #[test]
    fn binary_round_trip_welds_the_cube_back() {
        let bytes = write_stl(&cube_doc());
        assert_eq!(bytes.len(), 84 + 50 * 12);
        let d = read_stl(&bytes).unwrap();
        let m = &d.objects[0].mesh;
        assert_eq!((m.verts.len(), m.faces.len()), (8, 12));
        assert!((m.signed_volume() - 8.0).abs() < 1e-6, "closed, outward, transform baked");
        assert!(m.bbox().unwrap().0.z.abs() < 1e-9);
    }

    #[test]
    fn binary_starting_with_solid_is_still_binary() {
        let mut bytes = write_stl(&cube_doc());
        bytes[..5].copy_from_slice(b"solid");
        assert_eq!(read_stl(&bytes).unwrap().objects[0].mesh.faces.len(), 12);
    }

    #[test]
    fn ascii_with_two_solids() {
        let tri =
            |z: f64| format!("facet normal 0 0 1\n outer loop\n  vertex 0 0 {z}\n  vertex 1 0 {z}\n  vertex 0 1 {z}\n endloop\nendfacet\n");
        let text = format!("solid a\n{}{}endsolid a\nsolid\r\n{}endsolid\n", tri(0.0), tri(-0.0), tri(1.0));
        let d = read_stl(text.as_bytes()).unwrap();
        assert_eq!(d.objects.len(), 2);
        assert_eq!(d.objects[0].name, "a");
        assert_eq!(d.objects[0].mesh.verts.len(), 3, "-0 welds with 0");
        assert_eq!(d.objects[0].mesh.faces.len(), 2);
        assert_eq!(d.objects[1].mesh.verts[0], V3::new(0., 0., 1.));
    }

    #[test]
    fn bad_files_are_errors() {
        let err = |b: &[u8]| read_stl(b).err().expect("should fail");
        assert!(err(b"hello").contains("too short"));
        let mut bytes = write_stl(&cube_doc());
        bytes.pop();
        assert!(err(&bytes).contains("promises 12 triangles"));
        assert!(err(b"solid x\nvertex 1 2\nendsolid\n").contains("line 2"));
        assert!(err(b"solid x\nfoo\n").contains("unexpected"));
        let mut nan = write_stl(&cube_doc());
        nan[84 + 12..88 + 12].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(err(&nan).contains("triangle 0"));
    }
}
