//! Filling holes, and connecting vertices across the faces they share.

use std::collections::HashSet;

use polyforge_mesh::topo::chain_directed;
use polyforge_mesh::{Edge, Face, Mesh, Sel, Topology, ek, geom};

use crate::Result;
use crate::poly2d;
use crate::util::{split_along, sub_face, verts_arg};

/// Fills boundary holes with at most `max_sides` sides (0 = any size).
pub fn fill_holes(m: &mut Mesh, max_sides: usize) -> Result<Sel> {
    let t = Topology::new(m);
    // A hole is walked against the faces around it, so its new face winds like them.
    let mut rim: Vec<(usize, usize)> = vec![];
    let mut beside = std::collections::HashMap::new();
    for (f, face) in m.faces.iter().enumerate() {
        for (i, (a, b)) in face.edges().enumerate() {
            if t.is_boundary(t.face_edges[f][i]) {
                rim.push((b, a));
                beside.insert((b, a), f);
            }
        }
    }
    let have: HashSet<(usize, usize)> = rim.iter().copied().collect();
    let mut out = vec![];
    for ring in chain_directed(&rim) {
        if !have.contains(&(ring[ring.len() - 1], ring[0])) {
            continue; // open chain: not a hole
        }
        for hole in split_at_repeats(ring) {
            if hole.len() >= 3 && (max_sides == 0 || hole.len() <= max_sides) {
                let like = &m.faces[beside[&(hole[0], hole[1])]];
                out.push(m.faces.len());
                m.faces.push(Face::like(hole, like));
            }
        }
    }
    m.tidy_wire_edges();
    Ok(Sel::from_faces(m, out))
}

/// Splits a ring that passes a vertex twice (holes meeting at a corner) into simple rings.
fn split_at_repeats(ring: Vec<usize>) -> Vec<Vec<usize>> {
    for i in 0..ring.len() {
        if let Some(j) = (i + 1..ring.len()).find(|&j| ring[j] == ring[i]) {
            let mut out = split_at_repeats(ring[i..j].to_vec());
            out.extend(split_at_repeats(ring[j..].iter().chain(&ring[..i]).copied().collect()));
            return out;
        }
    }
    vec![ring]
}

/// Connects vertices that share a face by splitting it between them (J).
pub fn connect_verts(m: &mut Mesh, verts: &[usize]) -> Result<Sel> {
    let verts = verts_arg(m, verts, "connect")?;
    let chosen: HashSet<usize> = verts.iter().copied().collect();
    let mut made: Vec<Edge> = vec![];
    for f in 0..m.faces.len() {
        let n = m.faces[f].len();
        let corners: Vec<usize> = (0..n).filter(|&i| chosen.contains(&m.faces[f].verts[i])).collect();
        if corners.len() < 2 {
            continue;
        }
        // Chords between selected corners that follow each other round the face, inside it.
        let flat = geom::project_2d(&m.face_points(f), m.face_normal(f));
        let mut chords = vec![];
        for k in 0..corners.len() {
            let (a, b) = (corners[k], corners[(k + 1) % corners.len()]);
            let pair = (a.min(b), a.max(b));
            if (a + 1) % n == b || (b + 1) % n == a || chords.contains(&pair) || !poly2d::inside((flat[a] + flat[b]) / 2.0, &flat) {
                continue;
            }
            chords.push(pair);
        }
        if chords.is_empty() {
            continue;
        }
        let face = m.faces[f].clone();
        let mut rings: Vec<Vec<usize>> = vec![(0..n).collect()];
        for &(a, b) in &chords {
            if split_along(&mut rings, a, b) {
                made.push(ek(face.verts[a], face.verts[b]));
            }
        }
        m.faces[f] = sub_face(&face, &rings[0]);
        m.faces.extend(rings[1..].iter().map(|r| sub_face(&face, r)));
    }
    if made.is_empty() {
        return Err("nothing to connect: no two of these vertices share a face without already being joined by an edge; pass vertices of one face that are not its neighbours".into());
    }
    m.tidy_wire_edges();
    Ok(Sel::from_edges(m, made))
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim::{self, Fill};
    use polyforge_mesh::{V2, V3};

    use super::*;
    use crate::util::testing::{assert_solid, counts};

    #[test]
    fn holes_get_ngons_up_to_the_size_limit() {
        let mut m = prim::cylinder(1.0, 2.0, 8, Fill::None);
        m.faces[0].mat = 5;
        let sel = fill_holes(&mut m, 0).unwrap();
        assert_eq!(counts(&m), (16, 24, 10, [vec![4; 8], vec![8, 8]].concat()));
        assert_eq!(sel.faces.len(), 2);
        assert_solid(&m);
        let mut m = prim::cube(2.0);
        m.faces.truncate(4); // two opposite-ish faces gone
        let before = m.faces.len();
        fill_holes(&mut m, 3).unwrap();
        assert_eq!(m.faces.len(), before, "4-sided holes are over the limit of 3");
        fill_holes(&mut m, 4).unwrap();
        assert_solid(&m);
        assert_eq!(fill_holes(&mut m, 0).unwrap(), Sel::default());
    }

    #[test]
    fn connecting_corners_splits_faces_like_blender() {
        let mut m = prim::plane(2.0);
        m.faces[0].uv = vec![V2::ZERO, V2::X, V2::ONE, V2::Y];
        let sel = connect_verts(&mut m, &[0, 3]).unwrap(); // the face is [0, 1, 3, 2]
        assert_eq!(counts(&m), (4, 5, 2, vec![3, 3])); // Blender: two triangles
        assert_eq!(sel.edges, vec![[0, 3]]);
        assert!(m.faces.iter().all(|f| f.uv.len() == 3));
        let mut m = prim::plane(2.0);
        assert!(connect_verts(&mut m, &[0, 1, 2, 3]).unwrap_err().contains("nothing to connect")); // Blender: no change
        let mut m = prim::circle(1.0, 6, Fill::Ngon);
        connect_verts(&mut m, &[0, 2, 4]).unwrap();
        assert_eq!(counts(&m).3, vec![3, 3, 3, 3]); // Blender: 4 triangles
        let mut m = prim::circle(1.0, 8, Fill::Ngon);
        connect_verts(&mut m, &[0, 4]).unwrap();
        assert_eq!(counts(&m).3, vec![5, 5]); // Blender: [5, 5]
        assert!((0..2).all(|f| m.face_normal(f).z > 0.99));
    }

    #[test]
    fn chords_outside_a_concave_face_are_skipped() {
        // An L: corners 1 and 5 see each other only outside the face.
        let pts = [(0., 0.), (2., 0.), (2., 1.), (1., 1.), (1., 2.), (0., 2.)];
        let mut m = Mesh::from_faces(pts.map(|(x, y)| V3::new(x, y, 0.0)).to_vec(), vec![(0..6).collect()]);
        assert!(connect_verts(&mut m, &[2, 4]).is_err());
        connect_verts(&mut m, &[0, 3]).unwrap();
        assert_eq!(counts(&m).3, vec![4, 4]);
    }
}
