//! Face winding: flipping it, and making it consistent and outward-facing per connected part.

use std::collections::HashSet;

use polyforge_mesh::{Mesh, Sel, Topology, V3};

use crate::Result;
use crate::util::faces_arg;

/// Reverses the faces' winding, so their normals point the other way.
pub fn flip_normals(m: &mut Mesh, faces: &[usize]) -> Result<Sel> {
    let faces = faces_arg(m, faces, "flip")?;
    faces.iter().for_each(|&f| m.faces[f].reverse());
    Ok(Sel::from_faces(m, faces))
}

/// Makes winding consistent across each connected part and points it outwards (or inwards).
pub fn recalc_normals(m: &mut Mesh, faces: &[usize], inside: bool) -> Result<Sel> {
    let faces = faces_arg(m, faces, "recalculate")?;
    let t = Topology::new(m);
    let chosen: HashSet<usize> = faces.iter().copied().collect();
    // flip[f]: whether face f must be reversed to agree with the part's first face.
    let mut flip: Vec<Option<bool>> = vec![None; m.faces.len()];
    for &seed in &faces {
        if flip[seed].is_some() {
            continue;
        }
        flip[seed] = Some(false);
        let (mut part, mut stack, mut closed) = (vec![seed], vec![seed], true);
        while let Some(f) = stack.pop() {
            let fv = &m.faces[f].verts;
            for (i, &e) in t.face_edges[f].iter().enumerate() {
                let [g] = t.edge_faces[e].iter().copied().filter(|&g| g != f).collect::<Vec<_>>()[..] else {
                    closed = false; // a boundary or a fin
                    continue;
                };
                if !chosen.contains(&g) {
                    closed = false;
                    continue;
                }
                if flip[g].is_none() {
                    let (a, b) = (fv[i], fv[(i + 1) % fv.len()]);
                    let gv = &m.faces[g].verts;
                    let same = gv.iter().position(|&v| v == a).is_some_and(|j| gv[(j + 1) % gv.len()] == b);
                    flip[g] = Some(flip[f].unwrap() ^ same);
                    part.push(g);
                    stack.push(g);
                }
            }
        }
        // Outward: positive volume for a closed part; for an open one, normals pointing away from its
        // area-weighted centre. A tie (a flat part) keeps the winding most of its faces already had.
        let sign = |f: usize| if flip[f].unwrap() { -1.0 } else { 1.0 };
        let (mut score, mut size) = (0.0, 0.0);
        if closed {
            for &f in &part {
                let p = m.face_points(f);
                for k in 1..p.len() - 1 {
                    let v = p[0].dot(p[k].cross(p[k + 1])) / 6.0;
                    score += sign(f) * v;
                    size += v.abs();
                }
            }
        } else {
            let area: f64 = part.iter().map(|&f| m.face_area(f)).sum();
            let centre = part.iter().map(|&f| m.face_center(f) * m.face_area(f)).sum::<V3>() / area.max(f64::MIN_POSITIVE);
            for &f in &part {
                let (a, d) = (m.face_area(f), m.face_center(f) - centre);
                score += sign(f) * a * m.face_normal(f).dot(d);
                size += a * d.length();
            }
        }
        let flipped = part.iter().filter(|&&f| flip[f].unwrap()).count();
        let invert = if score.abs() > 1e-9 * size { score < 0.0 } else { 2 * flipped > part.len() };
        for &f in &part {
            if flip[f].unwrap() ^ invert ^ inside {
                m.faces[f].reverse();
            }
        }
    }
    Ok(Sel::from_faces(m, faces))
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim;

    use super::*;
    use crate::util::testing::assert_solid;

    #[test]
    fn flipping_reverses_winding_and_uvs() {
        let mut m = prim::plane(2.0);
        m.faces[0].uv = vec![polyforge_mesh::V2::ZERO, polyforge_mesh::V2::X, polyforge_mesh::V2::ONE, polyforge_mesh::V2::Y];
        let (v0, uv0) = (m.faces[0].verts[0], m.faces[0].uv[0]);
        flip_normals(&mut m, &[0]).unwrap();
        m.validate().unwrap();
        assert!(m.face_normal(0).z < -0.99);
        let i = m.faces[0].corner_of(v0).unwrap();
        assert_eq!(m.faces[0].uv[i], uv0);
        assert!(flip_normals(&mut m, &[1]).is_err());
    }

    #[test]
    fn recalc_points_closed_parts_outwards() {
        let mut m = prim::cube(2.0);
        m.faces[2].reverse();
        m.faces[5].reverse();
        let all: Vec<usize> = (0..6).collect();
        recalc_normals(&mut m, &all, false).unwrap();
        assert_solid(&m);
        recalc_normals(&mut m, &all, true).unwrap();
        m.validate().unwrap();
        assert!((m.signed_volume() + 8.0).abs() < 1e-12, "inside");
        // Wholly inside out: turned back.
        let mut m = prim::uv_sphere(1.0, 16, 8);
        m.flip();
        let all: Vec<usize> = (0..m.faces.len()).collect();
        recalc_normals(&mut m, &all, false).unwrap();
        assert_solid(&m);
    }

    #[test]
    fn recalc_on_open_parts() {
        // A bowl (lower half of a sphere) with every third face flipped: all outward, as Blender.
        let mut m = prim::uv_sphere(1.0, 16, 8);
        let top: Vec<usize> = (0..m.faces.len()).filter(|&f| m.face_center(f).z > 0.0).collect();
        m.remove_faces(&top);
        (0..m.faces.len()).step_by(3).for_each(|f| m.faces[f].reverse());
        let all: Vec<usize> = (0..m.faces.len()).collect();
        recalc_normals(&mut m, &all, false).unwrap();
        assert!((0..m.faces.len()).all(|f| m.face_normal(f).dot(m.face_center(f)) > 0.0));
        // A flat grid, three faces down and one up: the majority wins (Blender: all down).
        let mut m = prim::grid(2, 2, 2.0);
        (0..3).for_each(|f| m.faces[f].reverse());
        recalc_normals(&mut m, &[0, 1, 2, 3], false).unwrap();
        assert!((0..4).all(|f| m.face_normal(f).z < -0.99));
    }
}
