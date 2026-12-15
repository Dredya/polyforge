//! Triangulating faces and joining triangle pairs back into quads.

use std::collections::HashSet;
use std::f64::consts::FRAC_PI_2;

use polyforge_mesh::{Edge, Face, Mesh, Sel, Topology, V3, geom};

use crate::Result;
use crate::util::{Joiner, angle_arg, faces_arg};

/// Triangulates faces, quads along their better diagonal, n-gons by ear clipping.
pub fn triangulate(m: &mut Mesh, faces: &[usize]) -> Result<Sel> {
    let faces = faces_arg(m, faces, "triangulate")?;
    let chosen: HashSet<usize> = faces.iter().copied().collect();
    let old = std::mem::take(&mut m.faces);
    let mut out = vec![];
    for (f, face) in old.into_iter().enumerate() {
        if !chosen.contains(&f) || face.len() == 3 {
            if chosen.contains(&f) {
                out.push(m.faces.len());
            }
            m.faces.push(face);
            continue;
        }
        let pts: Vec<V3> = face.verts.iter().map(|&v| m.verts[v]).collect();
        let uv = face.uv.len() == face.len();
        for t in geom::triangulate(&pts) {
            out.push(m.faces.len());
            m.faces.push(Face {
                verts: t.iter().map(|&i| face.verts[i]).collect(),
                uv: if uv { t.iter().map(|&i| face.uv[i]).collect() } else { vec![] },
                ..Face::like(vec![], &face)
            });
        }
    }
    Ok(Sel::from_faces(m, out))
}

/// Most a quad's corner may turn from a right angle and still be made (Blender's shape threshold).
const SHAPE_LIMIT: f64 = 40.0 * std::f64::consts::PI / 180.0;

/// Joins pairs of adjacent triangles of the same material into quads where the result is flat
/// within `max_angle` radians, convex, and no corner is more than 40° off square (Alt+J).
pub fn tris_to_quads(m: &mut Mesh, faces: &[usize], max_angle: f64) -> Result<Sel> {
    let faces = faces_arg(m, faces, "join")?;
    let limit = angle_arg(max_angle, "angle")? + 1e-6;
    let t = Topology::new(m);
    let tri: HashSet<usize> = faces.iter().copied().filter(|&f| m.faces[f].len() == 3).collect();
    let normals = m.face_normals();
    // Every allowed pair, best shaped first; each triangle joins at most once.
    let mut cand: Vec<(f64, Edge, usize, usize)> = (0..t.edges.len())
        .filter_map(|e| {
            let [f, g] = t.edge_faces[e][..] else { return None };
            let ok =
                tri.contains(&f) && tri.contains(&g) && m.faces[f].mat == m.faces[g].mat && geom::angle(normals[f], normals[g]) <= limit;
            let err = quad_error(m, f, g)?;
            (ok && err <= SHAPE_LIMIT).then_some((err, t.edges[e], f, g))
        })
        .collect();
    cand.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    let mut j = Joiner::new(m);
    let mut used = HashSet::new();
    for &(_, _, f, g) in &cand {
        if !used.contains(&f) && !used.contains(&g) && j.join(f, g) {
            used.extend([f, g]);
        }
    }
    let map = j.apply(m);
    Ok(Sel::from_faces(m, faces.iter().filter_map(|&f| map[f])))
}

/// How far the quad joining triangles `f` and `g` turns from right angles at its worst corner, or None
/// when they don't share one edge the opposite way round or the quad would not be strictly convex.
fn quad_error(m: &Mesh, f: usize, g: usize) -> Option<f64> {
    let (a, b) = (&m.faces[f].verts, &m.faces[g].verts);
    // Rotate f so its edge shared with g comes last: f = [p, q, r] with r → p shared, g has p → r.
    let k = (0..3).find(|&i| {
        let (u, v) = (a[(i + 2) % 3], a[i]);
        (0..3).any(|j| b[j] == v && b[(j + 1) % 3] == u)
    })?;
    let (p, q, r) = (a[k], a[(k + 1) % 3], a[(k + 2) % 3]);
    let s = *b.iter().find(|&&v| v != p && v != r)?;
    let quad = [p, q, r, s].map(|v| m.verts[v]);
    let n = geom::polygon_normal(&quad);
    let mut worst: f64 = 0.0;
    for i in 0..4 {
        let (prev, cur, next) = (quad[(i + 3) % 4], quad[i], quad[(i + 1) % 4]);
        let turn = (cur - prev).cross(next - cur).dot(n);
        if turn <= 1e-12 * (cur - prev).length() * (next - cur).length() {
            return None;
        }
        worst = worst.max((geom::angle(prev - cur, next - cur) - FRAC_PI_2).abs());
    }
    Some(worst)
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::V2;
    use polyforge_mesh::prim::{self, Fill};

    use super::*;
    use crate::util::testing::{assert_solid, counts};

    #[test]
    fn triangulating_a_cube_gives_twelve_triangles() {
        let mut m = prim::cube(2.0);
        m.faces[0].uv = vec![V2::ZERO, V2::X, V2::ONE, V2::Y];
        m.faces[0].mat = 4;
        let sel = triangulate(&mut m, &(0..6).collect::<Vec<_>>()).unwrap();
        assert_eq!(counts(&m), (8, 18, 12, vec![3; 12])); // Blender: 12 tris, 18 edges
        assert_eq!(sel.faces.len(), 12);
        assert_solid(&m);
        assert!((m.signed_volume() - 8.0).abs() < 1e-12);
        assert_eq!((m.faces[0].uv.len(), m.faces[1].uv.len(), m.faces[1].mat), (3, 3, 4));
    }

    #[test]
    fn triangulating_part_of_a_mesh_keeps_the_rest() {
        let mut m = prim::cylinder(1.0, 2.0, 8, Fill::Ngon);
        let caps: Vec<usize> = (0..m.faces.len()).filter(|&f| m.faces[f].len() == 8).collect();
        triangulate(&mut m, &caps).unwrap();
        assert_eq!(counts(&m).2, 8 + 2 * 6);
        assert_solid(&m);
    }

    #[test]
    fn triangles_join_back_into_the_quads_they_came_from() {
        let mut m = prim::grid(3, 3, 3.0);
        triangulate(&mut m, &(0..9).collect::<Vec<_>>()).unwrap();
        let sel = tris_to_quads(&mut m, &(0..18).collect::<Vec<_>>(), 40f64.to_radians()).unwrap();
        assert_eq!(counts(&m), (16, 24, 9, vec![4; 9])); // Blender: 9 quads
        assert_eq!(sel.faces.len(), 9);
        assert!((0..9).all(|f| m.face_normal(f).z > 0.99));
    }

    #[test]
    fn pole_triangles_of_a_sphere_stay_triangles() {
        let mut m = prim::uv_sphere(1.0, 16, 8);
        let all: Vec<usize> = (0..m.faces.len()).collect();
        triangulate(&mut m, &all).unwrap();
        assert_eq!(m.faces.len(), 224);
        tris_to_quads(&mut m, &(0..224).collect::<Vec<_>>(), 40f64.to_radians()).unwrap();
        let c = counts(&m);
        assert_eq!((c.3.iter().filter(|&&n| n == 3).count(), c.3.iter().filter(|&&n| n == 4).count()), (32, 96)); // as Blender
        assert_solid(&m);
    }

    #[test]
    fn folded_or_mixed_material_pairs_stay_apart() {
        // Two triangles folded 90 degrees along their shared edge.
        let pts = vec![V3::ZERO, V3::X, V3::new(1.0, 1.0, 0.0), V3::new(0.0, 0.0, 1.0)];
        let mut m = Mesh::from_faces(pts, vec![vec![0, 1, 2], vec![0, 3, 1]]);
        tris_to_quads(&mut m, &[0, 1], 40f64.to_radians()).unwrap();
        assert_eq!(m.faces.len(), 2);
        let mut m = prim::plane(2.0);
        triangulate(&mut m, &[0]).unwrap();
        m.faces[1].mat = 1;
        tris_to_quads(&mut m, &[0, 1], 1.0).unwrap();
        assert_eq!(m.faces.len(), 2);
        assert!(tris_to_quads(&mut m, &[0, 1], f64::NAN).is_err());
    }
}
