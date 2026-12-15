//! Plane cuts: bisect, mirror and symmetrize.

use std::collections::{HashMap, HashSet};

use polyforge_mesh::{Edge, Mesh, Sel, V3, ek, geom, topo::fill_loops};

use crate::Result;
use crate::poly2d;
use crate::util::{drop_unused, faces_arg, mesh_scale, split_along, sub_face, tidy_marks, vec_arg};

/// Cuts the faces along the plane through `co` with normal `no`. Optionally removes the part
/// behind (`clear_inner`) or in front (`clear_outer`) and fills the cut. Returns the cut edges.
pub fn bisect(m: &mut Mesh, faces: &[usize], co: V3, no: V3, clear_inner: bool, clear_outer: bool, fill: bool) -> Result<Sel> {
    let faces = faces_arg(m, faces, "bisect")?;
    let co = vec_arg(co, "point")?;
    let no =
        vec_arg(no, "normal")?.try_normalize().ok_or("normal must not be zero: pass the direction the cut plane faces, e.g. [0, 0, 1]")?;
    let tol = 1e-6 * mesh_scale(m);
    let (d, pieces) = cut(m, &faces, co, no, tol);
    // Each piece lies on one side (or on the plane, or on both when it couldn't be split: those stay).
    let side = |f: usize| {
        let vs = &m.faces[f].verts;
        (vs.iter().any(|&v| d[v] > 0.0), vs.iter().any(|&v| d[v] < 0.0))
    };
    let gone: Vec<usize> = pieces
        .iter()
        .copied()
        .filter(|&f| matches!(side(f), (false, true) if clear_inner) || matches!(side(f), (true, false) if clear_outer))
        .collect();
    let mut cut_edges: Vec<Edge> =
        pieces.iter().flat_map(|&f| m.faces[f].edges()).filter(|&(a, b)| d[a] == 0.0 && d[b] == 0.0).map(|(a, b)| ek(a, b)).collect();
    cut_edges.sort_unstable();
    cut_edges.dedup();
    let corners: Vec<usize> = gone.iter().flat_map(|&f| m.faces[f].verts.clone()).collect();
    m.remove_faces(&gone);
    let map = drop_unused(m, corners);
    let cut_edges: Vec<Edge> = cut_edges.iter().filter_map(|e| Some(ek(map[e[0]]?, map[e[1]]?))).collect();
    if fill {
        fill_loops(m, &cut_edges);
    }
    tidy_marks(m);
    Ok(Sel::from_edges(m, cut_edges))
}

/// Splits the faces along the plane: a new vertex where each of their edges crosses it (shared with any
/// other face on that edge, which gains the vertex too), then each face along chords between those. Returns
/// every vertex's signed distance (exactly 0 within `tol` of the plane) and the faces made from `faces`.
fn cut(m: &mut Mesh, faces: &[usize], co: V3, no: V3, tol: f64) -> (Vec<f64>, Vec<usize>) {
    let dist = |p: V3| {
        let d = geom::plane_dist(p, co, no);
        if d.abs() <= tol { 0.0 } else { d }
    };
    let mut d: Vec<f64> = m.verts.iter().map(|&p| dist(p)).collect();
    let crossing: Vec<Edge> =
        faces.iter().flat_map(|&f| m.faces[f].edges()).filter(|&(a, b)| d[a] * d[b] < 0.0).map(|(a, b)| ek(a, b)).collect();
    let mut split: HashMap<Edge, usize> = HashMap::new();
    for [a, b] in crossing {
        split.entry([a, b]).or_insert_with(|| {
            let p = m.verts[a].lerp(m.verts[b], d[a] / (d[a] - d[b]));
            d.push(0.0);
            m.add_vert(p - no * geom::plane_dist(p, co, no))
        });
    }
    for marks in [&mut m.sharp, &mut m.seams, &mut m.creases] {
        let halves: Vec<Edge> = split.iter().filter(|(e, _)| marks.contains(*e)).flat_map(|(&[a, b], &x)| [ek(a, x), ek(x, b)]).collect();
        marks.extend(halves);
    }
    for face in m.faces.iter_mut().filter(|f| f.edges().any(|(a, b)| split.contains_key(&ek(a, b)))) {
        let (n, uv) = (face.len(), face.uv.len() == face.len());
        let (mut verts, mut uvs) = (vec![], vec![]);
        for i in 0..n {
            let (a, b) = (face.verts[i], face.verts[(i + 1) % n]);
            verts.push(a);
            if uv {
                uvs.push(face.uv[i]);
            }
            if let Some(&x) = split.get(&ek(a, b)) {
                verts.push(x);
                if uv {
                    uvs.push(face.uv[i].lerp(face.uv[(i + 1) % n], d[a] / (d[a] - d[b])));
                }
            }
        }
        (face.verts, face.uv) = (verts, uvs);
    }
    let mut pieces = vec![];
    for &f in faces {
        pieces.push(f);
        let vs = &m.faces[f].verts;
        if !(vs.iter().any(|&v| d[v] > 0.0) && vs.iter().any(|&v| d[v] < 0.0)) {
            continue;
        }
        let rings = split_ring(m, f, &d, no);
        let face = m.faces[f].clone();
        m.faces[f] = sub_face(&face, &rings[0]);
        for r in &rings[1..] {
            pieces.push(m.faces.len());
            m.faces.push(sub_face(&face, r));
        }
    }
    (d, pieces)
}

/// Corner rings that split face `f` (corners on both sides, crossing points already in its ring) into
/// pieces on one side each. The cut runs between ring corners on the plane where the ring crosses it;
/// sorted along the cut line, consecutive ones pair up when the chord between them runs inside the face.
fn split_ring(m: &Mesh, f: usize, d: &[f64], no: V3) -> Vec<Vec<usize>> {
    let vs = &m.faces[f].verts;
    let n = vs.len();
    let sign = |i: usize| d[vs[i % n]].partial_cmp(&0.0).unwrap() as i8;
    let mut ends = vec![];
    for i in (0..n).filter(|&i| sign(i) == 0) {
        let prev = (1..n).map(|k| (i + n - k) % n).find(|&j| sign(j) != 0).unwrap();
        let next = (1..n).map(|k| (i + k) % n).find(|&j| sign(j) != 0).unwrap();
        if sign(prev) != sign(next) && (sign(i + n - 1) != 0 || sign(i + 1) != 0) {
            ends.push(i);
        }
    }
    let pts = m.face_points(f);
    let normal = geom::polygon_normal(&pts);
    let along = no.cross(normal);
    ends.sort_by(|&a, &b| pts[a].dot(along).total_cmp(&pts[b].dot(along)));
    let flat = geom::project_2d(&pts, normal);
    let mut rings: Vec<Vec<usize>> = vec![(0..n).collect()];
    let mut k = 0;
    while k + 1 < ends.len() {
        let (a, b) = (ends[k], ends[k + 1]);
        let next_to = (a + 1) % n == b || (b + 1) % n == a;
        if next_to || !poly2d::inside((flat[a] + flat[b]) / 2.0, &flat) {
            k += 1;
            continue;
        }
        k += 2;
        split_along(&mut rings, a, b);
    }
    rings
}

/// Adds a mirrored copy across the plane `axis` (0 = X, 1 = Y, 2 = Z) = `center`, merging
/// vertices within `merge_dist` of the plane. Returns the whole result.
pub fn mirror(m: &mut Mesh, axis: usize, center: f64, merge_dist: f64) -> Result<Sel> {
    axis_arg(axis)?;
    if !center.is_finite() {
        return Err(format!("center must be finite (got {center})"));
    }
    if !(merge_dist.is_finite() && merge_dist >= 0.0) {
        return Err(format!("merge_dist must be a distance, 0 or more (got {merge_dist})"));
    }
    let n = m.verts.len();
    let mut copy = m.clone();
    copy.verts.iter_mut().for_each(|p| p[axis] = 2.0 * center - p[axis]);
    copy.flip();
    m.append(&copy);
    // A vertex within merge_dist of the plane goes onto it and merges with its own mirror image.
    let mut map = vec![None; 2 * n];
    let mut k = 0;
    let mut on_plane = HashSet::new();
    for v in 0..n {
        map[v] = Some(k);
        k += 1;
        if (m.verts[v][axis] - center).abs() <= merge_dist {
            m.verts[v][axis] = center;
            map[v + n] = map[v];
            on_plane.insert(map[v].unwrap());
        }
    }
    for slot in map[n..].iter_mut().filter(|s| s.is_none()) {
        *slot = Some(k);
        k += 1;
    }
    m.remap_verts(&map, k);
    // A face lying on the plane met its own copy: keep one.
    let mut seen = HashSet::new();
    let dup: Vec<usize> = (0..m.faces.len())
        .filter(|&f| {
            let vs = &m.faces[f].verts;
            vs.iter().all(|v| on_plane.contains(v)) && {
                let mut key = vs.clone();
                key.sort_unstable();
                !seen.insert(key)
            }
        })
        .collect();
    m.remove_faces(&dup);
    Ok(Sel::all(m))
}

/// Makes the mesh symmetric across `axis` = 0: the positive side (or the negative one when
/// `positive_to_negative` is false) replaces the other.
pub fn symmetrize(m: &mut Mesh, axis: usize, positive_to_negative: bool, merge_dist: f64) -> Result<Sel> {
    axis_arg(axis)?;
    if !(merge_dist.is_finite() && merge_dist >= 0.0) {
        return Err(format!("merge_dist must be a distance, 0 or more (got {merge_dist})"));
    }
    let mut no = V3::ZERO;
    no[axis] = if positive_to_negative { 1.0 } else { -1.0 };
    let tol = 1e-6 * mesh_scale(m);
    if !m.faces.is_empty() {
        let all: Vec<usize> = (0..m.faces.len()).collect();
        bisect(m, &all, V3::ZERO, no, true, false, false)?;
    }
    // shortcut: wire edges and loose vertices on the replaced side are deleted, not cut, cut them when needed.
    let behind: Vec<usize> = (0..m.verts.len()).filter(|&v| m.verts[v].dot(no) < -tol).collect();
    if !behind.is_empty() {
        m.remove_verts(&behind);
    }
    mirror(m, axis, 0.0, merge_dist.max(tol))
}

fn axis_arg(axis: usize) -> Result<()> {
    if axis < 3 { Ok(()) } else { Err(format!("axis must be 0 (X), 1 (Y) or 2 (Z), got {axis}")) }
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::V2;
    use polyforge_mesh::prim;

    use super::*;
    use crate::util::testing::{assert_solid, counts};

    fn all(m: &Mesh) -> Vec<usize> {
        (0..m.faces.len()).collect()
    }

    #[test]
    fn bisecting_a_cube_through_its_middle() {
        let mut m = prim::cube(2.0);
        let sel = bisect(&mut m, &all(&prim::cube(2.0)), V3::ZERO, V3::Z, false, false, false).unwrap();
        assert_eq!(counts(&m), (12, 20, 10, vec![4; 10])); // Blender: V12 E20 F10
        assert_eq!(sel.edges.len(), 4);
        assert!(sel.verts.iter().all(|&v| m.verts[v].z == 0.0));
        assert_solid(&m);
        let mut m = prim::cube(2.0);
        let sel = bisect(&mut m, &all(&prim::cube(2.0)), V3::ZERO, V3::Z, false, true, false).unwrap();
        assert_eq!(counts(&m), (8, 12, 5, vec![4; 5])); // Blender: V8 F5, 4 cut edges
        assert_eq!(sel.edges.len(), 4);
        let mut m = prim::cube(2.0);
        let sel = bisect(&mut m, &all(&prim::cube(2.0)), V3::ZERO, V3::Z, false, true, true).unwrap();
        assert_eq!(counts(&m).2, 6); // Blender: F6
        assert_solid(&m);
        assert!((m.signed_volume() - 4.0).abs() < 1e-12);
        assert_eq!(sel.faces.len(), 1, "the fill face");
    }

    #[test]
    fn bisecting_along_a_diagonal_through_vertices() {
        let mut m = prim::cube(2.0);
        let sel = bisect(&mut m, &all(&prim::cube(2.0)), V3::ZERO, V3::new(1.0, 1.0, 0.0), false, false, false).unwrap();
        assert_eq!(counts(&m).3, vec![3, 3, 3, 3, 4, 4, 4, 4]); // as Blender
        assert_eq!(sel.edges.len(), 4); // two diagonals and the two vertical edges on the plane
        assert_solid(&m);
    }

    #[test]
    fn a_face_on_the_plane_stays_and_its_edges_are_the_cut() {
        let mut m = prim::cube(2.0);
        let sel = bisect(&mut m, &all(&prim::cube(2.0)), V3::Z, V3::Z, true, false, false).unwrap();
        assert_eq!(counts(&m), (4, 4, 1, vec![4]));
        assert_eq!(sel.edges.len(), 4);
    }

    #[test]
    fn bisect_cuts_concave_faces_into_every_piece() {
        // A U-shaped face cut across both arms: three pieces.
        let pts = [(0., 0.), (3., 0.), (3., 3.), (2., 3.), (2., 1.), (1., 1.), (1., 3.), (0., 3.)];
        let mut m = Mesh::from_faces(pts.map(|(x, y)| V3::new(x, y, 0.0)).to_vec(), vec![(0..8).collect()]);
        m.faces[0].uv = pts.map(|(x, y)| V2::new(x, y)).to_vec();
        let sel = bisect(&mut m, &[0], V3::new(0.0, 2.0, 0.0), V3::Y, false, false, false).unwrap();
        let c = counts(&m);
        assert_eq!((c.0, c.2), (12, 3));
        assert_eq!(sel.edges.len(), 2);
        assert!((0..3).all(|f| m.face_normal(f).z > 0.99));
        assert!(m.faces.iter().all(|f| f.verts.iter().zip(&f.uv).all(|(&v, uv)| (m.verts[v].x, m.verts[v].y) == (uv.x, uv.y))));
        let area: f64 = (0..3).map(|f| m.face_area(f)).sum();
        assert!((area - 7.0).abs() < 1e-12);
    }

    #[test]
    fn mirror_merges_on_the_plane() {
        // Half a cube (x >= 0, open at x = 0) mirrored across X: a closed box.
        let mut m = prim::box_mesh(V3::new(1.0, 2.0, 2.0));
        m.translate(V3::X * 0.5);
        let open = (0..6).find(|&f| m.face_normal(f).x < -0.9).unwrap();
        m.remove_faces(&[open]);
        let sel = mirror(&mut m, 0, 0.0, 1e-4).unwrap();
        assert_eq!(counts(&m), (12, 20, 10, vec![4; 10])); // Blender: 12 verts
        assert_eq!(sel.verts.len(), 12);
        assert_solid(&m);
        assert!((m.signed_volume() - 8.0).abs() < 1e-12);
        let mut m = prim::cube(2.0);
        mirror(&mut m, 1, 3.0, 0.0).unwrap(); // far away: a second, separate cube
        assert_eq!(counts(&m).0, 16);
        assert_solid(&m);
        assert!(mirror(&mut m, 3, 0.0, 0.0).unwrap_err().contains("axis"));
    }

    #[test]
    fn symmetrize_replaces_the_other_half() {
        let mut m = prim::cube(2.0);
        m.translate(V3::X * 0.5);
        symmetrize(&mut m, 0, true, 1e-4).unwrap();
        assert_eq!(counts(&m), (12, 20, 10, vec![4; 10]));
        assert_solid(&m);
        let (lo, hi) = m.bbox().unwrap();
        assert!((lo.x + 1.5).abs() < 1e-12 && (hi.x - 1.5).abs() < 1e-12);
        let mut m = prim::cube(2.0);
        m.translate(V3::X * 0.5);
        symmetrize(&mut m, 0, false, 1e-4).unwrap();
        let (lo, hi) = m.bbox().unwrap();
        assert!((lo.x + 0.5).abs() < 1e-12 && (hi.x - 0.5).abs() < 1e-12);
        assert!((m.signed_volume() - 4.0).abs() < 1e-12);
    }
}
