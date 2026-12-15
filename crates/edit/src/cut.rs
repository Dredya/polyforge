//! Cutting faces into more faces: subdivide and loop cut.

use std::collections::{BTreeMap, BTreeSet};

use polyforge_mesh::{Edge, Mesh, Sel, Topology, V3, ek, topo};

use crate::{Result, patch, util};

/// Cuts every edge of the faces `cuts` times and fills them as grids: a quad becomes
/// (cuts+1)² quads, a triangle (cuts+1)² triangles, and an n-gon rings of quads around a
/// centre (Blender leaves n-gons whole with the new vertices on their sides). Neighbouring
/// faces get the new vertices on their shared edges. Returns the subdivided faces.
pub fn subdivide(m: &mut Mesh, faces: &[usize], cuts: usize) -> Result<Sel> {
    util::count(cuts, "cuts", 100)?;
    let faces = util::check_faces(m, faces, "subdivide")?;
    let t = Topology::new(m);
    let n = cuts + 1;
    let ts: Vec<f64> = (1..n).map(|j| j as f64 / n as f64).collect();
    // The cut points of every edge of the faces, ordered from its lower vertex.
    let mut pts: BTreeMap<Edge, Vec<usize>> = BTreeMap::new();
    for &f in &faces {
        let edges: Vec<(usize, usize)> = m.faces[f].edges().collect();
        for (a, b) in edges {
            let e = ek(a, b);
            if !pts.contains_key(&e) {
                let (p, q) = (m.verts[e[0]], m.verts[e[1]]);
                let ids = ts.iter().map(|&s| m.add_vert(p.lerp(q, s))).collect();
                pts.insert(e, ids);
            }
        }
    }
    let selected: BTreeSet<usize> = faces.iter().copied().collect();
    for (&e, ids) in &pts {
        for &g in &t.edge_faces[t.edge(e[0], e[1]).unwrap()] {
            if !selected.contains(&g) {
                // shortcut: neighbours only gain the vertices (Blender also splits e.g. the
                // corner quad of an L-shaped selection); add its corner patterns if needed.
                util::insert_on_edge(m, g, e[0], e[1], ids, &ts);
            }
        }
        util::split_marks(m, e, ids);
    }
    let side = |a: usize, b: usize| {
        let cut = &pts[&ek(a, b)];
        let mut s = vec![a];
        if a < b {
            s.extend(cut)
        } else {
            s.extend(cut.iter().rev())
        }
        s.push(b);
        s
    };
    let mut out = vec![];
    for &f in &faces {
        let vs = m.faces[f].verts.clone();
        let k = vs.len();
        let sides: Vec<Vec<usize>> = (0..k).map(|i| side(vs[i], vs[(i + 1) % k])).collect();
        let rings = match k {
            3 => tri_grid(m, &sides, n),
            4 => quad_grid(m, &sides, n),
            _ => patch::fill(m, &sides, None).0,
        };
        out.extend(util::replace_face(m, f, rings));
    }
    Ok(Sel::from_faces(m, out))
}

/// An n×n grid of quads filling a quad whose side i (`sides[i]`, n+1 points) runs from corner
/// i to corner i+1; interior points are bilinear in the corners.
fn quad_grid(m: &mut Mesh, sides: &[Vec<usize>], n: usize) -> Vec<Vec<usize>> {
    let c: Vec<V3> = sides.iter().map(|s| m.verts[s[0]]).collect();
    let mut g = vec![vec![0; n + 1]; n + 1];
    for i in 0..=n {
        (g[i][0], g[n][i], g[i][n], g[0][i]) = (sides[0][i], sides[1][i], sides[2][n - i], sides[3][n - i]);
    }
    for (a, row) in g.iter_mut().enumerate().take(n).skip(1) {
        for (b, slot) in row.iter_mut().enumerate().take(n).skip(1) {
            let (u, v) = (a as f64 / n as f64, b as f64 / n as f64);
            *slot = m.add_vert(c[0] * ((1.0 - u) * (1.0 - v)) + c[1] * (u * (1.0 - v)) + c[2] * (u * v) + c[3] * ((1.0 - u) * v));
        }
    }
    let mut out = Vec::with_capacity(n * n);
    for b in 0..n {
        for a in 0..n {
            out.push(vec![g[a][b], g[a + 1][b], g[a + 1][b + 1], g[a][b + 1]]);
        }
    }
    out
}

/// The n² triangles filling a triangle whose side i (`sides[i]`, n+1 points) runs from corner
/// i to corner i+1.
fn tri_grid(m: &mut Mesh, sides: &[Vec<usize>], n: usize) -> Vec<Vec<usize>> {
    let c: Vec<V3> = sides.iter().map(|s| m.verts[s[0]]).collect();
    // g[a][b], a + b <= n: corner 0 + a steps towards corner 1 + b towards corner 2
    let mut g = vec![vec![0; n + 1]; n + 1];
    for i in 0..=n {
        (g[i][0], g[n - i][i], g[0][i]) = (sides[0][i], sides[1][i], sides[2][n - i]);
    }
    for a in 1..n {
        for b in 1..n - a {
            g[a][b] = m.add_vert(c[0] + (c[1] - c[0]) * (a as f64 / n as f64) + (c[2] - c[0]) * (b as f64 / n as f64));
        }
    }
    let mut out = Vec::with_capacity(n * n);
    for b in 0..n {
        for a in 0..n - b {
            out.push(vec![g[a][b], g[a + 1][b], g[a][b + 1]]);
            if a + b + 2 <= n {
                out.push(vec![g[a + 1][b], g[a + 1][b + 1], g[a][b + 1]]);
            }
        }
    }
    out
}

/// Loop cut: cuts the edge ring through `edge` `cuts` times, evenly. With one cut, `slide` in
/// -1..1 moves it from the middle (0) towards `edge[0]`'s side (-1) or `edge[1]`'s (1). Where
/// the ring ends at a face that is not a quad, that face takes the new vertex. Returns the new
/// edge loops.
pub fn loop_cut(m: &mut Mesh, edge: Edge, cuts: usize, slide: f64) -> Result<Sel> {
    util::count(cuts, "cuts", 100)?;
    util::finite(slide, "slide")?;
    if !(-1.0..=1.0).contains(&slide) {
        return Err(format!("slide must be within -1..1 (0 is the middle), got {slide}"));
    }
    if cuts > 1 && slide != 0.0 {
        return Err(format!("slide only moves a single cut; pass cuts 1, or slide 0 for {cuts} even cuts"));
    }
    let t = Topology::new(m);
    util::check_edges(m, &t, &[edge], "loop_cut")?;
    let [a, b] = edge;
    let e = t.edge(a, b).unwrap();
    let ring_err = || format!("loop_cut: the edge ring through [{a}, {b}] runs into itself; cut a different edge");
    if !t.edge_faces[e].iter().any(|&f| m.faces[f].len() == 4) {
        return Err(format!("loop_cut: edge [{a}, {b}] has no quad beside it; a loop cut runs across quads, so pick an edge of one"));
    }
    let across = |x: usize, f: usize| {
        let k = t.face_edges[f].iter().position(|&y| y == x)?;
        (t.face_edges[f].len() == 4).then(|| t.face_edges[f][(k + 2) % 4])
    };
    let between =
        |x: usize, y: usize, skip: Option<usize>| t.edge_faces[x].iter().copied().find(|&f| Some(f) != skip && across(x, f) == Some(y));
    let ring = topo::edge_ring(m, &t, e);
    if ring.len() < 2 {
        return Err(format!(
            "loop_cut: no edge ring crosses a quad from [{a}, {b}] (its quad is beyond a non-manifold edge); pick an edge between two faces"
        ));
    }
    let mut quads: Vec<usize> = ring.windows(2).map(|w| between(w[0], w[1], None)).collect::<Option<_>>().ok_or_else(ring_err)?;
    let l = ring.len();
    let closing = between(ring[l - 1], ring[0], quads.last().copied());
    quads.extend(closing);
    let in_ring: BTreeSet<usize> = quads.iter().copied().collect();
    // Faces at the open ends take the cut points instead of being split.
    let ends: Vec<(usize, usize)> = if closing.is_some() {
        vec![]
    } else {
        [(0, quads[0]), (l - 1, quads[l - 2])]
            .into_iter()
            .flat_map(|(k, q)| t.edge_faces[ring[k]].iter().filter(move |&&g| g != q).map(move |&g| (k, g)))
            .collect()
    };
    if in_ring.len() != quads.len() || ends.iter().any(|(_, g)| in_ring.contains(g)) {
        return Err(ring_err());
    }
    // Each ring edge directed like its neighbour across their quad, then like the caller's edge.
    let mut dirs = vec![(t.edges[ring[0]][0], t.edges[ring[0]][1])];
    for k in 0..l - 1 {
        let (x, y) = dirs[k];
        let next = next_to(m, quads[k], x, y);
        let [p, q] = t.edges[ring[k + 1]];
        dirs.push(if p == next { (p, q) } else { (q, p) });
    }
    let kc = ring.iter().position(|&r| r == e).unwrap();
    if dirs[kc] != (a, b) {
        dirs.iter_mut().for_each(|d| *d = (d.1, d.0));
    }

    let ts: Vec<f64> = if cuts == 1 { vec![(1.0 + slide) / 2.0] } else { (1..=cuts).map(|j| j as f64 / (cuts + 1) as f64).collect() };
    let rails: Vec<Vec<usize>> = dirs
        .iter()
        .map(|&(x, y)| {
            let (p, q) = (m.verts[x], m.verts[y]);
            let mut rail = vec![x];
            rail.extend(ts.iter().map(|&s| m.add_vert(p.lerp(q, s))));
            rail.push(y);
            rail
        })
        .collect();
    let mut loops = vec![];
    for (k, &q) in quads.iter().enumerate() {
        let (r1, mut r2) = (&rails[k], rails[(k + 1) % l].clone());
        if next_to(m, q, r1[0], r1[cuts + 1]) != r2[0] {
            r2.reverse(); // the ring closes with a twist (a Möbius strip)
        }
        let forward = util::runs(m, q, r1[0], r1[cuts + 1]);
        let subs = (0..=cuts)
            .map(|j| {
                let sub = vec![r1[j], r1[j + 1], r2[j + 1], r2[j]];
                if forward { sub } else { sub.into_iter().rev().collect() }
            })
            .collect();
        util::replace_face(m, q, subs);
        loops.extend((1..=cuts).map(|j| ek(r1[j], r2[j])));
    }
    for (k, g) in ends {
        let (x, y) = dirs[k];
        util::insert_on_edge(m, g, x, y, &rails[k][1..=cuts], &ts);
    }
    for rail in &rails {
        let (x, y, mid) = (rail[0], rail[cuts + 1], &rail[1..=cuts]);
        let ordered: Vec<usize> = if x < y { mid.to_vec() } else { mid.iter().rev().copied().collect() };
        util::split_marks(m, ek(x, y), &ordered);
    }
    Ok(Sel::from_edges(m, loops))
}

/// In quad `f`, the neighbour of corner `x` other than `y`.
fn next_to(m: &Mesh, f: usize, x: usize, y: usize) -> usize {
    let vs = &m.faces[f].verts;
    let i = vs.iter().position(|&v| v == x).unwrap_or(0);
    let (prev, next) = (vs[(i + 3) % 4], vs[(i + 1) % 4]);
    if next == y { prev } else { next }
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim::{self, Fill};

    use super::*;
    use crate::util::testing::*;

    fn top(m: &Mesh) -> Vec<usize> {
        (0..m.faces.len()).filter(|&f| m.face_normal(f).z > 0.9).collect()
    }

    #[test]
    fn subdivided_cube_top_matches_blender() {
        for (cuts, c) in [(1, (13, 20, 9)), (2, (20, 32, 14))] {
            let mut m = prim::cube(2.0);
            let t = top(&m);
            let sel = subdivide(&mut m, &t, cuts).unwrap();
            assert_eq!(counts(&m), c, "cuts {cuts}");
            assert_closed(&m);
            assert!(near(m.signed_volume(), 8.0));
            assert_eq!(sel.faces.len(), (cuts + 1) * (cuts + 1));
            assert!(sel.faces.iter().all(|&f| m.face_normal(f).z > 0.99 && near(m.face_area(f), 4.0 / ((cuts + 1) * (cuts + 1)) as f64)));
        }
        let mut m = prim::cube(2.0);
        subdivide(&mut m, &[0, 1, 2, 3, 4, 5], 1).unwrap();
        assert_eq!(counts(&m), (26, 48, 24));
        assert_closed(&m);
    }

    #[test]
    fn triangles_split_into_triangles_like_blender() {
        for (cuts, c) in [(1, (6, 9, 4)), (2, (10, 18, 9)), (3, (15, 30, 16))] {
            let mut m = Mesh::from_faces(vec![V3::ZERO, V3::X, V3::Y], vec![vec![0, 1, 2]]);
            subdivide(&mut m, &[0], cuts).unwrap();
            assert_eq!(counts(&m), c);
            m.validate().unwrap();
            assert_consistent(&m);
            assert!((0..m.faces.len()).all(|f| m.face_normal(f).z > 0.99 && near(m.face_area(f), 0.5 / c.2 as f64)));
        }
    }

    #[test]
    fn ngons_become_quads_around_a_centre() {
        let mut m = prim::circle(1.0, 5, Fill::Ngon);
        let sel = subdivide(&mut m, &[0], 1).unwrap();
        assert_eq!(counts(&m), (11, 15, 5));
        assert_eq!(sel.faces.len(), 5);
        assert!(has_vert(&m, V3::ZERO));
        assert!((0..5).all(|f| m.faces[f].len() == 4 && m.face_normal(f).z > 0.99));
    }

    #[test]
    fn neighbours_take_the_new_vertices_with_their_uvs_and_marks() {
        let mut m = prim::cube(2.0);
        let t = top(&m);
        let side = (0..6).find(|&f| m.face_normal(f).y < -0.9).unwrap();
        m.faces[side].uv = vec![polyforge_mesh::V2::ZERO; 4];
        let rim = *m.edge_list().iter().find(|e| m.verts[e[0]].z > 0.9 && m.verts[e[1]].z > 0.9).unwrap();
        m.sharp.insert(rim);
        subdivide(&mut m, &t, 3).unwrap();
        m.validate().unwrap();
        assert_eq!(m.faces[side].len(), 7);
        assert_eq!(m.faces[side].uv.len(), 7);
        assert_eq!(m.sharp.len(), 4);
    }

    #[test]
    fn subdivide_rejects_bad_input() {
        let mut m = prim::cube(2.0);
        assert!(subdivide(&mut m, &[], 1).unwrap_err().starts_with("nothing to subdivide"));
        assert!(subdivide(&mut m, &[6], 1).unwrap_err().contains("does not exist"));
        assert!(subdivide(&mut m, &[0], 0).is_err());
        assert_eq!(m, prim::cube(2.0));
    }

    #[test]
    fn loop_cut_around_a_cube_matches_blender() {
        for (cuts, c) in [(1, (12, 20, 10)), (2, (16, 28, 14))] {
            let mut m = prim::cube(2.0);
            let e = m.edge_list()[0];
            let sel = loop_cut(&mut m, e, cuts, 0.0).unwrap();
            assert_eq!(counts(&m), c, "cuts {cuts}");
            assert_closed(&m);
            assert!(near(m.signed_volume(), 8.0));
            assert_eq!(sel.edges.len(), 4 * cuts);
        }
    }

    #[test]
    fn slide_moves_a_single_cut_towards_either_end() {
        let mut m = prim::cube(2.0);
        let (a, b) = (0, 4); // a vertical edge, from z=-1 to z=1
        assert_eq!(m.verts[a].z, -1.0);
        loop_cut(&mut m, [a, b], 1, 0.5).unwrap();
        assert!(m.verts[8..].iter().all(|p| near(p.z, 0.5)));
        let mut m = prim::cube(2.0);
        loop_cut(&mut m, [b, a], 1, 0.5).unwrap();
        assert!(m.verts[8..].iter().all(|p| near(p.z, -0.5)));
        assert_closed(&m);
    }

    #[test]
    fn open_rings_end_in_the_faces_beyond() {
        // A rim edge of a capped cylinder: the ring crosses one side quad and ends at both caps.
        let mut m = prim::cylinder(1.0, 2.0, 8, Fill::Ngon);
        let rim = *m.edge_list().iter().find(|e| m.verts[e[0]].z > 0.9 && m.verts[e[1]].z > 0.9).unwrap();
        let sel = loop_cut(&mut m, rim, 1, 0.0).unwrap();
        assert_eq!(counts(&m), (18, 27, 11));
        assert_closed(&m);
        assert_eq!(sel.edges.len(), 1);
        // A strip of three quads in a grid: the ring runs to the boundary on both sides.
        let mut g = prim::grid(3, 1, 3.0);
        let e = *g.edge_list().iter().find(|e| g.verts[e[0]].x == -1.5 && g.verts[e[1]].x == -1.5).unwrap();
        loop_cut(&mut g, e, 3, 0.0).unwrap();
        assert_eq!(counts(&g), (20, 31, 12));
        g.validate().unwrap();
        assert_consistent(&g);
    }

    #[test]
    fn loop_cut_rejects_bad_input() {
        let mut m = prim::cube(2.0);
        assert!(loop_cut(&mut m, [0, 6], 1, 0.0).unwrap_err().contains("not an edge"));
        assert!(loop_cut(&mut m, [0, 99], 1, 0.0).unwrap_err().contains("does not exist"));
        assert!(loop_cut(&mut m, [0, 1], 2, 0.5).unwrap_err().contains("single cut"));
        assert!(loop_cut(&mut m, [0, 1], 1, 1.5).is_err());
        assert!(loop_cut(&mut m, [0, 1], 0, 0.0).is_err());
        let mut tri = Mesh::from_faces(vec![V3::ZERO, V3::X, V3::Y], vec![vec![0, 1, 2]]);
        assert!(loop_cut(&mut tri, [0, 1], 1, 0.0).unwrap_err().contains("no quad"));
        assert_eq!(m, prim::cube(2.0));
    }
}
