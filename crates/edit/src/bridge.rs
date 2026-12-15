//! Bridging edge loops with faces, and the holes left by removing faces.

use std::collections::{BTreeMap, BTreeSet, HashSet};

use polyforge_mesh::{Edge, Mesh, Sel, Topology, V3, ek, geom, topo};

use crate::{Result, util};

/// Bridges two or more edge loops (open or closed) with faces, `segments` deep. Loops are
/// joined in order of nearness, closed ones rotated and turned to pair up their nearest
/// vertices, then rotated `twist` vertices more. Loops of different lengths get a triangle
/// for each extra vertex (Blender triangulates the whole strip). Returns the bridge faces.
pub fn bridge_edge_loops(m: &mut Mesh, edges: &[Edge], segments: usize, twist: i32) -> Result<Sel> {
    util::count(segments, "segments", util::MAX_STEPS)?;
    let t = Topology::new(m);
    let edges = util::check_edges(m, &t, edges, "bridge_edge_loops")?;
    let mut valence: BTreeMap<usize, usize> = BTreeMap::new();
    for &v in edges.iter().flatten() {
        *valence.entry(v).or_default() += 1;
    }
    if let Some((v, _)) = valence.iter().find(|(_, n)| **n > 2) {
        return Err(format!("bridge_edge_loops: vertex {v} joins 3 or more of the edges; pass loops that neither branch nor touch"));
    }
    let chains = topo::edge_chains(&edges);
    if chains.len() < 2 {
        let kind = if chains[0].1 { "closed loop" } else { "open chain" };
        return Err(format!("bridge_edge_loops needs at least 2 edge loops; these edges form 1 {kind}"));
    }
    if chains.iter().any(|c| c.1) && chains.iter().any(|c| !c.1) {
        return Err("bridge_edge_loops: some of the loops are closed and some open; bridge closed loops with closed loops and open chains with open chains".into());
    }
    let faces = bridge(m, chains, segments, twist);
    m.tidy_wire_edges();
    Ok(Sel::from_faces(m, faces))
}

/// Removes the given faces (two or more separate regions) and bridges the holes they leave,
/// e.g. a tunnel through a box. Returns the bridge faces.
pub fn bridge_faces(m: &mut Mesh, faces: &[usize], segments: usize, twist: i32) -> Result<Sel> {
    util::count(segments, "segments", util::MAX_STEPS)?;
    let faces = util::check_faces(m, faces, "bridge_faces")?;
    let t = Topology::new(m);
    let regions = util::regions(&t, &faces);
    if regions.len() < 2 {
        return Err("bridge_faces needs at least 2 separate face regions; these faces form 1 connected region (pass faces of two or more parts that share no edge)".into());
    }
    let mut loops = vec![];
    for r in &regions {
        let mut ls = topo::region_loops(m, &t, r);
        if ls.len() != 1 {
            return Err(format!(
                "bridge_faces: the region of faces {r:?} has {} boundary loops; each region must have exactly one, like a face or a cap",
                ls.len()
            ));
        }
        loops.push(ls.remove(0));
    }
    let mut seen = BTreeSet::new();
    if let Some(v) = loops.iter().flatten().find(|&&v| !seen.insert(v)) {
        return Err(format!("bridge_faces: the regions touch at vertex {v}; pass regions that share no vertex"));
    }
    let inner: Vec<usize> = regions.iter().flatten().flat_map(|&f| m.faces[f].verts.clone()).filter(|v| !seen.contains(v)).collect();
    let (_, vmap) = util::drop_faces_and_orphans(m, &faces, &inner);
    let chains = loops.into_iter().map(|l| (l.into_iter().map(|v| vmap[v].unwrap()).collect(), true)).collect();
    let new = bridge(m, chains, segments, twist);
    Ok(Sel::from_faces(m, new))
}

/// Bridges each chain with the next nearest, starting from the outermost. Returns the faces.
fn bridge(m: &mut Mesh, mut chains: Vec<(Vec<usize>, bool)>, segments: usize, twist: i32) -> Vec<usize> {
    let centre = |m: &Mesh, c: &[usize]| geom::centroid(&c.iter().map(|&v| m.verts[v]).collect::<Vec<_>>());
    let cs: Vec<V3> = chains.iter().map(|c| centre(m, &c.0)).collect();
    let mid = cs.iter().sum::<V3>() / cs.len() as f64;
    let far = (0..cs.len()).max_by(|&a, &b| cs[a].distance(mid).total_cmp(&cs[b].distance(mid))).unwrap_or(0);
    let mut order = vec![far];
    let mut left: BTreeSet<usize> = (0..cs.len()).filter(|&i| i != far).collect();
    while let Some(&next) =
        left.iter().min_by(|&&a, &&b| cs[a].distance(cs[order[order.len() - 1]]).total_cmp(&cs[b].distance(cs[order[order.len() - 1]])))
    {
        left.remove(&next);
        order.push(next);
    }
    let mut out = vec![];
    for w in order.windows(2) {
        let (a, closed) = chains[w[0]].clone();
        align(m, &a, &mut chains[w[1]].0, closed, twist);
        out.extend(strip(m, &a, &chains[w[1]].0, closed, segments));
    }
    out
}

/// Turns chain `b` to run like `a` (and, if closed, rotates it so their nearest vertices pair
/// up, then `twist` vertices more).
fn align(m: &Mesh, a: &[usize], b: &mut Vec<usize>, closed: bool, twist: i32) {
    let p = |v: usize| m.verts[v];
    let (na, nb) = (a.len(), b.len());
    if !closed {
        let straight = p(a[0]).distance(p(b[0])) + p(a[na - 1]).distance(p(b[nb - 1]));
        let crossed = p(a[0]).distance(p(b[nb - 1])) + p(a[na - 1]).distance(p(b[0]));
        if crossed < straight {
            b.reverse();
        }
        return;
    }
    let mut best = (f64::INFINITY, false, 0);
    for rev in [false, true] {
        let cand: Vec<usize> = if rev { b.iter().rev().copied().collect() } else { b.clone() };
        for s in 0..nb {
            let cost: f64 = (0..na).map(|i| p(a[i]).distance(p(cand[(s + i * nb / na) % nb]))).sum();
            if cost < best.0 - 1e-12 {
                best = (cost, rev, s);
            }
        }
    }
    if best.1 {
        b.reverse();
    }
    b.rotate_left((best.2 as i64 + twist as i64).rem_euclid(nb as i64) as usize);
}

/// Pairs the vertices of two aligned chains (a closed one wraps back to its first vertex)
/// into rungs `(i, j)`: a quad where both advance, a triangle where one does, choosing by
/// arc length. Chains of equal length pair one to one.
fn rungs(pa: &[V3], pb: &[V3], closed: bool) -> Vec<(usize, usize)> {
    let params = |p: &[V3]| {
        let steps = if closed { p.len() } else { p.len() - 1 };
        let mut acc = vec![0.0];
        for i in 0..steps {
            acc.push(acc[i] + p[i].distance(p[(i + 1) % p.len()]));
        }
        let total = acc[steps];
        acc.iter().enumerate().map(|(i, &l)| if total > 0.0 { l / total } else { i as f64 / steps.max(1) as f64 }).collect::<Vec<f64>>()
    };
    let (ta, tb) = (params(pa), params(pb));
    let (na, nb) = (ta.len() - 1, tb.len() - 1);
    if na == nb {
        return (0..=na).map(|i| (i, i)).collect();
    }
    let cost = |(i, j): (usize, usize)| (ta[i] - tb[j]).abs();
    let mut out = vec![(0, 0)];
    let (mut i, mut j) = (0, 0);
    while i < na || j < nb {
        (i, j) = if i == na {
            (i, j + 1)
        } else if j == nb {
            (i + 1, j)
        } else {
            [(i + 1, j + 1), (i + 1, j), (i, j + 1)].into_iter().min_by(|&x, &y| cost(x).total_cmp(&cost(y))).unwrap_or((i + 1, j + 1))
        };
        out.push((i, j));
    }
    out
}

/// Adds the faces between two aligned chains, `segments` deep, wound to agree with the faces
/// already on their edges (or, with none, facing away from the axis of a tube).
fn strip(m: &mut Mesh, a: &[usize], b: &[usize], closed: bool, segments: usize) -> Vec<usize> {
    let pts = |c: &[usize]| c.iter().map(|&v| m.verts[v]).collect::<Vec<V3>>();
    let (pa, pb) = (pts(a), pts(b));
    let rs = rungs(&pa, &pb, closed);
    let n = if closed { rs.len() - 1 } else { rs.len() };
    let cols: Vec<Vec<usize>> = rs[..n]
        .iter()
        .map(|&(i, j)| {
            let (va, vb) = (a[i % a.len()], b[j % b.len()]);
            let mut col = vec![va];
            col.extend((1..segments).map(|k| m.add_vert(m.verts[va].lerp(m.verts[vb], k as f64 / segments as f64))));
            col.push(vb);
            col
        })
        .collect();
    let mut rings = vec![];
    for r in 0..rs.len() - 1 {
        let (c0, c1) = (&cols[r], &cols[(r + 1) % n]);
        for k in 0..segments {
            let mut ring = vec![c0[k], c1[k], c1[k + 1], c0[k + 1]];
            ring.dedup(); // a triangle where one chain does not advance
            rings.push(ring);
        }
    }
    let used: HashSet<(usize, usize)> = m.faces.iter().flat_map(|f| f.edges()).collect();
    let mut votes: f64 = rings
        .iter()
        .flat_map(|r| (0..r.len()).map(move |i| (r[i], r[(i + 1) % r.len()])))
        .map(|(x, y)| {
            if used.contains(&(x, y)) {
                -1.0
            } else if used.contains(&(y, x)) {
                1.0
            } else {
                0.0
            }
        })
        .sum();
    if votes == 0.0 && closed {
        let (ca, cb) = (geom::centroid(&pa), geom::centroid(&pb));
        let axis = (cb - ca).normalize_or_zero();
        let up = geom::polygon_normal(&pa);
        votes = rings
            .iter()
            .map(|r| {
                let ps: Vec<V3> = r.iter().map(|&v| m.verts[v]).collect();
                let (n, c) = (geom::polygon_normal(&ps), geom::centroid(&ps) - ca);
                n.dot(if axis == V3::ZERO { up } else { c - axis * c.dot(axis) })
            })
            .sum();
    }
    if votes < 0.0 {
        rings.iter_mut().for_each(|r| r.reverse());
    }
    let loop_edges: BTreeSet<Edge> = [a, b].iter().flat_map(|c| c.windows(2).map(|w| ek(w[0], w[1]))).collect();
    let like = m.faces.iter().position(|f| f.edges().any(|(x, y)| loop_edges.contains(&ek(x, y))));
    rings
        .into_iter()
        .map(|r| match like {
            Some(l) => m.add_face_like(r, l),
            None => m.add_face(r),
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim::{self, Fill};

    use super::*;
    use crate::inset;
    use crate::util::testing::*;

    /// Two wire circles of `n1` and `n2` vertices, the second `dz` above the first.
    fn rings(n1: usize, n2: usize, dz: f64) -> Mesh {
        let mut m = prim::circle(1.0, n1, Fill::None);
        let mut top = prim::circle(1.0, n2, Fill::None);
        top.translate(V3::Z * dz);
        m.append(&top);
        m
    }

    fn outward(m: &Mesh, faces: &[usize]) -> bool {
        faces.iter().all(|&f| {
            let c = m.face_center(f);
            m.face_normal(f).dot(V3::new(c.x, c.y, 0.0)) > 0.0
        })
    }

    #[test]
    fn equal_loops_bridge_like_blender() {
        for (segments, c) in [(1, (16, 24, 8)), (3, (32, 56, 24))] {
            let mut m = rings(8, 8, 2.0);
            let all = m.edges.clone();
            let sel = bridge_edge_loops(&mut m, &all, segments, 0).unwrap();
            assert_eq!(counts(&m), c, "segments {segments}");
            m.validate().unwrap();
            assert_consistent(&m);
            assert!(m.edges.is_empty(), "the loops are no longer wire edges");
            assert!(outward(&m, &sel.faces), "a tube faces away from its axis");
            assert!(sel.faces.iter().all(|&f| m.faces[f].len() == 4 && near(m.face_area(f), m.face_area(sel.faces[0]))));
        }
    }

    #[test]
    fn unequal_loops_get_a_triangle_per_extra_vertex() {
        for (n1, n2) in [(8, 12), (6, 9)] {
            let mut m = rings(n1, n2, 1.0);
            let all = m.edges.clone();
            let sel = bridge_edge_loops(&mut m, &all, 1, 0).unwrap();
            assert_eq!(counts(&m), (n1 + n2, n1 + 2 * n2, n2));
            let quads = sel.faces.iter().filter(|&&f| m.faces[f].len() == 4).count();
            assert_eq!(quads, n1);
            assert_consistent(&m);
            assert!(outward(&m, &sel.faces));
            let t = Topology::new(&m);
            assert!(t.edge_faces.iter().all(|fs| fs.len() == 1 || fs.len() == 2));
        }
        let mut m = rings(8, 12, 1.0);
        let all = m.edges.clone();
        bridge_edge_loops(&mut m, &all, 2, 0).unwrap();
        assert_eq!(counts(&m), (32, 56, 24));
        m.validate().unwrap();
        assert_consistent(&m);
    }

    #[test]
    fn twist_rotates_the_pairing() {
        let mut m = rings(8, 8, 2.0);
        let all = m.edges.clone();
        bridge_edge_loops(&mut m, &all, 1, 1).unwrap();
        // every rung now leans one step around the circle
        let rung = m.faces[0].edges().find(|&(x, y)| (x < 8) != (y < 8)).unwrap();
        let (p, q) = (m.verts[rung.0], m.verts[rung.1]);
        assert!(near(V3::new(p.x, p.y, 0.0).distance(V3::new(q.x, q.y, 0.0)), 2.0 * (std::f64::consts::PI / 8.0).sin()));
    }

    #[test]
    fn open_chains_and_neighbours_set_the_winding() {
        // Two parallel open chains of three edges: three quads.
        let mut m = Mesh::new();
        for y in [0.0, 1.0] {
            for x in 0..4 {
                m.add_vert(V3::new(x as f64, y, 0.0));
            }
        }
        m.edges = vec![[0, 1], [1, 2], [2, 3], [4, 5], [5, 6], [6, 7]];
        let all = m.edges.clone();
        bridge_edge_loops(&mut m, &all, 1, 0).unwrap();
        assert_eq!(counts(&m), (8, 10, 3));
        // Two open tubes end to end: bridging their facing rims makes one tube, wound alike.
        let mut m = prim::cylinder(1.0, 2.0, 8, Fill::None);
        let mut upper = prim::cylinder(1.0, 2.0, 8, Fill::None);
        upper.translate(V3::Z * 3.0);
        m.append(&upper);
        let rims: Vec<Edge> = m
            .edge_list()
            .into_iter()
            .filter(|e| e.iter().all(|&v| (m.verts[v].z - 1.0).abs() < 1e-9 || (m.verts[v].z - 2.0).abs() < 1e-9))
            .collect();
        assert_eq!(rims.len(), 16);
        let sel = bridge_edge_loops(&mut m, &rims, 2, 0).unwrap();
        assert_eq!(counts(&m), (40, 72, 32));
        assert_consistent(&m);
        assert!(outward(&m, &sel.faces));
    }

    #[test]
    fn bad_loops_are_explained() {
        let mut m = prim::circle(1.0, 8, Fill::None);
        let all = m.edges.clone();
        assert!(bridge_edge_loops(&mut m, &all, 1, 0).unwrap_err().contains("form 1 closed loop"));
        let mut m = rings(8, 8, 1.0);
        let mut some = m.edges.clone();
        some.remove(0);
        assert!(bridge_edge_loops(&mut m, &some, 1, 0).unwrap_err().contains("some of the loops are closed"));
        assert!(bridge_edge_loops(&mut m, &[], 1, 0).unwrap_err().starts_with("nothing to"));
        let all = m.edges.clone();
        assert!(bridge_edge_loops(&mut m, &all, 0, 0).is_err());
    }

    #[test]
    fn tunnel_through_a_box_matches_blender() {
        let mut m = prim::cube(2.0);
        let caps: Vec<usize> = (0..6).filter(|&f| m.face_normal(f).z.abs() > 0.9).collect();
        let inner = inset::inset(&mut m, &caps, 0.5, 0.0, true).unwrap();
        let sel = bridge_faces(&mut m, &inner.faces, 1, 0).unwrap();
        assert_eq!(counts(&m), (16, 32, 16));
        assert_closed(&m);
        assert!(near(m.signed_volume(), 6.0), "a 1×1 tunnel through the 2×2×2 box");
        assert_eq!(sel.faces.len(), 4);
    }

    #[test]
    fn facing_cubes_join_into_one_solid() {
        let mut m = prim::cube(2.0);
        let mut other = prim::cube(2.0);
        other.translate(V3::X * 3.0);
        m.append(&other);
        let facing: Vec<usize> =
            (0..12).filter(|&f| (m.face_center(f).x - 1.0).abs() < 1e-9 || (m.face_center(f).x - 2.0).abs() < 1e-9).collect();
        assert_eq!(facing.len(), 2);
        bridge_faces(&mut m, &facing, 2, 0).unwrap();
        assert_eq!(counts(&m), (20, 36, 18));
        assert_closed(&m);
        assert!(near(m.signed_volume(), 20.0));
    }

    #[test]
    fn bridge_faces_rejects_bad_regions() {
        let mut m = prim::cube(2.0);
        assert!(bridge_faces(&mut m, &[0], 1, 0).unwrap_err().contains("at least 2 separate"));
        let sides: Vec<usize> = (0..6).filter(|&f| m.face_normal(f).z.abs() < 0.1).collect();
        let mut two = prim::cube(2.0);
        two.translate(V3::X * 3.0);
        m.append(&two);
        let mut faces = sides.clone();
        faces.push(6);
        assert!(bridge_faces(&mut m, &faces, 1, 0).unwrap_err().contains("2 boundary loops"));
        assert!(bridge_faces(&mut m, &[0, 99], 1, 0).unwrap_err().contains("does not exist"));
    }
}
