//! Adjacency built on demand, and the walks operators share: region boundaries, edge chains,
//! edge loops and edge rings.

use std::collections::{BTreeSet, HashMap};

use crate::{Edge, Mesh, V2, V3, ek, geom};

/// Adjacency of a mesh at the moment it was built. Rebuild it after changing topology.
pub struct Topology {
    /// Every distinct edge (face edges and wire edges), canonical.
    pub edges: Vec<Edge>,
    pub edge_id: HashMap<Edge, usize>,
    /// Faces using each edge.
    pub edge_faces: Vec<Vec<usize>>,
    /// Faces using each vertex.
    pub vert_faces: Vec<Vec<usize>>,
    /// Edge ids touching each vertex.
    pub vert_edges: Vec<Vec<usize>>,
    /// For each face, the edge id of corner `i` → `i + 1`.
    pub face_edges: Vec<Vec<usize>>,
}

impl Topology {
    pub fn new(m: &Mesh) -> Self {
        let mut t = Topology {
            edges: vec![],
            edge_id: HashMap::new(),
            edge_faces: vec![],
            vert_faces: vec![vec![]; m.verts.len()],
            vert_edges: vec![vec![]; m.verts.len()],
            face_edges: Vec::with_capacity(m.faces.len()),
        };
        for (fi, f) in m.faces.iter().enumerate() {
            let mut fe = Vec::with_capacity(f.len());
            for (a, b) in f.edges() {
                let e = t.intern(ek(a, b));
                if !t.edge_faces[e].contains(&fi) {
                    t.edge_faces[e].push(fi);
                }
                fe.push(e);
            }
            for &v in &f.verts {
                t.vert_faces[v].push(fi);
            }
            t.face_edges.push(fe);
        }
        for e in &m.edges {
            t.intern(*e);
        }
        t
    }

    fn intern(&mut self, e: Edge) -> usize {
        if let Some(&i) = self.edge_id.get(&e) {
            return i;
        }
        let i = self.edges.len();
        self.edges.push(e);
        self.edge_id.insert(e, i);
        self.edge_faces.push(vec![]);
        self.vert_edges[e[0]].push(i);
        self.vert_edges[e[1]].push(i);
        i
    }

    pub fn edge(&self, a: usize, b: usize) -> Option<usize> {
        self.edge_id.get(&ek(a, b)).copied()
    }

    /// Edge used by exactly one face.
    pub fn is_boundary(&self, e: usize) -> bool {
        self.edge_faces[e].len() == 1
    }

    /// Edge used by exactly two faces.
    pub fn is_manifold(&self, e: usize) -> bool {
        self.edge_faces[e].len() == 2
    }

    /// Edge no face uses.
    pub fn is_wire(&self, e: usize) -> bool {
        self.edge_faces[e].is_empty()
    }

    pub fn other_vert(&self, e: usize, v: usize) -> usize {
        let [a, b] = self.edges[e];
        if a == v { b } else { a }
    }

    /// Faces sharing an edge with face `f`.
    pub fn face_neighbors(&self, f: usize) -> Vec<usize> {
        let mut out: Vec<usize> = self.face_edges[f].iter().flat_map(|&e| self.edge_faces[e].iter().copied()).filter(|&g| g != f).collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    /// Angle in radians between the normals of the two faces of a manifold edge
    /// (0 = flat, π/2 = a cube's edge). None for other edges.
    pub fn dihedral(&self, m: &Mesh, e: usize) -> Option<f64> {
        match self.edge_faces[e][..] {
            [a, b] => Some(geom::angle(m.face_normal(a), m.face_normal(b))),
            _ => None,
        }
    }
}

/// Directed edges on the boundary of a face region, oriented like the region's faces
/// (so walking them keeps the region on the left, seen from the normal side).
/// An edge is on the boundary when exactly one of its faces is in the region.
pub fn region_boundary(m: &Mesh, t: &Topology, faces: &[usize]) -> Vec<(usize, usize)> {
    let inside: BTreeSet<usize> = faces.iter().copied().collect();
    let mut out = vec![];
    for &f in &inside {
        for (i, (a, b)) in m.faces[f].edges().enumerate() {
            let e = t.face_edges[f][i];
            if t.edge_faces[e].iter().filter(|g| inside.contains(g)).count() == 1 {
                out.push((a, b));
            }
        }
    }
    out
}

/// Chains directed edges end-to-start into closed vertex loops (e.g. the output of
/// [`region_boundary`]). Open chains are returned too, as they are. Each loop lists its
/// vertices once, in walking order.
pub fn chain_directed(edges: &[(usize, usize)]) -> Vec<Vec<usize>> {
    let mut next: HashMap<usize, Vec<usize>> = HashMap::new();
    let mut has_incoming: BTreeSet<usize> = BTreeSet::new();
    for &(a, b) in edges {
        next.entry(a).or_default().push(b);
        has_incoming.insert(b);
    }
    let mut used: BTreeSet<(usize, usize)> = BTreeSet::new();
    let mut loops = vec![];
    // Start open chains at vertices with no incoming edge, then close the rest.
    let mut starts: Vec<usize> = edges.iter().map(|e| e.0).filter(|a| !has_incoming.contains(a)).collect();
    starts.extend(edges.iter().map(|e| e.0));
    for s in starts {
        loop {
            let Some(&first) = next.get(&s).and_then(|ns| ns.iter().find(|&&n| !used.contains(&(s, n)))) else { break };
            let mut ring = vec![s];
            let mut cur = s;
            let mut nxt = first;
            loop {
                used.insert((cur, nxt));
                if nxt == s {
                    break;
                }
                ring.push(nxt);
                cur = nxt;
                match next.get(&cur).and_then(|ns| ns.iter().find(|&&n| !used.contains(&(cur, n)))) {
                    Some(&n) => nxt = n,
                    None => break,
                }
            }
            loops.push(ring);
        }
    }
    loops
}

/// Ordered vertex loops around a face region, wound like the region.
pub fn region_loops(m: &Mesh, t: &Topology, faces: &[usize]) -> Vec<Vec<usize>> {
    chain_directed(&region_boundary(m, t, faces))
}

/// Orders an unordered set of edges into chains of vertices. Returns `(verts, closed)` per
/// chain. Vertices where three or more of the edges meet end chains.
pub fn edge_chains(edges: &[Edge]) -> Vec<(Vec<usize>, bool)> {
    let mut adj: HashMap<usize, Vec<usize>> = HashMap::new();
    for e in edges.iter().copied().collect::<BTreeSet<Edge>>() {
        adj.entry(e[0]).or_default().push(e[1]);
        adj.entry(e[1]).or_default().push(e[0]);
    }
    let mut used: BTreeSet<Edge> = BTreeSet::new();
    let mut out = vec![];
    let walk = |start: usize, first: usize, used: &mut BTreeSet<Edge>| -> (Vec<usize>, bool) {
        let mut chain = vec![start];
        let (mut prev, mut cur) = (start, first);
        used.insert(ek(prev, cur));
        loop {
            if cur == start {
                return (chain, true);
            }
            chain.push(cur);
            let ns = &adj[&cur];
            if ns.len() != 2 {
                return (chain, false);
            }
            let n = if ns[0] == prev { ns[1] } else { ns[0] };
            if !used.insert(ek(cur, n)) {
                return (chain, false);
            }
            (prev, cur) = (cur, n);
        }
    };
    // Open chains first (from endpoints and branch points), then the remaining closed loops.
    let mut keys: Vec<usize> = adj.keys().copied().collect();
    keys.sort_unstable();
    for &v in keys.iter().filter(|v| adj[v].len() != 2) {
        for &n in &adj[&v].clone() {
            if !used.contains(&ek(v, n)) {
                out.push(walk(v, n, &mut used));
            }
        }
    }
    for &v in &keys {
        for &n in &adj[&v].clone() {
            if !used.contains(&ek(v, n)) {
                out.push(walk(v, n, &mut used));
            }
        }
    }
    out
}

/// The edge loop through edge `e` (edge ids, `e` included), Blender's Alt+click.
///
/// At a vertex with exactly four edges the loop continues along the edge that shares no face
/// with the edge it arrived by. Boundary edges continue along the boundary. The walk stops at
/// poles (other valences) or where it closes. Ordered from one end to the other.
pub fn edge_loop(m: &Mesh, t: &Topology, e: usize) -> Vec<usize> {
    let mut seen: BTreeSet<usize> = [e].into();
    let mut halves: Vec<Vec<usize>> = vec![];
    for &start_v in &t.edges[e] {
        let mut half = vec![];
        let (mut cur_e, mut v) = (e, start_v);
        while let Some(n) = loop_step(m, t, cur_e, v) {
            if !seen.insert(n) {
                break; // closed loop (or met the other half)
            }
            half.push(n);
            v = t.other_vert(n, v);
            cur_e = n;
        }
        halves.push(half);
    }
    let mut out: Vec<usize> = halves[1].iter().rev().copied().collect();
    out.push(e);
    out.extend(&halves[0]);
    out
}

fn loop_step(m: &Mesh, t: &Topology, e: usize, v: usize) -> Option<usize> {
    let around = &t.vert_edges[v];
    if t.is_boundary(e) {
        // Follow the boundary while it continues unambiguously.
        let nexts: Vec<usize> = around.iter().copied().filter(|&o| o != e && t.is_boundary(o)).collect();
        return (nexts.len() == 1).then(|| nexts[0]);
    }
    if around.len() != 4 || !t.is_manifold(e) {
        // The rim of an n-gon (a cylinder's cap) is followed around, like a boundary.
        let ngon = t.edge_faces[e].iter().copied().find(|&f| m.faces[f].verts.len() > 4)?;
        return around.iter().copied().find(|&o| o != e && t.edge_faces[o].contains(&ngon));
    }
    let faces_e = &t.edge_faces[e];
    around.iter().copied().find(|&o| o != e && t.edge_faces[o].iter().all(|f| !faces_e.contains(f)))
}

/// The edge ring through edge `e` (edge ids, `e` included), Blender's Ctrl+Alt+click: the
/// opposite edges across each quad, in both directions, until a non-quad or the boundary.
/// Ordered from one end to the other.
pub fn edge_ring(m: &Mesh, t: &Topology, e: usize) -> Vec<usize> {
    let mut seen: BTreeSet<usize> = [e].into();
    let mut sides: Vec<Vec<usize>> = vec![];
    let start_faces = t.edge_faces[e].clone();
    for &f0 in start_faces.iter().take(2) {
        let mut chain = vec![];
        let (mut cur_e, mut f) = (e, f0);
        loop {
            if m.faces[f].len() != 4 {
                break;
            }
            let k = t.face_edges[f].iter().position(|&x| x == cur_e).expect("edge in face");
            let opp = t.face_edges[f][(k + 2) % 4];
            if !seen.insert(opp) {
                break; // ring closed on itself
            }
            chain.push(opp);
            let Some(&nf) = t.edge_faces[opp].iter().find(|&&g| g != f) else { break };
            if t.edge_faces[opp].len() != 2 {
                break;
            }
            (cur_e, f) = (opp, nf);
        }
        sides.push(chain);
    }
    let mut out: Vec<usize> = sides.first().cloned().unwrap_or_default();
    out.reverse();
    out.push(e);
    if let Some(s) = sides.get(1) {
        out.extend(s);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::prim::{self, Fill};

    #[test]
    fn cube_top_region_has_one_loop_of_four() {
        let m = prim::cube(2.0);
        let t = Topology::new(&m);
        let top: Vec<usize> = (0..6).filter(|&f| m.face_normal(f).z > 0.9).collect();
        let loops = region_loops(&m, &t, &top);
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].len(), 4);
        // Same winding as the face: walking the loop keeps the top face on the left.
        let pts: Vec<_> = loops[0].iter().map(|&v| m.verts[v]).collect();
        assert!(geom::polygon_normal(&pts).z > 0.9);
    }

    #[test]
    fn grid_loop_and_ring() {
        let m = prim::grid(4, 3, 2.0); // 4 x 3 quads
        let t = Topology::new(&m);
        // A horizontal interior edge between rows: its loop runs across the whole grid.
        let e = (0..t.edges.len())
            .find(|&e| {
                let [a, b] = t.edges[e];
                let (pa, pb) = (m.verts[a], m.verts[b]);
                (pa.y - pb.y).abs() < 1e-9 && pa.y.abs() < 0.5 && pa.x.min(pb.x) > -0.1 && pa.x.min(pb.x) < 0.1
            })
            .expect("edge");
        assert_eq!(edge_loop(&m, &t, e).len(), 4);
        assert_eq!(edge_ring(&m, &t, e).len(), 4); // 3 rows of quads → 4 parallel edges
        // A cylinder's rim edge (cap n-gon on one side) loops all the way round the cap.
        let m = prim::cylinder(1.0, 2.0, 12, Fill::Ngon);
        let t = Topology::new(&m);
        let rim = (0..t.edges.len()).find(|&e| t.edges[e].iter().all(|&v| m.verts[v].z > 0.9)).expect("rim edge");
        assert_eq!(edge_loop(&m, &t, rim).len(), 12);
    }

    #[test]
    fn chains_split_open_and_closed() {
        let edges = [ek(0, 1), ek(1, 2), ek(5, 6), ek(6, 7), ek(7, 5)];
        let chains = edge_chains(&edges);
        assert_eq!(chains.len(), 2);
        assert!(chains.iter().any(|(c, closed)| !closed && c.len() == 3));
        assert!(chains.iter().any(|(c, closed)| *closed && c.len() == 3));
    }
}

/// Reverses face `f` if it runs along a shared edge in the same direction as a neighbour,
/// so a new face's normal agrees with the surface around it. Returns true if it flipped.
pub fn orient_to_neighbors(m: &mut Mesh, f: usize) -> bool {
    let mine: BTreeSet<(usize, usize)> = m.faces[f].edges().collect();
    let clash = m.faces.iter().enumerate().any(|(g, face)| g != f && face.edges().any(|d| mine.contains(&d)));
    if clash {
        m.faces[f].reverse();
    }
    clash
}

/// Closes every closed chain in `edges` with an n-gon (Blender's F on an edge loop), wound to
/// agree with the faces around the hole. A chain lying inside another chain in the same plane
/// (the inner wall of a cut through a hollow part) is a hole in that chain's fill, which is then
/// made of triangles. Open chains are skipped. Returns the new faces.
pub fn fill_loops(m: &mut Mesh, edges: &[Edge]) -> Vec<usize> {
    let rings: Vec<Vec<usize>> = edge_chains(edges).into_iter().filter(|(r, closed)| *closed && r.len() >= 3).map(|(r, _)| r).collect();
    let pts = |m: &Mesh, r: &[usize]| r.iter().map(|&v| m.verts[v]).collect::<Vec<_>>();
    let info: Vec<(V3, f64, V3)> = rings
        .iter()
        .map(|r| {
            let p = pts(m, r);
            (geom::polygon_normal(&p), geom::polygon_area(&p), geom::centroid(&p))
        })
        .collect();
    // is ring b inside ring a, in a's plane?
    let inside = |a: usize, b: usize| -> bool {
        let ((na, aa, ca), (nb, ab, _)) = (info[a], info[b]);
        if a == b || ab >= aa || na.dot(nb).abs() < 1.0 - 1e-6 {
            return false;
        }
        let tol = 1e-6 * aa.sqrt().max(1e-9);
        if rings[b].iter().any(|&v| geom::plane_dist(m.verts[v], ca, na).abs() > tol) {
            return false;
        }
        let (u, v) = geom::plane_basis(na);
        let flat = |p: V3| V2::new(p.dot(u), p.dot(v));
        let poly: Vec<V2> = rings[a].iter().map(|&i| flat(m.verts[i])).collect();
        point_in_polygon(flat(m.verts[rings[b][0]]), &poly)
    };
    let parent: Vec<Option<usize>> =
        (0..rings.len()).map(|b| (0..rings.len()).filter(|&a| inside(a, b)).min_by(|&x, &y| info[x].1.total_cmp(&info[y].1))).collect();
    let depth = |mut r: usize| {
        let mut d = 0;
        while let Some(p) = parent[r] {
            d += 1;
            r = p;
        }
        d
    };
    let mut out = vec![];
    for r in (0..rings.len()).filter(|&r| depth(r) % 2 == 0) {
        let ring = &rings[r];
        let holes: Vec<&Vec<usize>> = (0..rings.len()).filter(|&h| parent[h] == Some(r)).map(|h| &rings[h]).collect();
        let like = m.faces.iter().position(|face| face.edges().any(|(a, b)| ek(a, b) == ek(ring[0], ring[1])));
        let new: Vec<usize> = if holes.is_empty() {
            vec![m.add_face(ring.clone())]
        } else {
            let merged = keyhole(m, ring, &holes, info[r].0);
            let tris: Vec<[usize; 3]> = geom::triangulate(&pts(m, &merged)).into_iter().map(|t| t.map(|k| merged[k])).collect();
            tris.into_iter().filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2]).map(|t| m.add_face(t.to_vec())).collect()
        };
        if let Some(l) = like {
            for &f in &new {
                m.faces[f].mat = m.faces[l].mat;
                m.faces[f].smooth = m.faces[l].smooth;
            }
        }
        // orient by a face on the rim (it borders the old surface), the rest follow it
        let rim: BTreeSet<Edge> = ring.iter().enumerate().map(|(k, &v)| ek(v, ring[(k + 1) % ring.len()])).collect();
        let probe = new.iter().copied().find(|&f| m.faces[f].edges().any(|(a, b)| rim.contains(&ek(a, b)))).or(new.first().copied());
        if let Some(p) = probe
            && orient_to_neighbors(m, p)
        {
            new.iter().filter(|&&f| f != p).for_each(|&f| m.faces[f].reverse());
        }
        out.extend(new);
    }
    m.tidy_wire_edges();
    out
}

fn point_in_polygon(p: V2, poly: &[V2]) -> bool {
    let mut inside = false;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            inside = !inside;
        }
    }
    inside
}

/// One ring that runs around `outer`, along a bridge edge into each hole, around it and back, so
/// a polygon with holes triangulates as a simple polygon. Each bridge goes to the nearest outer
/// vertex it can reach without crossing an edge.
fn keyhole(m: &Mesh, outer: &[usize], holes: &[&Vec<usize>], n: V3) -> Vec<usize> {
    let (bu, bv) = geom::plane_basis(n);
    let q = |v: usize| V2::new(m.verts[v].dot(bu), m.verts[v].dot(bv));
    let area = |r: &[usize]| (0..r.len()).map(|k| q(r[k]).perp_dot(q(r[(k + 1) % r.len()]))).sum::<f64>();
    let outer_ccw = area(outer) > 0.0;
    let mut holes: Vec<Vec<usize>> = holes
        .iter()
        .map(|h| {
            let mut h = h.to_vec();
            if (area(&h) > 0.0) == outer_ccw {
                h.reverse(); // holes wind against the outer ring
            }
            h
        })
        .collect();
    let max_x = |h: &[usize]| h.iter().map(|&v| q(v).x).fold(f64::MIN, f64::max);
    holes.sort_by(|a, b| max_x(b).total_cmp(&max_x(a)));
    let segs = |r: &[usize]| (0..r.len()).map(|k| (q(r[k]), q(r[(k + 1) % r.len()]))).collect::<Vec<_>>();
    let cross = |a: V2, b: V2, c: V2| (b - a).perp_dot(c - a);
    let mut merged = outer.to_vec();
    for (i, h) in holes.iter().enumerate() {
        let mi = (0..h.len()).max_by(|&a, &b| q(h[a]).x.total_cmp(&q(h[b]).x)).unwrap();
        let mp = q(h[mi]);
        let mut walls = segs(&merged);
        holes[i..].iter().for_each(|h| walls.extend(segs(h)));
        let clear = |o: V2| {
            !walls.iter().any(|&(a, b)| {
                a != o && b != o && a != mp && b != mp && cross(mp, o, a) * cross(mp, o, b) < 0.0 && cross(a, b, mp) * cross(a, b, o) < 0.0
            })
        };
        let dist = |k: &usize| q(merged[*k]).distance(mp);
        let best = (0..merged.len())
            .filter(|&k| clear(q(merged[k])))
            .min_by(|a, b| dist(a).total_cmp(&dist(b)))
            .unwrap_or_else(|| (0..merged.len()).min_by(|a, b| dist(a).total_cmp(&dist(b))).unwrap());
        let mut ins: Vec<usize> = (0..=h.len()).map(|k| h[(mi + k) % h.len()]).collect();
        ins.push(merged[best]);
        merged.splice(best + 1..best + 1, ins);
    }
    merged
}

#[cfg(test)]
mod fill_tests {
    use super::*;
    use crate::prim;

    #[test]
    fn a_loop_inside_another_becomes_a_hole() {
        let mut m = Mesh::new();
        let sq = |m: &mut Mesh, r: f64| (0..4).map(|k| m.add_vert(V3::new([r, -r, -r, r][k], [r, r, -r, -r][k], 0.0))).collect::<Vec<_>>();
        let (outer, inner) = (sq(&mut m, 1.0), sq(&mut m, 0.5));
        let ring = |r: &[usize]| (0..4).map(|k| ek(r[k], r[(k + 1) % 4])).collect::<Vec<_>>();
        let edges: Vec<Edge> = ring(&outer).into_iter().chain(ring(&inner)).collect();
        let new = fill_loops(&mut m, &edges);
        m.validate().unwrap();
        let area: f64 = new.iter().map(|&f| m.face_area(f)).sum();
        assert!((area - 3.0).abs() < 1e-9, "the fill should cover the ring only, got area {area}");
        let n0 = m.face_normal(new[0]);
        assert!(new.iter().all(|&f| m.face_normal(f).dot(n0) > 0.999), "faces should agree");
    }

    #[test]
    fn refilling_a_removed_cube_face_restores_a_closed_outward_mesh() {
        let mut m = prim::cube(2.0);
        let top = (0..6).find(|&f| m.face_normal(f).z > 0.9).unwrap();
        let ring: Vec<Edge> = m.faces[top].edges().map(|(a, b)| ek(a, b)).collect();
        m.remove_faces(&[top]);
        let new = fill_loops(&mut m, &ring);
        assert_eq!(new.len(), 1);
        assert!(m.face_normal(new[0]).z > 0.9, "faces up like the rest of the cube");
        assert!((m.signed_volume() - 8.0).abs() < 1e-9);
    }
}
