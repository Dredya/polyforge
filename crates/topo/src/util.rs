//! Helpers the operators share: argument checks, joining face rings, vertex cleanup.

use std::collections::{HashMap, HashSet};

use polyforge_mesh::{Edge, Face, Mesh, Topology, V2, V3, ek};

use crate::Result;

/// Sorted, deduplicated vertex indices; errors on an empty list or an index out of range.
pub(crate) fn verts_arg(m: &Mesh, verts: &[usize], what: &str) -> Result<Vec<usize>> {
    if verts.is_empty() {
        return Err(format!("nothing to {what}: pass the indices of the vertices to {what}"));
    }
    let n = m.verts.len();
    if let Some(&v) = verts.iter().find(|&&v| v >= n) {
        return Err(format!("vertex {v} does not exist: the mesh has {n} vertices (indices 0..{n})"));
    }
    let mut out = verts.to_vec();
    out.sort_unstable();
    out.dedup();
    Ok(out)
}

/// Sorted, deduplicated face indices; errors on an empty list or an index out of range.
pub(crate) fn faces_arg(m: &Mesh, faces: &[usize], what: &str) -> Result<Vec<usize>> {
    if faces.is_empty() {
        return Err(format!("nothing to {what}: pass the indices of the faces to {what}"));
    }
    let n = m.faces.len();
    if let Some(&f) = faces.iter().find(|&&f| f >= n) {
        return Err(format!("face {f} does not exist: the mesh has {n} faces (indices 0..{n})"));
    }
    let mut out = faces.to_vec();
    out.sort_unstable();
    out.dedup();
    Ok(out)
}

/// Canonical, deduplicated edges that all exist in the mesh (face or wire edges).
pub(crate) fn edges_arg(m: &Mesh, t: &Topology, edges: &[Edge], what: &str) -> Result<Vec<Edge>> {
    if edges.is_empty() {
        return Err(format!("nothing to {what}: pass the edges to {what} as vertex pairs [a, b]"));
    }
    let n = m.verts.len();
    let mut out = Vec::with_capacity(edges.len());
    for &[a, b] in edges {
        if a >= n || b >= n {
            return Err(format!("edge [{a}, {b}] uses a vertex that does not exist: the mesh has {n} vertices (indices 0..{n})"));
        }
        if a == b {
            return Err(format!("edge [{a}, {b}] joins a vertex to itself: pass two different vertices"));
        }
        if t.edge(a, b).is_none() {
            return Err(format!("[{a}, {b}] is not an edge of the mesh: pass pairs of vertices joined by an edge"));
        }
        out.push(ek(a, b));
    }
    out.sort_unstable();
    out.dedup();
    Ok(out)
}

/// An angle limit in radians: finite and not negative.
pub(crate) fn angle_arg(angle: f64, name: &str) -> Result<f64> {
    if angle.is_finite() && angle >= 0.0 { Ok(angle) } else { Err(format!("{name} must be an angle in radians, 0 or more (got {angle})")) }
}

/// A finite point or direction.
pub(crate) fn vec_arg(v: V3, name: &str) -> Result<V3> {
    if v.is_finite() { Ok(v) } else { Err(format!("{name} must be finite (got {v})")) }
}

/// Size of the mesh's bounding box (its largest side), at least `f64::MIN_POSITIVE`.
pub(crate) fn mesh_scale(m: &Mesh) -> f64 {
    m.bbox().map_or(1.0, |(lo, hi)| (hi - lo).max_element()).max(f64::MIN_POSITIVE)
}

/// Deletes the `cand` vertices that no face or wire edge uses. Returns the old → new vertex map.
pub(crate) fn drop_unused(m: &mut Mesh, cand: impl IntoIterator<Item = usize>) -> Vec<Option<usize>> {
    let mut used = vec![false; m.verts.len()];
    m.faces.iter().flat_map(|f| &f.verts).for_each(|&v| used[v] = true);
    m.edges.iter().flatten().for_each(|&v| used[v] = true);
    let mut gone = vec![false; m.verts.len()];
    cand.into_iter().filter(|&v| !used[v]).for_each(|v| gone[v] = true);
    let mut map = vec![None; m.verts.len()];
    let mut n = 0;
    for (v, g) in gone.iter().enumerate() {
        if !g {
            map[v] = Some(n);
            n += 1;
        }
    }
    if n < m.verts.len() {
        m.remap_verts(&map, n);
    }
    map
}

/// Adds edges as wire edges unless a face already uses them (degenerate and duplicate ones are dropped).
pub(crate) fn add_wire_edges(m: &mut Mesh, edges: impl IntoIterator<Item = Edge>) {
    m.edges.extend(edges.into_iter().map(|e| ek(e[0], e[1])));
    m.tidy_wire_edges();
}

/// Drops sharp/seam/crease marks on edges the mesh no longer has.
pub(crate) fn tidy_marks(m: &mut Mesh) {
    if m.sharp.is_empty() && m.seams.is_empty() && m.creases.is_empty() {
        return;
    }
    let edges: HashSet<Edge> = m.edge_list().into_iter().collect();
    for marks in [&mut m.sharp, &mut m.seams, &mut m.creases] {
        marks.retain(|e| edges.contains(e));
    }
}

/// Outline loops of a face region as (vertex, face, corner) steps, each loop walked the way the region's
/// faces wind. None when the outline touches itself at a vertex or does not close.
pub(crate) fn outline(m: &Mesh, t: &Topology, faces: &[usize]) -> Option<Vec<Vec<(usize, usize, usize)>>> {
    let inside: HashSet<usize> = faces.iter().copied().collect();
    let mut next: HashMap<usize, (usize, usize, usize)> = HashMap::new();
    for &f in &inside {
        let fv = &m.faces[f].verts;
        for i in 0..fv.len() {
            let e = t.face_edges[f][i];
            if t.edge_faces[e].iter().filter(|g| inside.contains(g)).count() == 1
                && next.insert(fv[i], (fv[(i + 1) % fv.len()], f, i)).is_some()
            {
                return None;
            }
        }
    }
    let mut starts: Vec<usize> = next.keys().copied().collect();
    starts.sort_unstable();
    let mut seen = HashSet::new();
    let mut loops = vec![];
    for s in starts {
        if seen.contains(&s) {
            continue;
        }
        let (mut lp, mut v) = (vec![], s);
        while seen.insert(v) {
            let (w, f, i) = *next.get(&v)?;
            lp.push((v, f, i));
            v = w;
        }
        if v != s {
            return None;
        }
        loops.push(lp);
    }
    Some(loops)
}

/// Joins two rings wound the same way across the edges they share. Valid only when they share exactly one
/// run of edges and touch nowhere else, so the result is a simple ring (no hole, no pinch). Returns the
/// joined ring as `(from_b, corner)` steps.
pub(crate) fn join_rings(a: &[usize], b: &[usize]) -> Option<Vec<(bool, usize)>> {
    let (na, nb) = (a.len(), b.len());
    let pos_b: HashMap<usize, usize> = b.iter().enumerate().map(|(i, &v)| (v, i)).collect();
    let shared: Vec<bool> = (0..na)
        .map(|i| {
            let (u, v) = (a[i], a[(i + 1) % na]);
            pos_b.get(&v).is_some_and(|&j| b[(j + 1) % nb] == u)
        })
        .collect();
    let mut runs = (0..na).filter(|&i| shared[i] && !shared[(i + na - 1) % na]);
    let s = runs.next()?;
    if runs.next().is_some() {
        return None; // two runs: the joined face would wrap around a hole
    }
    let mut e = s;
    while shared[e % na] {
        e += 1;
    }
    let e = e % na;
    let mut out = vec![];
    let mut i = e;
    loop {
        out.push((false, i));
        if i == s {
            break;
        }
        i = (i + 1) % na;
    }
    let (js, je) = (pos_b[&a[s]], pos_b[&a[e]]);
    let mut j = (js + 1) % nb;
    while j != je {
        out.push((true, j));
        j = (j + 1) % nb;
    }
    let mut seen = HashSet::new();
    let simple = out.iter().all(|&(fb, k)| seen.insert(if fb { b[k] } else { a[k] }));
    (simple && out.len() >= 3).then_some(out)
}

/// A face being joined with others: its ring and per-corner UVs (empty when it has none).
#[derive(Clone, Debug)]
pub(crate) struct Ring {
    pub verts: Vec<usize>,
    pub uv: Vec<V2>,
}

/// Greedy face joining across shared edges that keeps every face a simple ring.
pub(crate) struct Joiner {
    /// One slot per face of the mesh it was built from; None once joined into another slot.
    pub rings: Vec<Option<Ring>>,
    changed: Vec<bool>,
    owner: HashMap<(usize, usize), usize>,
}

impl Joiner {
    pub fn new(m: &Mesh) -> Joiner {
        let mut owner = HashMap::new();
        for (f, face) in m.faces.iter().enumerate() {
            for d in face.edges() {
                owner.insert(d, f);
            }
        }
        let rings = m.faces.iter().map(|f| Some(Ring { verts: f.verts.clone(), uv: f.uv.clone() })).collect();
        Joiner { rings, changed: vec![false; m.faces.len()], owner }
    }

    /// Slot whose ring walks `a → b`.
    pub fn owner(&self, a: usize, b: usize) -> Option<usize> {
        self.owner.get(&(a, b)).copied()
    }

    /// The two slots on either side of edge `a`–`b`, if both exist and differ.
    pub fn across(&self, a: usize, b: usize) -> Option<(usize, usize)> {
        let (f, g) = (self.owner(a, b)?, self.owner(b, a)?);
        (f != g).then_some((f, g))
    }

    /// Joins slot `g` into slot `f` if the result is a simple ring. Returns whether it joined.
    pub fn join(&mut self, f: usize, g: usize) -> bool {
        let (Some(rf), Some(rg)) = (&self.rings[f], &self.rings[g]) else { return false };
        if f == g {
            return false;
        }
        let Some(steps) = join_rings(&rf.verts, &rg.verts) else { return false };
        let uv = rf.uv.len() == rf.verts.len() && rg.uv.len() == rg.verts.len();
        let ring = Ring {
            verts: steps.iter().map(|&(fb, k)| if fb { rg.verts[k] } else { rf.verts[k] }).collect(),
            uv: if uv { steps.iter().map(|&(fb, k)| if fb { rg.uv[k] } else { rf.uv[k] }).collect() } else { vec![] },
        };
        for r in [rf, rg] {
            let n = r.verts.len();
            for i in 0..n {
                let d = (r.verts[i], r.verts[(i + 1) % n]);
                if matches!(self.owner.get(&d), Some(&o) if o == f || o == g) {
                    self.owner.remove(&d);
                }
            }
        }
        let n = ring.verts.len();
        for i in 0..n {
            self.owner.insert((ring.verts[i], ring.verts[(i + 1) % n]), f);
        }
        self.rings[f] = Some(ring);
        self.rings[g] = None;
        self.changed[f] = true;
        true
    }

    /// Writes the rings back: joined faces take their slot's material and shading, the rest stay as they
    /// were. Returns the new index of every surviving slot.
    pub fn apply(self, m: &mut Mesh) -> Vec<Option<usize>> {
        let old = std::mem::take(&mut m.faces);
        let mut map = vec![None; old.len()];
        for (i, (face, ring)) in old.into_iter().zip(self.rings).enumerate() {
            let Some(ring) = ring else { continue };
            map[i] = Some(m.faces.len());
            m.faces.push(if self.changed[i] { Face { verts: ring.verts, uv: ring.uv, ..face } } else { face });
        }
        map
    }
}

/// Removes vertices that have exactly two neighbours and pass `straight(prev, v, next)` from the faces
/// using them (each must keep at least 3 corners; vertices on wire edges stay). Returns the vertices
/// removed; they are left unused for the caller to drop.
pub(crate) fn dissolve_straight(m: &mut Mesh, cand: impl IntoIterator<Item = usize>, straight: impl Fn(V3, V3, V3) -> bool) -> Vec<usize> {
    let mut nbrs: Vec<Vec<usize>> = vec![vec![]; m.verts.len()];
    let mut vfaces: Vec<Vec<usize>> = vec![vec![]; m.verts.len()];
    for (fi, f) in m.faces.iter().enumerate() {
        for (a, b) in f.edges() {
            nbrs[a].push(b);
            nbrs[b].push(a);
        }
        f.verts.iter().for_each(|&v| vfaces[v].push(fi));
    }
    let mut on_wire = vec![false; m.verts.len()];
    m.edges.iter().flatten().for_each(|&v| on_wire[v] = true);
    for n in &mut nbrs {
        n.sort_unstable();
        n.dedup();
    }
    let mut removed = vec![];
    for v in cand {
        if on_wire[v] || nbrs[v].len() != 2 || vfaces[v].is_empty() {
            continue;
        }
        let (u, w) = (nbrs[v][0], nbrs[v][1]);
        if !straight(m.verts[u], m.verts[v], m.verts[w]) || vfaces[v].iter().any(|&f| m.faces[f].len() <= 3) {
            continue;
        }
        for &f in &vfaces[v] {
            let face = &mut m.faces[f];
            if let Some(i) = face.corner_of(v) {
                face.verts.remove(i);
                if face.uv.len() > i {
                    face.uv.remove(i);
                }
            }
        }
        for (x, y) in [(u, w), (w, u)] {
            for n in nbrs[x].iter_mut().filter(|n| **n == v) {
                *n = y;
            }
            nbrs[x].sort_unstable();
            nbrs[x].dedup();
        }
        nbrs[v].clear();
        removed.push(v);
    }
    removed
}

/// Splits whichever ring holds corners `a` and `b` (not neighbours in it) along the chord between them.
/// Returns whether one did.
pub(crate) fn split_along(rings: &mut Vec<Vec<usize>>, a: usize, b: usize) -> bool {
    for r in 0..rings.len() {
        let ring = &rings[r];
        let (Some(i), Some(j)) = (ring.iter().position(|&c| c == a), ring.iter().position(|&c| c == b)) else { continue };
        let (i, j) = (i.min(j), i.max(j));
        if j - i < 2 || i + ring.len() - j < 2 {
            continue;
        }
        let other: Vec<usize> = ring[j..].iter().chain(&ring[..=i]).copied().collect();
        rings[r] = ring[i..=j].to_vec();
        rings.push(other);
        return true;
    }
    false
}

/// The part of `face` on the given corners (UVs included when it has them).
pub(crate) fn sub_face(face: &Face, corners: &[usize]) -> Face {
    Face {
        verts: corners.iter().map(|&i| face.verts[i]).collect(),
        uv: if face.uv.len() == face.len() { corners.iter().map(|&i| face.uv[i]).collect() } else { vec![] },
        ..face.clone()
    }
}

/// True when `v` lies within `tol` of the segment `u`–`w`, strictly between its ends.
pub(crate) fn on_segment(u: V3, v: V3, w: V3, tol: f64) -> bool {
    let d = w - u;
    let len2 = d.length_squared();
    if len2 <= 0.0 {
        return false;
    }
    let t = (v - u).dot(d) / len2;
    t > 0.0 && t < 1.0 && (u + d * t).distance(v) <= tol
}

#[cfg(test)]
pub(crate) mod testing {
    use polyforge_mesh::{Mesh, Topology};

    /// Every edge has exactly two faces.
    pub fn closed(m: &Mesh) -> bool {
        let t = Topology::new(m);
        t.edge_faces.iter().all(|f| f.len() == 2)
    }

    /// Valid, closed and wound outwards (consistent winding: every edge is walked once each way).
    pub fn assert_solid(m: &Mesh) {
        m.validate().unwrap();
        assert!(closed(m), "not closed: {} edges without two faces", Topology::new(m).edge_faces.iter().filter(|f| f.len() != 2).count());
        let mut dirs = std::collections::HashSet::new();
        for f in &m.faces {
            for d in f.edges() {
                assert!(dirs.insert(d), "edge {d:?} walked twice the same way");
            }
        }
        assert!(m.signed_volume() > 0.0, "inside out");
    }

    pub fn approx(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    /// Validates, then gives (verts, edges, faces) and the sorted face sizes.
    pub fn counts(m: &Mesh) -> (usize, usize, usize, Vec<usize>) {
        m.validate().unwrap();
        let mut sizes: Vec<usize> = m.faces.iter().map(|f| f.len()).collect();
        sizes.sort_unstable();
        (m.verts.len(), m.edge_list().len(), m.faces.len(), sizes)
    }

    /// The vertex at `p`.
    pub fn vert_at(m: &Mesh, p: polyforge_mesh::V3) -> usize {
        (0..m.verts.len()).find(|&v| m.verts[v].distance(p) < 1e-9).unwrap_or_else(|| panic!("no vertex at {p}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn join_rings_shares_one_run() {
        // Two quads side by side: 0 1 4 3 and 1 2 5 4 share edge 1-4.
        let j = join_rings(&[0, 1, 4, 3], &[1, 2, 5, 4]).unwrap();
        let ring: Vec<usize> = j.iter().map(|&(fb, k)| if fb { [1, 2, 5, 4][k] } else { [0, 1, 4, 3][k] }).collect();
        assert_eq!(ring, vec![4, 3, 0, 1, 2, 5]);
        // Not adjacent, or adjacent with opposite winding.
        assert!(join_rings(&[0, 1, 2], &[3, 4, 5]).is_none());
        assert!(join_rings(&[0, 1, 4, 3], &[1, 4, 5, 2]).is_none());
    }

    #[test]
    fn join_rings_refuses_holes_and_pinches() {
        // A C-shape 0..7 around a hole, and a face closing it along two separate runs.
        let c = [0, 1, 2, 3, 4, 5, 6, 7];
        assert!(join_rings(&c, &[1, 0, 9, 6, 5]).is_none());
        // Touching at vertex 3 besides the shared edge 0-1.
        assert!(join_rings(&[0, 1, 2, 3], &[1, 0, 7, 3, 8]).is_none());
    }

    #[test]
    fn straight_vertex_is_dissolved_from_both_faces() {
        // Two quads sharing a split edge 1-6-4 (6 is straight between 1 and 4).
        let mut m = Mesh::from_faces(
            [(0., 0.), (1., 0.), (2., 0.), (0., 2.), (1., 2.), (2., 2.), (1., 1.)].map(|(x, y)| V3::new(x, y, 0.0)).to_vec(),
            vec![vec![0, 1, 6, 4, 3], vec![1, 2, 5, 4, 6]],
        );
        let gone = dissolve_straight(&mut m, [6], |u, v, w| on_segment(u, v, w, 1e-9));
        assert_eq!(gone, vec![6]);
        drop_unused(&mut m, gone);
        m.validate().unwrap();
        assert_eq!((m.verts.len(), m.faces[0].len(), m.faces[1].len()), (6, 4, 4));
    }
}
