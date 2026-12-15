//! Helpers the operators share: input checks, face regions, corner groups, offsets and the
//! bookkeeping of replacing faces.

use std::collections::{BTreeSet, HashMap};

use polyforge_mesh::{Edge, Face, Mesh, Topology, V2, V3, ek, geom};

use crate::Result;

/// Most segments, cuts or steps one call may ask for, so a typo cannot exhaust memory.
pub(crate) const MAX_STEPS: usize = 10_000;

pub(crate) fn finite(x: f64, what: &str) -> Result<()> {
    if x.is_finite() { Ok(()) } else { Err(format!("{what} must be a finite number, got {x}")) }
}

pub(crate) fn finite_v(v: V3, what: &str) -> Result<()> {
    if v.is_finite() { Ok(()) } else { Err(format!("{what} must be a finite vector, got {v}")) }
}

/// Err unless `1 <= n <= max`.
pub(crate) fn count(n: usize, what: &str, max: usize) -> Result<()> {
    if (1..=max).contains(&n) { Ok(()) } else { Err(format!("{what} must be between 1 and {max}, got {n}")) }
}

/// The faces sorted and deduplicated; Err if there are none or one does not exist.
pub(crate) fn check_faces(m: &Mesh, faces: &[usize], op: &str) -> Result<Vec<usize>> {
    if faces.is_empty() {
        return Err(format!("nothing to {op}: pass the faces to {op}"));
    }
    if let Some(&f) = faces.iter().find(|&&f| f >= m.faces.len()) {
        return Err(format!("{op}: face {f} does not exist; the mesh has {} faces", m.faces.len()));
    }
    let mut out = faces.to_vec();
    out.sort_unstable();
    out.dedup();
    Ok(out)
}

/// The vertices sorted and deduplicated; Err if there are none or one does not exist.
pub(crate) fn check_verts(m: &Mesh, verts: &[usize], op: &str) -> Result<Vec<usize>> {
    if verts.is_empty() {
        return Err(format!("nothing to {op}: pass the vertices to {op}"));
    }
    if let Some(&v) = verts.iter().find(|&&v| v >= m.verts.len()) {
        return Err(format!("{op}: vertex {v} does not exist; the mesh has {} vertices", m.verts.len()));
    }
    let mut out = verts.to_vec();
    out.sort_unstable();
    out.dedup();
    Ok(out)
}

/// The edges made canonical, sorted and deduplicated; Err if there are none or one is not an
/// edge of the mesh.
pub(crate) fn check_edges(m: &Mesh, t: &Topology, edges: &[Edge], op: &str) -> Result<Vec<Edge>> {
    if edges.is_empty() {
        return Err(format!("nothing to {op}: pass the edges to {op}"));
    }
    let n = m.verts.len();
    let mut out = Vec::with_capacity(edges.len());
    for &[a, b] in edges {
        if a >= n || b >= n {
            return Err(format!("{op}: edge [{a}, {b}] uses a vertex that does not exist; the mesh has {n} vertices"));
        }
        if t.edge(a, b).is_none() {
            return Err(format!("{op}: [{a}, {b}] is not an edge of the mesh (no face or wire edge joins those vertices)"));
        }
        out.push(ek(a, b));
    }
    out.sort_unstable();
    out.dedup();
    Ok(out)
}

/// Splits faces into groups connected through shared edges.
pub(crate) fn regions(t: &Topology, faces: &[usize]) -> Vec<Vec<usize>> {
    let inside: BTreeSet<usize> = faces.iter().copied().collect();
    let mut seen = BTreeSet::new();
    let mut out = vec![];
    for &f in faces {
        if !seen.insert(f) {
            continue;
        }
        let (mut comp, mut stack) = (vec![f], vec![f]);
        while let Some(g) = stack.pop() {
            for &e in &t.face_edges[g] {
                for &h in &t.edge_faces[e] {
                    if inside.contains(&h) && seen.insert(h) {
                        comp.push(h);
                        stack.push(h);
                    }
                }
            }
        }
        comp.sort_unstable();
        out.push(comp);
    }
    out
}

/// Directed boundary edges `(a, b, f)` of a face region, as its face `f` runs them.
pub(crate) fn boundary(m: &Mesh, t: &Topology, inside: &BTreeSet<usize>) -> Vec<(usize, usize, usize)> {
    let mut out = vec![];
    for &f in inside {
        for (i, (a, b)) in m.faces[f].edges().enumerate() {
            let e = t.face_edges[f][i];
            if t.edge_faces[e].iter().filter(|g| inside.contains(g)).count() == 1 {
                out.push((a, b, f));
            }
        }
    }
    out
}

/// Groups the region's faces around each of `verts`: faces joined through region edges at
/// the vertex share a group, so a region that touches itself at a vertex gets one group per
/// side. Returns (vertex, face) → group and the vertex of each group.
pub(crate) fn corner_groups(
    t: &Topology,
    inside: &BTreeSet<usize>,
    verts: &BTreeSet<usize>,
) -> (HashMap<(usize, usize), usize>, Vec<usize>) {
    fn find(r: &mut [usize], mut x: usize) -> usize {
        while r[x] != x {
            x = r[x];
        }
        x
    }
    let mut group = HashMap::new();
    let mut owner = vec![];
    for &v in verts {
        let mut fs: Vec<usize> = t.vert_faces[v].iter().copied().filter(|f| inside.contains(f)).collect();
        fs.sort_unstable();
        fs.dedup();
        let mut root: Vec<usize> = (0..fs.len()).collect();
        for &e in &t.vert_edges[v] {
            let ids: Vec<usize> = t.edge_faces[e].iter().filter_map(|f| fs.binary_search(f).ok()).collect();
            for w in ids.windows(2) {
                let (a, b) = (find(&mut root, w[0]), find(&mut root, w[1]));
                root[a.max(b)] = a.min(b);
            }
        }
        let mut ids = HashMap::new();
        for (i, &f) in fs.iter().enumerate() {
            let r = find(&mut root, i);
            let g = *ids.entry(r).or_insert_with(|| {
                owner.push(v);
                owner.len() - 1
            });
            group.insert((v, f), g);
        }
    }
    (group, owner)
}

/// Offset per vertex of `faces` that moves the surface one unit along its normals while
/// keeping it parallel: the corner-angle weighted normal, lengthened by 1/cos of its angle to
/// each face (clamped at 10×), so corners keep the thickness even.
pub(crate) fn shell_dirs(m: &Mesh, faces: &[usize]) -> HashMap<usize, V3> {
    let mut acc: HashMap<usize, Vec<(V3, f64)>> = HashMap::new();
    for &f in faces {
        let n = m.face_normal(f);
        if n == V3::ZERO {
            continue;
        }
        let vs = &m.faces[f].verts;
        let k = vs.len();
        for i in 0..k {
            let (p, c, x) = (m.verts[vs[(i + k - 1) % k]], m.verts[vs[i]], m.verts[vs[(i + 1) % k]]);
            acc.entry(vs[i]).or_default().push((n, geom::angle(p - c, x - c).max(1e-6)));
        }
    }
    acc.into_iter()
        .map(|(v, ns)| {
            let dir = ns.iter().map(|&(n, a)| n * a).sum::<V3>().normalize_or_zero();
            let (sum, wsum) = ns.iter().fold((0.0, 0.0), |(s, w), &(n, a)| (s + a / dir.dot(n).max(0.1), w + a));
            (v, dir * (sum / wsum))
        })
        .collect()
}

/// Area-weighted average normal of the faces (zero when they cancel out).
pub(crate) fn region_normal(m: &Mesh, faces: &[usize]) -> V3 {
    faces.iter().map(|&f| m.face_normal(f) * m.face_area(f)).sum::<V3>().normalize_or_zero()
}

/// Unit normal, inside face plane `nf`, of the face edge a→b, pointing into the face.
pub(crate) fn inward(nf: V3, a: V3, b: V3) -> V3 {
    nf.cross(b - a).normalize_or_zero()
}

/// Offset from a corner to the point one unit away from both of its edges, given the edges'
/// unit normals pointing to the side the point goes (even offset). Clamped at 20 units for
/// needle-sharp corners.
pub(crate) fn miter(d_in: V3, d_out: V3) -> V3 {
    let s = d_in + d_out;
    let l2 = s.length_squared();
    if l2 < 0.01 { d_in } else { s * (2.0 / l2) }
}

/// True when face `f` runs along a→b in that direction.
pub(crate) fn runs(m: &Mesh, f: usize, a: usize, b: usize) -> bool {
    m.faces[f].edges().any(|e| e == (a, b))
}

/// Inserts `pts`, which lie on the edge a-b at parameters `ts` from `a`, into face `f`'s side
/// along that edge, interpolating the face's UVs.
pub(crate) fn insert_on_edge(m: &mut Mesh, f: usize, a: usize, b: usize, pts: &[usize], ts: &[f64]) {
    let face = &mut m.faces[f];
    let k = face.verts.len();
    let Some(i) = (0..k).find(|&i| {
        let (x, y) = (face.verts[i], face.verts[(i + 1) % k]);
        (x, y) == (a, b) || (x, y) == (b, a)
    }) else {
        return;
    };
    let forward = face.verts[i] == a;
    let mut ins: Vec<(usize, f64)> = pts.iter().copied().zip(ts.iter().map(|&t| if forward { t } else { 1.0 - t })).collect();
    if !forward {
        ins.reverse();
    }
    if face.uv.len() == k {
        let (u0, u1) = (face.uv[i], face.uv[(i + 1) % k]);
        face.uv.splice(i + 1..i + 1, ins.iter().map(|&(_, t)| u0.lerp(u1, t)).collect::<Vec<V2>>());
    } else {
        face.uv.clear();
    }
    face.verts.splice(i + 1..i + 1, ins.iter().map(|p| p.0));
}

/// Moves the marks of edge `e` onto the pieces it was cut into by `pts` (ordered from `e[0]`).
pub(crate) fn split_marks(m: &mut Mesh, e: Edge, pts: &[usize]) {
    let chain: Vec<usize> = [e[0]].into_iter().chain(pts.iter().copied()).chain([e[1]]).collect();
    for marks in [&mut m.sharp, &mut m.seams, &mut m.creases] {
        if marks.remove(&e) {
            marks.extend(chain.windows(2).map(|w| ek(w[0], w[1])));
        }
    }
}

/// Replaces face `f` by `rings` (the first takes its index, the rest are appended), all with
/// `f`'s material and shading and no UVs. Returns their indices.
pub(crate) fn replace_face(m: &mut Mesh, f: usize, rings: Vec<Vec<usize>>) -> Vec<usize> {
    let like = Face::like(vec![], &m.faces[f]);
    let mut out = Vec::with_capacity(rings.len());
    for (i, verts) in rings.into_iter().enumerate() {
        let face = Face { verts, ..like.clone() };
        if i == 0 {
            m.faces[f] = face;
            out.push(f);
        } else {
            m.faces.push(face);
            out.push(m.faces.len() - 1);
        }
    }
    out
}

/// Removes `faces`, then the vertices among `cands` nothing uses any more. Returns the old →
/// new face and vertex maps.
pub(crate) fn drop_faces_and_orphans(m: &mut Mesh, faces: &[usize], cands: &[usize]) -> (Vec<Option<usize>>, Vec<Option<usize>>) {
    let fmap = m.remove_faces(faces);
    let mut used = vec![false; m.verts.len()];
    m.faces.iter().flat_map(|f| f.verts.iter()).chain(m.edges.iter().flatten()).for_each(|&v| used[v] = true);
    let gone: BTreeSet<usize> = cands.iter().copied().filter(|&v| !used[v]).collect();
    let mut vmap = vec![None; m.verts.len()];
    let mut n = 0;
    for (v, slot) in vmap.iter_mut().enumerate() {
        if !gone.contains(&v) {
            *slot = Some(n);
            n += 1;
        }
    }
    m.remap_verts(&vmap, n);
    (fmap, vmap)
}

#[cfg(test)]
pub(crate) mod testing {
    use std::collections::BTreeSet;

    use polyforge_mesh::{Mesh, Topology};

    /// (vertices, edges, faces), the counts Blender reports.
    pub fn counts(m: &Mesh) -> (usize, usize, usize) {
        (m.verts.len(), m.edge_list().len(), m.faces.len())
    }

    /// Valid, every edge shared by exactly two faces, and neighbours wound alike.
    pub fn assert_closed(m: &Mesh) {
        m.validate().unwrap();
        let t = Topology::new(m);
        for (e, fs) in t.edge_faces.iter().enumerate() {
            assert_eq!(fs.len(), 2, "edge {:?} has {} faces", t.edges[e], fs.len());
        }
        assert_consistent(m);
    }

    /// No directed edge is used twice, so every shared edge is run in opposite directions.
    pub fn assert_consistent(m: &Mesh) {
        let mut seen = BTreeSet::new();
        for (fi, f) in m.faces.iter().enumerate() {
            for d in f.edges() {
                assert!(seen.insert(d), "face {fi} runs edge {d:?} the same way as another face");
            }
        }
    }

    pub fn near(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-6
    }

    /// True when some vertex sits at `p`.
    pub fn has_vert(m: &Mesh, p: polyforge_mesh::V3) -> bool {
        m.verts.iter().any(|v| v.distance(p) < 1e-6)
    }
}
