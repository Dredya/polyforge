//! Mesh storage and the edits every operator needs: adding, removing, remapping, welding.

use std::collections::{BTreeSet, HashMap};

use serde::{Deserialize, Serialize};

use crate::{M4, V2, V3, geom};

/// An undirected edge as a sorted vertex pair. Build it with [`ek`].
pub type Edge = [usize; 2];

/// Canonical (sorted) key of the edge between `a` and `b`.
#[inline]
pub fn ek(a: usize, b: usize) -> Edge {
    if a < b { [a, b] } else { [b, a] }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Face {
    /// Vertex ring, counter-clockwise seen from the side the face points to.
    pub verts: Vec<usize>,
    /// Material slot on the owning object.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub mat: usize,
    /// Smooth shading (vertex normals averaged with neighbours).
    #[serde(default, skip_serializing_if = "is_false")]
    pub smooth: bool,
    /// Per-corner UVs, same length as `verts`, or empty when the face has none.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub uv: Vec<V2>,
}

fn is_zero(v: &usize) -> bool {
    *v == 0
}
fn is_false(v: &bool) -> bool {
    !*v
}

impl Face {
    pub fn new(verts: Vec<usize>) -> Self {
        Face { verts, ..Default::default() }
    }

    /// A new face with the material and shading of `like` (UVs are not carried over).
    pub fn like(verts: Vec<usize>, like: &Face) -> Self {
        Face { verts, mat: like.mat, smooth: like.smooth, uv: vec![] }
    }

    pub fn len(&self) -> usize {
        self.verts.len()
    }

    pub fn is_empty(&self) -> bool {
        self.verts.is_empty()
    }

    /// Directed edges `(v[i], v[i+1])` around the ring.
    pub fn edges(&self) -> impl Iterator<Item = (usize, usize)> + '_ {
        let n = self.verts.len();
        (0..n).map(move |i| (self.verts[i], self.verts[(i + 1) % n]))
    }

    /// Flips the winding (and with it the normal), keeping UVs attached to their corners.
    pub fn reverse(&mut self) {
        self.verts.reverse();
        self.uv.reverse();
    }

    /// Position of `v` in the ring.
    pub fn corner_of(&self, v: usize) -> Option<usize> {
        self.verts.iter().position(|&x| x == v)
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Mesh {
    pub verts: Vec<V3>,
    pub faces: Vec<Face>,
    /// Wire edges no face uses (circle outlines, extruded vertices, spin profiles).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub edges: Vec<Edge>,
    /// Edges marked sharp: shading does not smooth across them; tools may read them as hints.
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    pub sharp: BTreeSet<Edge>,
    /// Edges marked as UV seams.
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    pub seams: BTreeSet<Edge>,
    /// Edges kept sharp by subdivision surface (full crease).
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    pub creases: BTreeSet<Edge>,
}

/// Counts reported to agents.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize)]
pub struct Stats {
    pub verts: usize,
    pub edges: usize,
    pub faces: usize,
    pub tris: usize,
    pub quads: usize,
    pub ngons: usize,
    /// Triangles after triangulating every face.
    pub triangles: usize,
}

impl Mesh {
    pub fn new() -> Self {
        Self::default()
    }

    /// Builds a mesh from positions and faces (like Blender's `from_pydata`).
    pub fn from_faces(verts: Vec<V3>, faces: Vec<Vec<usize>>) -> Self {
        Mesh { verts, faces: faces.into_iter().map(Face::new).collect(), ..Default::default() }
    }

    pub fn add_vert(&mut self, p: V3) -> usize {
        self.verts.push(p);
        self.verts.len() - 1
    }

    pub fn add_face(&mut self, verts: Vec<usize>) -> usize {
        self.faces.push(Face::new(verts));
        self.faces.len() - 1
    }

    /// Adds a face that inherits material and shading from face `like`.
    pub fn add_face_like(&mut self, verts: Vec<usize>, like: usize) -> usize {
        let f = Face::like(verts, &self.faces[like]);
        self.faces.push(f);
        self.faces.len() - 1
    }

    pub fn face_points(&self, f: usize) -> Vec<V3> {
        self.faces[f].verts.iter().map(|&v| self.verts[v]).collect()
    }

    /// Unit normal (zero for a degenerate face).
    pub fn face_normal(&self, f: usize) -> V3 {
        geom::polygon_normal(&self.face_points(f))
    }

    /// Mean of the face's vertices.
    pub fn face_center(&self, f: usize) -> V3 {
        geom::centroid(&self.face_points(f))
    }

    pub fn face_area(&self, f: usize) -> f64 {
        geom::polygon_area(&self.face_points(f))
    }

    pub fn face_normals(&self) -> Vec<V3> {
        (0..self.faces.len()).map(|f| self.face_normal(f)).collect()
    }

    /// Vertex normals weighted by each face's corner angle, so dense fans don't dominate.
    pub fn vertex_normals(&self) -> Vec<V3> {
        let mut acc = vec![V3::ZERO; self.verts.len()];
        for (fi, f) in self.faces.iter().enumerate() {
            let n = self.face_normal(fi);
            let k = f.verts.len();
            for i in 0..k {
                let (p, c, nx) = (f.verts[(i + k - 1) % k], f.verts[i], f.verts[(i + 1) % k]);
                let a = geom::angle(self.verts[p] - self.verts[c], self.verts[nx] - self.verts[c]);
                acc[c] += n * a;
            }
        }
        acc.into_iter().map(|n| n.normalize_or_zero()).collect()
    }

    /// Shading normal of every face corner, as Blender splits them: a flat face uses its own
    /// normal; a smooth face averages (angle-weighted) the smooth faces around the vertex it can
    /// reach without crossing a sharp-marked edge, an open edge or a flat face.
    pub fn corner_normals(&self) -> Vec<Vec<V3>> {
        let fnorm = self.face_normals();
        let base: Vec<usize> = self.faces.iter().scan(0, |acc, f| Some(std::mem::replace(acc, *acc + f.verts.len()))).collect();
        let total = base.last().map_or(0, |b| b + self.faces.last().map_or(0, |f| f.verts.len()));
        let mut parent: Vec<usize> = (0..total).collect();
        fn root(p: &mut [usize], mut i: usize) -> usize {
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        // corners of two smooth faces meeting at a smooth manifold edge share a fan
        let mut by_edge: std::collections::HashMap<Edge, Vec<usize>> = std::collections::HashMap::new();
        for (fi, f) in self.faces.iter().enumerate().filter(|(_, f)| f.smooth) {
            for (a, b) in f.edges() {
                by_edge.entry(ek(a, b)).or_default().push(fi);
            }
        }
        for (e, fs) in &by_edge {
            if fs.len() != 2 || self.sharp.contains(e) {
                continue;
            }
            for v in *e {
                let (Some(c0), Some(c1)) = (self.faces[fs[0]].corner_of(v), self.faces[fs[1]].corner_of(v)) else { continue };
                let (r0, r1) = (root(&mut parent, base[fs[0]] + c0), root(&mut parent, base[fs[1]] + c1));
                parent[r0] = r1;
            }
        }
        let mut acc = vec![V3::ZERO; total];
        for (fi, f) in self.faces.iter().enumerate().filter(|(_, f)| f.smooth) {
            let k = f.verts.len();
            for i in 0..k {
                let (p, c, nx) = (f.verts[(i + k - 1) % k], f.verts[i], f.verts[(i + 1) % k]);
                let a = geom::angle(self.verts[p] - self.verts[c], self.verts[nx] - self.verts[c]);
                acc[root(&mut parent, base[fi] + i)] += fnorm[fi] * a;
            }
        }
        self.faces
            .iter()
            .enumerate()
            .map(|(fi, f)| {
                (0..f.verts.len())
                    .map(|i| if f.smooth { acc[root(&mut parent, base[fi] + i)].normalize_or(fnorm[fi]) } else { fnorm[fi] })
                    .collect()
            })
            .collect()
    }

    /// Gives faces without UVs some, when other faces have them (after an edit rebuilt part of
    /// an unwrapped mesh): each corner takes its vertex's UV from a neighbouring face across a
    /// shared edge if possible, else from any face at that vertex, else the average of the UVs
    /// around it. Approximate (stretched) UVs keep a texture on the new faces; none would drop
    /// the whole map at export. Returns how many faces were filled.
    pub fn fill_missing_uvs(&mut self) -> usize {
        let missing: Vec<usize> = (0..self.faces.len()).filter(|&f| self.faces[f].uv.len() != self.faces[f].verts.len()).collect();
        if missing.is_empty() || missing.len() == self.faces.len() {
            return 0;
        }
        let mut at_vert: Vec<Option<V2>> = vec![None; self.verts.len()];
        let mut by_edge: std::collections::HashMap<(Edge, usize), V2> = std::collections::HashMap::new();
        for f in self.faces.iter().filter(|f| f.uv.len() == f.verts.len()) {
            for (k, &v) in f.verts.iter().enumerate() {
                at_vert[v].get_or_insert(f.uv[k]);
                let n = f.verts.len();
                for w in [f.verts[(k + 1) % n], f.verts[(k + n - 1) % n]] {
                    by_edge.insert((ek(v, w), v), f.uv[k]);
                }
            }
        }
        // vertices no UV face touches (new inner geometry) average their neighbours, outwards
        let mut nbrs: Vec<Vec<usize>> = vec![vec![]; self.verts.len()];
        for e in self.edge_list() {
            nbrs[e[0]].push(e[1]);
            nbrs[e[1]].push(e[0]);
        }
        loop {
            let fill: Vec<(usize, V2)> = (0..self.verts.len())
                .filter(|&v| at_vert[v].is_none())
                .filter_map(|v| {
                    let known: Vec<V2> = nbrs[v].iter().filter_map(|&w| at_vert[w]).collect();
                    (!known.is_empty()).then(|| (v, known.iter().copied().sum::<V2>() / known.len() as f64))
                })
                .collect();
            if fill.is_empty() {
                break;
            }
            fill.into_iter().for_each(|(v, uv)| at_vert[v] = Some(uv));
        }
        for &fi in &missing {
            let f = &self.faces[fi];
            let n = f.verts.len();
            let uv: Vec<V2> = (0..n)
                .map(|k| {
                    let v = f.verts[k];
                    let across = [f.verts[(k + 1) % n], f.verts[(k + n - 1) % n]].into_iter().find_map(|w| by_edge.get(&(ek(v, w), v)).copied());
                    across.or(at_vert[v]).unwrap_or(V2::ZERO)
                })
                .collect();
            self.faces[fi].uv = uv;
        }
        missing.len()
    }

    /// Axis-aligned bounds of all vertices.
    pub fn bbox(&self) -> Option<(V3, V3)> {
        let first = *self.verts.first()?;
        Some(self.verts.iter().fold((first, first), |(lo, hi), &p| (lo.min(p), hi.max(p))))
    }

    /// Applies an affine transform. A mirroring transform (negative determinant) also flips
    /// every face so normals keep pointing outwards.
    pub fn transform(&mut self, m: &M4) {
        for p in &mut self.verts {
            *p = m.transform_point3(*p);
        }
        if m.determinant() < 0.0 {
            self.faces.iter_mut().for_each(Face::reverse);
        }
    }

    /// Transforms only the given vertices.
    pub fn transform_verts(&mut self, verts: &[usize], m: &M4) {
        for &v in verts {
            self.verts[v] = m.transform_point3(self.verts[v]);
        }
    }

    pub fn translate(&mut self, d: V3) {
        self.verts.iter_mut().for_each(|p| *p += d);
    }

    /// Reverses every face.
    pub fn flip(&mut self) {
        self.faces.iter_mut().for_each(Face::reverse);
    }

    /// Appends `other`, returning the index offset its vertices got. Its faces come after
    /// the existing ones, so they start at the old `faces.len()`.
    pub fn append(&mut self, other: &Mesh) -> usize {
        let off = self.verts.len();
        self.verts.extend_from_slice(&other.verts);
        self.faces.extend(other.faces.iter().map(|f| Face { verts: f.verts.iter().map(|v| v + off).collect(), ..f.clone() }));
        let shift = |e: &Edge| [e[0] + off, e[1] + off];
        self.edges.extend(other.edges.iter().map(shift));
        self.sharp.extend(other.sharp.iter().map(shift));
        self.seams.extend(other.seams.iter().map(shift));
        self.creases.extend(other.creases.iter().map(shift));
        off
    }

    /// Removes faces by index (vertices stay). Returns old→new face index (None if removed).
    pub fn remove_faces(&mut self, faces: &[usize]) -> Vec<Option<usize>> {
        let mut gone = vec![false; self.faces.len()];
        faces.iter().for_each(|&f| gone[f] = true);
        let mut map = vec![None; self.faces.len()];
        let mut next = 0;
        let old = std::mem::take(&mut self.faces);
        for (i, f) in old.into_iter().enumerate() {
            if !gone[i] {
                map[i] = Some(next);
                next += 1;
                self.faces.push(f);
            }
        }
        map
    }

    /// Renumbers vertices: `map[old]` is the new index, or `None` to delete the vertex.
    /// Several old vertices may map to the same new one (that is a merge).
    ///
    /// Faces lose consecutive duplicate corners; faces left with fewer than 3 distinct
    /// corners, or touching a deleted vertex, are removed. Wire edges and edge marks follow
    /// the map. `new_len` is the new vertex count. Each new vertex takes the position of the
    /// lowest old vertex mapped to it, so a caller merging vertices writes the merged position
    /// there first.
    pub fn remap_verts(&mut self, map: &[Option<usize>], new_len: usize) {
        let mut verts = vec![V3::ZERO; new_len];
        let mut written = vec![false; new_len];
        for (old, m) in map.iter().enumerate() {
            if let Some(n) = *m
                && !written[n]
            {
                verts[n] = self.verts[old];
                written[n] = true;
            }
        }
        self.verts = verts;

        let old_faces = std::mem::take(&mut self.faces);
        for f in old_faces {
            let Some(vs) = f.verts.iter().map(|&v| map[v]).collect::<Option<Vec<usize>>>() else { continue };
            let has_uv = f.uv.len() == f.verts.len();
            let corners: Vec<(usize, V2)> = vs.iter().enumerate().map(|(i, &v)| (v, if has_uv { f.uv[i] } else { V2::ZERO })).collect();
            for ring in split_pinched(corners) {
                self.faces.push(Face {
                    verts: ring.iter().map(|c| c.0).collect(),
                    uv: if has_uv { ring.iter().map(|c| c.1).collect() } else { vec![] },
                    ..f.clone()
                });
            }
        }

        let remap_edge = |e: &Edge| -> Option<Edge> {
            let (a, b) = (map[e[0]]?, map[e[1]]?);
            (a != b).then(|| ek(a, b))
        };
        self.edges = self.edges.iter().filter_map(remap_edge).collect();
        self.sharp = self.sharp.iter().filter_map(remap_edge).collect();
        self.seams = self.seams.iter().filter_map(remap_edge).collect();
        self.creases = self.creases.iter().filter_map(remap_edge).collect();
        self.tidy_wire_edges();
    }

    /// Deletes vertices (and every face or edge using them), compacting indices.
    pub fn remove_verts(&mut self, verts: &[usize]) {
        let mut gone = vec![false; self.verts.len()];
        verts.iter().for_each(|&v| gone[v] = true);
        let mut map = vec![None; self.verts.len()];
        let mut n = 0;
        for (i, g) in gone.iter().enumerate() {
            if !g {
                map[i] = Some(n);
                n += 1;
            }
        }
        self.remap_verts(&map, n);
    }

    /// Deletes vertices that no face or wire edge uses. Returns how many were removed.
    pub fn remove_unused_verts(&mut self) -> usize {
        let mut used = vec![false; self.verts.len()];
        self.faces.iter().flat_map(|f| f.verts.iter()).for_each(|&v| used[v] = true);
        self.edges.iter().flatten().for_each(|&v| used[v] = true);
        let unused: Vec<usize> = (0..self.verts.len()).filter(|&v| !used[v]).collect();
        self.remove_verts(&unused);
        unused.len()
    }

    /// Merges vertices closer than `dist` to each other (among `only`, or all vertices).
    /// Merged vertices move to their cluster's average. Returns how many vertices were removed.
    pub fn weld(&mut self, dist: f64, only: Option<&[usize]>) -> usize {
        let cand: Vec<usize> = match only {
            Some(vs) => vs.to_vec(),
            None => (0..self.verts.len()).collect(),
        };
        if cand.len() < 2 {
            return 0;
        }
        let cell = dist.max(1e-12);
        let key = |p: V3| ((p.x / cell).floor() as i64, (p.y / cell).floor() as i64, (p.z / cell).floor() as i64);
        let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
        for &v in &cand {
            grid.entry(key(self.verts[v])).or_default().push(v);
        }
        // Union-find over candidate pairs within `dist` (searching the 27 neighbour cells).
        let mut parent: Vec<usize> = (0..self.verts.len()).collect();
        fn find(p: &mut [usize], mut x: usize) -> usize {
            while p[x] != x {
                p[x] = p[p[x]];
                x = p[x];
            }
            x
        }
        let d2 = dist * dist;
        for &v in &cand {
            let (kx, ky, kz) = key(self.verts[v]);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let Some(bucket) = grid.get(&(kx + dx, ky + dy, kz + dz)) else { continue };
                        for &w in bucket {
                            if w > v && self.verts[v].distance_squared(self.verts[w]) <= d2 {
                                let (a, b) = (find(&mut parent, v), find(&mut parent, w));
                                if a != b {
                                    parent[a.max(b)] = a.min(b);
                                }
                            }
                        }
                    }
                }
            }
        }
        let roots: Vec<usize> = (0..self.verts.len()).map(|v| find(&mut parent, v)).collect();
        if roots.iter().enumerate().all(|(i, &r)| i == r) {
            return 0;
        }
        // Average positions per cluster into its root (the lowest index, so remap keeps it).
        let mut sum = vec![(V3::ZERO, 0.0); self.verts.len()];
        for (v, &r) in roots.iter().enumerate() {
            sum[r].0 += self.verts[v];
            sum[r].1 += 1.0;
        }
        for (r, &(s, c)) in sum.iter().enumerate() {
            if c > 1.0 {
                self.verts[r] = s / c;
            }
        }
        let mut map = vec![None; self.verts.len()];
        let mut n = 0;
        for v in 0..self.verts.len() {
            if roots[v] == v {
                map[v] = Some(n);
                n += 1;
            }
        }
        for v in 0..self.verts.len() {
            map[v] = map[roots[v]];
        }
        let removed = self.verts.len() - n;
        self.remap_verts(&map, n);
        self.remove_duplicate_faces();
        removed
    }

    /// Removes faces that use exactly the same vertex set as an earlier face.
    pub fn remove_duplicate_faces(&mut self) -> usize {
        let mut seen = std::collections::HashSet::new();
        let dup: Vec<usize> = (0..self.faces.len())
            .filter(|&f| {
                let mut k = self.faces[f].verts.clone();
                k.sort_unstable();
                !seen.insert(k)
            })
            .collect();
        self.remove_faces(&dup);
        dup.len()
    }

    /// Drops wire edges that are degenerate, duplicated or now used by a face.
    pub fn tidy_wire_edges(&mut self) {
        if self.edges.is_empty() {
            return;
        }
        let face_edges: BTreeSet<Edge> = self.faces.iter().flat_map(|f| f.edges().map(|(a, b)| ek(a, b))).collect();
        let mut seen = BTreeSet::new();
        self.edges.retain(|e| e[0] != e[1] && !face_edges.contains(e) && seen.insert(*e));
    }

    /// Every distinct edge: face edges and wire edges.
    pub fn edge_list(&self) -> Vec<Edge> {
        let mut set: BTreeSet<Edge> = self.faces.iter().flat_map(|f| f.edges().map(|(a, b)| ek(a, b))).collect();
        set.extend(self.edges.iter().copied());
        set.into_iter().collect()
    }

    /// Triangles of all faces, each with the face it came from.
    pub fn triangles(&self) -> Vec<([usize; 3], usize)> {
        let mut out = Vec::new();
        for (fi, f) in self.faces.iter().enumerate() {
            let pts = self.face_points(fi);
            for t in geom::triangulate(&pts) {
                out.push(([f.verts[t[0]], f.verts[t[1]], f.verts[t[2]]], fi));
            }
        }
        out
    }

    /// Volume enclosed by the faces; positive when normals point outwards. Only meaningful
    /// for closed meshes.
    pub fn signed_volume(&self) -> f64 {
        self.triangles().iter().map(|(t, _)| self.verts[t[0]].dot(self.verts[t[1]].cross(self.verts[t[2]])) / 6.0).sum()
    }

    pub fn stats(&self) -> Stats {
        let mut s = Stats { verts: self.verts.len(), faces: self.faces.len(), edges: self.edge_list().len(), ..Default::default() };
        for f in &self.faces {
            match f.len() {
                3 => s.tris += 1,
                4 => s.quads += 1,
                _ => s.ngons += 1,
            }
            s.triangles += f.len().saturating_sub(2);
        }
        s
    }

    /// True when every face carries UVs.
    pub fn has_uvs(&self) -> bool {
        !self.faces.is_empty() && self.faces.iter().all(|f| f.uv.len() == f.verts.len())
    }

    pub fn clear_uvs(&mut self) {
        self.faces.iter_mut().for_each(|f| f.uv.clear());
    }

    /// Checks indices and face sizes. Operators' tests call this on their output.
    pub fn validate(&self) -> Result<(), String> {
        let n = self.verts.len();
        for (i, p) in self.verts.iter().enumerate() {
            if !p.is_finite() {
                return Err(format!("vertex {i} is not finite: {p}"));
            }
        }
        for (fi, f) in self.faces.iter().enumerate() {
            if f.verts.len() < 3 {
                return Err(format!("face {fi} has {} corners", f.verts.len()));
            }
            if let Some(v) = f.verts.iter().find(|&&v| v >= n) {
                return Err(format!("face {fi} uses vertex {v} of {n}"));
            }
            let unique: BTreeSet<_> = f.verts.iter().collect();
            if unique.len() != f.verts.len() {
                return Err(format!("face {fi} repeats a vertex: {:?}", f.verts));
            }
            if !f.uv.is_empty() && f.uv.len() != f.verts.len() {
                return Err(format!("face {fi} has {} uvs for {} corners", f.uv.len(), f.verts.len()));
            }
        }
        for e in self.edges.iter().chain(&self.sharp).chain(&self.seams).chain(&self.creases) {
            if e[0] >= n || e[1] >= n || e[0] == e[1] {
                return Err(format!("edge {e:?} is invalid for {n} vertices"));
            }
        }
        Ok(())
    }
}

/// Cleans a face ring after a merge: drops corners equal to their predecessor and splits a
/// ring that touches itself (`a b c a d e`) into separate rings. Rings under 3 corners vanish.
fn split_pinched(mut ring: Vec<(usize, V2)>) -> Vec<Vec<(usize, V2)>> {
    let mut i = 0;
    while ring.len() > 1 && i < ring.len() {
        if ring[i].0 == ring[(i + ring.len() - 1) % ring.len()].0 {
            ring.remove(i);
        } else {
            i += 1;
        }
    }
    for i in 0..ring.len() {
        if let Some(j) = (i + 1..ring.len()).find(|&j| ring[j].0 == ring[i].0) {
            let inner: Vec<_> = ring[i..j].to_vec();
            let outer: Vec<_> = ring[j..].iter().chain(&ring[..i]).copied().collect();
            let mut out = split_pinched(inner);
            out.extend(split_pinched(outer));
            return out;
        }
    }
    if ring.len() >= 3 { vec![ring] } else { vec![] }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::prim;

    #[test]
    fn corner_normals_split_at_sharp_edges_and_flat_faces() {
        let mut m = prim::cube(2.0);
        m.faces.iter_mut().for_each(|f| f.smooth = true);
        let diag = m.corner_normals()[0][0];
        assert!((diag.abs() - V3::splat(1.0 / 3f64.sqrt())).length() < 1e-9, "all smooth: corners average to the diagonal, got {diag}");
        m.sharp = m.edge_list().into_iter().collect();
        let cn = m.corner_normals();
        for f in 0..6 {
            assert!(cn[f].iter().all(|n| (*n - m.face_normal(f)).length() < 1e-9), "sharp edges keep each face flat");
        }
        m.sharp.clear();
        m.faces[0].smooth = false;
        let cn = m.corner_normals();
        assert!(cn[0].iter().all(|n| (*n - m.face_normal(0)).length() < 1e-9));
        assert!(cn[1].iter().all(|n| n.dot(m.face_normal(0)).abs() < 1e-9 || n.dot(m.face_normal(1)) > 0.0));
    }

    #[test]
    fn missing_uvs_are_borrowed_from_neighbours() {
        let mut m = prim::grid(2, 1, 2.0);
        for f in &mut m.faces {
            f.uv = f.verts.iter().map(|&v| V2::new(m.verts[v].x, m.verts[v].y)).collect();
        }
        let want = m.faces[1].uv.clone();
        m.faces[1].uv.clear();
        let new = m.add_vert(V3::new(5.0, 5.0, 0.0));
        m.faces.push(Face::new(vec![1, 4, new]));
        assert_eq!(m.fill_missing_uvs(), 2);
        assert!(m.has_uvs());
        // corners on vertices shared with a UV face get that face's UVs back
        for (k, &v) in m.faces[1].verts.iter().enumerate() {
            if m.faces[0].verts.contains(&v) {
                assert!((m.faces[1].uv[k] - want[k]).length() < 1e-12, "corner {k}");
            }
        }
        m.validate().unwrap();
    }

    #[test]
    fn pinched_ring_splits_in_two() {
        let ring = [0, 1, 2, 0, 3, 4].map(|v| (v, V2::ZERO)).to_vec();
        let rings: Vec<Vec<usize>> = split_pinched(ring).into_iter().map(|r| r.into_iter().map(|c| c.0).collect()).collect();
        assert_eq!(rings, vec![vec![0, 1, 2], vec![0, 3, 4]]);
    }

    #[test]
    fn weld_merges_coincident_cube_copies() {
        let mut m = prim::cube(2.0);
        let c = m.clone();
        m.append(&c);
        assert_eq!(m.verts.len(), 16);
        let removed = m.weld(1e-6, None);
        assert_eq!(removed, 8);
        assert_eq!(m.faces.len(), 6, "duplicate faces dropped");
        m.validate().unwrap();
    }

    #[test]
    fn remap_collapses_degenerate_faces() {
        let mut m = prim::plane(2.0);
        // Grid order is row-major, so the quad is [0, 1, 3, 2]. Merging 0 and 1 leaves a triangle.
        m.remap_verts(&[Some(0), Some(0), Some(1), Some(2)], 3);
        assert_eq!(m.faces[0].verts, vec![0, 2, 1]);
        m.validate().unwrap();
    }

    #[test]
    fn cube_volume_is_positive() {
        let m = prim::cube(2.0);
        assert!((m.signed_volume() - 8.0).abs() < 1e-9);
    }
}
