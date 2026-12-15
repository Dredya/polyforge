//! Edge-collapse decimation ordered by quadric error metrics (Garland & Heckbert 1997).

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::ops::Add;

use polyforge_mesh::{Face, M3, Mesh, V2, V3, ek, geom};

use crate::Result;

/// Weight of the planes that pin open borders, material edges and UV seams, relative to the
/// surface planes (both scale with area).
const KEEP: f64 = 10.0;

/// Sum of squared distances to weighted planes: `x·Ax + 2b·x + c`.
#[derive(Clone, Copy)]
struct Quadric {
    a: M3,
    b: V3,
    c: f64,
}

impl Quadric {
    const ZERO: Quadric = Quadric { a: M3::ZERO, b: V3::ZERO, c: 0.0 };

    /// The plane through `p` with unit normal `n`, weighted by `w`.
    fn plane(n: V3, p: V3, w: f64) -> Self {
        let d = -n.dot(p);
        Quadric { a: M3::from_cols(n * n.x, n * n.y, n * n.z) * w, b: n * (d * w), c: d * d * w }
    }

    fn error(&self, x: V3) -> f64 {
        x.dot(self.a * x) + 2.0 * self.b.dot(x) + self.c
    }
}

impl Add for Quadric {
    type Output = Quadric;
    fn add(self, o: Quadric) -> Quadric {
        Quadric { a: self.a + o.a, b: self.b + o.b, c: self.c + o.c }
    }
}

struct Tri {
    v: [usize; 3],
    uv: [V2; 3],
    face: usize,
}

impl Tri {
    fn uv_at(&self, v: usize) -> V2 {
        self.uv[self.v.iter().position(|&x| x == v).unwrap()]
    }
}

/// Heap entry: cost (as ordered bits), the edge, and both vertices' versions when it was costed.
type Entry = Reverse<(u64, u32, u32, u32, u32)>;

struct Dec {
    pos: Vec<V3>,
    tris: Vec<Tri>,
    has_uv: Vec<bool>,
    alive: Vec<bool>,
    /// Live triangles at each vertex.
    vt: Vec<Vec<usize>>,
    q: Vec<Quadric>,
    ver: Vec<u32>,
    /// The vertex each collapsed vertex went into (itself while alive).
    into: Vec<usize>,
    heap: BinaryHeap<Entry>,
}

pub fn decimate(m: &Mesh, ratio: f64) -> Result<Mesh> {
    if ratio.is_nan() {
        return Err("decimate: ratio is not a number".into());
    }
    if ratio >= 1.0 {
        return Ok(m.clone());
    }
    let mut d = Dec::new(m);
    let target = (ratio.max(0.0) * d.tris.len() as f64).round() as usize;
    d.run(target);
    Ok(d.finish(m))
}

impl Dec {
    fn new(m: &Mesh) -> Self {
        let n = m.verts.len();
        let mut tris = vec![];
        for (fi, f) in m.faces.iter().enumerate() {
            for t in geom::triangulate(&m.face_points(fi)) {
                tris.push(Tri { v: t.map(|i| f.verts[i]), uv: t.map(|i| f.uv.get(i).copied().unwrap_or_default()), face: fi });
            }
        }
        let has_uv: Vec<bool> = tris.iter().map(|t| !m.faces[t.face].uv.is_empty()).collect();
        let mut d = Dec {
            pos: m.verts.clone(),
            alive: vec![true; tris.len()],
            has_uv,
            vt: vec![vec![]; n],
            q: vec![Quadric::ZERO; n],
            ver: vec![0; n],
            into: (0..n).collect(),
            heap: BinaryHeap::new(),
            tris,
        };
        let normals: Vec<V3> = (0..d.tris.len()).map(|t| d.normal(t, None)).collect();
        for (ti, t) in d.tris.iter().enumerate() {
            let area = normals[ti].length() / 2.0;
            let plane = Quadric::plane(normals[ti].normalize_or_zero(), d.pos[t.v[0]], area);
            for &v in &t.v {
                d.vt[v].push(ti);
                d.q[v] = d.q[v] + plane;
            }
        }
        // Edges whose sides must stay put get a plane through the edge, upright on each face.
        let mut edges: Vec<([usize; 2], usize)> =
            d.tris.iter().enumerate().flat_map(|(ti, t)| (0..3).map(move |i| (ek(t.v[i], t.v[(i + 1) % 3]), ti))).collect();
        edges.sort_unstable();
        for group in edges.chunk_by(|x, y| x.0 == y.0) {
            let [a, b] = group[0].0;
            let feature = match group {
                [(_, s), (_, t)] => {
                    let (s, t) = (*s, *t);
                    let uv_differs = |v| d.tris[s].uv_at(v).distance_squared(d.tris[t].uv_at(v)) > 1e-18;
                    m.faces[d.tris[s].face].mat != m.faces[d.tris[t].face].mat
                        || d.has_uv[s] != d.has_uv[t]
                        || (d.has_uv[s] && (uv_differs(a) || uv_differs(b)))
                }
                _ => true,
            };
            if feature {
                let e = d.pos[b] - d.pos[a];
                for &(_, t) in group {
                    let n = e.cross(normals[t]).normalize_or_zero();
                    let keep = Quadric::plane(n, d.pos[a], KEEP * e.length_squared());
                    d.q[a] = d.q[a] + keep;
                    d.q[b] = d.q[b] + keep;
                }
            }
        }
        edges.dedup_by_key(|e| e.0);
        edges.into_iter().for_each(|([a, b], _)| d.push(a, b));
        d
    }

    /// Normal (twice the area) of triangle `t`, with `moved = (vertex, new position)` applied.
    fn normal(&self, t: usize, moved: Option<(usize, usize, V3)>) -> V3 {
        let p = self.tris[t].v.map(|v| match moved {
            Some((a, b, to)) if v == a || v == b => to,
            _ => self.pos[v],
        });
        (p[1] - p[0]).cross(p[2] - p[0])
    }

    /// Where the merged vertex goes and what that costs: the quadric's minimum when the
    /// system is well conditioned (and the point stays near the edge), else the best of the
    /// midpoint and the two ends.
    fn plan(&self, a: usize, b: usize) -> (V3, f64) {
        let q = self.q[a] + self.q[b];
        let (pa, pb) = (self.pos[a], self.pos[b]);
        let mid = (pa + pb) * 0.5;
        let tr = q.a.x_axis.x + q.a.y_axis.y + q.a.z_axis.z;
        let det = q.a.determinant();
        if det > 1e-10 * (tr / 3.0).powi(3) {
            let x = q.a.inverse() * -q.b;
            if x.distance_squared(mid) <= pa.distance_squared(pb) {
                return (x, q.error(x));
            }
        }
        [mid, pa, pb].into_iter().map(|x| (x, q.error(x))).fold((mid, f64::INFINITY), |best, c| if c.1 < best.1 { c } else { best })
    }

    fn push(&mut self, a: usize, b: usize) {
        // The length term only breaks ties (flat areas cost nothing), shortest edge first, so
        // flat regions thin out evenly instead of one vertex swallowing its neighbours.
        let cost = self.plan(a, b).1.max(0.0) + 1e-8 * self.pos[a].distance_squared(self.pos[b]).powi(2);
        self.heap.push(Reverse((cost.to_bits(), a as u32, b as u32, self.ver[a], self.ver[b])));
    }

    fn neighbors(&self, v: usize) -> Vec<usize> {
        let mut n: Vec<usize> = self.vt[v].iter().flat_map(|&t| self.tris[t].v).filter(|&w| w != v).collect();
        n.sort_unstable();
        n.dedup();
        n
    }

    /// Faces on edge (v, w).
    fn edge_tris(&self, v: usize, w: usize) -> usize {
        self.vt[v].iter().filter(|&&t| self.tris[t].v.contains(&w)).count()
    }

    fn on_border(&self, v: usize) -> bool {
        self.neighbors(v).into_iter().any(|w| self.edge_tris(v, w) == 1)
    }

    /// Whether collapsing `b` into `a` at `p` keeps the surface a valid manifold without folds.
    fn can_collapse(&self, a: usize, b: usize, p: V3) -> bool {
        let shared: Vec<usize> = self.vt[a].iter().copied().filter(|&t| self.tris[t].v.contains(&b)).collect();
        if shared.is_empty() || shared.len() > 2 {
            return false;
        }
        // Link condition: the ends may share no neighbour but the edge's opposite corners.
        let nb = self.neighbors(b);
        if self.neighbors(a).iter().filter(|w| nb.binary_search(w).is_ok()).count() != shared.len() {
            return false;
        }
        if shared.len() == 1 {
            // A lone triangle (three border edges) would vanish entirely.
            let c = self.tris[shared[0]].v.into_iter().find(|&v| v != a && v != b).unwrap();
            if self.edge_tris(a, c) == 1 && self.edge_tris(b, c) == 1 {
                return false;
            }
        } else if self.on_border(a) && self.on_border(b) {
            return false; // an inner edge between two borders would pinch the surface
        }
        // Faces around must keep facing the same way and keep some area (one that had none
        // cannot fold).
        let flat = |t: usize, moved: Option<(usize, usize, V3)>| {
            let p = self.tris[t].v.map(|v| if moved.is_some() && (v == a || v == b) { p } else { self.pos[v] });
            let longest = (0..3).map(|i| p[i].distance_squared(p[(i + 1) % 3])).fold(0.0, f64::max);
            self.normal(t, moved).length() <= 1e-6 * longest
        };
        for t in self.vt[a].iter().chain(&self.vt[b]).copied().filter(|t| !shared.contains(t)) {
            let moved = Some((a, b, p));
            if !flat(t, None) && (self.normal(t, None).dot(self.normal(t, moved)) <= 0.0 || flat(t, moved)) {
                return false;
            }
        }
        // Two faces on the same three vertices (the last step before a tetrahedron flattens).
        let key = |t: usize| {
            let mut k = self.tris[t].v.map(|v| if v == b { a } else { v });
            k.sort_unstable();
            k
        };
        let at_a: Vec<[usize; 3]> = self.vt[a].iter().copied().filter(|t| !shared.contains(t)).map(key).collect();
        !self.vt[b].iter().copied().filter(|t| !shared.contains(t)).any(|t| at_a.contains(&key(t)))
    }

    /// Collapses `b` into `a`, moving `a` to `p`. Returns how many triangles went away.
    fn collapse(&mut self, a: usize, b: usize, p: V3) -> usize {
        let shared: Vec<usize> = self.vt[a].iter().copied().filter(|&t| self.tris[t].v.contains(&b)).collect();
        // UVs: corners at a or b on the same island as a collapsed face take the UV of the
        // point p along that face's edge.
        let (pa, pb) = (self.pos[a], self.pos[b]);
        let s = ((p - pa).dot(pb - pa) / pa.distance_squared(pb).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
        let islands: Vec<(V2, V2)> =
            shared.iter().filter(|&&t| self.has_uv[t]).map(|&t| (self.tris[t].uv_at(a), self.tris[t].uv_at(b))).collect();
        for &t in &shared {
            self.alive[t] = false;
            for v in self.tris[t].v {
                self.vt[v].retain(|&x| x != t);
            }
        }
        let moved = std::mem::take(&mut self.vt[b]);
        for &t in &moved {
            let i = self.tris[t].v.iter().position(|&x| x == b).unwrap();
            self.tris[t].v[i] = a;
        }
        self.vt[a].extend(moved.iter().copied());
        for &t in &self.vt[a] {
            if !self.has_uv[t] {
                continue;
            }
            let i = self.tris[t].v.iter().position(|&x| x == a).unwrap();
            let was_b = moved.contains(&t);
            let u = self.tris[t].uv[i];
            if let Some((ua, ub)) = islands.iter().find(|(ua, ub)| u.distance_squared(if was_b { *ub } else { *ua }) < 1e-18) {
                self.tris[t].uv[i] = ua.lerp(*ub, s);
            }
        }
        self.pos[a] = p;
        self.q[a] = self.q[a] + self.q[b];
        self.into[b] = a;
        self.ver[a] += 1;
        shared.len()
    }

    fn run(&mut self, target: usize) {
        let mut live = self.tris.len();
        let mut since_rebuild = 0;
        while live > target {
            let Some(Reverse((_, a, b, va, vb))) = self.heap.pop() else {
                // Edges refused earlier may be fine now; retry them once anything changed.
                if since_rebuild == 0 {
                    break;
                }
                since_rebuild = 0;
                let mut es: Vec<[usize; 2]> = (0..self.tris.len())
                    .filter(|&t| self.alive[t])
                    .flat_map(|t| (0..3).map(move |i| (t, i)))
                    .map(|(t, i)| ek(self.tris[t].v[i], self.tris[t].v[(i + 1) % 3]))
                    .collect();
                es.sort_unstable();
                es.dedup();
                es.into_iter().for_each(|[a, b]| self.push(a, b));
                continue;
            };
            let (a, b) = (a as usize, b as usize);
            if self.into[a] != a || self.into[b] != b || self.ver[a] != va || self.ver[b] != vb {
                continue; // stale entry
            }
            let p = self.plan(a, b).0;
            if !self.can_collapse(a, b, p) {
                continue;
            }
            live -= self.collapse(a, b, p);
            since_rebuild += 1;
            for w in self.neighbors(a) {
                self.push(a, w);
            }
        }
    }

    fn finish(mut self, m: &Mesh) -> Mesh {
        let root = |mut v: usize| {
            while self.into[v] != v {
                v = self.into[v];
            }
            v
        };
        let roots: Vec<usize> = (0..self.pos.len()).map(root).collect();
        let mut index = vec![0; self.pos.len()];
        let mut n = 0;
        for v in 0..self.pos.len() {
            if roots[v] == v {
                index[v] = n;
                n += 1;
            }
        }
        // remap_verts takes each new vertex's position from its lowest old one.
        for v in 0..self.pos.len() {
            self.pos[v] = self.pos[roots[v]];
        }
        let faces = (0..self.tris.len())
            .filter(|&t| self.alive[t])
            .map(|t| {
                let (tri, f) = (&self.tris[t], &m.faces[self.tris[t].face]);
                Face { verts: tri.v.to_vec(), mat: f.mat, smooth: f.smooth, uv: if self.has_uv[t] { tri.uv.to_vec() } else { vec![] } }
            })
            .collect();
        let mut out = Mesh {
            verts: self.pos,
            faces,
            edges: m.edges.clone(),
            sharp: m.sharp.clone(),
            seams: m.seams.clone(),
            creases: m.creases.clone(),
        };
        out.remap_verts(&roots.iter().map(|&r| Some(index[r])).collect::<Vec<_>>(), n);
        out
    }
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim;
    use polyforge_mesh::{Mesh, Topology, V2, V3, ek, select};

    use super::{Dec, decimate};

    fn closed_manifold(m: &Mesh) {
        m.validate().unwrap();
        assert!(select::non_manifold_edges(&Topology::new(m)).is_empty(), "closed and manifold");
    }

    fn tris(m: &Mesh) -> usize {
        m.faces.iter().map(|f| f.len() - 2).sum()
    }

    #[test]
    fn sphere_reaches_blenders_count_and_stays_close() {
        let ico = prim::ico_sphere(1.0, 5); // 5120 triangles
        let d = decimate(&ico, 0.1).unwrap();
        // Blender 5.3 keeps 512 triangles at ratio 0.1, its vertices at most 0.0083 off the original.
        assert_eq!(tris(&d), 512);
        assert!(d.faces.iter().all(|f| f.len() == 3));
        closed_manifold(&d);
        // The original's vertices are on the unit sphere and its flat facets dip at most
        // ~0.0007 inside it, so radius error bounds the distance to the original surface.
        let err = d.verts.iter().map(|p| (p.length() - 1.0).abs()).fold(0.0, f64::max);
        assert!(err < 0.009, "max error {err}");
        assert!(d.signed_volume() > 0.98 * ico.signed_volume());
    }

    #[test]
    fn grid_keeps_its_outline_material_border_and_uvs() {
        let mut m = prim::grid(20, 20, 2.0);
        for f in &mut m.faces {
            f.uv = f.verts.iter().map(|&v| V2::new(m.verts[v].x, m.verts[v].y)).collect();
        }
        for f in 0..m.faces.len() {
            if m.face_center(f).x < 0.0 {
                m.faces[f].mat = 1;
            }
        }
        m.sharp.insert(ek(0, 1));
        let d = decimate(&m, 0.1).unwrap();
        d.validate().unwrap();
        assert!((tris(&d) as i64 - 80).abs() <= 1, "{} triangles (Blender: 80)", tris(&d));
        let area: f64 = (0..d.faces.len()).map(|f| d.face_area(f)).sum();
        assert!((area - 4.0).abs() < 1e-9, "outline kept: area {area}");
        for c in [V3::new(-1., -1., 0.), V3::new(1., -1., 0.), V3::new(1., 1., 0.), V3::new(-1., 1., 0.)] {
            assert!(d.verts.iter().any(|p| p.distance(c) < 1e-9), "corner {c} kept");
        }
        for f in &d.faces {
            let xs = f.verts.iter().map(|&v| d.verts[v].x);
            assert!(
                if f.mat == 1 { xs.fold(f64::MIN, f64::max) < 1e-9 } else { xs.fold(f64::MAX, f64::min) > -1e-9 },
                "material border kept"
            );
            for (i, &v) in f.verts.iter().enumerate() {
                assert!(f.uv[i].distance(V2::new(d.verts[v].x, d.verts[v].y)) < 1e-9, "uv follows its vertex");
            }
        }
        let edges = d.edge_list();
        assert!(d.sharp.iter().all(|e| edges.contains(e)), "marks stay on edges");
    }

    #[test]
    fn a_zero_area_face_does_not_freeze_its_corners() {
        // a, m, b in a row: the triangle (a, b, m) has no area but closes the fan around m.
        let p = |x: f64, y: f64| V3::new(x, y, 0.0);
        let (a, b, m, c, d) = (0, 1, 2, 3, 4);
        let faces = vec![vec![a, m, c], vec![m, b, c], vec![a, b, m], vec![b, a, d]];
        let mesh = Mesh::from_faces(vec![p(0., 0.), p(2., 0.), p(1., 0.), p(1., 1.), p(1., -1.)], faces);
        assert!(Dec::new(&mesh).can_collapse(c, m, mesh.verts[c]));
    }

    #[test]
    fn extremes_and_loose_geometry() {
        let cube = prim::cube(2.0);
        assert_eq!(decimate(&cube, 1.0).unwrap(), cube);
        assert!(decimate(&cube, f64::NAN).is_err());
        // Down to nothing a closed mesh stops at the smallest closed shape.
        let mut m = prim::uv_sphere(1.0, 16, 8);
        let loose = m.add_vert(V3::new(3.0, 0.0, 0.0));
        let tip = m.add_vert(V3::new(3.0, 0.0, 1.0));
        m.edges.push(ek(loose, tip));
        let d = decimate(&m, 0.0).unwrap();
        closed_manifold(&Mesh { edges: vec![], ..d.clone() });
        assert!((4..=8).contains(&tris(&d)), "{} triangles", tris(&d));
        assert!(d.signed_volume() > 0.0, "no fold-over");
        assert_eq!(d.edges.len(), 1, "wire edge kept");
        let [a, b] = d.edges[0];
        assert_eq!(d.verts[a].distance(d.verts[b]), 1.0);
    }
}
