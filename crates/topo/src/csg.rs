//! Booleans by BSP-tree CSG on convex polygons (f64, tolerances relative to the inputs' size). The pieces
//! are then welded, stitched where one side was split and the other not, and joined back into whole faces.

use std::collections::{BTreeMap, HashMap, HashSet};

use polyforge_mesh::{Face, Mesh, Topology, V2, V3, geom};

use crate::poly2d;
use crate::util::{Joiner, dissolve_straight, drop_unused, on_segment, outline};
use crate::{BoolOp, Result};

/// Boolean of two closed meshes given in the same space. Faces of the result keep the
/// material and shading of the face they came from (`b`'s faces keep their own `mat`).
/// Input faces the other mesh does not cut come through unchanged, UVs included.
pub fn boolean(a: &Mesh, b: &Mesh, op: BoolOp) -> Result<Mesh> {
    check_solid(a, "a")?;
    check_solid(b, "b")?;
    let (box_a, box_b) = (a.bbox().expect("has faces"), b.bbox().expect("has faces"));
    let scale = (box_a.1.max(box_b.1) - box_a.0.min(box_b.0)).max_element().max(f64::MIN_POSITIVE);
    let eps = scale * 1e-9; // half-thickness of a plane
    let tol = scale * 1e-8; // vertices closer than this are one

    let mut srcs = vec![];
    let pa = to_polys(a, false, eps, &mut srcs);
    let pb = to_polys(b, true, eps, &mut srcs);
    // Input coordinates per axis, so balancing cuts can keep clear of every vertex.
    let coords: [Vec<f64>; 3] = std::array::from_fn(|k| {
        let mut c: Vec<f64> = a.verts.iter().chain(&b.verts).map(|p| p[k]).collect();
        c.sort_by(f64::total_cmp);
        c
    });
    let ta = Tree::build(pa.iter().map(Poly::bare).collect(), eps, &coords);
    let tb = Tree::build(pb.iter().map(Poly::bare).collect(), eps, &coords);
    // Polygons outside the other mesh's box are outside it: no need to cut them.
    let (a_near, a_far) = near_far(pa, box_b, eps);
    let (b_near, b_far) = near_far(pb, box_a, eps);

    // The csg.js recipe, with the trees kept as classifiers and the original polygons clipped by them.
    let mut lost = vec![false; srcs.len()];
    let mut keep = vec![];
    let flip = |v: Vec<Poly>| v.into_iter().map(Poly::flip).collect::<Vec<_>>();
    let discard = |v: Vec<Poly>, lost: &mut [bool]| v.iter().for_each(|p| lost[p.src] = true);
    match op {
        BoolOp::Union => {
            keep.extend(a_far);
            keep.extend(b_far);
            keep.extend(tb.clip(false, a_near, eps, &mut lost));
            let b1 = ta.clip(false, b_near, eps, &mut lost);
            keep.extend(flip(ta.clip(false, flip(b1), eps, &mut lost)));
        }
        BoolOp::Difference => {
            keep.extend(a_far);
            discard(b_far, &mut lost);
            keep.extend(flip(tb.clip(false, flip(a_near), eps, &mut lost)));
            let b1 = ta.clip(true, b_near, eps, &mut lost);
            keep.extend(ta.clip(true, flip(b1), eps, &mut lost));
        }
        BoolOp::Intersect => {
            discard(a_far, &mut lost);
            discard(b_far, &mut lost);
            keep.extend(flip(tb.clip(true, flip(a_near), eps, &mut lost)));
            let b1 = ta.clip(true, b_near, eps, &mut lost);
            keep.extend(flip(ta.clip(true, flip(b1), eps, &mut lost)));
        }
    }
    let flip_b = op == BoolOp::Difference;

    let mut kept = vec![false; srcs.len()];
    keep.iter().for_each(|p| kept[p.src] = true);
    keep.sort_by_key(|p| p.src);
    // Input vertices go in first so they keep their exact positions; split points weld onto them.
    let mut pool = Pool::new(tol);
    a.verts.iter().chain(&b.verts).for_each(|&p| _ = pool.id(p));
    let n_input = pool.verts.len();
    let mut faces = vec![];
    let mut frags = keep.into_iter().peekable();
    for (s, &(from_b, fi)) in srcs.iter().enumerate() {
        if kept[s] && !lost[s] {
            // Nothing of this face was cut away: take the original ring (exact corners, UVs).
            let m = if from_b { b } else { a };
            let f = &m.faces[fi];
            let mut face = Face { verts: f.verts.iter().map(|&v| pool.id(m.verts[v])).collect(), uv: f.uv.clone(), mat: s, smooth: false };
            if from_b && flip_b {
                face.reverse();
            }
            faces.push(face);
        }
        while let Some(p) = frags.next_if(|p| p.src == s) {
            if lost[s] {
                faces.push(Face { verts: p.pts.iter().map(|&q| pool.id(q)).collect(), uv: p.uv, mat: s, smooth: false });
            }
        }
    }

    // `mat` holds the source index until the end.
    // shortcut: sharp/seam/crease marks of the inputs are dropped, carry them over by vertex position when needed.
    let mut out = Mesh { verts: pool.verts, faces, ..Default::default() };
    let n = out.verts.len();
    out.remap_verts(&(0..n).map(Some).collect::<Vec<_>>(), n); // drops corners welded together
    let verts = &out.verts;
    out.faces.retain(|f| !lost[f.mat] || !sliver(verts, f, tol));
    fix_t_junctions(&mut out, tol);
    join_fragments(&mut out, &lost, n_input, tol);
    fix_t_junctions(&mut out, tol); // only finds work where a holed face fell back to greedy joining
    let n = out.verts.len();
    dissolve_straight(&mut out, n_input..n, |u, v, w| on_segment(u, v, w, tol));
    drop_unused(&mut out, 0..n);
    for f in &mut out.faces {
        let (from_b, fi) = srcs[f.mat];
        let src = if from_b { &b.faces[fi] } else { &a.faces[fi] };
        (f.mat, f.smooth) = (src.mat, src.smooth);
    }
    debug_assert!(out.validate().is_ok());
    Ok(out)
}

/// Booleans need closed, consistently wound, outward-facing input.
fn check_solid(m: &Mesh, name: &str) -> Result<()> {
    m.validate().map_err(|e| format!("mesh {name} is invalid: {e}"))?;
    if m.faces.is_empty() {
        return Err(format!("nothing to boolean: mesh {name} has no faces; pass a closed mesh"));
    }
    let t = Topology::new(m);
    let open = t.edge_faces.iter().filter(|f| f.len() == 1).count();
    if open > 0 {
        return Err(format!(
            "mesh {name} is not closed: {open} edges have only one face (holes or T-junctions); close it first (fill_holes) or weld its vertices"
        ));
    }
    let mut walks: HashMap<(usize, usize), i32> = HashMap::new();
    for (u, v) in m.faces.iter().flat_map(|f| f.edges()) {
        *walks.entry((u.min(v), u.max(v))).or_default() += if u < v { 1 } else { -1 };
    }
    let bad = walks.values().filter(|&&w| w != 0).count();
    if bad > 0 {
        return Err(format!(
            "mesh {name} has inconsistent normals: {bad} edges are walked the same way by two faces; run recalc_normals on it first"
        ));
    }
    let vol = m.signed_volume();
    if vol <= 0.0 {
        return Err(format!("mesh {name} is inside out or flat (volume {vol:.6}); fix it with recalc_normals first"));
    }
    Ok(())
}

#[derive(Clone, Copy, Debug)]
struct Plane {
    n: V3,
    w: f64,
}

impl Plane {
    fn dist(&self, p: V3) -> f64 {
        self.n.dot(p) - self.w
    }

    fn flip(self) -> Plane {
        Plane { n: -self.n, w: -self.w }
    }
}

/// A convex planar polygon cut from source face `src`, with per-corner UVs (empty when it has none).
#[derive(Clone, Debug)]
struct Poly {
    pts: Vec<V3>,
    uv: Vec<V2>,
    plane: Plane,
    src: usize,
}

impl Poly {
    fn bare(&self) -> Poly {
        Poly { pts: self.pts.clone(), uv: vec![], plane: self.plane, src: self.src }
    }

    fn flip(mut self) -> Poly {
        self.pts.reverse();
        self.uv.reverse();
        self.plane = self.plane.flip();
        self
    }
}

/// Splits faces into convex planar polygons (convex planar faces stay whole), recording each one's source.
fn to_polys(m: &Mesh, from_b: bool, eps: f64, srcs: &mut Vec<(bool, usize)>) -> Vec<Poly> {
    let mut out = vec![];
    for (fi, f) in m.faces.iter().enumerate() {
        let pts = m.face_points(fi);
        let n = geom::polygon_normal(&pts);
        if n == V3::ZERO {
            continue;
        }
        let src = srcs.len();
        srcs.push((from_b, fi));
        let uv = if f.uv.len() == pts.len() { f.uv.clone() } else { vec![] };
        let plane = Plane { n, w: n.dot(geom::centroid(&pts)) };
        let planar = pts.iter().all(|&p| plane.dist(p).abs() <= eps);
        if planar && convex(&pts, n) {
            out.push(Poly { pts, uv, plane, src });
            continue;
        }
        for t in geom::triangulate(&pts) {
            let tp: Vec<V3> = t.iter().map(|&k| pts[k]).collect();
            let tn = geom::polygon_normal(&tp);
            if tn == V3::ZERO || (planar && tn.dot(n) <= 0.0) {
                continue;
            }
            let plane = if planar { plane } else { Plane { n: tn, w: tn.dot(geom::centroid(&tp)) } };
            let uv = if uv.is_empty() { vec![] } else { t.iter().map(|&k| uv[k]).collect() };
            out.push(Poly { pts: tp, uv, plane, src });
        }
    }
    out
}

/// No corner turns against the normal (straight corners are fine).
fn convex(pts: &[V3], n: V3) -> bool {
    let k = pts.len();
    (0..k).all(|i| {
        let (a, b, c) = (pts[(i + k - 1) % k], pts[i], pts[(i + 1) % k]);
        (b - a).cross(c - b).dot(n) >= -1e-12 * (b - a).length() * (c - b).length()
    })
}

fn near_far(polys: Vec<Poly>, (lo, hi): (V3, V3), eps: f64) -> (Vec<Poly>, Vec<Poly>) {
    polys.into_iter().partition(|p| {
        let (plo, phi) = p.pts.iter().fold((p.pts[0], p.pts[0]), |(l, h), &q| (l.min(q), h.max(q)));
        plo.cmple(hi + eps).all() && phi.cmpge(lo - eps).all()
    })
}

enum Side {
    Front(Poly),
    Back(Poly),
    Both(Poly, Poly),
    CoFront(Poly),
    CoBack(Poly),
}

/// Whether any point lies in front of / behind the plane by more than `eps`.
fn classify(pl: &Plane, pts: &[V3], eps: f64) -> (bool, bool) {
    pts.iter().fold((false, false), |(f, b), &p| {
        let d = pl.dist(p);
        (f || d > eps, b || d < -eps)
    })
}

fn split(pl: &Plane, p: Poly, eps: f64) -> Side {
    match classify(pl, &p.pts, eps) {
        (false, false) if pl.n.dot(p.plane.n) > 0.0 => Side::CoFront(p),
        (false, false) => Side::CoBack(p),
        (true, false) => Side::Front(p),
        (false, true) => Side::Back(p),
        (true, true) => {
            let n = p.pts.len();
            let d: Vec<f64> = p.pts.iter().map(|&q| pl.dist(q)).collect();
            let has_uv = !p.uv.is_empty();
            let mut f = Poly { pts: Vec::with_capacity(n + 1), uv: vec![], plane: p.plane, src: p.src };
            let mut b = f.clone();
            for i in 0..n {
                let j = (i + 1) % n;
                if d[i] >= -eps {
                    f.pts.push(p.pts[i]);
                    if has_uv {
                        f.uv.push(p.uv[i]);
                    }
                }
                if d[i] <= eps {
                    b.pts.push(p.pts[i]);
                    if has_uv {
                        b.uv.push(p.uv[i]);
                    }
                }
                if (d[i] > eps && d[j] < -eps) || (d[i] < -eps && d[j] > eps) {
                    let t = d[i] / (d[i] - d[j]);
                    let q = p.pts[i].lerp(p.pts[j], t);
                    f.pts.push(q);
                    b.pts.push(q);
                    if has_uv {
                        let u = p.uv[i].lerp(p.uv[j], t);
                        f.uv.push(u);
                        b.uv.push(u);
                    }
                }
            }
            Side::Both(f, b)
        }
    }
}

const NONE: u32 = u32::MAX;

struct Node {
    plane: Plane,
    front: u32,
    back: u32,
    /// A balancing cut through space rather than a face's plane: both sides hold polygons.
    virt: bool,
}

/// A solid BSP tree: a point behind every plane along its path is inside, in front of one is outside.
/// Built and walked without recursion, so convex inputs (one long chain) cannot overflow the stack.
struct Tree {
    nodes: Vec<Node>,
}

impl Tree {
    fn build(polys: Vec<Poly>, eps: f64, coords: &[Vec<f64>; 3]) -> Tree {
        let mut nodes = vec![];
        let mut stack = vec![];
        if let Some(p) = polys.first() {
            nodes.push(Node { plane: p.plane, front: NONE, back: NONE, virt: false });
            stack.push((0, polys));
        }
        while let Some((ni, polys)) = stack.pop() {
            let (plane, virt) = pick_plane(&polys, eps, coords);
            (nodes[ni].plane, nodes[ni].virt) = (plane, virt);
            let (mut fs, mut bs) = (vec![], vec![]);
            for p in polys {
                match split(&plane, p, eps) {
                    Side::Front(p) => fs.push(p),
                    Side::Back(p) => bs.push(p),
                    Side::Both(f, b) => {
                        fs.push(f);
                        bs.push(b);
                    }
                    // On a face's plane a polygon is part of that node; a balancing cut passes it on.
                    Side::CoFront(p) if virt => fs.push(p),
                    Side::CoBack(p) if virt => bs.push(p),
                    Side::CoFront(_) | Side::CoBack(_) => {}
                }
            }
            for (list, front) in [(fs, true), (bs, false)] {
                if list.is_empty() {
                    continue;
                }
                let c = nodes.len();
                nodes.push(Node { plane, front: NONE, back: NONE, virt: false });
                if front {
                    nodes[ni].front = c as u32;
                } else {
                    nodes[ni].back = c as u32;
                }
                stack.push((c, list));
            }
        }
        Tree { nodes }
    }

    /// Cuts the polygons by the tree and keeps the parts outside the solid (outside its complement when
    /// `inv`). A polygon lying on a plane goes to the side its normal faces. Sources of parts thrown away
    /// are marked in `lost`.
    fn clip(&self, inv: bool, polys: Vec<Poly>, eps: f64, lost: &mut [bool]) -> Vec<Poly> {
        if self.nodes.is_empty() {
            if inv {
                polys.iter().for_each(|p| lost[p.src] = true);
                return vec![];
            }
            return polys;
        }
        let mut out = vec![];
        let mut stack = vec![(0u32, polys)];
        while let Some((ni, polys)) = stack.pop() {
            let node = &self.nodes[ni as usize];
            let (plane, fc, bc) = if inv { (node.plane.flip(), node.back, node.front) } else { (node.plane, node.front, node.back) };
            let (mut fs, mut bs) = (vec![], vec![]);
            for p in polys {
                match split(&plane, p, eps) {
                    Side::Front(p) | Side::CoFront(p) => fs.push(p),
                    Side::Back(p) | Side::CoBack(p) => bs.push(p),
                    Side::Both(f, b) => {
                        fs.push(f);
                        bs.push(b);
                    }
                }
            }
            if !fs.is_empty() {
                if fc == NONE { out.extend(fs) } else { stack.push((fc, fs)) }
            }
            if !bs.is_empty() {
                if bc == NONE { bs.iter().for_each(|p| lost[p.src] = true) } else { stack.push((bc, bs)) }
            }
        }
        out
    }
}

/// The candidate plane (of a few sampled polygons) that splits the fewest polygons, then balances best.
/// When no face plane divides a large set (a convex part would make a chain as deep as its face count),
/// an axis-aligned cut through the middle of the set is used instead, keeping the tree shallow. The cut
/// sits in the widest gap between input coordinates there, clear of every vertex (a cut grazing a vertex
/// leaves slivers too thin to stitch), and only where polygons lie on both sides, so both children exist.
fn pick_plane(polys: &[Poly], eps: f64, coords: &[Vec<f64>; 3]) -> (Plane, bool) {
    let n = polys.len();
    if n < 4 {
        return (polys[0].plane, false);
    }
    let step = (n / 24).max(1);
    let mut best = (usize::MAX, polys[0].plane, false);
    for c in 0..5 {
        let cand = polys[c * n / 5].plane;
        let (mut splits, mut front, mut back) = (0, 0usize, 0usize);
        for p in polys.iter().step_by(step) {
            match classify(&cand, &p.pts, eps) {
                (true, true) => splits += 1,
                (true, false) => front += 1,
                (false, true) => back += 1,
                _ => {}
            }
        }
        let score = splits * 8 + front.abs_diff(back);
        if score < best.0 {
            best = (score, cand, front == 0 || back == 0);
        }
    }
    if n < 16 || !best.2 {
        return (best.1, false);
    }
    let centres: Vec<V3> = polys.iter().map(|p| p.pts.iter().copied().sum::<V3>() / p.pts.len() as f64).collect();
    let (lo, hi) = centres.iter().fold((centres[0], centres[0]), |(l, h), &c| (l.min(c), h.max(c)));
    let axis = (hi - lo).max_position();
    let mut along: Vec<f64> = centres.iter().map(|c| c[axis]).collect();
    let q0 = *along.select_nth_unstable_by(n * 3 / 10, f64::total_cmp).1;
    let q1 = *along.select_nth_unstable_by(n * 7 / 10, f64::total_cmp).1;
    let cs = &coords[axis];
    let (i0, i1) = (cs.partition_point(|&c| c < q0).saturating_sub(1), cs.partition_point(|&c| c <= q1).min(cs.len() - 1));
    let mut cut = (f64::NEG_INFINITY, (q0 + q1) / 2.0);
    for w in cs[i0..=i1].windows(2) {
        let mid = (w[0] + w[1]) / 2.0;
        if w[1] - w[0] > cut.0 && mid >= q0 && mid <= q1 {
            cut = (w[1] - w[0], mid);
        }
    }
    let pos = cut.1;
    if along.iter().any(|&c| c < pos - eps) && along.iter().any(|&c| c > pos + eps) {
        let mut normal = V3::ZERO;
        normal[axis] = 1.0;
        return (Plane { n: normal, w: pos }, true);
    }
    (best.1, false)
}

/// Vertex positions merged within `tol`; the first position inserted near a spot is kept.
struct Pool {
    tol: f64,
    grid: HashMap<[i64; 3], Vec<usize>>,
    verts: Vec<V3>,
}

impl Pool {
    fn new(tol: f64) -> Pool {
        Pool { tol, grid: HashMap::new(), verts: vec![] }
    }

    fn id(&mut self, p: V3) -> usize {
        let q = (p / self.tol).floor();
        let k = [q.x as i64, q.y as i64, q.z as i64];
        let t2 = self.tol * self.tol;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(list) = self.grid.get(&[k[0] + dx, k[1] + dy, k[2] + dz])
                        && let Some(&i) = list.iter().find(|&&i| self.verts[i].distance_squared(p) <= t2)
                    {
                        return i;
                    }
                }
            }
        }
        self.verts.push(p);
        self.grid.entry(k).or_default().push(self.verts.len() - 1);
        self.verts.len() - 1
    }
}

/// Thinner than `tol` everywhere: twice the area over the longest edge bounds the width.
fn sliver(verts: &[V3], f: &Face, tol: f64) -> bool {
    let pts: Vec<V3> = f.verts.iter().map(|&v| verts[v]).collect();
    let longest = (0..pts.len()).map(|i| pts[i].distance(pts[(i + 1) % pts.len()])).fold(0.0, f64::max);
    2.0 * geom::polygon_area(&pts) <= tol * longest
}

/// Inserts every vertex lying along an unmatched edge into it, so faces meeting along a line share all of
/// its vertices (BSP pieces leave T-junctions where the two sides of a line were split at different points).
fn fix_t_junctions(m: &mut Mesh, tol: f64) {
    let dirs: HashSet<(usize, usize)> = m.faces.iter().flat_map(|f| f.edges()).collect();
    let open: HashSet<(usize, usize)> = dirs.iter().copied().filter(|&(u, v)| !dirs.contains(&(v, u))).collect();
    if open.is_empty() {
        return;
    }
    // Grid of the open edges' ends, with cells about one edge long; each edge scans the cells along it.
    let mut lens: Vec<f64> = open.iter().map(|&(u, v)| m.verts[u].distance(m.verts[v])).collect();
    lens.sort_by(f64::total_cmp);
    let h = lens[lens.len() / 2].max(4.0 * tol);
    let key = |p: V3| (p / h).floor().as_i64vec3().to_array();
    let mut grid: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    let mut ends: Vec<usize> = open.iter().flat_map(|&(u, v)| [u, v]).collect();
    ends.sort_unstable();
    ends.dedup();
    for &c in &ends {
        grid.entry(key(m.verts[c])).or_default().push(c);
    }
    for f in 0..m.faces.len() {
        let face = &m.faces[f];
        let k = face.len();
        let has_uv = face.uv.len() == k;
        let (mut verts, mut uv) = (Vec::with_capacity(k), vec![]);
        let mut changed = false;
        for i in 0..k {
            let (a, b) = (face.verts[i], face.verts[(i + 1) % k]);
            verts.push(a);
            if has_uv {
                uv.push(face.uv[i]);
            }
            if !open.contains(&(a, b)) {
                continue;
            }
            let (pa, pb) = (m.verts[a], m.verts[b]);
            let steps = (pa.distance(pb) / h).ceil().max(1.0) as usize;
            let mut hits: Vec<(f64, usize)> = vec![];
            for s in 0..=steps {
                let [x, y, z] = key(pa.lerp(pb, s as f64 / steps as f64));
                for (dx, dy, dz) in (-1..=1).flat_map(|dx| (-1..=1).flat_map(move |dy| (-1..=1).map(move |dz| (dx, dy, dz)))) {
                    for &c in grid.get(&[x + dx, y + dy, z + dz]).into_iter().flatten() {
                        if c != a
                            && c != b
                            && !face.verts.contains(&c)
                            && !hits.iter().any(|h| h.1 == c)
                            && on_segment(pa, m.verts[c], pb, tol)
                        {
                            hits.push(((m.verts[c] - pa).dot(pb - pa) / pa.distance_squared(pb), c));
                        }
                    }
                }
            }
            hits.sort_by(|x, y| x.0.total_cmp(&y.0));
            for (t, c) in hits {
                verts.push(c);
                if has_uv {
                    uv.push(face.uv[i].lerp(face.uv[(i + 1) % k], t));
                }
                changed = true;
            }
        }
        if changed {
            (m.faces[f].verts, m.faces[f].uv) = (verts, uv);
        }
    }
}

/// Puts the pieces of each cut face back together: one face when they form a simple region; a face with a
/// hole is triangulated between its real corners and joined back into a few faces, so the seams run between
/// existing corners rather than along BSP cuts.
fn join_fragments(m: &mut Mesh, lost: &[bool], n_input: usize, tol: f64) {
    let t = Topology::new(m);
    let src = |f: usize| m.faces[f].mat;
    let internal = |e: usize| {
        let fs = &t.edge_faces[e];
        fs.len() >= 2 && lost[src(fs[0])] && fs.iter().all(|&f| src(f) == src(fs[0]))
    };
    // Split points that will lie straight between two neighbours once the pieces are joined: no new face
    // uses them (deciding this for all faces at once keeps neighbouring faces in agreement).
    let skip: HashSet<usize> = (n_input..m.verts.len())
        .filter(|&v| {
            let ext: Vec<usize> = t.vert_edges[v].iter().filter(|&&e| !internal(e)).map(|&e| t.other_vert(e, v)).collect();
            ext.len() == 2 && on_segment(m.verts[ext[0]], m.verts[v], m.verts[ext[1]], tol)
        })
        .collect();
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for f in 0..m.faces.len() {
        if lost[src(f)] {
            groups.entry(src(f)).or_default().push(f);
        }
    }
    let mut repl: HashMap<usize, Vec<Face>> = HashMap::new();
    let mut gone = vec![false; m.faces.len()];
    let mut rejoin = HashSet::new();
    for (&s, faces) in groups.iter().filter(|g| g.1.len() > 1) {
        let uv = faces.iter().all(|&f| m.faces[f].uv.len() == m.faces[f].len());
        let face_of = |steps: &[(usize, usize, usize)]| Face {
            verts: steps.iter().map(|st| st.0).collect(),
            uv: if uv { steps.iter().map(|&(_, f, i)| m.faces[f].uv[i]).collect() } else { vec![] },
            mat: s,
            smooth: false,
        };
        let Some(loops) = outline(m, &t, faces) else {
            rejoin.insert(s);
            continue;
        };
        let loops: Vec<Vec<(usize, usize, usize)>> =
            loops.into_iter().map(|lp| lp.into_iter().filter(|st| !skip.contains(&st.0)).collect()).collect();
        let new: Vec<Face> = if loops.len() == 1 {
            vec![face_of(&loops[0])]
        } else {
            rejoin.insert(s);
            match triangulate_region(m, faces, &loops) {
                Some(tris) => tris.iter().map(|tri| face_of(tri)).collect(),
                None => continue,
            }
        };
        faces.iter().for_each(|&f| gone[f] = true);
        repl.insert(faces[0], new);
    }
    let old = std::mem::take(&mut m.faces);
    for (f, face) in old.into_iter().enumerate() {
        if let Some(new) = repl.remove(&f) {
            m.faces.extend(new);
        } else if !gone[f] {
            m.faces.push(face);
        }
    }
    if rejoin.is_empty() {
        return;
    }
    // Greedy joining within each source, across its longest shared edges first.
    let mut j = Joiner::new(m);
    let mut cands: Vec<(f64, usize, usize)> = vec![];
    for face in m.faces.iter().filter(|f| rejoin.contains(&f.mat)) {
        for (u, v) in face.edges().filter(|&(u, v)| u < v) {
            if j.owner(v, u).is_some_and(|g| m.faces[g].mat == face.mat) {
                cands.push((m.verts[u].distance(m.verts[v]), u, v));
            }
        }
    }
    cands.sort_by(|a, b| b.0.total_cmp(&a.0));
    loop {
        let mut joined = false;
        for &(_, u, v) in &cands {
            if let Some((f, g)) = j.across(u, v)
                && m.faces[f].mat == m.faces[g].mat
            {
                joined |= j.join(f, g);
            }
        }
        if !joined {
            break;
        }
    }
    j.apply(m);
}

/// Triangles covering a face region with holes, from its outline loops. None unless the loops are one
/// outer boundary around holes and the triangles fit together exactly along them.
fn triangulate_region(m: &Mesh, faces: &[usize], loops: &[Vec<(usize, usize, usize)>]) -> Option<Vec<[(usize, usize, usize); 3]>> {
    let normal: V3 = faces.iter().map(|&f| m.face_normal(f) * m.face_area(f)).sum::<V3>().normalize_or_zero();
    let flat: Vec<Vec<V2>> =
        loops.iter().map(|lp| geom::project_2d(&lp.iter().map(|s| m.verts[s.0]).collect::<Vec<_>>(), normal)).collect();
    let outer = (0..flat.len()).max_by(|&a, &b| poly2d::area(&flat[a]).abs().total_cmp(&poly2d::area(&flat[b]).abs()))?;
    if poly2d::area(&flat[outer]) <= 0.0 || flat.iter().enumerate().any(|(i, l)| i != outer && poly2d::area(l) >= 0.0) {
        return None;
    }
    let order: Vec<usize> = std::iter::once(outer).chain((0..flat.len()).filter(|&i| i != outer)).collect();
    let tris = poly2d::triangulate_holes(&order.iter().map(|&i| flat[i].clone()).collect::<Vec<_>>())?;
    let tris: Vec<[(usize, usize, usize); 3]> = tris.iter().map(|tri| tri.map(|(l, k)| loops[order[l]][k])).collect();
    // Every outline edge once, every other edge once each way.
    let mut walked: HashMap<(usize, usize), usize> = HashMap::new();
    for tri in &tris {
        for k in 0..3 {
            *walked.entry((tri[k].0, tri[(k + 1) % 3].0)).or_default() += 1;
        }
    }
    let rim: HashSet<(usize, usize)> = loops.iter().flat_map(|lp| (0..lp.len()).map(|k| (lp[k].0, lp[(k + 1) % lp.len()].0))).collect();
    let fits = rim.iter().all(|e| walked.get(e) == Some(&1))
        && walked.iter().all(|(&(a, b), &c)| c == 1 && (rim.contains(&(a, b)) || walked.contains_key(&(b, a))));
    fits.then_some(tris)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, TAU};

    use polyforge_mesh::M4;
    use polyforge_mesh::prim::{self, Fill};

    use super::*;
    use crate::util::testing::{approx, assert_solid};

    fn moved(mut m: Mesh, d: V3) -> Mesh {
        m.translate(d);
        m
    }

    fn cubes() -> (Mesh, Mesh) {
        (prim::cube(1.0), moved(prim::cube(1.0), V3::new(0.5, 0.0, 0.0)))
    }

    #[test]
    fn offset_cubes_union_intersect_difference() {
        let (a, b) = cubes();
        let u = boolean(&a, &b, BoolOp::Union).unwrap();
        assert_solid(&u);
        assert!(approx(u.signed_volume(), 1.5, 1e-9), "{}", u.signed_volume());
        // Same as Blender's exact solver where faces are uncut; here the long sides are A's whole face plus
        // B's uncovered half.
        assert_eq!((u.verts.len(), u.faces.len()), (12, 10));
        for op in [BoolOp::Intersect, BoolOp::Difference] {
            let r = boolean(&a, &b, op).unwrap();
            assert_solid(&r);
            assert!(approx(r.signed_volume(), 0.5, 1e-9), "{op:?} {}", r.signed_volume());
            assert_eq!((r.verts.len(), r.faces.len()), (8, 6), "{op:?}: a box, like Blender");
            let (lo, hi) = r.bbox().unwrap();
            let x = if op == BoolOp::Intersect { (0.0, 0.5) } else { (-0.5, 0.0) };
            assert!(approx(lo.x, x.0, 1e-12) && approx(hi.x, x.1, 1e-12));
        }
    }

    #[test]
    fn cube_minus_cylinder_makes_a_hole() {
        let a = prim::cube(2.0);
        let b = prim::cylinder(0.5, 3.0, 32, Fill::Ngon);
        let r = boolean(&a, &b, BoolOp::Difference).unwrap();
        assert_solid(&r);
        let section = 16.0 * 0.25 * (TAU / 32.0).sin(); // area of the 32-gon
        assert!(approx(r.signed_volume(), 8.0 - 2.0 * section, 1e-9), "{}", r.signed_volume());
        assert_eq!(r.verts.len(), 72, "cube corners plus two rings of 32, as in Blender");
        // The hole's walls are the cylinder's sides, facing into the hole.
        let walls: Vec<usize> =
            (0..r.faces.len()).filter(|&f| r.face_normal(f).z.abs() < 1e-9 && r.face_center(f).truncate().length() < 0.6).collect();
        assert_eq!(walls.len(), 32);
        assert!(walls.iter().all(|&f| r.face_normal(f).dot(r.face_center(f).with_z(0.0)) < 0.0));
    }

    #[test]
    fn cube_and_sphere_volumes_add_up() {
        let a = prim::cube(2.0);
        let b = prim::uv_sphere(1.3, 32, 16);
        let (va, vb) = (a.signed_volume(), b.signed_volume());
        let u = boolean(&a, &b, BoolOp::Union).unwrap();
        let i = boolean(&a, &b, BoolOp::Intersect).unwrap();
        let d = boolean(&a, &b, BoolOp::Difference).unwrap();
        let d2 = boolean(&b, &a, BoolOp::Difference).unwrap();
        for r in [&u, &i, &d, &d2] {
            assert_solid(r);
        }
        let (vu, vi, vd, vd2) = (u.signed_volume(), i.signed_volume(), d.signed_volume(), d2.signed_volume());
        assert!(approx(vu + vi, va + vb, 1e-9), "{vu} + {vi} vs {va} + {vb}");
        assert!(approx(vd, va - vi, 1e-9) && approx(vd2, vb - vi, 1e-9));
        assert!(vu > va.max(vb) && vi < va.min(vb));
    }

    #[test]
    fn touching_and_flush_cubes() {
        let a = prim::cube(1.0);
        let b = moved(prim::cube(1.0), V3::X);
        // Touching from outside: nothing to cut, and no sliver left on the shared plane.
        let d = boolean(&a, &b, BoolOp::Difference).unwrap();
        assert_solid(&d);
        assert_eq!((d.verts.len(), d.faces.len()), (8, 6));
        assert!(approx(d.signed_volume(), 1.0, 1e-12));
        let u = boolean(&a, &b, BoolOp::Union).unwrap();
        assert_solid(&u);
        assert_eq!((u.verts.len(), u.faces.len()), (12, 10), "Blender: 12 verts, 10 faces");
        assert!(approx(u.signed_volume(), 2.0, 1e-12));
        let i = boolean(&a, &b, BoolOp::Intersect).unwrap();
        assert!(i.faces.is_empty() && i.verts.is_empty());
        // A notch cut flush with the top face: coplanar faces on three planes.
        let big = prim::cube(2.0);
        let notch = moved(prim::cube(1.0), V3::new(1.0, 0.0, 0.5));
        let r = boolean(&big, &notch, BoolOp::Difference).unwrap();
        assert_solid(&r);
        assert!(approx(r.signed_volume(), 7.5, 1e-12), "{}", r.signed_volume());
        assert_eq!((r.verts.len(), r.faces.len()), (16, 10), "Blender: 16 verts, 10 faces");
    }

    #[test]
    fn torus_through_cube_matches_blender() {
        // Volumes and counts from Blender 5.3's exact solver on these same meshes.
        let a = prim::cube(2.0);
        let b = moved(prim::torus(1.0, 0.4, 24, 12), V3::new(0.3, 0.0, 0.2));
        for (op, v, f, vol) in
            [(BoolOp::Union, 198, 160, 9.268813), (BoolOp::Intersect, 246, 212, 1.712782), (BoolOp::Difference, 254, 216, 6.287218)]
        {
            let r = boolean(&a, &b, op).unwrap();
            assert_solid(&r);
            assert_eq!((r.verts.len(), r.faces.len()), (v, f), "{op:?}");
            assert!(approx(r.signed_volume(), vol, 1e-6), "{op:?} {}", r.signed_volume());
        }
    }

    #[test]
    fn cavity_and_disjoint() {
        let a = prim::cube(2.0);
        let inner = prim::cube(1.0);
        let r = boolean(&a, &inner, BoolOp::Difference).unwrap();
        assert_solid(&r);
        assert_eq!((r.verts.len(), r.faces.len()), (16, 12), "outer shell plus an inward-facing inner one");
        assert!(approx(r.signed_volume(), 7.0, 1e-12));
        let far = moved(prim::cube(1.0), V3::new(5.0, 0.0, 0.0));
        let u = boolean(&a, &far, BoolOp::Union).unwrap();
        assert_solid(&u);
        assert_eq!((u.verts.len(), u.faces.len()), (16, 12));
        assert!(boolean(&a, &far, BoolOp::Intersect).unwrap().faces.is_empty());
        assert_eq!(boolean(&a, &far, BoolOp::Difference).unwrap().faces.len(), 6);
    }

    #[test]
    fn identical_meshes() {
        let a = prim::cube(1.0);
        for op in [BoolOp::Union, BoolOp::Intersect] {
            let r = boolean(&a, &a, op).unwrap();
            assert_solid(&r);
            assert_eq!((r.verts.len(), r.faces.len()), (8, 6), "{op:?}");
        }
        assert!(boolean(&a, &a, BoolOp::Difference).unwrap().faces.is_empty());
    }

    #[test]
    fn materials_and_uvs_carry_over() {
        let mut a = prim::cube(2.0);
        let top = (0..6).find(|&f| a.face_normal(f).z > 0.9).unwrap();
        a.faces[top].uv = a.faces[top].verts.iter().map(|&v| (a.verts[v].truncate() + V2::ONE) / 2.0).collect();
        // A box biting the top corner at +x +y.
        let mut b = moved(prim::cube(1.0), V3::new(1.0, 1.0, 1.0));
        b.faces.iter_mut().for_each(|f| (f.mat, f.smooth) = (1, true));
        let r = boolean(&a, &b, BoolOp::Difference).unwrap();
        assert_solid(&r);
        assert!(approx(r.signed_volume(), 8.0 - 0.125, 1e-12));
        let from_b: Vec<&Face> = r.faces.iter().filter(|f| f.mat == 1).collect();
        assert_eq!(from_b.len(), 3, "the bite's three inner walls come from b");
        assert!(from_b.iter().all(|f| f.smooth));
        // The top face lost a corner; its piece keeps UVs interpolated from the original corners.
        let tops: Vec<usize> = (0..r.faces.len()).filter(|&f| r.face_normal(f).z > 0.9 && r.face_center(f).z > 0.9).collect();
        assert_eq!(tops.len(), 1, "one L-shaped face");
        let face = &r.faces[tops[0]];
        assert_eq!((face.len(), face.uv.len()), (6, 6));
        for (k, &v) in face.verts.iter().enumerate() {
            assert!(face.uv[k].distance((r.verts[v].truncate() + V2::ONE) / 2.0) < 1e-9);
        }
    }

    #[test]
    fn open_or_empty_input_is_refused() {
        let mut open = prim::cube(1.0);
        open.faces.pop();
        let e = boolean(&open, &prim::cube(1.0), BoolOp::Union).unwrap_err();
        assert!(e.contains("not closed"), "{e}");
        let mut flipped = prim::cube(1.0);
        flipped.flip();
        assert!(boolean(&prim::cube(1.0), &flipped, BoolOp::Union).unwrap_err().contains("inside out"));
        assert!(boolean(&Mesh::new(), &prim::cube(1.0), BoolOp::Union).unwrap_err().contains("nothing to boolean"));
    }

    #[test]
    fn spheres_with_thousands_of_faces_are_quick() {
        let a = prim::uv_sphere(1.0, 64, 32);
        let b = moved(prim::uv_sphere(1.0, 64, 32), V3::new(0.7, 0.3, 0.2));
        let t = std::time::Instant::now();
        let u = boolean(&a, &b, BoolOp::Union).unwrap();
        let dt = t.elapsed();
        assert_solid(&u);
        assert!(dt.as_secs_f64() < 3.0, "took {dt:?}"); // debug build; release is far quicker
    }

    #[test]
    fn three_crossing_holes_chain() {
        let c1 = prim::cylinder(0.4, 3.0, 24, Fill::Ngon);
        let turned = |m: M4| {
            let mut c = c1.clone();
            c.transform(&m);
            c
        };
        let mut r = prim::cube(2.0);
        for c in [c1.clone(), turned(M4::from_rotation_x(FRAC_PI_2)), turned(M4::from_rotation_y(FRAC_PI_2))] {
            r = boolean(&r, &c, BoolOp::Difference).unwrap();
        }
        assert_solid(&r);
        // Blender's exact solver: 228 verts (it keeps 8 straight split points), 156 faces.
        assert_eq!((r.verts.len(), r.faces.len()), (220, 156));
        assert!(approx(r.signed_volume(), 5.730146, 1e-6), "{}", r.signed_volume());
    }
}
