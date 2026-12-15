//! Automatic skin weights, as Blender's Parent › With Automatic Weights: bone heat diffusion
//! (Baran & Popović 2007, "Automatic Rigging and Animation of 3D Characters"), or every vertex
//! wholly to its nearest bone.
//!
//! Bone heat, per connected part of the triangulated surface: (L + M·H) w_b = M·H·p_b for every
//! bone b, with L the cotangent stiffness matrix, M the area lumped on each vertex, H_j = c / d_j²
//! the heat vertex j takes from its nearest visible bone at distance d_j, and p_b(j) = 1 when b is
//! that bone (shared evenly between exact ties). A vertex's weights then sum to 1. A bone is
//! visible from a vertex when the segment to its closest point heads into the surface and crosses
//! no face but the vertex's own.

use polyforge_mesh::{Mesh, V3};

use crate::{Binding, Result};

/// Influences kept per vertex (what glTF and game engines take).
const MAX_INFLUENCES: usize = 4;
/// The heat constant c, with M a third of each triangle's area: fitted to Blender's weights,
/// which it reproduces to 1e-4 along a capped tube.
const HEAT: f64 = 4.0;
/// Weights fade linearly from FADE_START to nothing at FADE_END, as Blender's do, so a small
/// influence never pops in or out.
const FADE_START: f64 = 0.05;
const FADE_END: f64 = 0.025;
/// Bones whose distances differ by less than this fraction tie.
const TIE: f64 = 1e-6;
/// The solver stops once no weight would move by more than this.
const TOL: f64 = 1e-8;

pub fn skin_weights(m: &Mesh, bones: &[(V3, V3)], binding: Binding) -> Result<Vec<Vec<(usize, f32)>>> {
    if bones.is_empty() {
        return Err("automatic weights need at least one bone".into());
    }
    if bones.iter().any(|(h, t)| !h.is_finite() || !t.is_finite()) {
        return Err("bone heads and tails must be finite".into());
    }
    if m.verts.iter().any(|p| !p.is_finite()) {
        return Err("the mesh has non-finite vertex positions".into());
    }
    let nearest: Vec<usize> = m.verts.iter().map(|&p| nearest_bone(p, bones)).collect();
    Ok(match binding {
        Binding::Nearest => nearest.into_iter().map(|b| vec![(b, 1.0)]).collect(),
        Binding::Heat => heat(m, bones, &nearest),
    })
}

/// Closest point on the segment `(a, b)` to `p`.
fn closest_on_segment(p: V3, (a, b): (V3, V3)) -> V3 {
    let d = b - a;
    let len2 = d.length_squared();
    if len2 <= 0.0 { a } else { a + d * ((p - a).dot(d) / len2).clamp(0.0, 1.0) }
}

fn nearest_bone(p: V3, bones: &[(V3, V3)]) -> usize {
    let mut best = (0, f64::INFINITY);
    for (b, &bone) in bones.iter().enumerate() {
        let d = p.distance_squared(closest_on_segment(p, bone));
        if d < best.1 {
            best = (b, d);
        }
    }
    best.0
}

fn heat(m: &Mesh, bones: &[(V3, V3)], nearest: &[usize]) -> Vec<Vec<(usize, f32)>> {
    let n = m.verts.len();
    // a triangle that repeats a vertex has no area and joins nothing
    let tris: Vec<([usize; 3], usize)> = m.triangles().into_iter().filter(|(t, _)| t[0] != t[1] && t[1] != t[2] && t[0] != t[2]).collect();
    let (heat, share) = sources(m, bones, &tris);
    let (mut a, mass) = laplacian(&m.verts, &tris);
    // Parts that take no heat from any bone have nothing to diffuse: they keep the nearest bone.
    let comp = components(n, &tris);
    let mut warm = vec![false; n];
    for v in (0..n).filter(|&v| mass[v] * heat[v] > 0.0) {
        warm[comp[v]] = true;
    }
    let active: Vec<bool> = (0..n).map(|v| warm[comp[v]] && a.diag(v) > 0.0).collect();
    for v in 0..n {
        a.add_diag(v, mass[v] * heat[v]);
    }
    let inv_diag: Vec<f64> = (0..n).map(|v| if active[v] { 1.0 / a.diag(v) } else { 0.0 }).collect();

    let mut out: Vec<Vec<(usize, f64)>> = vec![vec![]; n];
    let mut best: Vec<(f64, usize)> = nearest.iter().map(|&b| (f64::NEG_INFINITY, b)).collect();
    let (mut rhs, mut x) = (vec![0.0; n], vec![0.0; n]);
    for b in 0..bones.len() {
        let mut any = false;
        for v in 0..n {
            let s = if active[v] && share[v].contains(&b) { 1.0 / share[v].len() as f64 } else { 0.0 };
            rhs[v] = mass[v] * heat[v] * s;
            x[v] = s;
            any |= rhs[v] > 0.0;
        }
        if !any {
            continue; // nothing heats this bone: its weight is 0 everywhere
        }
        a.solve(&inv_diag, &rhs, &mut x);
        for v in (0..n).filter(|&v| active[v]) {
            let w = x[v].clamp(0.0, 1.0);
            if w > best[v].0 {
                best[v] = (w, b);
            }
            let w = if w < FADE_START { FADE_START * (w - FADE_END) / (FADE_START - FADE_END) } else { w };
            if w > 0.0 {
                out[v].push((b, w));
            }
        }
    }
    out.into_iter()
        .enumerate()
        .map(|(v, mut ws)| {
            if !active[v] {
                return vec![(nearest[v], 1.0)];
            }
            if ws.is_empty() {
                ws.push((best[v].1, 1.0)); // every weight faded out: keep the strongest
            }
            ws.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
            ws.truncate(MAX_INFLUENCES);
            let sum: f64 = ws.iter().map(|w| w.1).sum();
            ws.into_iter().map(|(b, w)| (b, (w / sum) as f32)).collect()
        })
        .collect()
}

/// The heat each vertex takes, and the bones it takes it from: its nearest visible ones.
fn sources(m: &Mesh, bones: &[(V3, V3)], tris: &[([usize; 3], usize)]) -> (Vec<f64>, Vec<Vec<usize>>) {
    let (p, n) = (&m.verts, m.verts.len());
    let own_faces = Rows::new(n, m.faces.iter().enumerate().flat_map(|(f, face)| face.verts.iter().map(move |&v| (v, f))));
    let bvh = Bvh::new(p, tris);
    let (vnorm, fnorm) = (m.vertex_normals(), m.face_normals());
    // a vertex on a bone would take infinite heat
    let floor = (m.bbox().map_or(0.0, |(lo, hi)| (hi - lo).length()) * 1e-4).max(1e-12);
    let (mut heat, mut share) = (vec![0.0; n], vec![vec![]; n]);
    let mut order: Vec<(f64, usize)> = Vec::with_capacity(bones.len());
    for v in 0..n {
        let own = own_faces.row(v);
        if own.is_empty() {
            continue;
        }
        order.clear();
        order.extend(bones.iter().enumerate().map(|(b, &bone)| (p[v].distance(closest_on_segment(p[v], bone)), b)));
        order.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let visible = |b: usize| {
            let q = closest_on_segment(p[v], bones[b]);
            let dir = (q - p[v]).normalize_or_zero();
            // Into the surface by the vertex normal; a segment square to it (along the surface)
            // counts unless it leaves in front of one of the vertex's faces.
            let dn = dir.dot(vnorm[v]);
            let inward = dn < -1e-6 || (dn <= 1e-6 && own.iter().all(|&f| dir.dot(fnorm[f]) <= 1e-6));
            inward && !bvh.hits(p[v], q, tris, p, |f| own.contains(&f))
        };
        let mut i = 0;
        while i < order.len() {
            let d = order[i].0;
            let tied = order[i..].iter().take_while(|o| o.0 <= d * (1.0 + TIE) + floor * 1e-8).count();
            let seen: Vec<usize> = order[i..i + tied].iter().map(|o| o.1).filter(|&b| visible(b)).collect();
            if !seen.is_empty() {
                heat[v] = HEAT / d.max(floor).powi(2);
                share[v] = seen;
                break;
            }
            i += tied;
        }
    }
    (heat, share)
}

/// Compressed rows: `items[start[i]..start[i + 1]]` belong to row `i`.
struct Rows<T> {
    start: Vec<usize>,
    items: Vec<T>,
}

impl<T: Copy + Default> Rows<T> {
    /// Groups `(row, item)` pairs by row, keeping their order within a row.
    fn new(rows: usize, pairs: impl Iterator<Item = (usize, T)> + Clone) -> Self {
        let mut start = vec![0; rows + 1];
        for (r, _) in pairs.clone() {
            start[r + 1] += 1;
        }
        for i in 0..rows {
            start[i + 1] += start[i];
        }
        let mut fill = start.clone();
        let mut items = vec![T::default(); start[rows]];
        for (r, x) in pairs {
            items[fill[r]] = x;
            fill[r] += 1;
        }
        Rows { start, items }
    }

    fn row(&self, i: usize) -> &[T] {
        &self.items[self.start[i]..self.start[i + 1]]
    }
}

/// Connected component of every vertex through the triangles, as a representative vertex.
fn components(n: usize, tris: &[([usize; 3], usize)]) -> Vec<usize> {
    let mut parent: Vec<usize> = (0..n).collect();
    fn root(p: &mut [usize], mut i: usize) -> usize {
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    for (t, _) in tris {
        for e in 0..3 {
            let (r0, r1) = (root(&mut parent, t[e]), root(&mut parent, t[(e + 1) % 3]));
            parent[r0.max(r1)] = r0.min(r1);
        }
    }
    (0..n).map(|v| root(&mut parent, v)).collect()
}

/// Symmetric sparse matrix in compressed rows, columns sorted; every row holds its diagonal.
struct Sparse {
    start: Vec<usize>,
    col: Vec<u32>,
    val: Vec<f64>,
}

impl Sparse {
    fn at(&mut self, r: usize, c: usize) -> &mut f64 {
        let (s, e) = (self.start[r], self.start[r + 1]);
        let i = s + self.col[s..e].binary_search(&(c as u32)).expect("entry exists");
        &mut self.val[i]
    }

    fn diag(&self, r: usize) -> f64 {
        let (s, e) = (self.start[r], self.start[r + 1]);
        self.col[s..e].binary_search(&(r as u32)).map_or(0.0, |i| self.val[s + i])
    }

    fn add_diag(&mut self, r: usize, x: f64) {
        *self.at(r, r) += x;
    }

    fn mul(&self, x: &[f64], y: &mut [f64]) {
        for (r, y) in y.iter_mut().enumerate() {
            let (s, e) = (self.start[r], self.start[r + 1]);
            *y = self.col[s..e].iter().zip(&self.val[s..e]).map(|(&c, &a)| a * x[c as usize]).sum();
        }
    }

    /// Conjugate gradients with a Jacobi preconditioner, from the guess in `x`. Rows whose
    /// `inv_diag` is 0 stay out, at their guess.
    fn solve(&self, inv_diag: &[f64], b: &[f64], x: &mut [f64]) {
        let n = b.len();
        let mut r = vec![0.0; n];
        self.mul(x, &mut r);
        let (mut z, mut rz, mut worst) = (vec![0.0; n], 0.0, 0.0f64);
        for i in 0..n {
            r[i] = if inv_diag[i] == 0.0 { 0.0 } else { b[i] - r[i] };
            z[i] = r[i] * inv_diag[i];
            rz += r[i] * z[i];
            worst = worst.max(z[i].abs());
        }
        let (mut d, mut q) = (z.clone(), vec![0.0; n]);
        for _ in 0..4 * n + 100 {
            // z is the step each weight would take alone
            if worst <= TOL {
                return;
            }
            self.mul(&d, &mut q);
            let dq: f64 = d.iter().zip(&q).map(|(a, b)| a * b).sum();
            if !(dq > 0.0 && dq.is_finite()) {
                return;
            }
            let (alpha, rz_old) = (rz / dq, rz);
            (rz, worst) = (0.0, 0.0);
            for i in 0..n {
                x[i] += alpha * d[i];
                r[i] -= alpha * q[i];
                z[i] = r[i] * inv_diag[i];
                rz += r[i] * z[i];
                worst = worst.max(z[i].abs());
            }
            let beta = rz / rz_old;
            for i in 0..n {
                d[i] = z[i] + beta * d[i];
            }
        }
    }
}

/// Cotangent stiffness matrix of the triangles, and the area lumped on each vertex: a third of
/// each of its triangles'.
fn laplacian(p: &[V3], tris: &[([usize; 3], usize)]) -> (Sparse, Vec<f64>) {
    let n = p.len();
    let entries = (0..n).map(|v| (v, v as u32)).chain(tris.iter().flat_map(|(t, _)| (0..9).map(move |k| (t[k / 3], t[k % 3] as u32))));
    let nb = Rows::new(n, entries);
    let (mut start, mut col) = (vec![0; n + 1], Vec::with_capacity(nb.items.len()));
    for v in 0..n {
        let mut row = nb.row(v).to_vec();
        row.sort_unstable();
        row.dedup();
        col.extend(row);
        start[v + 1] = col.len();
    }
    let mut a = Sparse { val: vec![0.0; col.len()], start, col };
    let mut mass = vec![0.0; n];
    for (t, _) in tris {
        let [x, y, z] = t.map(|i| p[i]);
        let cross = (y - x).cross(z - x).length();
        let longest = (y - x).length_squared().max((z - y).length_squared()).max((x - z).length_squared());
        // A sliver's cotangents shrink together, which keeps the matrix positive semi-definite,
        // and finite where the triangle has no area.
        let den = cross.max(longest * 1e-9);
        if den <= 0.0 {
            continue;
        }
        for i in 0..3 {
            // the angle at corner i weighs the opposite edge
            let (o, u, w) = (t[i], t[(i + 1) % 3], t[(i + 2) % 3]);
            let h = (p[u] - p[o]).dot(p[w] - p[o]) / den / 2.0;
            *a.at(u, w) -= h;
            *a.at(w, u) -= h;
            *a.at(u, u) += h;
            *a.at(w, w) += h;
        }
        for &v in t {
            mass[v] += cross / 6.0;
        }
    }
    (a, mass)
}

/// Bounding volume hierarchy over triangles, for segment occlusion tests.
struct Bvh {
    nodes: Vec<Node>,
    order: Vec<usize>,
}

struct Node {
    lo: V3,
    hi: V3,
    /// An inner node's children; a leaf (`count` > 0) holds `order[first..first + count]`.
    left: usize,
    right: usize,
    first: usize,
    count: usize,
}

impl Bvh {
    fn new(p: &[V3], tris: &[([usize; 3], usize)]) -> Self {
        let cent: Vec<V3> = tris.iter().map(|(t, _)| (p[t[0]] + p[t[1]] + p[t[2]]) / 3.0).collect();
        let mut bvh = Bvh { nodes: vec![], order: (0..tris.len()).collect() };
        if !tris.is_empty() {
            bvh.build(p, tris, &cent, 0, tris.len());
        }
        bvh
    }

    /// Splits at the median along the longest axis of the centroids; returns the node's index.
    fn build(&mut self, p: &[V3], tris: &[([usize; 3], usize)], cent: &[V3], first: usize, count: usize) -> usize {
        let items = &mut self.order[first..first + count];
        let (mut lo, mut hi, mut clo, mut chi) = (V3::INFINITY, V3::NEG_INFINITY, V3::INFINITY, V3::NEG_INFINITY);
        for &t in items.iter() {
            for &v in &tris[t].0 {
                lo = lo.min(p[v]);
                hi = hi.max(p[v]);
            }
            clo = clo.min(cent[t]);
            chi = chi.max(cent[t]);
        }
        let pad = (hi - lo).max_element() * 1e-9 + 1e-12;
        let me = self.nodes.len();
        self.nodes.push(Node { lo: lo - pad, hi: hi + pad, left: 0, right: 0, first, count });
        if count <= 4 {
            return me;
        }
        let ext = chi - clo;
        let axis = if ext.x >= ext.y && ext.x >= ext.z {
            0
        } else if ext.y >= ext.z {
            1
        } else {
            2
        };
        let mid = count / 2;
        items.select_nth_unstable_by(mid, |&a, &b| cent[a][axis].total_cmp(&cent[b][axis]).then(a.cmp(&b)));
        let left = self.build(p, tris, cent, first, mid);
        let right = self.build(p, tris, cent, first + mid, count - mid);
        self.nodes[me] = Node { left, right, count: 0, ..self.nodes[me] };
        me
    }

    /// Whether the segment `a`–`b` crosses a triangle of a face that `skip` doesn't exclude.
    fn hits(&self, a: V3, b: V3, tris: &[([usize; 3], usize)], p: &[V3], skip: impl Fn(usize) -> bool) -> bool {
        if self.nodes.is_empty() {
            return false;
        }
        let d = b - a;
        let mut stack = vec![0];
        while let Some(i) = stack.pop() {
            let node = &self.nodes[i];
            if !segment_box(a, d, node.lo, node.hi) {
                continue;
            }
            if node.count == 0 {
                stack.extend([node.left, node.right]);
                continue;
            }
            for &t in &self.order[node.first..node.first + node.count] {
                let (tri, f) = tris[t];
                if !skip(f) && segment_triangle(a, d, tri.map(|v| p[v])) {
                    return true;
                }
            }
        }
        false
    }
}

fn segment_box(a: V3, d: V3, lo: V3, hi: V3) -> bool {
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for k in 0..3 {
        if d[k] == 0.0 {
            if a[k] < lo[k] || a[k] > hi[k] {
                return false;
            }
        } else {
            let (u, w) = ((lo[k] - a[k]) / d[k], (hi[k] - a[k]) / d[k]);
            t0 = t0.max(u.min(w));
            t1 = t1.min(u.max(w));
            if t0 > t1 {
                return false;
            }
        }
    }
    true
}

/// Möller–Trumbore for the segment `a`..`a + d`, leaving out its very ends; a segment in the
/// triangle's plane only grazes it.
fn segment_triangle(a: V3, d: V3, [p0, p1, p2]: [V3; 3]) -> bool {
    let (e1, e2) = (p1 - p0, p2 - p0);
    let s = d.cross(e2);
    let det = e1.dot(s);
    if det.abs() <= 1e-12 * d.length() * e1.cross(e2).length() {
        return false;
    }
    let inv = 1.0 / det;
    let o = a - p0;
    let u = o.dot(s) * inv;
    if !(-1e-9..=1.0 + 1e-9).contains(&u) {
        return false;
    }
    let q = o.cross(e1);
    let v = d.dot(q) * inv;
    if v < -1e-9 || u + v > 1.0 + 1e-9 {
        return false;
    }
    let t = e2.dot(q) * inv;
    t > 1e-6 && t < 1.0 - 1e-6
}

#[cfg(test)]
mod tests {
    use super::*;
    use polyforge_mesh::prim;

    /// Capped tube of radius 0.1 along X from 0 to 1: `rings` rings of 16 vertices.
    fn tube(rings: usize) -> Mesh {
        let mut m = Mesh::new();
        for k in 0..rings {
            for s in 0..16 {
                let a = std::f64::consts::TAU * s as f64 / 16.0;
                m.add_vert(V3::new(k as f64 / (rings - 1) as f64, 0.1 * a.cos(), 0.1 * a.sin()));
            }
        }
        let v = |k: usize, s: usize| k * 16 + s % 16;
        for k in 0..rings - 1 {
            for s in 0..16 {
                m.add_face(vec![v(k, s), v(k, s + 1), v(k + 1, s + 1), v(k + 1, s)]);
            }
        }
        m.add_face((0..16).rev().map(|s| v(0, s)).collect());
        m.add_face((0..16).map(|s| v(rings - 1, s)).collect());
        m
    }

    const TWO_BONES: [(V3, V3); 2] = [(V3::ZERO, V3::new(0.5, 0.0, 0.0)), (V3::new(0.5, 0.0, 0.0), V3::X)];

    fn check_sums(w: &[Vec<(usize, f32)>]) {
        for ws in w {
            assert!(!ws.is_empty() && ws.len() <= MAX_INFLUENCES, "{ws:?}");
            assert!(ws.windows(2).all(|p| p[0].1 >= p[1].1) && ws.iter().all(|x| x.1 > 0.0), "{ws:?}");
            assert!((ws.iter().map(|x| x.1).sum::<f32>() - 1.0).abs() < 1e-5, "{ws:?}");
        }
    }

    #[test]
    fn tube_blends_smoothly_from_bone_to_bone() {
        let w = skin_weights(&tube(13), &TWO_BONES, Binding::Heat).unwrap();
        check_sums(&w);
        let second = |v: usize| w[v].iter().find(|x| x.0 == 1).map_or(0.0, |x| x.1);
        for s in 0..16 {
            let along: Vec<f32> = (0..13).map(|k| second(k * 16 + s)).collect();
            assert!(along[0] == 0.0 && along[12] == 1.0, "ends wholly to their own bone: {along:?}");
            assert!((along[6] - 0.5).abs() < 0.01, "the joint shared evenly: {along:?}");
            assert!(along.windows(2).all(|p| p[1] >= p[0] - 1e-6), "monotone: {along:?}");
            assert!(along[5] > 0.1 && along[7] < 0.9, "a blend, not a step: {along:?}");
        }
    }

    #[test]
    fn loose_parts_take_only_their_own_bone() {
        // A cube with a short bone in its left half, and right of it a small box with its own
        // bone, nearer to the cube's right corners than the cube's bone.
        let mut m = prim::cube(1.0);
        let mut small = prim::box_mesh(V3::new(0.4, 0.5, 0.4));
        small.translate(V3::new(0.8, 0.0, 0.0));
        m.append(&small);
        let bones = [(V3::new(-0.3, 0.0, 0.0), V3::new(-0.2, 0.0, 0.0)), (V3::new(0.7, 0.0, 0.0), V3::new(0.9, 0.0, 0.0))];
        let near = skin_weights(&m, &bones, Binding::Nearest).unwrap();
        assert!(near[..8].iter().any(|w| w == &[(1, 1.0)]));
        let heat = skin_weights(&m, &bones, Binding::Heat).unwrap();
        for (v, w) in heat.iter().enumerate() {
            assert_eq!(w, &[(v / 8, 1.0)], "vertex {v}");
        }
    }

    #[test]
    fn a_bone_behind_a_wall_is_not_taken() {
        // A floor facing up with bone 0 under its left half, and bone 1 under its right half
        // but below a wall: nearer to that half than bone 0, and hidden from it.
        let mut m = prim::grid(8, 8, 2.0);
        let wall = [V3::new(0.15, -1.2, -0.05), V3::new(1.2, -1.2, -0.05), V3::new(1.2, 1.2, -0.05), V3::new(0.15, 1.2, -0.05)];
        m.append(&Mesh::from_faces(wall.to_vec(), vec![vec![0, 1, 2, 3]]));
        let bones = [(V3::new(-1.0, 0.0, -0.5), V3::new(0.0, 0.0, -0.5)), (V3::new(0.4, 0.0, -0.1), V3::new(1.0, 0.0, -0.1))];
        let near = skin_weights(&m, &bones, Binding::Nearest).unwrap();
        assert!(near[..81].iter().any(|w| w == &[(1, 1.0)]));
        let heat = skin_weights(&m, &bones, Binding::Heat).unwrap();
        for v in 0..81 {
            assert_eq!(heat[v], [(0, 1.0)], "vertex {v} at {}", m.verts[v]);
        }
        assert_eq!(heat[81], [(1, 1.0)]); // the wall sees bone 1 under it
    }

    #[test]
    fn a_bone_in_front_of_the_surface_is_not_taken() {
        // a floor facing up: bone 1 just above it is nearer than bone 0 under it, but outside
        let m = prim::grid(4, 4, 2.0);
        let bones = [(V3::new(-1.0, 0.0, -0.5), V3::new(1.0, 0.0, -0.5)), (V3::new(-0.5, 0.0, 0.1), V3::new(0.5, 0.0, 0.1))];
        assert!(skin_weights(&m, &bones, Binding::Nearest).unwrap().iter().any(|w| w == &[(1, 1.0)]));
        assert!(skin_weights(&m, &bones, Binding::Heat).unwrap().iter().all(|w| w == &[(0, 1.0)]));
    }

    #[test]
    fn vertices_without_faces_take_the_nearest_bone() {
        let m = Mesh::from_faces(vec![V3::new(0.1, 0.0, 0.0), V3::new(0.9, 0.2, 0.0), V3::new(-3.0, 0.0, 0.0)], vec![]);
        let w = skin_weights(&m, &TWO_BONES, Binding::Heat).unwrap();
        assert_eq!(w, [vec![(0, 1.0)], vec![(1, 1.0)], vec![(0, 1.0)]]);
        assert_eq!(w, skin_weights(&m, &TWO_BONES, Binding::Nearest).unwrap());
    }

    #[test]
    fn degenerate_faces_and_bones_stay_finite() {
        let mut m = tube(5);
        let [a, b, c, d] = [0.2, 0.4, 0.6, 0.6].map(|x| m.add_vert(V3::new(x, 0.0, 0.05)));
        m.add_face(vec![a, b, c]); // no area
        m.add_face(vec![a, b, b]); // repeats a vertex
        m.add_face(vec![b, c, d]); // two corners in one place
        let bones = [(V3::ZERO, V3::new(0.5, 0.0, 0.0)), (V3::X, V3::X), (V3::new(0.4, 0.0, 0.05), V3::new(0.6, 0.0, 0.05))];
        check_sums(&skin_weights(&m, &bones, Binding::Heat).unwrap());
    }

    #[test]
    fn same_input_same_weights() {
        let m = tube(9);
        assert_eq!(skin_weights(&m, &TWO_BONES, Binding::Heat).unwrap(), skin_weights(&m, &TWO_BONES, Binding::Heat).unwrap());
    }

    #[test]
    fn bones_are_required() {
        assert!(skin_weights(&tube(3), &[], Binding::Heat).is_err());
        assert!(skin_weights(&tube(3), &[(V3::ZERO, V3::NAN)], Binding::Nearest).is_err());
    }
}
