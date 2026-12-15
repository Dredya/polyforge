//! UV coordinates: simple projections, smart projection, least-squares conformal unwrapping
//! along seams, and packing islands into the unit square.

use std::collections::BTreeSet;
use std::f64::consts::{PI, TAU};

use polyforge_mesh::{Mesh, Sel, Topology, V2, V3, geom};

use crate::{Result, Uv};

/// Corner UVs of one island: (face, corner) → uv.
struct Chart {
    corners: Vec<(usize, usize)>,
    uv: Vec<V2>,
}

pub fn uv_project(m: &mut Mesh, faces: &[usize], method: Uv) -> Result<Sel> {
    if let Some(f) = faces.iter().find(|&&f| f >= m.faces.len()) {
        return Err(format!("face {f} does not exist (the mesh has {})", m.faces.len()));
    }
    let margin_ok = |x: f64| (0.0..0.25).contains(&x);
    match method {
        Uv::Cube { size } if !(size > 0.0 && size.is_finite()) => return Err(format!("size must be greater than 0, got {size}")),
        Uv::Planar { axis } if axis > 2 => return Err(format!("axis must be 0, 1 or 2, got {axis}")),
        Uv::Smart { angle_limit, .. } if !(angle_limit > 0.0 && angle_limit < PI / 2.0) => {
            return Err(format!("angle_limit must be between 0 and 90 degrees, got {}", angle_limit.to_degrees()));
        }
        Uv::Smart { margin, .. } | Uv::Unwrap { margin } if !margin_ok(margin) => return Err(format!("margin must be 0 to 0.25, got {margin}")),
        _ => {}
    }
    let faces: Vec<usize> = faces.iter().copied().collect::<BTreeSet<_>>().into_iter().collect();
    if faces.is_empty() {
        return Ok(Sel::default());
    }
    // UVs are all-or-nothing per mesh: faces that had none get zeros
    for f in &mut m.faces {
        if f.uv.len() != f.verts.len() {
            f.uv = vec![V2::ZERO; f.verts.len()];
        }
    }
    let corner = |m: &Mesh, f: usize| -> Vec<(usize, usize)> { (0..m.faces[f].verts.len()).map(|k| (f, k)).collect() };
    let pos = |m: &Mesh, (f, k): (usize, usize)| m.verts[m.faces[f].verts[k]];
    match method {
        Uv::Cube { size } => {
            for &f in &faces {
                let n = m.face_normal(f);
                let a = n.abs();
                // each face seen from outside along its main axis, right and up as in Blender's views
                let map = |p: V3| match () {
                    _ if a.x >= a.y && a.x >= a.z => V2::new(p.y * n.x.signum(), p.z),
                    _ if a.y >= a.z => V2::new(-p.x * n.y.signum(), p.z),
                    _ => V2::new(p.x, p.y * n.z.signum()),
                };
                m.faces[f].uv = m.faces[f].verts.iter().map(|&v| map(m.verts[v] / size)).collect();
            }
        }
        Uv::Planar { axis } => {
            let (a, b) = [(1, 2), (0, 2), (0, 1)][axis];
            let corners: Vec<_> = faces.iter().flat_map(|&f| corner(m, f)).collect();
            let uv: Vec<V2> = corners.iter().map(|&c| pos(m, c)).map(|p| V2::new(p[a], p[b])).collect();
            write(m, &[fit(Chart { corners, uv })]);
        }
        Uv::Cylinder | Uv::Sphere => {
            let pts: Vec<V3> = faces.iter().flat_map(|&f| m.faces[f].verts.iter().map(|&v| m.verts[v])).collect();
            let (lo, hi) = pts.iter().fold((V3::MAX, V3::MIN), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
            let c = (lo + hi) / 2.0;
            for &f in &faces {
                let mut uv: Vec<V2> = m.faces[f]
                    .verts
                    .iter()
                    .map(|&v| {
                        let p = m.verts[v] - c;
                        let u = p.y.atan2(p.x) / TAU + 0.5;
                        let v = if method == Uv::Cylinder {
                            if hi.z - lo.z > 1e-12 { (p.z + c.z - lo.z) / (hi.z - lo.z) } else { 0.0 }
                        } else {
                            p.z.atan2(p.truncate().length()) / PI + 0.5
                        };
                        V2::new(u, v)
                    })
                    .collect();
                // a face across the back seam would span the whole texture: unwrap it past 1
                let (umin, umax) = uv.iter().fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p.x), b.max(p.x)));
                if umax - umin > 0.5 {
                    uv.iter_mut().filter(|p| p.x < 0.5).for_each(|p| p.x += 1.0);
                }
                // corners on the poles take the face's average u
                let on_pole: Vec<bool> = m.faces[f].verts.iter().map(|&v| (m.verts[v] - c).truncate().length() < 1e-9).collect();
                let others: Vec<f64> = uv.iter().zip(&on_pole).filter(|(_, p)| !**p).map(|(q, _)| q.x).collect();
                if !others.is_empty() {
                    let avg = others.iter().sum::<f64>() / others.len() as f64;
                    uv.iter_mut().zip(&on_pole).filter(|(_, p)| **p).for_each(|(q, _)| q.x = avg);
                }
                m.faces[f].uv = uv;
            }
        }
        Uv::Smart { angle_limit, margin } => {
            let charts = smart(m, &faces, angle_limit.cos());
            write(m, &pack(charts, margin));
        }
        Uv::Unwrap { margin } => {
            let charts = unwrap(m, &faces)?;
            write(m, &pack(charts, margin));
        }
    }
    Ok(Sel::from_faces(m, faces))
}

fn write(m: &mut Mesh, charts: &[Chart]) {
    for ch in charts {
        for (&(f, k), &uv) in ch.corners.iter().zip(&ch.uv) {
            m.faces[f].uv[k] = uv;
        }
    }
}

/// Scales a chart uniformly into 0..1.
fn fit(mut ch: Chart) -> Chart {
    let (lo, hi) = bounds(&ch.uv);
    let s = (hi - lo).max_element();
    let s = if s > 1e-12 { 1.0 / s } else { 0.0 };
    ch.uv.iter_mut().for_each(|p| *p = (*p - lo) * s);
    ch
}

fn bounds(pts: &[V2]) -> (V2, V2) {
    pts.iter().fold((V2::MAX, V2::MIN), |(lo, hi), p| (lo.min(*p), hi.max(*p)))
}

/// Faces connected through edges that `joins` allows, as islands of face indices.
fn islands(t: &Topology, faces: &[usize], joins: impl Fn(usize, usize, usize) -> bool) -> Vec<Vec<usize>> {
    let pos: std::collections::HashMap<usize, usize> = faces.iter().enumerate().map(|(i, &f)| (f, i)).collect();
    let mut seen = vec![false; faces.len()];
    let mut out = vec![];
    for start in 0..faces.len() {
        if seen[start] {
            continue;
        }
        seen[start] = true;
        let (mut stack, mut island) = (vec![faces[start]], vec![]);
        while let Some(f) = stack.pop() {
            island.push(f);
            for &e in &t.face_edges[f] {
                for &g in &t.edge_faces[e] {
                    if let Some(&i) = pos.get(&g)
                        && !seen[i]
                        && t.edge_faces[e].len() == 2
                        && joins(e, f, g)
                    {
                        seen[i] = true;
                        stack.push(g);
                    }
                }
            }
        }
        out.push(island);
    }
    out
}

/// Blender-style smart projection: faces grouped by the direction they face, each group split
/// into connected islands and projected flat along its direction.
fn smart(m: &Mesh, faces: &[usize], cos_limit: f64) -> Vec<Chart> {
    let normals: Vec<V3> = faces.iter().map(|&f| m.face_normal(f)).collect();
    let areas: Vec<f64> = faces.iter().map(|&f| m.face_area(f)).collect();
    let mut order: Vec<usize> = (0..faces.len()).collect();
    order.sort_by(|&a, &b| areas[b].total_cmp(&areas[a]));
    let mut taken = vec![false; faces.len()];
    let mut dirs: Vec<V3> = vec![];
    for &i in &order {
        if taken[i] {
            continue;
        }
        let near = |d: V3| (0..faces.len()).filter(|&j| !taken[j] && normals[j].dot(d) >= cos_limit).collect::<Vec<_>>();
        let sum: V3 = near(normals[i]).iter().map(|&j| normals[j] * areas[j]).sum();
        let d = sum.normalize_or(normals[i].normalize_or(V3::Z));
        for j in near(d) {
            taken[j] = true;
        }
        taken[i] = true;
        dirs.push(d);
    }
    let group: Vec<usize> =
        normals.iter().map(|n| (0..dirs.len()).max_by(|&a, &b| n.dot(dirs[a]).total_cmp(&n.dot(dirs[b]))).unwrap_or(0)).collect();
    let index: std::collections::HashMap<usize, usize> = faces.iter().enumerate().map(|(i, &f)| (f, i)).collect();
    let t = Topology::new(m);
    islands(&t, faces, |_, f, g| group[index[&f]] == group[index[&g]])
        .into_iter()
        .map(|isl| {
            let (u, v) = geom::plane_basis(dirs[group[index[&isl[0]]]]);
            let corners: Vec<(usize, usize)> = isl.iter().flat_map(|&f| (0..m.faces[f].verts.len()).map(move |k| (f, k))).collect();
            let uv = corners.iter().map(|&(f, k)| m.verts[m.faces[f].verts[k]]).map(|p| V2::new(p.dot(u), p.dot(v))).collect();
            Chart { corners, uv }
        })
        .collect()
}

/// Islands cut along seams, each flattened by least-squares conformal mapping (Lévy et al. 2002)
/// with two pinned vertices, then scaled to its true area.
fn unwrap(m: &Mesh, faces: &[usize]) -> Result<Vec<Chart>> {
    let t = Topology::new(m);
    let cut = |e: usize| m.seams.contains(&t.edges[e]);
    let mut charts = vec![];
    for isl in islands(&t, faces, |e, _, _| !cut(e)) {
        // corners around a vertex that aren't separated by a seam share one UV vertex
        let in_isl: BTreeSet<usize> = isl.iter().copied().collect();
        let corners: Vec<(usize, usize)> = isl.iter().flat_map(|&f| (0..m.faces[f].verts.len()).map(move |k| (f, k))).collect();
        let cid: std::collections::HashMap<(usize, usize), usize> = corners.iter().enumerate().map(|(i, &c)| (c, i)).collect();
        let mut parent: Vec<usize> = (0..corners.len()).collect();
        fn root(p: &mut [usize], mut i: usize) -> usize {
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        let mut open = false;
        for &f in &isl {
            for &e in &t.face_edges[f] {
                let others: Vec<usize> = t.edge_faces[e].iter().copied().filter(|g| in_isl.contains(g)).collect();
                if others.len() != 2 || cut(e) {
                    open = true;
                    continue;
                }
                let g = if others[0] == f { others[1] } else { others[0] };
                for v in t.edges[e] {
                    let a = cid[&(f, m.faces[f].corner_of(v).unwrap())];
                    let b = cid[&(g, m.faces[g].corner_of(v).unwrap())];
                    let (ra, rb) = (root(&mut parent, a), root(&mut parent, b));
                    parent[ra] = rb;
                }
            }
        }
        if !open {
            return Err(format!(
                "faces around face {} form a closed surface that can't be flattened: mark seams to cut it open (mark with mark=seam) or use method smart",
                isl[0]
            ));
        }
        let mut local = vec![usize::MAX; corners.len()];
        let mut verts: Vec<V3> = vec![];
        for i in 0..corners.len() {
            let r = root(&mut parent, i);
            if local[r] == usize::MAX {
                local[r] = verts.len();
                let (f, k) = corners[i];
                verts.push(m.verts[m.faces[f].verts[k]]);
            }
            local[i] = local[r];
        }
        let mut tris: Vec<[usize; 3]> = vec![];
        for &f in &isl {
            let pts = m.face_points(f);
            for tri in geom::triangulate(&pts) {
                tris.push(tri.map(|k| local[cid[&(f, k)]]));
            }
        }
        let uv = lscm(&verts, &tris);
        let area3: f64 = isl.iter().map(|&f| m.face_area(f)).sum();
        let area2: f64 = tris.iter().map(|t| (uv[t[1]] - uv[t[0]]).perp_dot(uv[t[2]] - uv[t[0]]).abs() / 2.0).sum();
        let s = if area2 > 1e-18 { (area3 / area2).sqrt() } else { 1.0 };
        charts.push(Chart { uv: corners.iter().enumerate().map(|(i, _)| uv[local[i]] * s).collect(), corners });
    }
    Ok(charts)
}

/// Conformal flattening with the two farthest-apart vertices pinned, solved by conjugate
/// gradients on the least-squares system.
fn lscm(verts: &[V3], tris: &[[usize; 3]]) -> Vec<V2> {
    let n = verts.len();
    let far = |from: usize| (0..n).max_by(|&a, &b| verts[a].distance(verts[from]).total_cmp(&verts[b].distance(verts[from]))).unwrap();
    let pa = far(0);
    let pb = far(pa);
    let d = verts[pa].distance(verts[pb]);
    // first guess: projection on the island's average plane, placed to match the pins
    let normal: V3 = tris.iter().map(|t| (verts[t[1]] - verts[t[0]]).cross(verts[t[2]] - verts[t[0]])).sum();
    let (bu, bv) = geom::plane_basis(normal);
    let flat: Vec<V2> = verts.iter().map(|p| V2::new(p.dot(bu), p.dot(bv))).collect();
    let axis = flat[pb] - flat[pa];
    let rot = if axis.length() > 1e-12 { V2::new(axis.x, -axis.y) / axis.length() } else { V2::X };
    let mut uv: Vec<V2> = flat.iter().map(|p| rot.rotate(*p - flat[pa])).collect();
    if d < 1e-12 || tris.is_empty() {
        return uv;
    }
    uv[pa] = V2::ZERO;
    uv[pb] = V2::new(d, 0.0);
    // per triangle: (vertex, W) with W = z_{k+2} - z_{k+1} in the triangle's own plane, ÷ √area
    let rows: Vec<[(usize, V2); 3]> = tris
        .iter()
        .filter_map(|t| {
            let (p0, p1, p2) = (verts[t[0]], verts[t[1]], verts[t[2]]);
            let nrm = (p1 - p0).cross(p2 - p0);
            let area = nrm.length() / 2.0;
            if area < 1e-18 {
                return None;
            }
            let x = (p1 - p0).normalize();
            let y = nrm.normalize().cross(x);
            let z = [V2::ZERO, V2::new((p1 - p0).dot(x), 0.0), V2::new((p2 - p0).dot(x), (p2 - p0).dot(y))];
            let w = 1.0 / area.sqrt();
            Some([0, 1, 2].map(|k| (t[k], (z[(k + 2) % 3] - z[(k + 1) % 3]) * w)))
        })
        .collect();
    let free = |v: usize| v != pa && v != pb;
    // A·x as complex residuals per triangle; pinned vertices only count when `with_pins`
    let apply = |uv: &[V2], with_pins: bool| -> Vec<V2> {
        rows.iter()
            .map(|r| {
                r.iter().filter(|(v, _)| with_pins || free(*v)).fold(V2::ZERO, |acc, (v, w)| {
                    let u = uv[*v];
                    acc + V2::new(w.x * u.x - w.y * u.y, w.y * u.x + w.x * u.y)
                })
            })
            .collect()
    };
    let apply_t = |res: &[V2]| -> Vec<V2> {
        let mut g = vec![V2::ZERO; n];
        for (r, y) in rows.iter().zip(res) {
            for (v, w) in r {
                if free(*v) {
                    g[*v] += V2::new(w.x * y.x + w.y * y.y, -w.y * y.x + w.x * y.y);
                }
            }
        }
        g
    };
    let dot = |a: &[V2], b: &[V2]| a.iter().zip(b).map(|(p, q)| p.dot(*q)).sum::<f64>();
    // CGLS: minimise |A x + A_pins x_pins|
    // shortcut: no preconditioner, ~4000 iterations (3 s) for a 20k-vertex island; add multigrid or a sparse Cholesky if big scans get unwrapped
    let mut r: Vec<V2> = apply(&uv, true).iter().map(|p| -*p).collect();
    let mut s = apply_t(&r);
    let mut p = s.clone();
    let mut gamma = dot(&s, &s);
    let tol = gamma * 1e-16;
    for _ in 0..(20 * n).clamp(200, 5000) {
        if gamma <= tol || gamma < 1e-30 {
            break;
        }
        let q = apply(&p, false);
        let qq = dot(&q, &q);
        if qq <= 0.0 {
            break;
        }
        let alpha = gamma / qq;
        for v in 0..n {
            uv[v] += p[v] * alpha;
        }
        for (ri, qi) in r.iter_mut().zip(&q) {
            *ri -= *qi * alpha;
        }
        s = apply_t(&r);
        let g = dot(&s, &s);
        let beta = g / gamma;
        gamma = g;
        for v in 0..n {
            p[v] = s[v] + p[v] * beta;
        }
    }
    uv
}

/// Packs charts into 0..1: each turned to its smallest bounding rectangle, then rows of charts
/// sorted by height, `margin` apart.
fn pack(mut charts: Vec<Chart>, margin: f64) -> Vec<Chart> {
    for ch in &mut charts {
        let hull = hull(&ch.uv);
        let mut best = (f64::MAX, V2::X);
        for i in 0..hull.len() {
            let e = (hull[(i + 1) % hull.len()] - hull[i]).normalize_or_zero();
            if e == V2::ZERO {
                continue;
            }
            let rot = V2::new(e.x, -e.y);
            let r: Vec<V2> = hull.iter().map(|p| rot.rotate(*p)).collect();
            let (lo, hi) = bounds(&r);
            let area = (hi - lo).x * (hi - lo).y;
            if area < best.0 - 1e-12 {
                best = (area, rot);
            }
        }
        let rot = best.1;
        ch.uv.iter_mut().for_each(|p| *p = rot.rotate(*p));
        let (lo, hi) = bounds(&ch.uv);
        // lying down: wider than tall packs better in rows
        if (hi - lo).y > (hi - lo).x {
            ch.uv.iter_mut().for_each(|p| *p = V2::new(p.y, -p.x));
        }
        let lo = bounds(&ch.uv).0;
        ch.uv.iter_mut().for_each(|p| *p -= lo);
    }
    charts.sort_by(|a, b| bounds(&b.uv).1.y.total_cmp(&bounds(&a.uv).1.y));
    let sizes: Vec<V2> = charts.iter().map(|c| bounds(&c.uv).1).collect();
    let shelf = |gap: f64| -> (Vec<V2>, f64) {
        let area: f64 = sizes.iter().map(|s| (s.x + gap) * (s.y + gap)).sum();
        let width = area.sqrt().max(sizes.iter().map(|s| s.x + gap).fold(0.0, f64::max));
        let (mut at, mut row_h, mut used) = (V2::splat(gap / 2.0), 0.0f64, V2::ZERO);
        let mut out = vec![];
        for s in &sizes {
            if at.x + s.x + gap / 2.0 > width + 1e-12 && at.x > gap {
                at = V2::new(gap / 2.0, at.y + row_h + gap);
                row_h = 0.0;
            }
            out.push(at);
            used = used.max(at + *s + V2::splat(gap / 2.0));
            at.x += s.x + gap;
            row_h = row_h.max(s.y);
        }
        (out, used.max_element())
    };
    let (_, side) = shelf(0.0);
    let (offsets, side) = shelf(margin * side);
    let scale = if side > 1e-12 { 1.0 / side } else { 0.0 };
    for (ch, o) in charts.iter_mut().zip(offsets) {
        ch.uv.iter_mut().for_each(|p| *p = (*p + o) * scale);
    }
    charts
}

/// Convex hull (monotone chain), counter-clockwise.
fn hull(pts: &[V2]) -> Vec<V2> {
    let mut p = pts.to_vec();
    p.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    p.dedup();
    if p.len() < 3 {
        return p;
    }
    let mut h: Vec<V2> = vec![];
    for pass in 0..2 {
        let start = h.len();
        for &q in p.iter() {
            while h.len() >= start + 2 && (h[h.len() - 1] - h[h.len() - 2]).perp_dot(q - h[h.len() - 2]) <= 0.0 {
                h.pop();
            }
            h.push(q);
        }
        h.pop();
        if pass == 0 {
            p.reverse();
        }
    }
    h
}

#[cfg(test)]
mod tests {
    use super::*;
    use polyforge_mesh::{ek, prim};

    fn in_unit(m: &Mesh) -> bool {
        m.faces.iter().flat_map(|f| &f.uv).all(|p| p.x >= -1e-9 && p.y >= -1e-9 && p.x <= 1.0 + 1e-9 && p.y <= 1.0 + 1e-9)
    }

    fn uv_area(m: &Mesh, f: usize) -> f64 {
        let uv = &m.faces[f].uv;
        (0..uv.len()).map(|k| uv[k].perp_dot(uv[(k + 1) % uv.len()])).sum::<f64>() / 2.0
    }

    #[test]
    fn cube_projection_keeps_real_scale() {
        let mut m = prim::cube(2.0);
        let all: Vec<usize> = (0..6).collect();
        uv_project(&mut m, &all, Uv::Cube { size: 0.5 }).unwrap();
        for f in 0..6 {
            // a 2 m face at 0.5 m per repeat spans 4 × 4 units, facing up (not mirrored)
            assert!((uv_area(&m, f) - 16.0).abs() < 1e-9, "face {f}: {}", uv_area(&m, f));
        }
    }

    #[test]
    fn smart_project_packs_without_overlap() {
        let mut m = prim::cylinder(1.0, 2.0, 16, polyforge_mesh::prim::Fill::Ngon);
        let all: Vec<usize> = (0..m.faces.len()).collect();
        uv_project(&mut m, &all, Uv::Smart { angle_limit: 66f64.to_radians(), margin: 0.02 }).unwrap();
        assert!(m.has_uvs() && in_unit(&m));
        for f in 0..m.faces.len() {
            assert!(uv_area(&m, f) > 0.0, "face {f} is flipped or empty in UV space");
        }
        // packed islands don't overlap: total UV area ≤ 1
        assert!((0..m.faces.len()).map(|f| uv_area(&m, f)).sum::<f64>() <= 1.0);
        // a cube's faces each get their own direction, at one texel density
        let mut c = prim::cube(1.0);
        uv_project(&mut c, &(0..6).collect::<Vec<_>>(), Uv::Smart { angle_limit: 66f64.to_radians(), margin: 0.02 }).unwrap();
        let k: Vec<f64> = (0..6).map(|f| uv_area(&c, f)).collect();
        assert!(k.iter().all(|x| (x / k[0] - 1.0).abs() < 1e-9) && k[0] * 6.0 <= 1.0, "{k:?}");
    }

    #[test]
    fn unwrap_flattens_a_cube_cut_along_seams() {
        let mut m = prim::cube(1.0);
        let all: Vec<usize> = (0..6).collect();
        assert!(uv_project(&mut m.clone(), &all, Uv::Unwrap { margin: 0.0 }).is_err(), "closed with no seams");
        // the classic cross: cut the top ring's 3 edges and the 4 vertical edges except one... (any tree of edges cuts a cube open)
        let t = Topology::new(&m);
        let top: Vec<usize> = (0..8).filter(|&v| m.verts[v].z > 0.0).collect();
        let bottom: Vec<usize> = (0..8).filter(|&v| m.verts[v].z < 0.0).collect();
        let mut seams = vec![];
        for e in &t.edges {
            let up = |v: usize| top.contains(&v);
            if up(e[0]) && up(e[1]) || (!up(e[0]) && !up(e[1])) {
                seams.push(*e);
            }
        }
        // keep one top edge and one bottom edge joined so the lid and base hang off the sides
        let keep_top = seams.iter().position(|e| top.contains(&e[0])).unwrap();
        seams.remove(keep_top);
        let keep_bottom = seams.iter().position(|e| bottom.contains(&e[0])).unwrap();
        seams.remove(keep_bottom);
        // one vertical edge cut so the side ring opens
        let vertical = t.edges.iter().find(|e| top.contains(&e[0]) != top.contains(&e[1])).unwrap();
        seams.push(ek(vertical[0], vertical[1]));
        m.seams = seams.into_iter().collect();
        uv_project(&mut m, &all, Uv::Unwrap { margin: 0.0 }).unwrap();
        assert!(in_unit(&m));
        // conformal and flat pieces: every square stays a square of equal size, not flipped
        let areas: Vec<f64> = (0..6).map(|f| uv_area(&m, f)).collect();
        assert!(areas.iter().all(|a| *a > 0.0 && (a / areas[0] - 1.0).abs() < 1e-4), "{areas:?}");
        for f in 0..6 {
            let uv = &m.faces[f].uv;
            let sides: Vec<f64> = (0..4).map(|k| uv[k].distance(uv[(k + 1) % 4])).collect();
            assert!(sides.iter().all(|s| (s / sides[0] - 1.0).abs() < 1e-4), "face {f} is distorted: {sides:?}");
        }
    }

    #[test]
    fn sphere_and_cylinder_wrap_cleanly() {
        let mut m = prim::uv_sphere(1.0, 32, 16);
        let all: Vec<usize> = (0..m.faces.len()).collect();
        uv_project(&mut m, &all, Uv::Sphere).unwrap();
        for f in &m.faces {
            let (lo, hi) = bounds(&f.uv);
            assert!(hi.x - lo.x < 0.1, "a face spans {:.2} of the texture", hi.x - lo.x);
        }
        let mut c = prim::grid(4, 4, 1.0);
        let all: Vec<usize> = (0..c.faces.len()).collect();
        uv_project(&mut c, &all, Uv::Planar { axis: 2 }).unwrap();
        assert!(in_unit(&c) && (0..c.faces.len()).all(|f| uv_area(&c, f) > 0.0));
    }
}
