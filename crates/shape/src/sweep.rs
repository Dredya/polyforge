//! Sweeping a 2D profile along a 3D path, and smooth paths through control points.

use polyforge_mesh::{Face, Mesh, V2, V3};

use crate::Result;

fn dedupe(points: &[V3], closed: bool) -> Vec<V3> {
    let mut out: Vec<V3> = Vec::with_capacity(points.len());
    for &p in points {
        if out.last().is_none_or(|q| q.distance(p) > 1e-9) {
            out.push(p);
        }
    }
    if closed && out.len() > 1 && out[0].distance(out[out.len() - 1]) <= 1e-9 {
        out.pop();
    }
    out
}

pub fn sweep(profile: &[V2], path: &[V3], closed: bool, caps: bool) -> Result<Mesh> {
    if profile.len() < 3 {
        return Err(format!("the profile needs at least 3 points, got {}", profile.len()));
    }
    if !profile.iter().all(|p| p.is_finite()) || !path.iter().all(|p| p.is_finite()) {
        return Err("profile and path must be finite numbers".into());
    }
    let mut prof = profile.to_vec();
    let np = prof.len();
    let area: f64 = (0..np).map(|i| prof[i].perp_dot(prof[(i + 1) % np])).sum::<f64>() / 2.0;
    if area.abs() < 1e-12 {
        return Err("the profile encloses no area".into());
    }
    if area < 0.0 {
        prof.reverse();
    }
    let pts = dedupe(path, closed);
    let n = pts.len();
    if n < if closed { 3 } else { 2 } {
        return Err(format!("a {} path needs at least {} distinct points, got {n}", if closed { "closed" } else { "open" }, if closed { 3 } else { 2 }));
    }
    let segs = if closed { n } else { n - 1 };
    let dir = |i: usize| (pts[(i + 1) % n] - pts[i]).normalize();

    // Tangent at each point bisects the corner; the profile is stretched across the corner so
    // the walls keep their thickness (a mitre).
    let mut tangent = Vec::with_capacity(n);
    let mut mitre = Vec::with_capacity(n);
    for i in 0..n {
        let (din, dout) = if closed {
            (dir((i + n - 1) % n), dir(i))
        } else {
            let a = dir(i.saturating_sub(1).min(n - 2));
            let b = dir(i.min(n - 2));
            (a, b)
        };
        let sum = din + dout;
        tangent.push(if sum.length() < 1e-9 { din } else { sum.normalize() });
        mitre.push(((dout - din).normalize_or_zero(), 1.0 / (sum.length() / 2.0).max(0.25)));
    }

    // Rotation-minimising frames by double reflection (Wang, Jüttler, Zheng and Liu, 2008).
    let t0 = tangent[0];
    let mut up = V3::Z - t0 * t0.z;
    if up.length() < 1e-6 {
        up = V3::Y - t0 * t0.y;
    }
    let mut ups = vec![up.normalize()];
    for i in 0..segs {
        let j = (i + 1) % n;
        let (r, ti, tj) = (ups[i], tangent[i], tangent[j]);
        let v1 = pts[j] - pts[i];
        let c1 = v1.dot(v1);
        let rl = r - v1 * (2.0 / c1 * v1.dot(r));
        let tl = ti - v1 * (2.0 / c1 * v1.dot(ti));
        let v2 = tj - tl;
        let c2 = v2.dot(v2);
        let rn = if c2 < 1e-18 { rl } else { rl - v2 * (2.0 / c2 * v2.dot(rl)) };
        ups.push((rn - tj * tj.dot(rn)).normalize());
    }
    let mut dist = vec![0.0];
    for i in 0..segs {
        dist.push(dist[i] + pts[(i + 1) % n].distance(pts[i]));
    }
    if closed {
        // The frame carried once around the ring comes back twisted; spread the correction along
        // the length so the ends meet.
        let back = ups[n];
        let twist = back.cross(ups[0]).dot(t0).atan2(back.dot(ups[0]));
        for i in 1..n {
            ups[i] = polyforge_mesh::Quat::from_axis_angle(tangent[i], twist * dist[i] / dist[n]) * ups[i];
        }
    }
    ups.truncate(n);

    let mut m = Mesh::new();
    for i in 0..n {
        let (side, up) = (tangent[i].cross(ups[i]), ups[i]);
        let (k, stretch) = mitre[i];
        for p in &prof {
            let local = side * p.x + up * p.y;
            m.add_vert(pts[i] + local + k * (local.dot(k) * (stretch - 1.0)));
        }
    }
    // u runs around the profile, v along the path, both in units of the profile's perimeter so
    // texels stay square.
    let mut u = vec![0.0];
    for j in 0..np {
        u.push(u[j] + prof[j].distance(prof[(j + 1) % np]));
    }
    let perim = u[np];
    let vid = |i: usize, j: usize| (i % n) * np + j % np;
    for i in 0..segs {
        let (va, vb) = (dist[i] / perim, dist[i + 1] / perim);
        for j in 0..np {
            let (ua, ub) = (u[j] / perim, u[j + 1] / perim);
            m.faces.push(Face {
                verts: vec![vid(i, j), vid(i + 1, j), vid(i + 1, j + 1), vid(i, j + 1)],
                uv: vec![V2::new(ua, va), V2::new(ua, vb), V2::new(ub, vb), V2::new(ub, va)],
                ..Default::default()
            });
        }
    }
    if caps && !closed {
        let lo = prof.iter().fold(V2::splat(f64::MAX), |a, p| a.min(*p));
        let cap_uv: Vec<V2> = prof.iter().map(|p| (*p - lo) / perim).collect();
        m.faces.push(Face { verts: (0..np).map(|j| vid(0, j)).collect(), uv: cap_uv.clone(), ..Default::default() });
        m.faces.push(Face { verts: (0..np).rev().map(|j| vid(n - 1, j)).collect(), uv: cap_uv.into_iter().rev().collect(), ..Default::default() });
    }
    Ok(m)
}

pub fn smooth_path(points: &[V3], resolution: usize, closed: bool) -> Vec<V3> {
    let p = dedupe(points, closed);
    let n = p.len();
    if resolution < 2 || n < 2 {
        return p;
    }
    let at = |i: isize| -> V3 {
        if closed {
            p[i.rem_euclid(n as isize) as usize]
        } else if i < 0 {
            p[0] * 2.0 - p[1]
        } else if i as usize >= n {
            p[n - 1] * 2.0 - p[n - 2]
        } else {
            p[i as usize]
        }
    };
    let segs = if closed { n } else { n - 1 };
    let mut out = Vec::with_capacity(segs * resolution + 1);
    for s in 0..segs as isize {
        let (p0, p1, p2, p3) = (at(s - 1), at(s), at(s + 1), at(s + 2));
        // centripetal Catmull-Rom (no cusps or self-loops), as a Hermite segment
        let knot = |a: V3, b: V3| a.distance(b).sqrt().max(1e-9);
        let (t01, t12, t23) = (knot(p0, p1), knot(p1, p2), knot(p2, p3));
        let m1 = ((p1 - p0) / t01 - (p2 - p0) / (t01 + t12) + (p2 - p1) / t12) * t12;
        let m2 = ((p2 - p1) / t12 - (p3 - p1) / (t12 + t23) + (p3 - p2) / t23) * t12;
        for k in 0..resolution {
            let t = k as f64 / resolution as f64;
            let (t2, t3) = (t * t, t * t * t);
            out.push(p1 * (2.0 * t3 - 3.0 * t2 + 1.0) + m1 * (t3 - 2.0 * t2 + t) + p2 * (3.0 * t2 - 2.0 * t3) + m2 * (t3 - t2));
        }
    }
    if !closed {
        out.push(p[n - 1]);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use polyforge_mesh::{Topology, select};

    fn circle(r: f64, n: usize) -> Vec<V2> {
        (0..n).map(|k| V2::from_angle(std::f64::consts::TAU * k as f64 / n as f64) * r).collect()
    }

    fn closed_outward(m: &Mesh) {
        m.validate().unwrap();
        assert!(select::boundary_edges(&Topology::new(m)).is_empty(), "mesh should be closed");
        assert!(m.signed_volume() > 0.0, "normals should point out");
    }

    #[test]
    fn straight_pipe_is_a_closed_prism() {
        for prof in [circle(0.1, 16), circle(0.1, 16).into_iter().rev().collect()] {
            let m = sweep(&prof, &[V3::ZERO, V3::new(0.0, 0.0, 1.0), V3::new(0.0, 0.0, 2.0)], false, true).unwrap();
            closed_outward(&m);
            let area = 0.5 * 16.0 * 0.01 * (std::f64::consts::TAU / 16.0).sin();
            assert!((m.signed_volume() - area * 2.0).abs() < 1e-9);
            assert!(m.has_uvs());
            for f in 0..32 {
                let c = m.face_center(f);
                assert!(m.face_normal(f).dot(V3::new(c.x, c.y, 0.0)) > 0.0, "side face {f} faces inwards");
            }
        }
    }

    #[test]
    fn mitred_corner_keeps_thickness_and_ring_closes() {
        let sq = [V3::ZERO, V3::new(1.0, 0.0, 0.0), V3::new(1.0, 1.0, 0.0), V3::new(0.0, 1.0, 0.0)];
        let m = sweep(&circle(0.05, 8), &sq, true, true).unwrap();
        closed_outward(&m);
        assert_eq!(m.faces.len(), 4 * 8);
        // the ring at the (1, 0) corner is stretched by √2 across the corner
        let ring: Vec<V3> = m.verts[8..16].to_vec();
        let widest = ring.iter().map(|p| (*p - sq[1]).length()).fold(0.0, f64::max);
        assert!((widest - 0.05 * 2f64.sqrt()).abs() < 1e-9, "{widest}");
        // an open sweep along a curve
        let path = smooth_path(&[V3::ZERO, V3::new(0.3, 0.1, 0.0), V3::new(0.5, 0.4, 0.3)], 8, false);
        closed_outward(&sweep(&circle(0.01, 12), &path, false, true).unwrap());
    }

    #[test]
    fn smooth_path_passes_through_its_points() {
        let pts = [V3::ZERO, V3::new(1.0, 0.0, 0.0), V3::new(1.0, 2.0, 0.0), V3::new(3.0, 2.0, 1.0)];
        let open = smooth_path(&pts, 5, false);
        assert_eq!(open.len(), 3 * 5 + 1);
        for (k, p) in pts.iter().enumerate() {
            assert!((open[k * 5] - *p).length() < 1e-12);
        }
        let ring = smooth_path(&pts, 4, true);
        assert_eq!(ring.len(), 16);
        assert!((ring[12] - pts[3]).length() < 1e-12);
        assert!(sweep(&circle(0.1, 3), &[V3::ZERO, V3::ZERO], false, true).is_err());
        assert!(sweep(&[V2::ZERO, V2::X, V2::X * 2.0], &[V3::ZERO, V3::X], false, true).is_err());
    }
}
