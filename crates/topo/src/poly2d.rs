//! Planar polygon helpers: orientation, containment, and ear clipping of polygons with holes.

use polyforge_mesh::V2;

/// Twice the signed area of triangle `a b c` (positive when counter-clockwise).
pub(crate) fn cross(a: V2, b: V2, c: V2) -> f64 {
    (b - a).perp_dot(c - a)
}

/// Signed area of a ring (positive when counter-clockwise).
pub(crate) fn area(pts: &[V2]) -> f64 {
    (0..pts.len()).map(|i| pts[i].perp_dot(pts[(i + 1) % pts.len()])).sum::<f64>() / 2.0
}

/// Inside or on the border of triangle `a b c` (either winding).
fn in_tri(p: V2, a: V2, b: V2, c: V2) -> bool {
    let (d1, d2, d3) = (cross(a, b, p), cross(b, c, p), cross(c, a, p));
    !((d1 < 0.0 || d2 < 0.0 || d3 < 0.0) && (d1 > 0.0 || d2 > 0.0 || d3 > 0.0))
}

/// Strictly inside the ring (even-odd rule); points on the border may go either way.
pub(crate) fn inside(p: V2, ring: &[V2]) -> bool {
    let mut odd = false;
    for i in 0..ring.len() {
        let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y) {
            odd = !odd;
        }
    }
    odd
}

/// Ear-clips a polygon with holes: `loops[0]` is the outer boundary (counter-clockwise), the others are
/// holes (clockwise). Each hole is first bridged to the outer ring from its rightmost corner. Triangles
/// come back as `(loop, corner)` references; None when the input is too degenerate to clip.
pub(crate) fn triangulate_holes(loops: &[Vec<V2>]) -> Option<Vec<[(usize, usize); 3]>> {
    let pt = |r: (usize, usize)| loops[r.0][r.1];
    let mut ring: Vec<(usize, usize)> = (0..loops[0].len()).map(|i| (0, i)).collect();
    let rightmost = |l: &[V2]| (0..l.len()).max_by(|&i, &j| l[i].x.total_cmp(&l[j].x).then(l[j].y.total_cmp(&l[i].y))).unwrap_or(0);
    let mut holes: Vec<usize> = (1..loops.len()).filter(|&h| loops[h].len() >= 3).collect();
    // Rightmost hole first: a bridge then never crosses a hole still to come.
    holes.sort_by(|&a, &b| loops[b][rightmost(&loops[b])].x.total_cmp(&loops[a][rightmost(&loops[a])].x));
    for h in holes {
        let mi = rightmost(&loops[h]);
        let p = bridge_target(&ring, pt((h, mi)), pt)?;
        let hl = loops[h].len();
        let mut spliced = ring[..=p].to_vec();
        spliced.extend((0..=hl).map(|k| (h, (mi + k) % hl)));
        spliced.push(ring[p]);
        spliced.extend_from_slice(&ring[p + 1..]);
        ring = spliced;
    }
    ear_clip(&ring, pt)
}

/// The ring corner a bridge from hole corner `m` (rightmost on its hole) can reach: the nearer end of the
/// first edge a ray towards +x hits, or a reflex corner in the way at the smallest angle to the ray.
fn bridge_target(ring: &[(usize, usize)], m: V2, pt: impl Fn((usize, usize)) -> V2) -> Option<usize> {
    let n = ring.len();
    let mut hit: Option<(f64, usize)> = None;
    for i in 0..n {
        let (a, b) = (pt(ring[i]), pt(ring[(i + 1) % n]));
        if (a.y > m.y) == (b.y > m.y) {
            continue;
        }
        let x = a.x + (m.y - a.y) * (b.x - a.x) / (b.y - a.y);
        if x >= m.x && hit.is_none_or(|(hx, _)| x < hx) {
            hit = Some((x, if a.x > b.x { i } else { (i + 1) % n }));
        }
    }
    let (hx, mut p) = hit?;
    let (i_pt, p0) = (V2::new(hx, m.y), pt(ring[p]));
    let mut best = f64::INFINITY;
    for k in 0..n {
        let q = pt(ring[k]);
        let (prev, next) = (pt(ring[(k + n - 1) % n]), pt(ring[(k + 1) % n]));
        if k == p || q == p0 || q.x < m.x || cross(prev, q, next) > 0.0 || !in_tri(q, m, i_pt, p0) {
            continue;
        }
        let ang = (q.y - m.y).abs().atan2(q.x - m.x);
        if ang < best {
            (best, p) = (ang, k);
        }
    }
    Some(p)
}

/// Ear clipping of a weakly simple ring (bridges visit corners twice; copies of an ear's corners don't
/// block it).
fn ear_clip(ring: &[(usize, usize)], pt: impl Fn((usize, usize)) -> V2) -> Option<Vec<[(usize, usize); 3]>> {
    let p = |i: usize| pt(ring[i]);
    let scale = ring.iter().map(|&r| pt(r).abs().max_element()).fold(0.0, f64::max).max(f64::MIN_POSITIVE);
    let flat = 1e-14 * scale * scale;
    // A corner on (or within rounding of) an ear's border blocks it: such ears fold the ring.
    let slack = 1e-12 * scale;
    let near_tri = |q: V2, a: V2, b: V2, c: V2| [(a, b), (b, c), (c, a)].iter().all(|&(u, v)| cross(u, v, q) >= -slack * u.distance(v));
    let mut idx: Vec<usize> = (0..ring.len()).collect();
    let mut out = Vec::with_capacity(ring.len());
    while idx.len() > 3 {
        let n = idx.len();
        let ear = (0..n).find(|&k| {
            let (ia, ib, ic) = (idx[(k + n - 1) % n], idx[k], idx[(k + 1) % n]);
            let (a, b, c) = (p(ia), p(ib), p(ic));
            cross(a, b, c) > flat
                && !idx.iter().any(|&j| {
                    let q = p(j);
                    j != ia && j != ib && j != ic && q != a && q != b && q != c && near_tri(q, a, b, c)
                })
        })?;
        out.push([ring[idx[(ear + n - 1) % n]], ring[idx[ear]], ring[idx[(ear + 1) % n]]]);
        idx.remove(ear);
    }
    if idx.len() == 3 && cross(p(idx[0]), p(idx[1]), p(idx[2])) > flat {
        out.push([ring[idx[0]], ring[idx[1]], ring[idx[2]]]);
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(c: V2, h: f64, cw: bool) -> Vec<V2> {
        let mut s = vec![c + V2::new(-h, -h), c + V2::new(h, -h), c + V2::new(h, h), c + V2::new(-h, h)];
        if cw {
            s.reverse();
        }
        s
    }

    #[test]
    fn square_with_two_holes_triangulates_to_its_area() {
        let loops = vec![square(V2::ZERO, 2.0, false), square(V2::new(-1.0, 0.0), 0.5, true), square(V2::new(1.0, 0.5), 0.5, true)];
        let tris = triangulate_holes(&loops).unwrap();
        // n + 2h - 2 triangles for n corners and h holes.
        assert_eq!(tris.len(), 12 + 4 - 2);
        let total: f64 = tris.iter().map(|t| cross(loops[t[0].0][t[0].1], loops[t[1].0][t[1].1], loops[t[2].0][t[2].1]) / 2.0).sum();
        assert!((total - (16.0 - 2.0)).abs() < 1e-12, "{total}");
        assert!(tris.iter().all(|t| cross(loops[t[0].0][t[0].1], loops[t[1].0][t[1].1], loops[t[2].0][t[2].1]) > 0.0));
    }

    #[test]
    fn inside_and_area() {
        let s = square(V2::ZERO, 1.0, false);
        assert!((area(&s) - 4.0).abs() < 1e-12);
        assert!(inside(V2::new(0.5, 0.2), &s) && !inside(V2::new(1.5, 0.0), &s));
    }
}
