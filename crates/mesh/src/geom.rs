//! Geometry on point lists: polygon normals, areas, plane bases and triangulation.

use crate::{EPS, V2, V3};

/// Unit normal of a polygon by Newell's method, which stays stable for concave and
/// slightly non-planar polygons. Zero vector when the polygon has no area.
pub fn polygon_normal(pts: &[V3]) -> V3 {
    newell(pts).normalize_or_zero()
}

/// Area of a (roughly planar) polygon.
pub fn polygon_area(pts: &[V3]) -> f64 {
    newell(pts).length() * 0.5
}

/// Twice the area-weighted normal: the sum of cross products around the ring.
fn newell(pts: &[V3]) -> V3 {
    let n = pts.len();
    let mut acc = V3::ZERO;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        acc += V3::new((a.y - b.y) * (a.z + b.z), (a.z - b.z) * (a.x + b.x), (a.x - b.x) * (a.y + b.y));
    }
    acc
}

/// Mean of the points (Blender's "median" centre).
pub fn centroid(pts: &[V3]) -> V3 {
    if pts.is_empty() {
        return V3::ZERO;
    }
    pts.iter().copied().sum::<V3>() / pts.len() as f64
}

/// Two unit vectors spanning the plane with normal `n`, so that (u, v, n) is right-handed.
pub fn plane_basis(n: V3) -> (V3, V3) {
    let n = n.normalize_or(V3::Z);
    let helper = if n.x.abs() < 0.9 { V3::X } else { V3::Y };
    let u = helper.cross(n).normalize();
    let v = n.cross(u);
    (u, v)
}

/// Projects points onto the plane with normal `n` as 2D coordinates.
pub fn project_2d(pts: &[V3], n: V3) -> Vec<V2> {
    let (u, v) = plane_basis(n);
    pts.iter().map(|p| V2::new(p.dot(u), p.dot(v))).collect()
}

fn cross2(o: V2, a: V2, b: V2) -> f64 {
    (a - o).perp_dot(b - o)
}

/// Splits a polygon into triangles (indices into `pts`), keeping its winding.
///
/// Ear clipping on the polygon projected to its own plane, so concave n-gons triangulate
/// correctly. Falls back to a fan if the polygon is degenerate or self-intersecting.
pub fn triangulate(pts: &[V3]) -> Vec<[usize; 3]> {
    let n = pts.len();
    if n < 3 {
        return vec![];
    }
    if n == 3 {
        return vec![[0, 1, 2]];
    }
    let normal = polygon_normal(pts);
    if normal == V3::ZERO {
        return fan(n);
    }
    let p2 = project_2d(pts, normal);
    if n == 4 {
        // Split a quad along the diagonal that keeps both triangles facing the same way,
        // preferring the shorter one (avoids slivers).
        let ok02 = cross2(p2[0], p2[1], p2[2]) > 0.0 && cross2(p2[0], p2[2], p2[3]) > 0.0;
        let ok13 = cross2(p2[1], p2[2], p2[3]) > 0.0 && cross2(p2[1], p2[3], p2[0]) > 0.0;
        let short02 = pts[0].distance_squared(pts[2]) <= pts[1].distance_squared(pts[3]);
        return if ok02 && (short02 || !ok13) { vec![[0, 1, 2], [0, 2, 3]] } else { vec![[1, 2, 3], [1, 3, 0]] };
    }
    let mut idx: Vec<usize> = (0..n).collect();
    let mut out = Vec::with_capacity(n - 2);
    let mut guard = 0;
    while idx.len() > 3 && guard < n * n {
        guard += 1;
        let m = idx.len();
        let mut clipped = false;
        for i in 0..m {
            let (ia, ib, ic) = (idx[(i + m - 1) % m], idx[i], idx[(i + 1) % m]);
            let (a, b, c) = (p2[ia], p2[ib], p2[ic]);
            if a == b || b == c {
                // a zero-length edge (where a keyhole bridge folds back) covers no area: drop it
                idx.remove(i);
                clipped = true;
                break;
            }
            if cross2(a, b, c) <= EPS {
                continue; // reflex or collinear corner
            }
            let blocked = idx.iter().any(|&j| {
                j != ia && j != ib && j != ic && {
                    let p = p2[j];
                    // copies of the ear's own corners (keyhole bridges) don't block it
                    p != a && p != b && p != c && cross2(a, b, p) >= -EPS && cross2(b, c, p) >= -EPS && cross2(c, a, p) >= -EPS
                }
            });
            if !blocked {
                out.push([ia, ib, ic]);
                idx.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            // Degenerate leftovers (collinear runs, self-touching rings): fan what remains.
            for k in 1..idx.len() - 1 {
                out.push([idx[0], idx[k], idx[k + 1]]);
            }
            return out;
        }
    }
    if idx.len() == 3 {
        out.push([idx[0], idx[1], idx[2]]);
    }
    out
}

fn fan(n: usize) -> Vec<[usize; 3]> {
    (1..n - 1).map(|k| [0, k, k + 1]).collect()
}

/// Signed distance from `p` to the plane through `co` with unit normal `no`.
pub fn plane_dist(p: V3, co: V3, no: V3) -> f64 {
    (p - co).dot(no)
}

/// Angle in radians between two vectors (0 when either is zero).
pub fn angle(a: V3, b: V3) -> f64 {
    let d = a.length() * b.length();
    if d < EPS { 0.0 } else { (a.dot(b) / d).clamp(-1.0, 1.0).acos() }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn concave_polygon_triangulates_inside() {
        // An L shape: the naive fan from vertex 0 would cut outside the polygon.
        let pts = [(0., 0.), (2., 0.), (2., 1.), (1., 1.), (1., 2.), (0., 2.)].map(|(x, y)| V3::new(x, y, 0.0));
        let tris = triangulate(&pts);
        assert_eq!(tris.len(), 4);
        let area: f64 = tris.iter().map(|t| polygon_area(&[pts[t[0]], pts[t[1]], pts[t[2]]])).sum();
        assert!((area - 3.0).abs() < 1e-9, "area {area}");
        for t in &tris {
            let n = polygon_normal(&[pts[t[0]], pts[t[1]], pts[t[2]]]);
            assert!(n.z > 0.99, "winding kept");
        }
    }

    #[test]
    fn normal_and_area_of_square() {
        let sq = [V3::new(0., 0., 0.), V3::new(2., 0., 0.), V3::new(2., 2., 0.), V3::new(0., 2., 0.)];
        assert_eq!(polygon_normal(&sq), V3::Z);
        assert!((polygon_area(&sq) - 4.0).abs() < 1e-12);
    }
}
