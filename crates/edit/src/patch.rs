//! Filling an n-sided hole whose sides are all cut into the same number of segments: the
//! corner patches of bevels and the subdivision of n-gons.

use std::collections::{BTreeSet, HashMap};

use polyforge_mesh::{Mesh, V3, geom};

/// Fills a hole bounded by `sides` (side i runs from corner i to corner i+1, wound like the
/// fill, every side with the same number of segments s) with rings of quads around a centre
/// vertex (even s) or a centre n-gon (odd s), the layout of Blender's bevel corners. Interior
/// points settle at the average of their neighbours; with `radial`, they are then pushed out
/// from that centre to a distance blended from the boundary's. Returns the faces as vertex
/// rings (the caller adds them) and the new interior vertices.
pub(crate) fn fill(m: &mut Mesh, sides: &[Vec<usize>], radial: Option<V3>) -> (Vec<Vec<usize>>, Vec<usize>) {
    let n = sides.len();
    let segs = sides[0].len() - 1;
    let boundary: Vec<usize> = sides.iter().flat_map(|side| side[..segs].iter().copied()).collect();
    let start = geom::centroid(&boundary.iter().map(|&v| m.verts[v]).collect::<Vec<_>>());
    let mut inner_pts = vec![];
    let mut new_pt = |m: &mut Mesh| {
        let v = m.add_vert(start);
        inner_pts.push(v);
        v
    };
    let mut faces = vec![];
    let mut layer: Vec<Vec<usize>> = sides.to_vec();
    let mut s = segs;
    while s >= 3 {
        let corners: Vec<usize> = (0..n).map(|_| new_pt(m)).collect();
        let inner: Vec<Vec<usize>> = (0..n)
            .map(|i| {
                let mut side = vec![corners[i]];
                side.extend((1..s - 2).map(|_| new_pt(m)));
                side.push(corners[(i + 1) % n]);
                side
            })
            .collect();
        for i in 0..n {
            let (prev, cur) = (&layer[(i + n - 1) % n], &layer[i]);
            faces.push(vec![prev[s - 1], cur[0], cur[1], inner[i][0]]);
            for j in 1..s - 1 {
                faces.push(vec![cur[j], cur[j + 1], inner[i][j], inner[i][j - 1]]);
            }
        }
        layer = inner;
        s -= 2;
    }
    if s == 2 {
        let z = new_pt(m);
        for i in 0..n {
            let (prev, cur) = (&layer[(i + n - 1) % n], &layer[i]);
            faces.push(vec![prev[1], cur[0], cur[1], z]);
        }
    } else {
        faces.push(layer.iter().map(|side| side[0]).collect());
    }
    relax(m, &faces, &inner_pts, &boundary, radial, segs);
    (faces, inner_pts)
}

/// Gauss-Seidel relaxation of the free vertices to their neighbours' mean, then the optional
/// radial push (radii relaxed the same way, from the boundary's).
// shortcut: relaxed interior points, not Blender's subdivided-and-snapped corner mesh, so
// with 3+ segments they sit a few percent of the width away from Blender's; port that
// scheme if exact corner shapes matter.
fn relax(m: &mut Mesh, faces: &[Vec<usize>], free: &[usize], boundary: &[usize], radial: Option<V3>, segs: usize) {
    if free.is_empty() {
        return;
    }
    let mut nbrs: HashMap<usize, BTreeSet<usize>> = HashMap::new();
    for f in faces {
        for i in 0..f.len() {
            let (a, b) = (f[i], f[(i + 1) % f.len()]);
            nbrs.entry(a).or_default().insert(b);
            nbrs.entry(b).or_default().insert(a);
        }
    }
    let nbrs: Vec<Vec<usize>> = free.iter().map(|v| nbrs[v].iter().copied().collect()).collect();
    // Only push out when the whole boundary is on one side of the centre.
    let radial = radial.filter(|&c| {
        let mean = boundary.iter().map(|&v| m.verts[v] - c).sum::<V3>().normalize_or_zero();
        mean != V3::ZERO && boundary.iter().all(|&v| (m.verts[v] - c).dot(mean) > 0.0)
    });
    let mut rho: HashMap<usize, f64> = HashMap::new();
    if let Some(c) = radial {
        let mean = boundary.iter().map(|&v| m.verts[v].distance(c)).sum::<f64>() / boundary.len() as f64;
        rho.extend(boundary.iter().map(|&v| (v, m.verts[v].distance(c))));
        rho.extend(free.iter().map(|&v| (v, mean)));
    }
    for _ in 0..20 + 3 * segs * segs {
        for (&v, ns) in free.iter().zip(&nbrs) {
            m.verts[v] = ns.iter().map(|&u| m.verts[u]).sum::<V3>() / ns.len() as f64;
            if radial.is_some() {
                let r = ns.iter().map(|u| rho[u]).sum::<f64>() / ns.len() as f64;
                rho.insert(v, r);
            }
        }
    }
    if let Some(c) = radial {
        for &v in free {
            let d = (m.verts[v] - c).normalize_or_zero();
            if d != V3::ZERO {
                m.verts[v] = c + d * rho[&v];
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::{Topology, V3};

    use super::*;

    /// An n-gon outline in the XY plane with `s` segments per side, wound counter-clockwise.
    fn outline(m: &mut Mesh, n: usize, s: usize) -> Vec<Vec<usize>> {
        let corners: Vec<V3> = (0..n)
            .map(|i| V3::new((i as f64 * std::f64::consts::TAU / n as f64).cos(), (i as f64 * std::f64::consts::TAU / n as f64).sin(), 0.0))
            .collect();
        let ids: Vec<usize> =
            (0..n * s).map(|k| m.add_vert(corners[k / s].lerp(corners[(k / s + 1) % n], (k % s) as f64 / s as f64))).collect();
        (0..n).map(|i| (0..=s).map(|j| ids[(i * s + j) % (n * s)]).collect()).collect()
    }

    #[test]
    fn layouts_have_blender_counts_and_close_the_hole() {
        // (sides, segments) → (new vertices, faces); triangles match Blender's cube-corner patches.
        for (n, s, verts, faces) in [(3, 1, 0, 1), (3, 2, 1, 3), (3, 3, 3, 7), (3, 4, 7, 12), (4, 2, 1, 4), (4, 3, 4, 9), (5, 4, 11, 20)] {
            let mut m = Mesh::new();
            let sides = outline(&mut m, n, s);
            let before = m.verts.len();
            let (rings, inner) = fill(&mut m, &sides, None);
            assert_eq!((m.verts.len() - before, rings.len()), (verts, faces), "n={n} s={s}");
            assert_eq!(inner.len(), verts);
            for r in rings {
                m.add_face(r);
            }
            m.validate().unwrap();
            let t = Topology::new(&m);
            // Interior edges have two faces, the outline one; all faces face +Z like the outline.
            assert!(t.edge_faces.iter().all(|f| f.len() == 1 || f.len() == 2));
            assert_eq!(t.edge_faces.iter().filter(|f| f.len() == 1).count(), n * s);
            assert!((0..m.faces.len()).all(|f| m.face_normal(f).z > 0.0), "n={n} s={s}");
        }
    }
}
