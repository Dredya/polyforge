//! Convex hull by quickhull, with coplanar hull triangles merged into polygons.

use std::collections::{BTreeMap, HashMap, HashSet};

use polyforge_mesh::{Face, Mesh, Sel, Topology, V3};

use crate::Result;
use crate::util::{dissolve_straight, drop_unused, on_segment, outline, tidy_marks, verts_arg};

/// Replaces the vertices (and the faces between them) with their convex hull.
pub fn convex_hull(m: &mut Mesh, verts: &[usize]) -> Result<Sel> {
    let verts = verts_arg(m, verts, "hull")?;
    let pts: Vec<V3> = verts.iter().map(|&v| m.verts[v]).collect();
    let (lo, hi) = pts.iter().fold((pts[0], pts[0]), |(l, h), &p| (l.min(p), h.max(p)));
    let eps = 1e-9 * (hi - lo).length().max(f64::MIN_POSITIVE);
    let tris = quickhull(&pts, eps)
        .ok_or("convex hull needs at least 4 vertices that are not all in one plane: pass more vertices, spread in 3D")?;
    let rings = merge_coplanar(&pts, &tris, eps);

    let chosen: HashSet<usize> = verts.iter().copied().collect();
    let between: Vec<usize> = (0..m.faces.len()).filter(|&f| m.faces[f].verts.iter().all(|v| chosen.contains(v))).collect();
    let like = between.first().map(|&f| m.faces[f].clone()).unwrap_or_default();
    // A face already on the hull stays (with its UVs and material), turned outwards if needed.
    let key = |vs: &[usize]| {
        let mut k = vs.to_vec();
        k.sort_unstable();
        k
    };
    let mut old: HashMap<Vec<usize>, Face> = between.iter().map(|&f| (key(&m.faces[f].verts), m.faces[f].clone())).collect();
    m.remove_faces(&between);
    m.edges.retain(|e| !(chosen.contains(&e[0]) && chosen.contains(&e[1])));
    let mut out = vec![];
    for ring in rings {
        let ring: Vec<usize> = ring.iter().map(|&i| verts[i]).collect();
        let face = match old.remove(&key(&ring)) {
            Some(mut f) => {
                let n = |vs: &[usize]| polyforge_mesh::geom::polygon_normal(&vs.iter().map(|&v| m.verts[v]).collect::<Vec<_>>());
                if n(&f.verts).dot(n(&ring)) < 0.0 {
                    f.reverse();
                }
                f
            }
            None => Face::like(ring, &like),
        };
        out.push(m.faces.len());
        m.faces.push(face);
    }
    drop_unused(m, verts);
    tidy_marks(m);
    Ok(Sel::from_faces(m, out))
}

struct HullFace {
    v: [usize; 3],
    n: V3,
    w: f64,
    outside: Vec<usize>,
    alive: bool,
}

impl HullFace {
    fn new(pts: &[V3], v: [usize; 3]) -> HullFace {
        let n = (pts[v[1]] - pts[v[0]]).cross(pts[v[2]] - pts[v[0]]).normalize_or_zero();
        HullFace { v, n, w: n.dot(pts[v[0]]), outside: vec![], alive: true }
    }

    fn dist(&self, p: V3) -> f64 {
        self.n.dot(p) - self.w
    }
}

/// Outward-wound hull triangles (indices into `pts`), or None when the points span no volume.
fn quickhull(pts: &[V3], eps: f64) -> Option<Vec<[usize; 3]>> {
    // Start from a tetrahedron of far-apart points.
    let ext: Vec<usize> = (0..3)
        .flat_map(|k| {
            let by = |a: &usize, b: &usize| pts[*a][k].total_cmp(&pts[*b][k]);
            [(0..pts.len()).min_by(by).unwrap(), (0..pts.len()).max_by(by).unwrap()]
        })
        .collect();
    let (a, b) = ext
        .iter()
        .flat_map(|&i| ext.iter().map(move |&j| (i, j)))
        .max_by(|x, y| pts[x.0].distance(pts[x.1]).total_cmp(&pts[y.0].distance(pts[y.1])))?;
    let far = |d: &dyn Fn(V3) -> f64| (0..pts.len()).max_by(|&i, &j| d(pts[i]).total_cmp(&d(pts[j]))).filter(|&i| d(pts[i]) > eps);
    let ab = (pts[b] - pts[a]).normalize_or_zero();
    let c = far(&|p: V3| (p - pts[a]).reject_from_normalized(ab).length())?;
    let n = (pts[b] - pts[a]).cross(pts[c] - pts[a]).normalize_or_zero();
    let d = far(&|p: V3| (p - pts[a]).dot(n).abs())?;
    let centre = (pts[a] + pts[b] + pts[c] + pts[d]) / 4.0;
    let mut faces: Vec<HullFace> = vec![];
    let mut owner: HashMap<(usize, usize), usize> = HashMap::new();
    let add = |faces: &mut Vec<HullFace>, owner: &mut HashMap<(usize, usize), usize>, v: [usize; 3]| {
        let f = faces.len();
        for i in 0..3 {
            owner.insert((v[i], v[(i + 1) % 3]), f);
        }
        faces.push(HullFace::new(pts, v));
        f
    };
    for mut v in [[a, b, c], [a, c, d], [a, d, b], [b, d, c]] {
        if HullFace::new(pts, v).dist(centre) > 0.0 {
            v.swap(1, 2);
        }
        add(&mut faces, &mut owner, v);
    }
    let corners = [a, b, c, d];
    for p in (0..pts.len()).filter(|p| !corners.contains(p)) {
        if let Some(f) = faces.iter().position(|f| f.dist(pts[p]) > eps) {
            faces[f].outside.push(p);
        }
    }
    let mut stack: Vec<usize> = (0..4).collect();
    while let Some(f) = stack.pop() {
        if !faces[f].alive || faces[f].outside.is_empty() {
            continue;
        }
        let p = *faces[f].outside.iter().max_by(|&&i, &&j| faces[f].dist(pts[i]).total_cmp(&faces[f].dist(pts[j]))).unwrap();
        // Faces that see p, and the horizon edges around them (wound as in the visible face).
        let (mut visible, mut seen, mut todo, mut horizon) = (vec![], HashSet::from([f]), vec![f], vec![]);
        while let Some(g) = todo.pop() {
            visible.push(g);
            let v = faces[g].v;
            for i in 0..3 {
                let (x, y) = (v[i], v[(i + 1) % 3]);
                let Some(&h) = owner.get(&(y, x)) else {
                    horizon.push((x, y)); // only after rounding trouble: the hull stays a valid mesh, maybe not closed
                    continue;
                };
                if seen.contains(&h) {
                    continue;
                }
                if faces[h].dist(pts[p]) > eps {
                    seen.insert(h);
                    todo.push(h);
                } else {
                    horizon.push((x, y));
                }
            }
        }
        let mut orphans = vec![];
        for &g in &visible {
            faces[g].alive = false;
            orphans.append(&mut faces[g].outside);
            let v = faces[g].v;
            for i in 0..3 {
                owner.remove(&(v[i], v[(i + 1) % 3]));
            }
        }
        let new: Vec<usize> = horizon.iter().map(|&(x, y)| add(&mut faces, &mut owner, [x, y, p])).collect();
        for q in orphans.into_iter().filter(|&q| q != p) {
            if let Some(&g) = new.iter().find(|&&g| faces[g].dist(pts[q]) > eps) {
                faces[g].outside.push(q);
            }
        }
        stack.extend(new);
    }
    Some(faces.iter().filter(|f| f.alive).map(|f| f.v).collect())
}

/// Polygons of the hull: triangles in one plane join into a face along their outline, and points left
/// in the middle of a straight hull edge drop out.
fn merge_coplanar(pts: &[V3], tris: &[[usize; 3]], eps: f64) -> Vec<Vec<usize>> {
    let mut hull = Mesh::from_faces(pts.to_vec(), tris.iter().map(|t| t.to_vec()).collect());
    let t = Topology::new(&hull);
    let mut parent: Vec<usize> = (0..tris.len()).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    let planes: Vec<HullFace> = tris.iter().map(|&v| HullFace::new(pts, v)).collect();
    for fs in &t.edge_faces {
        let &[f, g] = &fs[..] else { continue };
        let apex = |a: usize, b: usize| tris[b].iter().find(|v| !tris[a].contains(v)).map(|&v| pts[v]);
        let flat = |a: usize, b: usize| apex(a, b).is_some_and(|p| planes[a].dist(p).abs() <= eps);
        if flat(f, g) && flat(g, f) {
            let (ra, rb) = (find(&mut parent, f), find(&mut parent, g));
            parent[ra.max(rb)] = ra.min(rb);
        }
    }
    let mut regions: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for f in 0..tris.len() {
        regions.entry(find(&mut parent, f)).or_default().push(f);
    }
    // A flat convex region has one outline; fall back to its triangles if rounding says otherwise.
    hull.faces = regions
        .values()
        .flat_map(|r| match outline(&hull, &t, r) {
            Some(loops) if loops.len() == 1 => vec![polyforge_mesh::Face::new(loops[0].iter().map(|s| s.0).collect())],
            _ => r.iter().map(|&f| hull.faces[f].clone()).collect(),
        })
        .collect();
    dissolve_straight(&mut hull, 0..pts.len(), |u, v, w| on_segment(u, v, w, eps));
    hull.faces.into_iter().map(|f| f.verts).collect()
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim::{self, Fill};
    use polyforge_mesh::{M4, V2};

    use super::*;
    use crate::util::testing::{assert_solid, counts};

    fn hull_of(mut m: Mesh) -> Mesh {
        let all: Vec<usize> = (0..m.verts.len()).collect();
        convex_hull(&mut m, &all).unwrap();
        m
    }

    #[test]
    fn hulls_of_primitives_match_blender() {
        let m = hull_of(prim::cube(2.0));
        assert_eq!(counts(&m), (8, 12, 6, vec![4; 6]));
        assert_solid(&m);
        let m = hull_of(prim::cylinder(1.0, 2.0, 32, Fill::None));
        let c = counts(&m);
        assert_eq!((c.0, c.1, c.2), (64, 96, 34)); // Blender: 32 quads and two 32-gons
        assert_eq!((c.3.iter().filter(|&&n| n == 4).count(), c.3.iter().filter(|&&n| n == 32).count()), (32, 2));
        assert_solid(&m);
        assert!((m.signed_volume() - 6.242890).abs() < 1e-6);
        let m = hull_of(prim::uv_sphere(1.0, 16, 8));
        let c = counts(&m);
        assert_eq!((c.0, c.2), (114, 128)); // Blender: 32 triangles and 96 quads
        assert_eq!(c.3.iter().filter(|&&n| n == 3).count(), 32);
        assert_solid(&m);
        assert!((m.signed_volume() - 3.926596).abs() < 1e-6);
    }

    #[test]
    fn points_inside_or_on_the_hull_go() {
        // A cube with every side split in four: centres and edge midpoints are not corners of the hull.
        let mut m = Mesh::new();
        for r in [
            M4::IDENTITY,
            M4::from_rotation_x(std::f64::consts::FRAC_PI_2),
            M4::from_rotation_x(std::f64::consts::PI),
            M4::from_rotation_x(-std::f64::consts::FRAC_PI_2),
            M4::from_rotation_y(std::f64::consts::FRAC_PI_2),
            M4::from_rotation_y(-std::f64::consts::FRAC_PI_2),
        ] {
            let mut side = prim::grid(2, 2, 2.0);
            side.transform(&(r * M4::from_translation(V3::Z)));
            m.append(&side);
        }
        m.weld(1e-9, None);
        m.add_vert(V3::splat(0.1)); // inside
        let m = hull_of(m);
        assert_eq!(counts(&m), (8, 12, 6, vec![4; 6])); // Blender: 8 verts, 6 faces
        assert_solid(&m);
    }

    #[test]
    fn faces_already_on_the_hull_keep_their_uvs() {
        let mut m = prim::cube(2.0);
        m.faces[0].uv = vec![V2::ZERO, V2::X, V2::ONE, V2::Y];
        m.faces[0].mat = 2;
        let before = m.faces[0].clone();
        let m = hull_of(m);
        assert!(m.faces.contains(&before));
    }

    #[test]
    fn a_random_cloud_is_wrapped() {
        let mut seed = 12345u64;
        let mut rand = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
        };
        let pts: Vec<V3> = (0..3000).map(|_| V3::new(rand(), rand(), rand())).collect();
        let m = hull_of(Mesh::from_faces(pts.clone(), vec![]));
        assert_solid(&m);
        for f in 0..m.faces.len() {
            let (n, c) = (m.face_normal(f), m.verts[m.faces[f].verts[0]]);
            assert!(pts.iter().all(|&p| n.dot(p - c) <= 1e-9), "a point outside face {f}");
        }
    }

    #[test]
    fn flat_or_too_few_points_are_refused() {
        let mut m = prim::grid(3, 3, 2.0);
        let all: Vec<usize> = (0..16).collect();
        assert!(convex_hull(&mut m, &all).unwrap_err().contains("not all in one plane"));
        assert!(convex_hull(&mut m, &[0, 1, 2]).is_err());
        assert_eq!(m, prim::grid(3, 3, 2.0));
    }
}
