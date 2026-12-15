//! Catmull-Clark subdivision with sharp creases and boundaries, finished on the limit surface.

use std::collections::{BTreeSet, HashMap};

use polyforge_mesh::{Edge, Face, Mesh, Topology, V2, V3, ek};

use crate::Result;

const MAX_FACES: usize = 2_000_000;

pub fn subdivide(m: &Mesh, levels: usize, limit: bool) -> Result<Mesh> {
    if levels == 0 {
        return Ok(m.clone());
    }
    let corners: usize = m.faces.iter().map(Face::len).sum();
    let faces_at = |l: usize| corners.saturating_mul(4usize.saturating_pow(l as u32 - 1));
    if faces_at(levels) > MAX_FACES {
        let fit = (1..levels).rev().find(|&l| faces_at(l) <= MAX_FACES);
        let hint = fit.map_or("even level 1 is too many: decimate or simplify the cage first".into(), |l| format!("levels up to {l} fit"));
        return Err(format!("subdivision level {levels} would make {} faces (limit {MAX_FACES}); {hint}", faces_at(levels)));
    }
    let fixed = if limit { level3_limits(m) } else { vec![] };
    let mut cur = step(m);
    for _ in 1..levels {
        cur = step(&cur);
    }
    if limit {
        to_limit(&mut cur);
        for (v, p) in fixed {
            cur.verts[v] = p;
        }
    }
    Ok(cur)
}

/// Face edges subdivision keeps sharp: creased, open boundary and non-manifold ones.
fn sharp_edges(m: &Mesh, t: &Topology) -> Vec<bool> {
    (0..t.edges.len()).map(|e| !t.is_wire(e) && (!t.is_manifold(e) || m.creases.contains(&t.edges[e]))).collect()
}

/// How a vertex moves.
enum Rule {
    /// Smooth (also a dart, one sharp edge): its face edges.
    Smooth(Vec<usize>),
    /// Along a crease, a border or a wire chain: its two neighbours on it.
    Crease(usize, usize),
    /// Corners (3+ sharp edges), loose vertices, wire ends, and face vertices with a wire edge
    /// (OpenSubdiv makes those corners).
    Fixed,
}

fn rule(t: &Topology, sharp: &[bool], v: usize) -> Rule {
    let (wires, es): (Vec<usize>, Vec<usize>) = t.vert_edges[v].iter().partition(|&&e| t.is_wire(e));
    let s: Vec<usize> = es.iter().copied().filter(|&e| sharp[e]).collect();
    match (wires.len(), es.len(), s.len()) {
        (0, 1.., 0 | 1) => Rule::Smooth(es),
        (0, _, 2) => Rule::Crease(t.other_vert(s[0], v), t.other_vert(s[1], v)),
        (2, 0, _) => Rule::Crease(t.other_vert(wires[0], v), t.other_vert(wires[1], v)),
        _ => Rule::Fixed,
    }
}

/// Blender (OpenSubdiv at its default quality 3) evaluates the limit three levels below the
/// cage. That shows where the limit masks are not exact: a smooth boundary corner (one face)
/// stays where three levels put it (a legacy sharp-corner patch), and a dart (one creased edge)
/// gets the smooth mask applied at level 3.
// shortcut: only the cage vertex itself is matched; at levels 4+ the points around it (inside
// Blender's level-3 patch) still differ by ~1e-4 of the cage size, evaluate those patches if
// high levels must match Blender exactly.
fn level3_limits(m: &Mesh) -> Vec<(usize, V3)> {
    let t = Topology::new(m);
    let sharp = sharp_edges(m, &t);
    let mut out = vec![];
    for v in 0..m.verts.len() {
        match rule(&t, &sharp, v) {
            Rule::Crease(a, b) if t.vert_faces[v].len() == 1 => {
                // Three levels of the corner rule (6c + a + b) / 8, its neighbours moving to midpoints.
                out.push((v, m.verts[v] * (43.0 / 64.0) + (m.verts[a] + m.verts[b]) * (21.0 / 128.0)));
                continue;
            }
            Rule::Smooth(es) if es.iter().filter(|&&e| sharp[e]).count() == 1 => {}
            _ => continue,
        }
        // A vertex's faces subdivide into the faces around it again, so three levels of just
        // those (trimmed back to its faces each time) give its exact level-3 neighbourhood.
        let mut index: HashMap<usize, usize> = HashMap::new();
        let mut local = |w: usize| {
            let n = index.len();
            *index.entry(w).or_insert(n)
        };
        let faces: Vec<Face> = t.vert_faces[v].iter().map(|&f| Face::new(m.faces[f].verts.iter().map(|&w| local(w)).collect())).collect();
        let mut verts = vec![V3::ZERO; index.len()];
        index.iter().for_each(|(&w, &i)| verts[i] = m.verts[w]);
        let around = t.vert_faces[v].iter().flat_map(|&f| m.faces[f].edges());
        let creases = around.filter(|&(a, b)| m.creases.contains(&ek(a, b))).map(|(a, b)| ek(index[&a], index[&b])).collect();
        let mut sub = Mesh { verts, faces, creases, ..Default::default() };
        let c = index[&v];
        for _ in 0..3 {
            sub = step(&sub);
            sub.faces.retain(|f| f.verts.contains(&c));
        }
        to_limit(&mut sub);
        out.push((v, sub.verts[c]));
    }
    out
}

/// One Catmull-Clark level. New vertices: the old ones (same indices), then one per edge, then
/// one per face. Each face corner becomes a quad.
fn step(m: &Mesh) -> Mesh {
    let t = Topology::new(m);
    let (nv, ne) = (m.verts.len(), t.edges.len());
    let sharp = sharp_edges(m, &t);
    let fp: Vec<V3> = (0..m.faces.len()).map(|f| m.face_center(f)).collect();
    let mid = |e: usize| (m.verts[t.edges[e][0]] + m.verts[t.edges[e][1]]) * 0.5;

    let mut verts = Vec::with_capacity(nv + ne + fp.len());
    for v in 0..nv {
        let p = m.verts[v];
        verts.push(match rule(&t, &sharp, v) {
            Rule::Smooth(es) => {
                let n = es.len() as f64;
                let q = t.vert_faces[v].iter().map(|&f| fp[f]).sum::<V3>() / t.vert_faces[v].len() as f64;
                let r = es.iter().map(|&e| mid(e)).sum::<V3>() / n;
                (q + 2.0 * r + (n - 3.0) * p) / n
            }
            Rule::Crease(a, b) => (6.0 * p + m.verts[a] + m.verts[b]) / 8.0,
            Rule::Fixed => p,
        });
    }
    for e in 0..ne {
        verts.push(match t.edge_faces[e][..] {
            [f, g] if !sharp[e] => (2.0 * mid(e) + fp[f] + fp[g]) * 0.25,
            _ => mid(e),
        });
    }
    verts.extend_from_slice(&fp);

    let mut faces = Vec::with_capacity(m.faces.iter().map(Face::len).sum());
    for (fi, f) in m.faces.iter().enumerate() {
        let k = f.len();
        let fe = &t.face_edges[fi];
        // shortcut: UVs are interpolated linearly, Blender smooths them (keep boundaries) so its
        // texture coordinates differ slightly inside islands, smooth them like positions if textures must match.
        let uvc = (!f.uv.is_empty()).then(|| f.uv.iter().sum::<V2>() / k as f64);
        for i in 0..k {
            let p = (i + k - 1) % k;
            let uv = match uvc {
                Some(c) => vec![f.uv[i], (f.uv[i] + f.uv[(i + 1) % k]) * 0.5, c, (f.uv[p] + f.uv[i]) * 0.5],
                None => vec![],
            };
            faces.push(Face { verts: vec![f.verts[i], nv + fe[i], nv + ne + fi, nv + fe[p]], uv, ..*f });
        }
    }
    // Both halves of a split edge keep its marks.
    let halves = |set: &BTreeSet<Edge>| -> BTreeSet<Edge> {
        set.iter().filter_map(|&[a, b]| t.edge(a, b)).flat_map(|e| [ek(t.edges[e][0], nv + e), ek(t.edges[e][1], nv + e)]).collect()
    };
    Mesh {
        verts,
        faces,
        edges: m.edges.iter().filter_map(|&[a, b]| t.edge(a, b)).flat_map(|e| [[t.edges[e][0], nv + e], [t.edges[e][1], nv + e]]).collect(),
        sharp: halves(&m.sharp),
        seams: halves(&m.seams),
        creases: halves(&m.creases),
    }
}

/// Moves every vertex of an all-quad mesh to its limit position (the standard Catmull-Clark
/// limit masks: smooth and dart, crease (1 4 1)/6, corner fixed).
fn to_limit(m: &mut Mesh) {
    let t = Topology::new(m);
    let sharp = sharp_edges(m, &t);
    let limit: Vec<V3> = (0..m.verts.len())
        .map(|v| {
            let p = m.verts[v];
            match rule(&t, &sharp, v) {
                Rule::Smooth(es) => {
                    let n = es.len() as f64;
                    let fs = &t.vert_faces[v];
                    let diag: V3 = fs
                        .iter()
                        .map(|&f| {
                            let fv = &m.faces[f].verts;
                            m.verts[fv[(fv.iter().position(|&x| x == v).unwrap() + 2) % 4]]
                        })
                        .sum();
                    let edge: V3 = es.iter().map(|&e| m.verts[t.other_vert(e, v)]).sum();
                    // Normalised by the weight sum so odd non-manifold fans still average.
                    (n * n * p + 4.0 * edge + diag) / (n * n + 4.0 * n + fs.len() as f64)
                }
                Rule::Crease(a, b) => (4.0 * p + m.verts[a] + m.verts[b]) / 6.0,
                Rule::Fixed => p,
            }
        })
        .collect();
    m.verts = limit;
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim::{self, Fill};
    use polyforge_mesh::{Mesh, Topology, V3, ek, select};

    use super::subdivide;

    /// Every vertex as its sorted absolute coordinates: compares symmetric shapes without
    /// depending on vertex order.
    fn sig(p: V3) -> [f64; 3] {
        let mut c = p.abs().to_array();
        c.sort_by(f64::total_cmp);
        c
    }

    /// Both ways: each of our vertices has a Blender signature within `tol`, and each Blender
    /// signature is matched by one of our vertices.
    fn matches_blender(m: &Mesh, blender: &[[f64; 3]], tol: f64) {
        let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|i| (a[i] - b[i]).abs() < tol);
        let ours: Vec<[f64; 3]> = m.verts.iter().map(|&p| sig(p)).collect();
        for s in &ours {
            assert!(blender.iter().any(|&b| near(*s, b)), "vertex {s:?} not in Blender's result");
        }
        for b in blender {
            assert!(ours.iter().any(|&s| near(s, *b)), "Blender's {b:?} missing");
        }
    }

    fn closed_manifold(m: &Mesh) {
        m.validate().unwrap();
        let t = Topology::new(m);
        assert!(select::non_manifold_edges(&t).is_empty(), "closed and manifold");
    }

    const TOL: f64 = 2e-6;

    #[test]
    fn cube_matches_blender() {
        let cube = prim::cube(2.0);
        let l1 = subdivide(&cube, 1, true).unwrap();
        assert_eq!((l1.verts.len(), l1.faces.len()), (26, 24));
        closed_manifold(&l1);
        matches_blender(&l1, &[[0.0, 0.0, 0.839506], [0.0, 0.609568, 0.609568], [0.5, 0.5, 0.5]], TOL);
        let l2 = subdivide(&cube, 2, true).unwrap();
        assert_eq!((l2.verts.len(), l2.faces.len()), (98, 96));
        closed_manifold(&l2);
        #[rustfmt::skip]
        matches_blender(&l2, &[[0.0, 0.0, 0.839506], [0.0, 0.33314, 0.781829], [0.0, 0.609568, 0.609568],
            [0.29665, 0.572933, 0.572933], [0.316157, 0.316157, 0.72899], [0.5, 0.5, 0.5]], TOL);
        assert!(l2.signed_volume() > 0.0, "still outward");
        // Plain levels (use_limit_surface off).
        let p1 = subdivide(&cube, 1, false).unwrap();
        matches_blender(&p1, &[[0.0, 0.0, 1.0], [0.0, 0.75, 0.75], [0.555556, 0.555556, 0.555556]], TOL);
        let p2 = subdivide(&cube, 2, false).unwrap();
        #[rustfmt::skip]
        matches_blender(&p2, &[[0.0, 0.0, 0.878472], [0.0, 0.350694, 0.819444], [0.0, 0.643229, 0.643229],
            [0.302083, 0.598958, 0.598958], [0.326389, 0.326389, 0.763889], [0.509259, 0.509259, 0.509259]], TOL);
    }

    #[test]
    fn plane_boundary_matches_blender() {
        let plane = prim::plane(2.0);
        let l1 = subdivide(&plane, 1, true).unwrap();
        assert_eq!((l1.verts.len(), l1.faces.len()), (9, 4));
        l1.validate().unwrap();
        matches_blender(&l1, &[[0.0, 0.0, 0.0], [0.0, 0.0, 0.916667], [0.0, 0.671875, 0.671875]], TOL);
        let l2 = subdivide(&plane, 2, true).unwrap();
        #[rustfmt::skip]
        matches_blender(&l2, &[[0.0, 0.0, 0.0], [0.0, 0.0, 0.458333], [0.0, 0.0, 0.916667], [0.0, 0.364583, 0.854167],
            [0.0, 0.430556, 0.430556], [0.0, 0.671875, 0.671875]], TOL);
        let p2 = subdivide(&plane, 2, false).unwrap();
        #[rustfmt::skip]
        matches_blender(&p2, &[[0.0, 0.0, 0.0], [0.0, 0.0, 0.46875], [0.0, 0.0, 0.9375], [0.0, 0.375, 0.875],
            [0.0, 0.4375, 0.4375], [0.0, 0.6875, 0.6875]], TOL);
    }

    #[test]
    fn cylinder_with_ngon_caps_matches_blender() {
        let cyl = prim::cylinder(1.0, 2.0, 8, Fill::Ngon);
        let l1 = subdivide(&cyl, 1, true).unwrap();
        assert_eq!((l1.verts.len(), l1.faces.len()), (50, 48));
        assert!(l1.faces.iter().all(|f| f.len() == 4));
        closed_manifold(&l1);
        #[rustfmt::skip]
        matches_blender(&l1, &[[0.0, 0.0, 0.848544], [0.0, 0.0, 0.888889], [0.0, 0.319958, 0.772448], [0.0, 0.5, 0.735702],
            [0.0, 0.600011, 0.600011], [0.247922, 0.598537, 0.609568], [0.5, 0.52022, 0.52022]], TOL);
        let l2 = subdivide(&cyl, 2, true).unwrap();
        assert_eq!((l2.verts.len(), l2.faces.len()), (194, 192));
        #[rustfmt::skip]
        matches_blender(&l2, &[[0.0, 0.0, 0.848544], [0.0, 0.0, 0.888889], [0.0, 0.161529, 0.826634], [0.0, 0.29665, 0.81242],
            [0.0, 0.319958, 0.772448], [0.0, 0.470301, 0.698737], [0.0, 0.5, 0.735702], [0.0, 0.5221, 0.730678],
            [0.0, 0.600011, 0.600011], [0.101732, 0.572933, 0.676062], [0.149105, 0.316157, 0.785949],
            [0.159285, 0.384547, 0.78858], [0.247922, 0.598537, 0.609568], [0.29665, 0.574468, 0.574468],
            [0.301592, 0.33314, 0.728107], [0.316157, 0.450317, 0.661183], [0.36918, 0.36918, 0.730678],
            [0.406113, 0.549983, 0.572933], [0.5, 0.52022, 0.52022]], TOL);
        let p1 = subdivide(&cyl, 1, false).unwrap();
        #[rustfmt::skip]
        matches_blender(&p1, &[[0.0, 0.0, 0.926777], [0.0, 0.0, 1.0], [0.0, 0.353553, 0.853553], [0.0, 0.555556, 0.791258],
            [0.0, 0.65533, 0.65533], [0.265165, 0.640165, 0.75], [0.555556, 0.559504, 0.559504]], TOL);
    }

    #[test]
    fn fully_creased_cube_stays_a_cube() {
        let mut cube = prim::cube(2.0);
        cube.creases = cube.edge_list().into_iter().collect();
        let l2 = subdivide(&cube, 2, true).unwrap();
        #[rustfmt::skip]
        matches_blender(&l2, &[[0.0, 0.0, 1.0], [0.0, 0.5, 1.0], [0.0, 1.0, 1.0], [0.5, 0.5, 1.0], [0.5, 1.0, 1.0],
            [1.0, 1.0, 1.0]], TOL);
        // Every child of a creased edge stays creased: 12 edges × 4 pieces.
        assert_eq!(l2.creases.len(), 48);
        assert!((l2.signed_volume() - 8.0).abs() < 1e-9);
    }

    #[test]
    fn dart_ends_of_a_single_crease_match_blender() {
        // One creased edge on a cube: its two ends are darts. Blender puts them at the same
        // place at every level (it evaluates them three levels down).
        let mut cube = prim::cube(2.0);
        cube.creases.insert(ek(4, 5));
        for levels in [1, 2] {
            let s = subdivide(&cube, levels, true).unwrap();
            for (v, x) in [(4, -0.493068), (5, 0.493068)] {
                assert!(s.verts[v].distance(V3::new(x, -0.561156, 0.561156)) < TOL, "level {levels}: {}", s.verts[v]);
            }
        }
    }

    #[test]
    fn wire_chains_curve_like_blender() {
        // A chain of three wire edges from the cube's (1,1,1) corner: Blender bends it like a
        // crease (a cubic B-spline) and keeps its two ends where they are.
        let mut m = prim::cube(2.0);
        let c = [[1.5, 1.5, 1.5], [2.0, 1.5, 1.5], [2.5, 1.0, 1.5]].map(|p| m.add_vert(V3::from_array(p)));
        m.edges.extend([ek(6, c[0]), ek(c[0], c[1]), ek(c[1], c[2])]);
        let s = subdivide(&m, 1, true).unwrap();
        assert_eq!(s.edges.len(), 6);
        #[rustfmt::skip]
        let blender = [(6, [1.0, 1.0, 1.0]), (c[0], [1.5, 1.416667, 1.416667]), (c[1], [2.0, 1.416667, 1.5]),
            (c[2], [2.5, 1.0, 1.5])];
        for (v, p) in blender {
            assert!(s.verts[v].distance(V3::from_array(p)) < TOL, "vertex {v}: {}", s.verts[v]);
        }
        assert!(s.verts.iter().any(|v| v.distance(V3::new(1.25, 1.239583, 1.239583)) < TOL), "first edge point");
    }

    #[test]
    fn attributes_marks_wires_and_loose_verts_carry_over() {
        let mut m = prim::plane(2.0);
        m.faces[0].mat = 2;
        m.faces[0].smooth = true;
        m.faces[0].uv = vec![[0.0, 0.0].into(), [1.0, 0.0].into(), [1.0, 1.0].into(), [0.0, 1.0].into()];
        m.seams.insert(ek(m.faces[0].verts[0], m.faces[0].verts[1]));
        let w = m.add_vert(V3::new(0.0, 0.0, 3.0));
        m.edges.push(ek(0, w));
        let loose = m.add_vert(V3::new(5.0, 5.0, 5.0));
        let s = subdivide(&m, 2, true).unwrap();
        s.validate().unwrap();
        assert!(s.faces.iter().all(|f| f.mat == 2 && f.smooth && f.uv.len() == 4));
        assert_eq!(s.seams.len(), 4, "a seam splits into 4 pieces over two levels");
        assert_eq!(s.edges.len(), 4, "the wire edge is split twice");
        assert_eq!(s.verts[loose], m.verts[loose]);
        assert_eq!(s.verts[w], m.verts[w], "wire ends stay");
        // UVs follow the corners: the child at the first corner starts at the corner's UV.
        let first = s.faces.iter().find(|f| f.verts[0] == m.faces[0].verts[0]).unwrap();
        assert_eq!(first.uv[0], m.faces[0].uv[0]);
    }

    #[test]
    fn triangles_and_ngons_become_quads_and_too_many_faces_is_an_error() {
        let ico = prim::ico_sphere(1.0, 2);
        let s = subdivide(&ico, 1, true).unwrap();
        assert_eq!(s.faces.len(), 240);
        closed_manifold(&s);
        let err = subdivide(&prim::uv_sphere(1.0, 32, 16), 6, true).unwrap_err();
        assert!(err.contains("levels up to 5 fit"), "{err}");
        assert_eq!(subdivide(&ico, 0, true).unwrap(), ico);
    }
}
