//! Spin (lathe and screw): sweeping a selection around an axis.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::f64::consts::TAU;

use polyforge_mesh::{Edge, Mesh, Quat, Sel, Topology, V3, ek, geom, topo};

use crate::{Result, util};

/// Where a spin puts step `i` of a point, and which points stay single on the axis.
struct Sweep {
    center: V3,
    dir: V3,
    angle: f64,
    steps: usize,
    advance: f64,
    tol: f64,
}

impl Sweep {
    fn at(&self, i: usize, p: V3) -> V3 {
        let s = i as f64 / self.steps as f64;
        self.center + Quat::from_axis_angle(self.dir, self.angle * s) * (p - self.center) + self.dir * (self.advance * self.angle.abs() / TAU * s)
    }

    /// On the axis, where turning does not move a point (only without advance).
    fn fixed(&self, p: V3) -> bool {
        let d = p - self.center;
        self.advance == 0.0 && (d - self.dir * d.dot(self.dir)).length() <= self.tol
    }

    /// A whole turn that ends where it started.
    fn closes(&self) -> bool {
        self.advance == 0.0 && (self.angle.abs() - TAU).abs() < 1e-9
    }
}

/// Spins (lathes) the selection around the axis through `center`: faces sweep into solids,
/// edges into surfaces, lone vertices into wire arcs. `angle` in radians over `steps` copies;
/// `advance` moves each full turn along the axis (a screw); like Blender, a negative angle
/// turns the other way (a left-hand thread) but still advances along +axis. A closed 360° spin with no
/// advance welds its ends (faces only when they stand free of the rest of the mesh), and
/// points on the axis stay single, so the faces there become triangles (Blender keeps
/// duplicates). Returns the last copy.
pub fn spin(m: &mut Mesh, sel: &Sel, center: V3, axis: V3, angle: f64, steps: usize, advance: f64) -> Result<Sel> {
    util::finite_v(center, "center")?;
    util::finite_v(axis, "axis")?;
    util::finite(angle, "angle")?;
    util::finite(advance, "advance")?;
    util::count(steps, "steps", util::MAX_STEPS)?;
    let dir = axis.normalize_or_zero();
    if dir == V3::ZERO {
        return Err("spin: axis must not be the zero vector; pass the direction to spin around, e.g. [0, 0, 1]".into());
    }
    if angle == 0.0 {
        return Err("spin: angle must not be 0; pass it in radians, e.g. 6.283185 for a full turn".into());
    }
    if sel.is_empty() {
        return Err("nothing to spin: pass faces, edges or vertices in the selection".into());
    }
    if let Some(v) = sel.verts.iter().find(|&&v| v >= m.verts.len()) {
        return Err(format!("spin: vertex {v} does not exist; the mesh has {} vertices", m.verts.len()));
    }
    let t = Topology::new(m);
    let scale = m.bbox().map_or(1.0, |(lo, hi)| (hi - lo).length().max(1.0));
    let sweep = Sweep { center, dir, angle, steps, advance, tol: 1e-9 * scale };
    if sel.faces.is_empty() {
        let edges = if sel.edges.is_empty() { vec![] } else { util::check_edges(m, &t, &sel.edges, "spin")? };
        Ok(spin_edges(m, &sel.verts, &edges, &sweep))
    } else {
        let faces = util::check_faces(m, &sel.faces, "spin")?;
        Ok(spin_faces(m, &t, &faces, &sweep))
    }
}

/// Faces sweep as a repeated region extrusion. Faces standing free leave a start cap behind
/// (a whole turn joins them into a ring instead); the solid is turned outward.
fn spin_faces(m: &mut Mesh, t: &Topology, region: &[usize], sw: &Sweep) -> Sel {
    let inside: BTreeSet<usize> = region.iter().copied().collect();
    let rim = util::boundary(m, t, &inside);
    let free = !rim.is_empty() && rim.iter().all(|&(a, b, _)| t.edge(a, b).is_some_and(|e| t.edge_faces[e].len() == 1));
    // shortcut: only free-standing faces close a full turn; attached faces end on top of
    // their start, weld that seam if a full-turn spin of attached faces is needed.
    let join = free && sw.closes();
    let rim_verts: BTreeSet<usize> = rim.iter().flat_map(|&(a, b, _)| [a, b]).collect();
    let (group, owner) = util::corner_groups(t, &inside, &rim_verts);
    let all: BTreeSet<usize> = region.iter().flat_map(|&f| m.faces[f].verts.iter().copied()).collect();
    let interior: Vec<usize> = all.difference(&rim_verts).copied().collect();
    let orig = m.verts.clone();
    let f0 = m.faces.len();
    if free && !join {
        for &f in region {
            let mut cap = m.faces[f].clone();
            cap.reverse();
            m.faces.push(cap);
        }
    }
    let mut prev = owner.clone();
    for i in 1..=sw.steps {
        let cur: Vec<usize> = owner
            .iter()
            .zip(&prev)
            .map(|(&v, &p)| {
                if sw.fixed(orig[v]) {
                    p
                } else if join && i == sw.steps {
                    v
                } else {
                    m.add_vert(sw.at(i, orig[v]))
                }
            })
            .collect();
        for &(a, b, f) in &rim {
            let (ga, gb) = (group[&(a, f)], group[&(b, f)]);
            if let Some(ring) = polygon(vec![prev[ga], prev[gb], cur[gb], cur[ga]]) {
                m.add_face_like(ring, f);
            }
        }
        prev = cur;
    }
    // The faces themselves end on the last copy.
    let moved: HashMap<usize, usize> = if free && !join {
        interior.iter().map(|&v| (v, if sw.fixed(orig[v]) { v } else { m.add_vert(sw.at(sw.steps, orig[v])) })).collect()
    } else {
        interior.iter().for_each(|&v| m.verts[v] = sw.at(sw.steps, orig[v]));
        HashMap::new()
    };
    for &f in region {
        for v in m.faces[f].verts.iter_mut() {
            if let Some(&g) = group.get(&(*v, f)) {
                *v = prev[g];
            } else if let Some(&c) = moved.get(v) {
                *v = c;
            }
        }
    }
    let n = m.faces.len();
    let (solid, out): (Vec<usize>, Sel) = if join {
        let (fmap, vmap) = util::drop_faces_and_orphans(m, region, &interior);
        let seam = rim.iter().map(|&(a, b, _)| ek(vmap[a].unwrap_or(a), vmap[b].unwrap_or(b))).collect::<Vec<_>>();
        ((f0..n).filter_map(|f| fmap[f]).collect(), Sel::from_edges(m, seam))
    } else {
        (region.iter().copied().chain(f0..n).collect(), Sel::from_faces(m, region.iter().copied()))
    };
    if free && volume(m, &solid) < 0.0 {
        solid.iter().for_each(|&f| m.faces[f].reverse());
    }
    out
}

/// Edges sweep into a face per step, wound to agree with faces already on them (or facing
/// away from the axis); lone vertices sweep into wire arcs.
fn spin_edges(m: &mut Mesh, verts: &[usize], edges: &[Edge], sw: &Sweep) -> Sel {
    let on_edges: BTreeSet<usize> = edges.iter().flatten().copied().collect();
    let loose: Vec<usize> = verts.iter().copied().filter(|v| !on_edges.contains(v)).collect();
    let orig = m.verts.clone();
    let mut col: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for &v in on_edges.iter().chain(&loose) {
        let copies = (0..=sw.steps)
            .map(|i| if i == 0 || sw.fixed(orig[v]) || (sw.closes() && i == sw.steps) { v } else { m.add_vert(sw.at(i, orig[v])) })
            .collect();
        col.insert(v, copies);
    }
    let chains = topo::edge_chains(edges);
    let directed: Vec<(usize, usize)> = chains
        .iter()
        .flat_map(|(c, closed)| {
            let k = c.len();
            (0..if *closed { k } else { k - 1 }).map(move |i| (c[i], c[(i + 1) % k]))
        })
        .collect();
    let mut rings: Vec<(Vec<usize>, Edge)> = vec![];
    for i in 1..=sw.steps {
        for &(a, b) in &directed {
            if let Some(ring) = polygon(vec![col[&a][i - 1], col[&b][i - 1], col[&b][i], col[&a][i]]) {
                rings.push((ring, ek(a, b)));
            }
        }
    }
    let used: HashSet<(usize, usize)> = m.faces.iter().flat_map(|f| f.edges()).collect();
    let mut votes: f64 = directed
        .iter()
        .map(|&(a, b)| {
            if used.contains(&(a, b)) {
                -1.0
            } else if used.contains(&(b, a)) {
                1.0
            } else {
                0.0
            }
        })
        .sum();
    if votes == 0.0 {
        votes = rings
            .iter()
            .map(|(r, _)| {
                let ps: Vec<V3> = r.iter().map(|&v| m.verts[v]).collect();
                let c = geom::centroid(&ps) - sw.center;
                geom::polygon_normal(&ps).dot(c - sw.dir * c.dot(sw.dir))
            })
            .sum();
    }
    let like: HashMap<Edge, usize> = m
        .faces
        .iter()
        .enumerate()
        .flat_map(|(f, face)| face.edges().map(move |(a, b)| (ek(a, b), f)))
        .filter(|(e, _)| on_edges.contains(&e[0]))
        .collect();
    for (mut ring, e) in rings {
        if votes < 0.0 {
            ring.reverse();
        }
        match like.get(&e) {
            Some(&f) => m.add_face_like(ring, f),
            None => m.add_face(ring),
        };
    }
    for &v in &loose {
        m.edges.extend(col[&v].windows(2).filter(|w| w[0] != w[1]).map(|w| ek(w[0], w[1])));
    }
    m.tidy_wire_edges();
    let mut out = Sel::from_edges(m, directed.iter().map(|&(a, b)| ek(col[&a][sw.steps], col[&b][sw.steps])));
    out.verts.extend(loose.iter().map(|v| col[v][sw.steps]));
    out.verts.sort_unstable();
    out.verts.dedup();
    out
}

/// The ring without repeated corners (points that stayed on the axis), if it is still a face.
fn polygon(mut ring: Vec<usize>) -> Option<Vec<usize>> {
    ring.dedup();
    if ring.len() > 1 && ring[0] == ring[ring.len() - 1] {
        ring.pop();
    }
    (ring.len() >= 3).then_some(ring)
}

/// Signed volume enclosed by some of the faces.
fn volume(m: &Mesh, faces: &[usize]) -> f64 {
    faces
        .iter()
        .map(|&f| {
            let p = m.face_points(f);
            geom::triangulate(&p).iter().map(|t| p[t[0]].dot(p[t[1]].cross(p[t[2]])) / 6.0).sum::<f64>()
        })
        .sum()
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use polyforge_mesh::prim;

    use super::*;
    use crate::util::testing::*;

    /// Blender's test profile in the XZ plane: two points on the Z axis, two off it.
    fn profile() -> Mesh {
        let mut m = Mesh::new();
        for p in [V3::ZERO, V3::new(1.0, 0.0, 0.2), V3::new(1.0, 0.0, 1.0), V3::new(0.0, 0.0, 1.2)] {
            m.add_vert(p);
        }
        m.edges = vec![[0, 1], [1, 2], [2, 3]];
        m
    }

    fn lone_square() -> Mesh {
        Mesh::from_faces(
            vec![V3::new(1.0, 0.0, 0.0), V3::new(2.0, 0.0, 0.0), V3::new(2.0, 0.0, 1.0), V3::new(1.0, 0.0, 1.0)],
            vec![vec![0, 1, 2, 3]],
        )
    }

    #[test]
    fn full_lathe_closes_without_duplicates_on_the_axis() {
        let mut m = profile();
        let sel = Sel::from_verts(&m, 0..4);
        let last = spin(&mut m, &sel, V3::ZERO, V3::Z, 2.0 * PI, 8, 0.0).unwrap();
        // Blender: 32, 56, 24 (it keeps a copy of each axis point per step).
        assert_eq!(counts(&m), (18, 40, 24));
        assert_closed(&m);
        assert!(m.signed_volume() > 0.0, "normals face outwards");
        assert!((0..m.faces.len()).all(|f| m.face_area(f) > 1e-6));
        assert_eq!(last.edges.len(), 3, "the last copy is the profile itself");
        assert!(m.edges.is_empty());
    }

    #[test]
    fn partial_lathe_matches_blender_faces() {
        let mut m = profile();
        let sel = Sel::from_verts(&m, 0..4);
        let last = spin(&mut m, &sel, V3::ZERO, V3::Z, FRAC_PI_2, 4, 0.0).unwrap();
        assert_eq!(counts(&m), (12, 23, 12)); // Blender: 20, 31, 12
        m.validate().unwrap();
        assert_consistent(&m);
        assert!(last.verts.iter().all(|&v| near(m.verts[v].x, 0.0)), "the last copy lies in the YZ plane");
    }

    #[test]
    fn face_spins_into_a_solid_like_blender() {
        let mut m = lone_square();
        let sel = Sel::from_faces(&m, [0]);
        let last = spin(&mut m, &sel, V3::ZERO, V3::Z, FRAC_PI_2, 4, 0.0).unwrap();
        assert_eq!(counts(&m), (20, 36, 18));
        assert_closed(&m);
        assert!(m.signed_volume() > 0.0);
        assert_eq!(last.faces, vec![0]);
        assert!(m.face_points(0).iter().all(|p| near(p.x, 0.0) && p.y > 0.9));
        // Turning the other way flips nothing inside out.
        let mut m = lone_square();
        let sel = Sel::from_faces(&m, [0]);
        spin(&mut m, &sel, V3::ZERO, V3::Z, -FRAC_PI_2, 4, 0.0).unwrap();
        assert_closed(&m);
        assert!(m.signed_volume() > 0.0);
    }

    #[test]
    fn full_turn_of_a_face_makes_a_clean_torus() {
        let mut m = lone_square();
        let sel = Sel::from_faces(&m, [0]);
        let seam = spin(&mut m, &sel, V3::ZERO, V3::Z, TAU, 8, 0.0).unwrap();
        assert_eq!(counts(&m), (32, 64, 32)); // Blender keeps the 8 step faces inside: 32, 64, 40
        assert_closed(&m);
        assert!(m.signed_volume() > 0.0);
        assert_eq!(seam.edges.len(), 4);
    }

    #[test]
    fn spinning_faces_of_a_mesh_extrudes_them_around() {
        // The +X face of a cube, a quarter turn about a vertical axis beyond it.
        let mut m = prim::cube(2.0);
        let f = (0..6).find(|&f| m.face_normal(f).x > 0.9).unwrap();
        let sel = Sel::from_faces(&m, [f]);
        let last = spin(&mut m, &sel, V3::new(1.0, 2.0, 0.0), V3::Z, FRAC_PI_2, 3, 0.0).unwrap();
        assert_eq!(counts(&m), (20, 36, 18));
        assert_closed(&m);
        assert!(m.signed_volume() > 8.0);
        assert!(m.face_normal(last.faces[0]).y > 0.99);
    }

    #[test]
    fn screw_moves_along_the_axis() {
        let mut m = Mesh::new();
        m.add_vert(V3::X);
        let sel = Sel::from_verts(&m, [0]);
        let end = spin(&mut m, &sel, V3::ZERO, V3::Z, 2.0 * TAU, 16, 1.0).unwrap();
        assert_eq!(counts(&m), (17, 16, 0));
        let p = m.verts[end.verts[0]];
        assert!(p.distance(V3::new(1.0, 0.0, 2.0)) < 1e-9, "two turns climb two units: {p}");
        m.validate().unwrap();
        // A negative angle winds the other way (left-hand) and still climbs, as in Blender.
        let mut m = Mesh::new();
        m.add_vert(V3::X);
        let end = spin(&mut m, &sel, V3::ZERO, V3::Z, -0.25 * TAU, 4, 1.0).unwrap();
        let p = m.verts[end.verts[0]];
        assert!(p.distance(V3::new(0.0, -1.0, 0.25)) < 1e-9, "a quarter turn clockwise climbs a quarter: {p}");
    }

    #[test]
    fn bad_spins_are_explained() {
        let mut m = profile();
        let sel = Sel::from_verts(&m, 0..4);
        assert!(spin(&mut m, &sel, V3::ZERO, V3::ZERO, PI, 4, 0.0).unwrap_err().contains("axis"));
        assert!(spin(&mut m, &sel, V3::ZERO, V3::Z, 0.0, 4, 0.0).unwrap_err().contains("angle"));
        assert!(spin(&mut m, &sel, V3::ZERO, V3::Z, PI, 0, 0.0).is_err());
        assert!(spin(&mut m, &Sel::default(), V3::ZERO, V3::Z, PI, 4, 0.0).unwrap_err().starts_with("nothing to spin"));
        let bad = Sel { verts: vec![9], edges: vec![], faces: vec![] };
        assert!(spin(&mut m, &bad, V3::ZERO, V3::Z, PI, 4, 0.0).unwrap_err().contains("does not exist"));
        assert_eq!(m, profile());
    }
}
