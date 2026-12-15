//! Extrusion of faces, edges and vertices, and duplication.

use std::collections::{BTreeSet, HashMap};

use polyforge_mesh::{Edge, Face, Mesh, Sel, Topology, V3, ek};

use crate::{Offset, Result, util};

fn check_offset(o: Offset) -> Result<()> {
    match o {
        Offset::Normal(d) | Offset::Shell(d) => util::finite(d, "offset distance"),
        Offset::Vector(v) => util::finite_v(v, "offset vector"),
    }
}

/// Extrudes connected face regions: side faces are built along each region's boundary and
/// the region's faces move by `offset`. A region whose boundary is all open mesh edges (a lone
/// plane) keeps a flipped copy of itself as the bottom, so it becomes a closed solid, as in
/// Blender. Returns the moved cap faces.
pub fn extrude_region(m: &mut Mesh, faces: &[usize], offset: Offset) -> Result<Sel> {
    let faces = util::check_faces(m, faces, "extrude")?;
    check_offset(offset)?;
    let t = Topology::new(m);
    let regions = util::regions(&t, &faces);
    // Plan every region on the untouched mesh first, so an error leaves it unchanged.
    let mut plans = vec![];
    for region in regions {
        let inside: BTreeSet<usize> = region.iter().copied().collect();
        let rim = util::boundary(m, &t, &inside);
        let moves: HashMap<usize, V3> = match offset {
            Offset::Vector(d) => region_verts(m, &region).into_iter().map(|v| (v, d)).collect(),
            Offset::Normal(d) => {
                let n = util::region_normal(m, &region);
                if n == V3::ZERO && d != 0.0 {
                    return Err(format!(
                        "extrude: the normals of faces {region:?} cancel out (a closed or symmetric region), so there is no \
                         normal to move along; pass Offset::Vector or Offset::Shell"
                    ));
                }
                region_verts(m, &region).into_iter().map(|v| (v, n * d)).collect()
            }
            Offset::Shell(d) => util::shell_dirs(m, &region).into_iter().map(|(v, n)| (v, n * d)).collect(),
        };
        // Blender keeps the original faces when nothing else borders the region.
        let keep = !rim.is_empty() && rim.iter().all(|&(a, b, _)| t.edge_faces[t.edge(a, b).unwrap()].len() == 1);
        plans.push((region, inside, rim, moves, keep));
    }
    let orig = m.verts.clone();
    let mut caps = vec![];
    for (region, inside, rim, moves, keep) in plans {
        let shift = |v: usize| moves.get(&v).copied().unwrap_or(V3::ZERO);
        let all = region_verts(m, &region);
        let copied: BTreeSet<usize> = if keep { all.clone() } else { rim.iter().flat_map(|&(a, b, _)| [a, b]).collect() };
        let (group, owner) = util::corner_groups(&t, &inside, &copied);
        let copies: Vec<usize> = owner.iter().map(|&v| m.add_vert(orig[v] + shift(v))).collect();
        if keep {
            for &f in &region {
                let mut bottom = m.faces[f].clone();
                bottom.reverse();
                m.faces.push(bottom);
            }
        }
        for &f in &region {
            for v in m.faces[f].verts.iter_mut() {
                if let Some(&g) = group.get(&(*v, f)) {
                    *v = copies[g];
                }
            }
        }
        for &v in all.difference(&copied) {
            m.verts[v] = orig[v] + shift(v);
        }
        for &(a, b, f) in &rim {
            let (ca, cb) = (copies[group[&(a, f)]], copies[group[&(b, f)]]);
            m.add_face_like(vec![a, b, cb, ca], f);
        }
        caps.extend(region);
    }
    Ok(Sel::from_faces(m, caps))
}

/// Distinct vertices of the faces.
fn region_verts(m: &Mesh, faces: &[usize]) -> BTreeSet<usize> {
    faces.iter().flat_map(|&f| m.faces[f].verts.iter().copied()).collect()
}

/// Extrudes every face on its own along its normal (or `offset`'s vector); the original
/// faces move. Returns the moved faces.
pub fn extrude_individual(m: &mut Mesh, faces: &[usize], offset: Offset) -> Result<Sel> {
    let faces = util::check_faces(m, faces, "extrude_individual")?;
    check_offset(offset)?;
    let mut moves = Vec::with_capacity(faces.len());
    for &f in &faces {
        moves.push(match offset {
            Offset::Vector(v) => v,
            Offset::Normal(d) | Offset::Shell(d) => {
                let n = m.face_normal(f);
                if n == V3::ZERO && d != 0.0 {
                    return Err(format!("extrude_individual: face {f} has no area, so no normal; pass Offset::Vector"));
                }
                n * d
            }
        });
    }
    for (&f, d) in faces.iter().zip(moves) {
        let ring = m.faces[f].verts.clone();
        let copies: Vec<usize> = ring.iter().map(|&v| m.add_vert(m.verts[v] + d)).collect();
        for i in 0..ring.len() {
            let j = (i + 1) % ring.len();
            m.add_face_like(vec![ring[i], ring[j], copies[j], copies[i]], f);
        }
        m.faces[f].verts = copies;
    }
    Ok(Sel::from_faces(m, faces))
}

/// Extrudes edges into quads whose far side is a copy of the edges moved by `offset` (copies
/// are shared where edges share a vertex). Each quad is wound to agree with a face already
/// on its edge. Returns the new edges.
pub fn extrude_edges(m: &mut Mesh, edges: &[Edge], offset: V3) -> Result<Sel> {
    util::finite_v(offset, "offset")?;
    let t = Topology::new(m);
    let edges = util::check_edges(m, &t, edges, "extrude_edges")?;
    let mut copy: HashMap<usize, usize> = HashMap::new();
    let mut out = vec![];
    for &[a, b] in &edges {
        let [ca, cb] = [a, b].map(|v| *copy.entry(v).or_insert_with(|| m.add_vert(m.verts[v] + offset)));
        let fs = &t.edge_faces[t.edge(a, b).unwrap()];
        let quad = if fs.iter().any(|&f| util::runs(m, f, a, b)) { vec![b, a, ca, cb] } else { vec![a, b, cb, ca] };
        match fs.first() {
            Some(&f) => m.add_face_like(quad, f),
            None => m.add_face(quad),
        };
        out.push(ek(ca, cb));
    }
    m.tidy_wire_edges();
    Ok(Sel::from_edges(m, out))
}

/// Extrudes vertices into wire edges ending at copies moved by `offset`. Returns the new
/// vertices.
pub fn extrude_verts(m: &mut Mesh, verts: &[usize], offset: V3) -> Result<Sel> {
    util::finite_v(offset, "offset")?;
    let verts = util::check_verts(m, verts, "extrude_verts")?;
    let mut out = vec![];
    for v in verts {
        let c = m.add_vert(m.verts[v] + offset);
        m.edges.push(ek(v, c));
        out.push(c);
    }
    Ok(Sel::from_verts(m, out))
}

/// Copies the selected faces, the selected wire edges (edges no face uses) and the selected
/// loose vertices (Shift+D), with their UVs, materials and edge marks. Returns the copies.
pub fn duplicate(m: &mut Mesh, sel: &Sel) -> Result<Sel> {
    let (nv, nf) = (m.verts.len(), m.faces.len());
    if let Some(&f) = sel.faces.iter().find(|&&f| f >= nf) {
        return Err(format!("duplicate: face {f} does not exist; the mesh has {nf} faces"));
    }
    if let Some(v) = sel.verts.iter().chain(sel.edges.iter().flatten()).find(|&&v| v >= nv) {
        return Err(format!("duplicate: vertex {v} does not exist; the mesh has {nv} vertices"));
    }
    let wires: BTreeSet<Edge> = m.edges.iter().copied().collect();
    let used: BTreeSet<usize> = m.faces.iter().flat_map(|f| f.verts.iter().copied()).chain(m.edges.iter().flatten().copied()).collect();
    let faces: BTreeSet<usize> = sel.faces.iter().copied().collect();
    let edges: BTreeSet<Edge> = sel.edges.iter().map(|e| ek(e[0], e[1])).filter(|e| wires.contains(e)).collect();
    let loose: BTreeSet<usize> = sel.verts.iter().copied().filter(|v| !used.contains(v)).collect();
    if faces.is_empty() && edges.is_empty() && loose.is_empty() {
        return Err("nothing to duplicate: pass faces, wire edges (edges no face uses) or loose vertices".into());
    }
    let mut map: HashMap<usize, usize> = HashMap::new();
    let mut dup = |m: &mut Mesh, v: usize| *map.entry(v).or_insert_with(|| m.add_vert(m.verts[v]));
    let mut copied_edges: BTreeSet<Edge> = edges.clone();
    for &f in &faces {
        let mut face: Face = m.faces[f].clone();
        copied_edges.extend(face.edges().map(|(a, b)| ek(a, b)));
        face.verts = face.verts.iter().map(|&v| dup(m, v)).collect();
        m.faces.push(face);
    }
    for e in &edges {
        let e = ek(dup(m, e[0]), dup(m, e[1]));
        m.edges.push(e);
    }
    for &v in &loose {
        dup(m, v);
    }
    let map = map;
    let shift = |e: &Edge| ek(map[&e[0]], map[&e[1]]);
    for marks in [&mut m.sharp, &mut m.seams, &mut m.creases] {
        let add: Vec<Edge> = marks.iter().filter(|e| copied_edges.contains(*e)).map(shift).collect();
        marks.extend(add);
    }
    Ok(Sel::from_verts(m, map.into_values()))
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::{V2, prim};

    use super::*;
    use crate::util::testing::*;

    fn top(m: &Mesh) -> Vec<usize> {
        (0..m.faces.len()).filter(|&f| m.face_normal(f).z > 0.9).collect()
    }

    #[test]
    fn region_on_cube_top_matches_blender() {
        let mut m = prim::cube(2.0);
        let t = top(&m);
        let s = extrude_region(&mut m, &t, Offset::Normal(1.0)).unwrap();
        assert_eq!(counts(&m), (12, 20, 10));
        assert_closed(&m);
        assert!(near(m.signed_volume(), 12.0));
        assert_eq!(s.faces.len(), 1);
        assert!(m.face_points(s.faces[0]).iter().all(|p| near(p.z, 2.0)));
    }

    #[test]
    fn lone_plane_becomes_a_closed_box() {
        let mut m = prim::plane(2.0);
        let s = extrude_region(&mut m, &[0], Offset::Normal(1.0)).unwrap();
        assert_eq!(counts(&m), (8, 12, 6), "Blender keeps the bottom, flipped");
        assert_closed(&m);
        assert!(near(m.signed_volume(), 4.0));
        assert!(m.face_normal(s.faces[0]).z > 0.99);
    }

    #[test]
    fn region_inside_a_grid_moves_its_faces() {
        // 3x3 grid, extrude the four quads of one corner: the shared interior vertex just moves.
        let mut m = prim::grid(3, 3, 3.0);
        let corner: Vec<usize> = (0..9).filter(|&f| m.face_center(f).x < 0.0 && m.face_center(f).y < 0.0).collect();
        assert_eq!(corner.len(), 1);
        let block: Vec<usize> = (0..9).filter(|&f| m.face_center(f).x < 0.6 && m.face_center(f).y < 0.6).collect();
        assert_eq!(block.len(), 4);
        extrude_region(&mut m, &block, Offset::Vector(V3::Z)).unwrap();
        // 16 + 8 boundary copies (the centre of the block moves), 9 + 8 side faces.
        assert_eq!(counts(&m).0, 24);
        assert_eq!(m.faces.len(), 17);
        m.validate().unwrap();
        assert_consistent(&m);
        let t = Topology::new(&m);
        assert!(t.edge_faces.iter().all(|f| f.len() <= 2));
    }

    #[test]
    fn shell_keeps_a_cube_corner_region_parallel() {
        // Extrude three faces meeting at a corner along their normals by 0.5.
        let mut m = prim::cube(2.0);
        let three: Vec<usize> = (0..6).filter(|&f| m.face_center(f).max_element() > 0.9).collect();
        assert_eq!(three.len(), 3);
        extrude_region(&mut m, &three, Offset::Shell(0.5)).unwrap();
        m.validate().unwrap();
        assert!(has_vert(&m, V3::splat(1.5)), "the corner moves by 0.5 along each face normal");
        assert!(has_vert(&m, V3::new(1.5, 1.5, -1.0)));
        assert_closed(&m);
    }

    #[test]
    fn zero_region_normal_is_an_error() {
        let mut m = prim::cube(2.0);
        let before = m.clone();
        let err = extrude_region(&mut m, &[0, 1, 2, 3, 4, 5], Offset::Normal(1.0)).unwrap_err();
        assert!(err.contains("cancel out"), "{err}");
        assert_eq!(m, before);
        // Moving a whole closed mesh by a vector just moves it.
        extrude_region(&mut m, &[0, 1, 2, 3, 4, 5], Offset::Vector(V3::X)).unwrap();
        assert_eq!(counts(&m), (8, 12, 6));
        assert!(has_vert(&m, V3::new(2.0, 1.0, 1.0)));
    }

    #[test]
    fn individual_faces_match_blender() {
        let mut m = prim::cube(2.0);
        let t = top(&m);
        extrude_individual(&mut m, &t, Offset::Normal(1.0)).unwrap();
        assert_eq!(counts(&m), (12, 20, 10));
        assert_closed(&m);
        let mut g = prim::grid(2, 2, 2.0);
        let s = extrude_individual(&mut g, &[0, 1, 2, 3], Offset::Normal(1.0)).unwrap();
        assert_eq!(counts(&g), (25, 44, 20));
        g.validate().unwrap();
        assert_consistent(&g);
        assert!(s.faces.iter().all(|&f| g.face_center(f).z > 0.99));
    }

    #[test]
    fn edges_extrude_into_quads_wound_with_their_face() {
        let mut m = prim::plane(2.0);
        let s = extrude_edges(&mut m, &[[0, 1]], V3::new(0.0, -1.0, 0.0)).unwrap();
        assert_eq!(counts(&m), (6, 7, 2));
        m.validate().unwrap();
        assert_consistent(&m);
        assert_eq!(s.edges.len(), 1);
        assert!(m.face_normal(1).z > 0.99, "the new quad continues the plane");
        // A wire edge extrudes into a face and stops being a wire edge.
        let mut w = Mesh { verts: vec![V3::ZERO, V3::X], edges: vec![[0, 1]], ..Default::default() };
        extrude_edges(&mut w, &[[1, 0]], V3::Z).unwrap();
        assert_eq!(counts(&w), (4, 4, 1));
        assert!(w.edges.is_empty());
        assert!(extrude_edges(&mut w, &[[0, 3]], V3::Z).unwrap_err().contains("not an edge"));
    }

    #[test]
    fn verts_extrude_into_wire_edges() {
        let mut m = prim::plane(2.0);
        let s = extrude_verts(&mut m, &[0, 3], V3::Z).unwrap();
        assert_eq!(counts(&m), (6, 6, 1));
        assert_eq!(s.verts, vec![4, 5]);
        assert!(near(m.verts[5].z, 1.0));
        m.validate().unwrap();
        assert!(extrude_verts(&mut m, &[], V3::Z).unwrap_err().starts_with("nothing to"));
    }

    #[test]
    fn duplicate_copies_faces_wires_and_loose_verts() {
        let mut m = prim::cube(2.0);
        m.faces[1].uv = vec![V2::ZERO, V2::X, V2::ONE, V2::Y];
        m.sharp.insert(ek(4, 5));
        m.edges.push(ek(0, 8));
        m.verts.push(V3::splat(3.0)); // 8, a wire end
        m.verts.push(V3::splat(4.0)); // 9, loose
        let all = Sel::all(&m);
        let s = duplicate(&mut m, &all).unwrap();
        assert_eq!(counts(&m), (20, 26, 12));
        assert_eq!(s.faces.len(), 6);
        assert_eq!(s.verts.len(), 10);
        assert_eq!(m.sharp.len(), 2);
        assert_eq!(m.faces[7].uv.len(), 4);
        m.validate().unwrap();
        assert!(duplicate(&mut m, &Sel::default()).unwrap_err().starts_with("nothing to"));
    }
}
