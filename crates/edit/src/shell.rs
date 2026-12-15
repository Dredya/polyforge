//! Thickening faces: solidify and wireframe.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use polyforge_mesh::{Edge, Mesh, Sel, Topology, V3, ek};

use crate::{Result, util};

/// Gives faces thickness: a shell offset along the normals, joined to them by rim faces at
/// open boundaries. `offset` -1 grows inwards, 0 centred, +1 outwards (Blender's modifier;
/// a negative thickness grows the other way). The thickness stays even at corners. Rims run along every edge where the faces end, as in
/// Blender, so faces still attached to others there meet them in three-face edges.
/// Returns the whole solidified part.
pub fn solidify(m: &mut Mesh, faces: &[usize], thickness: f64, offset: f64, rim: bool) -> Result<Sel> {
    util::finite(thickness, "thickness")?;
    util::finite(offset, "offset")?;
    if thickness == 0.0 {
        return Err("solidify: thickness must not be 0".into());
    }
    // A negative thickness grows the other way, as in Blender.
    let (thickness, offset) = if thickness < 0.0 { (-thickness, -offset) } else { (thickness, offset) };
    let faces = util::check_faces(m, faces, "solidify")?;
    let t = Topology::new(m);
    let inside: BTreeSet<usize> = faces.iter().copied().collect();
    let rims = if rim { util::boundary(m, &t, &inside) } else { vec![] };
    let dirs = util::shell_dirs(m, &faces);
    let verts: BTreeSet<usize> = faces.iter().flat_map(|&f| m.faces[f].verts.iter().copied()).collect();
    let own_edges: BTreeSet<Edge> = faces.iter().flat_map(|&f| m.faces[f].edges().map(|(a, b)| ek(a, b))).collect();
    let (up, down) = (thickness * (1.0 + offset) / 2.0, thickness * (1.0 - offset) / 2.0);
    let mut back = HashMap::new();
    for &v in &verts {
        let (p, n) = (m.verts[v], dirs.get(&v).copied().unwrap_or(V3::ZERO));
        back.insert(v, m.add_vert(p - n * down));
        m.verts[v] = p + n * up;
    }
    let mut out = faces.clone();
    for &f in &faces {
        let mut face = m.faces[f].clone();
        face.verts.iter_mut().for_each(|v| *v = back[v]);
        face.reverse();
        m.faces.push(face);
        out.push(m.faces.len() - 1);
    }
    for &(a, b, f) in &rims {
        out.push(m.add_face_like(vec![b, a, back[&a], back[&b]], f));
    }
    for marks in [&mut m.sharp, &mut m.seams, &mut m.creases] {
        let copies: Vec<Edge> = marks.intersection(&own_edges).map(|e| ek(back[&e[0]], back[&e[1]])).collect();
        marks.extend(copies);
    }
    Ok(Sel::from_faces(m, out))
}

/// Replaces faces with a frame of beams `thickness` thick along their edges (Blender's
/// Wireframe with even offset and boundary): each beam is a four-sided tube through the
/// points half the thickness above and below its vertices and the faces' corners inset by
/// half the thickness; along open edges a point outside the boundary closes it. Returns the
/// frame faces.
pub fn wireframe(m: &mut Mesh, faces: &[usize], thickness: f64) -> Result<Sel> {
    util::finite(thickness, "thickness")?;
    if thickness <= 0.0 {
        return Err(format!("wireframe: thickness must be more than 0, got {thickness}"));
    }
    let faces = util::check_faces(m, faces, "wireframe")?;
    let t = Topology::new(m);
    let h = thickness / 2.0;
    let inside: BTreeSet<usize> = faces.iter().copied().collect();
    let verts: Vec<usize> = faces.iter().flat_map(|&f| m.faces[f].verts.iter().copied()).collect::<BTreeSet<_>>().into_iter().collect();
    let normals = util::shell_dirs(m, &faces);
    let (mut above, mut below) = (HashMap::new(), HashMap::new());
    for &v in &verts {
        let (p, n) = (m.verts[v], normals.get(&v).map_or(V3::ZERO, |d| d.normalize_or_zero()));
        above.insert(v, m.add_vert(p + n * h));
        below.insert(v, m.add_vert(p - n * h));
    }
    let mut rings = vec![];
    for &f in &faces {
        let vs = m.faces[f].verts.clone();
        let (k, nf) = (vs.len(), m.face_normal(f));
        let corners: Vec<usize> = (0..k)
            .map(|i| {
                let (p, c, x) = (m.verts[vs[(i + k - 1) % k]], m.verts[vs[i]], m.verts[vs[(i + 1) % k]]);
                m.add_vert(c + util::miter(util::inward(nf, p, c), util::inward(nf, c, x)) * h)
            })
            .collect();
        for i in 0..k {
            let (a, b, j) = (vs[i], vs[(i + 1) % k], (i + 1) % k);
            rings.push((vec![above[&a], above[&b], corners[j], corners[i]], f));
            rings.push((vec![corners[i], corners[j], below[&b], below[&a]], f));
        }
    }
    // Along open edges a point outside each boundary corner closes the beams.
    let rim = util::boundary(m, &t, &inside);
    // shortcut: one outside point per vertex, so a boundary that touches itself at a vertex
    // (a bow-tie) gets one squeezed corner; pair corners through the fan if that matters.
    let mut sides: BTreeMap<usize, (Option<V3>, Option<V3>)> = BTreeMap::new();
    for &(a, b, f) in &rim {
        let d = -util::inward(m.face_normal(f), m.verts[a], m.verts[b]);
        sides.entry(b).or_default().0 = Some(d);
        sides.entry(a).or_default().1 = Some(d);
    }
    let outside: HashMap<usize, usize> = sides
        .into_iter()
        .map(|(v, (d_in, d_out))| {
            let (d_in, d_out) = (d_in.or(d_out).unwrap_or(V3::ZERO), d_out.or(d_in).unwrap_or(V3::ZERO));
            (v, m.add_vert(m.verts[v] + util::miter(d_in, d_out) * h))
        })
        .collect();
    for &(a, b, f) in &rim {
        rings.push((vec![below[&a], below[&b], outside[&b], outside[&a]], f));
        rings.push((vec![outside[&a], outside[&b], above[&b], above[&a]], f));
    }
    let n0 = m.faces.len();
    for (ring, f) in rings {
        m.add_face_like(ring, f);
    }
    let n1 = m.faces.len();
    let (fmap, _) = util::drop_faces_and_orphans(m, &faces, &verts);
    Ok(Sel::from_faces(m, (n0..n1).filter_map(|f| fmap[f])))
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim;

    use super::*;
    use crate::util::testing::*;

    #[test]
    fn solidified_plane_and_cube_match_blender() {
        let mut p = prim::plane(2.0);
        let sel = solidify(&mut p, &[0], 0.2, -1.0, true).unwrap();
        assert_eq!(counts(&p), (8, 12, 6));
        assert_closed(&p);
        assert!(near(p.signed_volume(), 0.8));
        assert!(has_vert(&p, V3::new(1.0, 1.0, 0.0)) && has_vert(&p, V3::new(1.0, 1.0, -0.2)));
        assert_eq!(sel.faces.len(), 6);
        // Even thickness: the inner cube is 1.6 wide (Blender: 16, 24, 12, volume 3.904).
        let mut c = prim::cube(2.0);
        solidify(&mut c, &[0, 1, 2, 3, 4, 5], 0.2, -1.0, true).unwrap();
        assert_eq!(counts(&c), (16, 24, 12));
        assert_closed(&c);
        assert!(near(c.signed_volume(), 8.0 - 1.6f64.powi(3)));
    }

    #[test]
    fn open_box_gets_rims_like_blender() {
        let mut m = prim::cube(2.0);
        let top = (0..6).find(|&f| m.face_normal(f).z > 0.9).unwrap();
        m.remove_faces(&[top]);
        let all: Vec<usize> = (0..5).collect();
        solidify(&mut m, &all, 0.2, -1.0, true).unwrap();
        assert_eq!(counts(&m), (16, 28, 14));
        assert_closed(&m);
        assert!(near(m.signed_volume(), 3.392));
    }

    #[test]
    fn offset_picks_the_side() {
        for (t, offset, hi, lo) in [(0.2, 1.0, 0.2, 0.0), (0.2, 0.0, 0.1, -0.1), (-0.2, -1.0, 0.2, 0.0)] {
            let mut p = prim::plane(2.0);
            solidify(&mut p, &[0], t, offset, false).unwrap();
            assert_eq!(counts(&p), (8, 8, 2));
            assert!(has_vert(&p, V3::new(-1.0, -1.0, hi)) && has_vert(&p, V3::new(-1.0, -1.0, lo)));
            assert!(p.face_normal(0).z > 0.99 && p.face_normal(1).z < -0.99);
        }
    }

    #[test]
    fn attached_faces_meet_their_rims_as_in_blender() {
        let mut m = prim::cube(2.0);
        let top = (0..6).find(|&f| m.face_normal(f).z > 0.9).unwrap();
        m.sharp.insert(ek(m.faces[top].verts[0], m.faces[top].verts[1]));
        solidify(&mut m, &[top], 0.2, -1.0, true).unwrap();
        assert_eq!(counts(&m), (12, 20, 11));
        m.validate().unwrap();
        assert_eq!(m.sharp.len(), 2, "marks are copied to the inner shell");
        assert!(solidify(&mut m, &[0], 0.0, 0.0, true).is_err());
        assert!(solidify(&mut m, &[0], 0.1, f64::NAN, true).unwrap_err().contains("offset"));
        assert!(solidify(&mut m, &[], 0.1, 0.0, true).unwrap_err().starts_with("nothing to"));
    }

    #[test]
    fn wireframe_cube_matches_blender() {
        let mut m = prim::cube(2.0);
        let sel = wireframe(&mut m, &[0, 1, 2, 3, 4, 5], 0.1).unwrap();
        assert_eq!(counts(&m), (40, 96, 48));
        assert_closed(&m);
        assert!(m.signed_volume() > 0.0);
        assert_eq!(sel.faces.len(), 48);
        assert!(has_vert(&m, V3::new(0.95, 0.95, 1.0)), "corners inset by half the thickness");
        let k = 1.0 + 0.05 / 3f64.sqrt();
        assert!(has_vert(&m, V3::splat(k)) && has_vert(&m, V3::splat(2.0 - k)), "vertices offset along their normals");
    }

    #[test]
    fn wireframe_closes_open_edges() {
        let mut p = prim::plane(2.0);
        wireframe(&mut p, &[0], 0.1).unwrap();
        assert_eq!(counts(&p), (16, 32, 16)); // Blender with Boundary
        assert_closed(&p);
        assert!(p.signed_volume() > 0.0);
        assert!(has_vert(&p, V3::new(1.05, 1.05, 0.0)));
        let mut g = prim::grid(2, 2, 4.0);
        wireframe(&mut g, &[0, 1, 2, 3], 0.1).unwrap();
        assert_closed(&g);
        assert!(has_vert(&g, V3::new(2.05, 0.0, 0.0)));
        // Faces left out keep their vertices.
        let mut c = prim::cube(2.0);
        let top = (0..6).find(|&f| c.face_normal(f).z > 0.9).unwrap();
        wireframe(&mut c, &[top], 0.1).unwrap();
        c.validate().unwrap();
        assert_eq!(c.faces.len(), 5 + 16);
        assert!(wireframe(&mut c, &[0], -1.0).is_err());
    }
}
