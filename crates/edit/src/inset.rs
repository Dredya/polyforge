//! Inset and poke: operators that rebuild faces inside their own outline.

use std::collections::BTreeSet;

use polyforge_mesh::{Mesh, Sel, Topology, V2, V3};

use crate::{Result, util};

/// Insets faces by `thickness` (even offset) and moves the inner faces by `depth` along
/// their normals (each vertex along its own, kept parallel like Blender's). `individual`
/// insets each face separately, otherwise each connected region as one. Returns the inner
/// faces.
pub fn inset(m: &mut Mesh, faces: &[usize], thickness: f64, depth: f64, individual: bool) -> Result<Sel> {
    let faces = util::check_faces(m, faces, "inset")?;
    util::finite(thickness, "thickness")?;
    util::finite(depth, "depth")?;
    if thickness < 0.0 {
        return Err(format!("inset thickness must be 0 or more, got {thickness}"));
    }
    let t = Topology::new(m);
    let regions = if individual { faces.iter().map(|&f| vec![f]).collect() } else { util::regions(&t, &faces) };
    let normals = m.face_normals();
    let mut plans = vec![];
    for region in regions {
        let inside: BTreeSet<usize> = region.iter().copied().collect();
        let rim = util::boundary(m, &t, &inside);
        let rim_verts: BTreeSet<usize> = rim.iter().flat_map(|&(a, b, _)| [a, b]).collect();
        let (group, owner) = util::corner_groups(&t, &inside, &rim_verts);
        // Each corner moves off both boundary edges it joins, inside their own faces.
        let (mut d_in, mut d_out) = (vec![None; owner.len()], vec![None; owner.len()]);
        for &(a, b, f) in &rim {
            let d = util::inward(normals[f], m.verts[a], m.verts[b]);
            d_out[group[&(a, f)]].get_or_insert(d);
            d_in[group[&(b, f)]].get_or_insert(d);
        }
        let pos: Vec<V3> = (0..owner.len())
            .map(|g| {
                let off = match (d_in[g], d_out[g]) {
                    (Some(i), Some(o)) => util::miter(i, o),
                    (Some(d), None) | (None, Some(d)) => d,
                    (None, None) => V3::ZERO,
                };
                m.verts[owner[g]] + off * thickness
            })
            .collect();
        // Depth follows the original faces' normals, as Blender's does.
        let dirs = if depth != 0.0 { util::shell_dirs(m, &region) } else { Default::default() };
        plans.push((region, rim, group, owner, pos, dirs));
    }
    let mut inner = vec![];
    for (region, rim, group, owner, pos, dirs) in plans {
        let lift = |v: usize| dirs.get(&v).map_or(V3::ZERO, |&d| d * depth);
        let copies: Vec<usize> = pos.into_iter().zip(&owner).map(|(p, &v)| m.add_vert(p + lift(v))).collect();
        let on_rim: BTreeSet<usize> = owner.iter().copied().collect();
        let interior: BTreeSet<usize> =
            region.iter().flat_map(|&f| m.faces[f].verts.iter().copied()).filter(|v| !on_rim.contains(v)).collect();
        for v in interior {
            m.verts[v] += lift(v);
        }
        for &f in &region {
            for v in m.faces[f].verts.iter_mut() {
                if let Some(&g) = group.get(&(*v, f)) {
                    *v = copies[g];
                }
            }
        }
        for &(a, b, f) in &rim {
            let (ca, cb) = (copies[group[&(a, f)]], copies[group[&(b, f)]]);
            m.add_face_like(vec![a, b, cb, ca], f);
        }
        inner.extend(region);
    }
    Ok(Sel::from_faces(m, inner))
}

/// Pokes faces: a vertex at each centre (moved `offset` along the normal) fanned to the
/// corners; UVs are kept. Returns the new triangles.
pub fn poke(m: &mut Mesh, faces: &[usize], offset: f64) -> Result<Sel> {
    let faces = util::check_faces(m, faces, "poke")?;
    util::finite(offset, "offset")?;
    let mut out = vec![];
    for f in faces {
        let face = m.faces[f].clone();
        let c = m.add_vert(m.face_center(f) + m.face_normal(f) * offset);
        let k = face.len();
        let ids = util::replace_face(m, f, (0..k).map(|i| vec![face.verts[i], face.verts[(i + 1) % k], c]).collect());
        if face.uv.len() == k {
            let mid = face.uv.iter().copied().sum::<V2>() / k as f64;
            for (i, &id) in ids.iter().enumerate() {
                m.faces[id].uv = vec![face.uv[i], face.uv[(i + 1) % k], mid];
            }
        }
        out.extend(ids);
    }
    Ok(Sel::from_faces(m, out))
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim;

    use super::*;
    use crate::util::testing::*;

    fn top(m: &Mesh) -> Vec<usize> {
        (0..m.faces.len()).filter(|&f| m.face_normal(f).z > 0.9).collect()
    }

    #[test]
    fn region_inset_of_cube_top_matches_blender() {
        let mut m = prim::cube(2.0);
        let faces = top(&m);
        let s = inset(&mut m, &faces, 0.2, 0.0, false).unwrap();
        assert_eq!(counts(&m), (12, 20, 10));
        assert_closed(&m);
        assert!(near(m.signed_volume(), 8.0));
        let inner = m.face_points(s.faces[0]);
        assert!(inner.iter().all(|p| near(p.x.abs(), 0.8) && near(p.y.abs(), 0.8) && near(p.z, 1.0)));
        assert!(m.face_normal(s.faces[0]).z > 0.99);
    }

    #[test]
    fn depth_sinks_the_inner_face() {
        let mut m = prim::cube(2.0);
        let faces = top(&m);
        let s = inset(&mut m, &faces, 0.2, -0.5, false).unwrap();
        assert!(m.face_points(s.faces[0]).iter().all(|p| near(p.z, 0.5)));
        assert_closed(&m);
        // The removed part is a frustum from the 2x2 outline down to the 1.6x1.6 inner face.
        assert!(near(m.signed_volume(), 8.0 - 0.5 / 3.0 * (4.0 + 2.56 + 3.2)));
    }

    #[test]
    fn individual_inset_of_all_cube_faces_matches_blender() {
        let mut m = prim::cube(2.0);
        inset(&mut m, &[0, 1, 2, 3, 4, 5], 0.2, 0.0, true).unwrap();
        assert_eq!(counts(&m), (32, 60, 30));
        assert_closed(&m);
    }

    #[test]
    fn region_across_an_edge_slides_along_it() {
        // Top and front faces as one region: where the boundary crosses their shared edge,
        // the inset corner stays on that edge.
        let mut m = prim::cube(2.0);
        let two: Vec<usize> = (0..6).filter(|&f| m.face_normal(f).z > 0.9 || m.face_normal(f).y < -0.9).collect();
        inset(&mut m, &two, 0.25, 0.0, false).unwrap();
        assert_eq!(counts(&m).0, 14);
        assert!(has_vert(&m, V3::new(0.75, -1.0, 1.0)));
        assert!(has_vert(&m, V3::new(-0.75, -1.0, 1.0)));
        assert!(has_vert(&m, V3::new(0.75, -1.0, -0.75)));
        assert_closed(&m);
    }

    #[test]
    fn curved_region_matches_blender_positions() {
        // Blender 5.3, uv sphere 8x4, inset of the top fan: thickness 0.1, depth 0.2.
        let mut m = prim::uv_sphere(1.0, 8, 4);
        let fan: Vec<usize> = (0..m.faces.len()).filter(|&f| m.face_center(f).z > 0.5).collect();
        assert_eq!(fan.len(), 8);
        let mut flat = m.clone();
        inset(&mut flat, &fan, 0.1, 0.0, false).unwrap();
        let close = |m: &Mesh, p: V3| m.verts.iter().any(|v| v.distance(p) < 1e-3);
        assert!(close(&flat, V3::new(0.6111, 0.0, 0.7537)));
        assert!(close(&flat, V3::new(0.4321, 0.4321, 0.7537)));
        inset(&mut m, &fan, 0.1, 0.2, false).unwrap();
        assert_eq!(counts(&m), (34, 72, 40));
        assert!(close(&m, V3::new(0.6886, 0.0, 0.9408)));
        assert!(close(&m, V3::new(0.0, 0.0, 1.2192)));
        assert_closed(&m);
    }

    #[test]
    fn lone_plane_inset_keeps_a_rim() {
        let mut m = prim::plane(2.0);
        inset(&mut m, &[0], 0.5, 0.0, false).unwrap();
        assert_eq!(counts(&m), (8, 12, 5));
        m.validate().unwrap();
        assert_consistent(&m);
        assert!(inset(&mut m, &[9], 0.1, 0.0, false).unwrap_err().contains("does not exist"));
        assert!(inset(&mut m, &[0], -0.1, 0.0, false).is_err());
    }

    #[test]
    fn poke_cube_matches_blender() {
        let mut m = prim::cube(2.0);
        m.faces[0].uv = vec![V2::ZERO, V2::X, V2::ONE, V2::Y];
        let s = poke(&mut m, &[0, 1, 2, 3, 4, 5], 0.0).unwrap();
        assert_eq!(counts(&m), (14, 36, 24));
        assert_eq!(s.faces.len(), 24);
        assert_closed(&m);
        assert!(near(m.signed_volume(), 8.0));
        assert_eq!(m.faces[0].uv[2], V2::splat(0.5));
        let mut p = prim::cube(2.0);
        poke(&mut p, &[0, 1, 2, 3, 4, 5], 0.5).unwrap();
        assert!(near(p.signed_volume(), 12.0), "six pyramids of height 0.5 on 2x2 faces");
    }
}
