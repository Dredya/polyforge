//! Dissolving: joining faces into one across the elements removed, and dropping vertices left
//! in straight runs.

use std::collections::{BTreeMap, HashSet};

use polyforge_mesh::{Edge, Face, Mesh, Sel, Topology, V3, geom};

use crate::Result;
use crate::util::{
    Joiner, angle_arg, dissolve_straight, drop_unused, edges_arg, faces_arg, mesh_scale, on_segment, outline, tidy_marks, verts_arg,
};

/// Dissolves vertices, joining the faces around each into one.
pub fn dissolve_verts(m: &mut Mesh, verts: &[usize]) -> Result<Sel> {
    let verts = verts_arg(m, verts, "dissolve")?;
    let t = Topology::new(m);
    let gone: HashSet<usize> = verts.iter().copied().collect();
    if let Some(&v) = verts.iter().find(|&&v| t.vert_faces[v].is_empty()) {
        return Err(format!("vertex {v} is not part of any face; dissolve needs face vertices (use delete_verts for loose ones)"));
    }
    // A vertex with two edges only drops out of its faces' rings; around any other, the faces become one.
    let mut parent: Vec<usize> = (0..m.faces.len()).collect();
    for &v in &verts {
        if t.vert_edges[v].len() != 2 {
            let fs = &t.vert_faces[v];
            fs.iter().for_each(|&f| union(&mut parent, fs[0], f));
        }
    }
    let regions =
        regions_of(&mut parent, verts.iter().filter(|&&v| t.vert_edges[v].len() != 2).flat_map(|&v| t.vert_faces[v].iter().copied()));
    let mut new = vec![];
    let mut in_region = HashSet::new();
    for faces in &regions {
        new.push(outline_face(m, &t, faces, &gone)?);
        in_region.extend(faces.iter().copied());
    }
    let mut edited = vec![];
    for (f, face) in m.faces.iter().enumerate().filter(|(f, _)| !in_region.contains(f)) {
        if face.verts.iter().any(|v| gone.contains(v)) {
            if face.verts.iter().filter(|v| !gone.contains(v)).count() < 3 {
                return Err(format!(
                    "dissolving these vertices would leave face {f} with fewer than 3 corners; delete it instead or dissolve fewer vertices"
                ));
            }
            edited.push(f);
        }
    }
    for &f in &edited {
        let face = &mut m.faces[f];
        let keep: Vec<bool> = face.verts.iter().map(|v| !gone.contains(v)).collect();
        if face.uv.len() == keep.len() {
            face.uv = face.uv.iter().zip(&keep).filter(|(_, k)| **k).map(|(uv, _)| *uv).collect();
        }
        face.verts.retain(|v| !gone.contains(v));
    }
    let in_region: Vec<usize> = in_region.into_iter().collect();
    let corners: Vec<usize> = in_region.iter().flat_map(|&f| m.faces[f].verts.clone()).chain(verts).collect();
    let (map, mut out) = replace_faces(m, &in_region, new);
    out.extend(edited.iter().filter_map(|&f| map[f]));
    finish(m, corners, &out)
}

/// Dissolves edges, joining the two faces of each into one. `dissolve_verts` also removes
/// vertices left with only two edges in a straight run.
pub fn dissolve_edges(m: &mut Mesh, edges: &[Edge], dissolve_verts: bool) -> Result<Sel> {
    let t = Topology::new(m);
    let edges = edges_arg(m, &t, edges, "dissolve")?;
    let mut j = Joiner::new(m);
    let (mut joined, mut into) = (vec![], vec![]);
    for &[a, b] in &edges {
        if let Some((f, g)) = j.across(a, b)
            && j.join(f, g)
        {
            joined.push([a, b]);
            into.push(f);
        }
    }
    let map = j.apply(m);
    let out: Vec<usize> = into.iter().filter_map(|&f| map[f]).collect();
    if dissolve_verts {
        let tol = 1e-6 * mesh_scale(m);
        let ends: Vec<usize> = joined.iter().flatten().copied().collect();
        dissolve_straight(m, ends, |u, v, w| on_segment(u, v, w, tol));
    }
    finish(m, edges.iter().flatten().copied(), &out)
}

/// Merges each connected region of faces into a single face.
pub fn dissolve_faces(m: &mut Mesh, faces: &[usize]) -> Result<Sel> {
    let faces = faces_arg(m, faces, "dissolve")?;
    let t = Topology::new(m);
    let chosen: HashSet<usize> = faces.iter().copied().collect();
    let mut parent: Vec<usize> = (0..m.faces.len()).collect();
    for fs in &t.edge_faces {
        let inside: Vec<usize> = fs.iter().copied().filter(|f| chosen.contains(f)).collect();
        inside.iter().for_each(|&f| union(&mut parent, inside[0], f));
    }
    let regions: Vec<Vec<usize>> = regions_of(&mut parent, faces.iter().copied()).into_iter().filter(|r| r.len() > 1).collect();
    let new = regions.iter().map(|r| outline_face(m, &t, r, &HashSet::new())).collect::<Result<Vec<_>>>()?;
    let gone: Vec<usize> = regions.iter().flatten().copied().collect();
    let corners: Vec<usize> = gone.iter().flat_map(|&f| m.faces[f].verts.clone()).collect();
    let (map, mut out) = replace_faces(m, &gone, new);
    out.extend(faces.iter().filter_map(|&f| map[f]));
    finish(m, corners, &out)
}

/// Limited dissolve: removes edges between faces flatter than `angle` radians and vertices
/// in straight runs, keeping the shape (Blender's Decimate › Planar).
pub fn limited_dissolve(m: &mut Mesh, faces: &[usize], angle: f64) -> Result<Sel> {
    let faces = faces_arg(m, faces, "dissolve")?;
    // Slack for the rounding in normals and acos, so a limit of 0 still joins exactly flat faces.
    let limit = angle_arg(angle, "angle")? + 1e-6;
    let t = Topology::new(m);
    let chosen: HashSet<usize> = faces.iter().copied().collect();
    let normals = m.face_normals();
    let mut cand: Vec<(f64, Edge)> = (0..t.edges.len())
        .filter_map(|e| match t.edge_faces[e][..] {
            [f, g] if chosen.contains(&f) && chosen.contains(&g) && m.faces[f].mat == m.faces[g].mat => {
                let a = geom::angle(normals[f], normals[g]);
                (a <= limit).then_some((a, t.edges[e]))
            }
            _ => None,
        })
        .collect();
    cand.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    let corners: Vec<usize> = faces.iter().flat_map(|&f| m.faces[f].verts.clone()).collect();
    let mut j = Joiner::new(m);
    for &(_, [a, b]) in &cand {
        if let Some((f, g)) = j.across(a, b) {
            j.join(f, g);
        }
    }
    let map = j.apply(m);
    let out: Vec<usize> = faces.iter().filter_map(|&f| map[f]).collect();
    // Vertices whose faces are all among the chosen ones, and whose two edges run on within the limit.
    let t = Topology::new(m);
    let kept: HashSet<usize> = out.iter().copied().collect();
    let verts: Vec<usize> =
        (0..m.verts.len()).filter(|&v| !t.vert_faces[v].is_empty() && t.vert_faces[v].iter().all(|f| kept.contains(f))).collect();
    dissolve_straight(m, verts, |u: V3, v: V3, w: V3| geom::angle(v - u, w - v) <= limit);
    finish(m, corners, &out)
}

fn union(parent: &mut [usize], a: usize, b: usize) {
    let (ra, rb) = (find(parent, a), find(parent, b));
    parent[ra.max(rb)] = ra.min(rb);
}

fn find(parent: &mut [usize], mut x: usize) -> usize {
    while parent[x] != x {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    x
}

/// Groups the faces by union-find root, each group sorted and deduplicated.
fn regions_of(parent: &mut [usize], faces: impl IntoIterator<Item = usize>) -> Vec<Vec<usize>> {
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for f in faces {
        groups.entry(find(parent, f)).or_default().push(f);
    }
    groups
        .into_values()
        .map(|mut g| {
            g.sort_unstable();
            g.dedup();
            g
        })
        .collect()
}

/// One face along the single outline of a face region, leaving out the `skip` vertices. It takes the
/// material and shading of the region's first face, and UVs when every face of the region has them.
fn outline_face(m: &Mesh, t: &Topology, faces: &[usize], skip: &HashSet<usize>) -> Result<Face> {
    let list = short_list(faces);
    let loops = outline(m, t, faces).ok_or_else(|| {
        format!(
            "faces {list} touch each other at a single vertex, so they have no single outline to become one face; dissolve fewer of them"
        )
    })?;
    match loops.len() {
        0 => return Err(format!("faces {list} form a closed surface with no outline; delete them instead, or dissolve fewer")),
        1 => {}
        _ => {
            return Err(format!(
                "faces {list} surround a hole, and one face can't have a hole; dissolve fewer of them (leave a strip across the hole)"
            ));
        }
    }
    let steps: Vec<(usize, usize, usize)> = loops[0].iter().copied().filter(|s| !skip.contains(&s.0)).collect();
    if steps.len() < 3 {
        return Err(format!("faces {list} would become a face with fewer than 3 corners; delete them instead"));
    }
    let uv = faces.iter().all(|&f| m.faces[f].uv.len() == m.faces[f].len());
    Ok(Face {
        verts: steps.iter().map(|s| s.0).collect(),
        uv: if uv { steps.iter().map(|&(_, f, i)| m.faces[f].uv[i]).collect() } else { vec![] },
        ..Face::like(vec![], &m.faces[faces[0]])
    })
}

/// Removes faces and adds new ones, except a new face whose vertices an existing face already uses
/// (Blender keeps one of the two). Returns the old → new face map and the new faces' indices.
fn replace_faces(m: &mut Mesh, gone: &[usize], new: Vec<Face>) -> (Vec<Option<usize>>, Vec<usize>) {
    let map = m.remove_faces(gone);
    let key = |f: &Face| {
        let mut k = f.verts.clone();
        k.sort_unstable();
        k
    };
    let mut existing: HashSet<Vec<usize>> = m.faces.iter().map(key).collect();
    let mut out = vec![];
    for f in new {
        if existing.insert(key(&f)) {
            out.push(m.faces.len());
            m.faces.push(f);
        }
    }
    (map, out)
}

/// Drops the `cand` vertices left unused and stale edge marks; selects the given faces.
fn finish(m: &mut Mesh, cand: impl IntoIterator<Item = usize>, faces: &[usize]) -> Result<Sel> {
    drop_unused(m, cand);
    tidy_marks(m);
    Ok(Sel::from_faces(m, faces.iter().copied()))
}

/// Up to eight indices for an error message.
fn short_list(items: &[usize]) -> String {
    let head: Vec<String> = items.iter().take(8).map(|i| i.to_string()).collect();
    if items.len() > 8 { format!("[{}, ... ({} in all)]", head.join(", "), items.len()) } else { format!("[{}]", head.join(", ")) }
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim::{self, Fill};
    use polyforge_mesh::{M4, V2};

    use super::*;
    use crate::util::testing::counts;

    /// A cube whose every side is a 2 x 2 grid (26 verts, 24 quads).
    fn subdivided_cube() -> Mesh {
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
        m
    }

    fn with_uvs(mut m: Mesh) -> Mesh {
        for f in &mut m.faces {
            f.uv = f.verts.iter().map(|&v| V2::new(m.verts[v].x, m.verts[v].y)).collect();
        }
        m
    }

    #[test]
    fn dissolving_verts_joins_the_faces_around_them() {
        let mut m = prim::grid(2, 2, 2.0);
        let sel = dissolve_verts(&mut m, &[4]).unwrap(); // the centre
        assert_eq!(counts(&m), (8, 8, 1, vec![8])); // Blender: an octagon
        assert_eq!(sel.faces, vec![0]);
        assert!(m.face_normal(0).z > 0.99);
        let mut m = prim::grid(2, 2, 2.0);
        dissolve_verts(&mut m, &[1]).unwrap(); // middle of a side: valence 3
        assert_eq!(counts(&m).3, vec![4, 4, 5]); // Blender: [4, 4, 5]
        let mut m = prim::plane(2.0);
        dissolve_verts(&mut m, &[0]).unwrap(); // a corner with two edges
        assert_eq!(counts(&m), (3, 3, 1, vec![3])); // Blender: a triangle
        let mut m = prim::cube(2.0);
        dissolve_verts(&mut m, &[6]).unwrap();
        assert_eq!(counts(&m), (7, 9, 4, vec![4, 4, 4, 6])); // Blender: a hexagon
        assert!(m.signed_volume() > 0.0);
    }

    #[test]
    fn dissolving_verts_on_a_straight_edge_keeps_faces_apart() {
        // Two quads sharing the split edge 1-6-4: vertex 6 has two edges.
        let pts = [(0., 0.), (1., 0.), (2., 0.), (0., 2.), (1., 2.), (2., 2.), (1., 1.)];
        let mut m = Mesh::from_faces(pts.map(|(x, y)| V3::new(x, y, 0.0)).to_vec(), vec![vec![0, 1, 6, 4, 3], vec![1, 2, 5, 4, 6]]);
        dissolve_verts(&mut m, &[6]).unwrap();
        assert_eq!(counts(&m), (6, 7, 2, vec![4, 4]));
    }

    #[test]
    fn dissolving_the_top_verts_of_a_cube_leaves_its_bottom() {
        let mut m = prim::cube(2.0);
        let top: Vec<usize> = (0..8).filter(|&v| m.verts[v].z > 0.0).collect();
        dissolve_verts(&mut m, &top).unwrap();
        assert_eq!(counts(&m), (4, 4, 1, vec![4])); // Blender: V4 E4 F1
        let mut m = prim::cube(2.0);
        let all: Vec<usize> = (0..8).collect();
        assert!(dissolve_verts(&mut m, &all).unwrap_err().contains("closed surface"));
        assert_eq!(m, prim::cube(2.0), "untouched on error");
    }

    #[test]
    fn dissolving_edges_skips_joins_that_would_wrap_a_hole() {
        let mut m = prim::cylinder(1.0, 2.0, 8, Fill::None);
        let vertical: Vec<Edge> = (0..8).map(|i| [i, i + 8]).collect();
        let sel = dissolve_edges(&mut m, &vertical, false).unwrap();
        assert_eq!(counts(&m).3, vec![4, 16]); // Blender: [4, 16]
        assert_eq!(sel.faces.len(), 1);
        // A boundary edge has nothing to join.
        let mut m = prim::plane(2.0);
        dissolve_edges(&mut m, &[[0, 1]], false).unwrap();
        assert_eq!(m, prim::plane(2.0));
    }

    #[test]
    fn dissolving_edges_with_verts_removes_straight_leftovers() {
        let mut m = with_uvs(prim::grid(3, 1, 3.0));
        let inner: Vec<Edge> = vec![[1, 5], [2, 6]];
        dissolve_edges(&mut m, &inner, false).unwrap();
        assert_eq!(counts(&m), (8, 8, 1, vec![8]));
        let mut m = with_uvs(prim::grid(3, 1, 3.0));
        dissolve_edges(&mut m, &inner, true).unwrap();
        assert_eq!(counts(&m), (4, 4, 1, vec![4]));
        let f = &m.faces[0];
        assert!(f.verts.iter().zip(&f.uv).all(|(&v, uv)| uv.x == m.verts[v].x && uv.y == m.verts[v].y), "uvs follow their corners");
    }

    #[test]
    fn dissolving_faces_makes_one_face_per_region() {
        let mut m = with_uvs(prim::grid(2, 2, 2.0));
        m.faces.iter_mut().for_each(|f| f.mat = 3);
        let sel = dissolve_faces(&mut m, &[0, 1, 2, 3]).unwrap();
        assert_eq!(counts(&m), (8, 8, 1, vec![8]));
        assert_eq!((sel.faces.clone(), m.faces[0].mat, m.faces[0].uv.len()), (vec![0], 3, 8));
        assert!(m.face_normal(0).z > 0.99);
        let mut m = prim::cube(2.0);
        let sides: Vec<usize> = (0..6).filter(|&f| m.face_normal(f).z < 0.5).collect();
        dissolve_faces(&mut m, &sides).unwrap();
        assert_eq!(counts(&m), (4, 4, 1, vec![4])); // Blender: V4 F1
        let mut m = prim::grid(3, 3, 3.0);
        let ring: Vec<usize> = (0..9).filter(|&f| f != 4).collect();
        assert!(dissolve_faces(&mut m, &ring).unwrap_err().contains("hole")); // Blender leaves it as it is
    }

    #[test]
    fn limited_dissolve_flattens_coplanar_faces() {
        let mut m = prim::grid(4, 4, 2.0);
        let all: Vec<usize> = (0..16).collect();
        limited_dissolve(&mut m, &all, 5f64.to_radians()).unwrap();
        assert_eq!(counts(&m), (4, 4, 1, vec![4])); // Blender: one quad
        let mut m = subdivided_cube();
        assert_eq!(counts(&m).0, 26);
        limited_dissolve(&mut m, &(0..24).collect::<Vec<_>>(), 5f64.to_radians()).unwrap();
        assert_eq!(counts(&m), (8, 12, 6, vec![4; 6])); // Blender: 8 verts, 6 faces
        assert!((m.signed_volume() - 8.0).abs() < 1e-9);
        let mut m = Mesh::from_faces(prim::grid(2, 2, 2.0).verts, vec![]);
        for ([a, b, c], _) in prim::grid(2, 2, 2.0).triangles() {
            m.add_face(vec![a, b, c]);
        }
        limited_dissolve(&mut m, &(0..8).collect::<Vec<_>>(), 0.0).unwrap();
        assert_eq!(counts(&m), (4, 4, 1, vec![4])); // Blender: one quad
    }

    #[test]
    fn limited_dissolve_keeps_curves_and_material_borders() {
        let mut m = prim::cylinder(1.0, 2.0, 32, Fill::Ngon);
        let before = m.clone();
        limited_dissolve(&mut m, &(0..34).collect::<Vec<_>>(), 5f64.to_radians()).unwrap();
        assert_eq!(m, before); // Blender: unchanged
        let mut m = prim::grid(2, 1, 2.0);
        m.faces[0].mat = 1;
        limited_dissolve(&mut m, &[0, 1], 0.1).unwrap();
        assert_eq!(counts(&m).2, 2); // Blender joins them; here materials stay apart
    }

    #[test]
    fn vertex_and_angle_arguments_are_checked() {
        let mut m = prim::cube(2.0);
        assert!(dissolve_verts(&mut m, &[8]).unwrap_err().contains("does not exist"));
        assert!(limited_dissolve(&mut m, &[0], -1.0).unwrap_err().contains("angle"));
        assert!(dissolve_faces(&mut m, &[]).unwrap_err().contains("nothing to dissolve"));
        let mut loose = prim::cube(2.0);
        loose.add_vert(V3::ONE);
        assert!(dissolve_verts(&mut loose, &[8]).unwrap_err().contains("not part of any face"));
    }
}
