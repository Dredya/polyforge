//! Merging vertices and deleting elements. Like Blender, edges of removed faces that are still
//! attached to something stay behind as wire edges.

use std::collections::{BTreeSet, HashSet};

use polyforge_mesh::{Edge, Mesh, Sel, Topology, V3, ek};

use crate::Result;
use crate::util::{add_wire_edges, drop_unused, edges_arg, faces_arg, tidy_marks, vec_arg, verts_arg};

/// Merges the vertices into one at `point` (Merge at Center / Cursor / First / Last; the
/// caller picks the point). Returns the merged vertex.
pub fn merge_at(m: &mut Mesh, verts: &[usize], point: V3) -> Result<Sel> {
    let verts = verts_arg(m, verts, "merge")?;
    let point = vec_arg(point, "point")?;
    let merged = merge_groups(m, vec![(verts, point)]);
    Ok(Sel::from_verts(m, merged))
}

/// Collapses each connected group of edges into one vertex at its centre.
pub fn collapse_edges(m: &mut Mesh, edges: &[Edge]) -> Result<Sel> {
    let t = Topology::new(m);
    let edges = edges_arg(m, &t, edges, "collapse")?;
    // Union-find over the edges' vertices; each group goes to the mean of its edge midpoints.
    let mut parent: Vec<usize> = (0..m.verts.len()).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    for &[a, b] in &edges {
        let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
        parent[ra.max(rb)] = ra.min(rb);
    }
    let mut groups: std::collections::BTreeMap<usize, (BTreeSet<usize>, V3, f64)> = Default::default();
    for &[a, b] in &edges {
        let g = groups.entry(find(&mut parent, a)).or_default();
        g.0.extend([a, b]);
        g.1 += (m.verts[a] + m.verts[b]) / 2.0;
        g.2 += 1.0;
    }
    let groups = groups.into_values().map(|(vs, sum, n)| (vs.into_iter().collect(), sum / n)).collect();
    let merged = merge_groups(m, groups);
    Ok(Sel::from_verts(m, merged))
}

/// Merges each group of vertices into one at the given point. Edges that survive the merge but lose
/// their faces stay as wire edges, and faces made identical by it are removed. Returns the merged
/// vertices' new indices.
fn merge_groups(m: &mut Mesh, groups: Vec<(Vec<usize>, V3)>) -> Vec<usize> {
    let n = m.verts.len();
    let mut target: Vec<usize> = (0..n).collect();
    for (vs, p) in &groups {
        m.verts[vs[0]] = *p; // the lowest index: remap keeps its position
        vs.iter().for_each(|&v| target[v] = vs[0]);
    }
    let mut map = vec![None; n];
    let mut k = 0;
    for v in 0..n {
        if target[v] == v {
            map[v] = Some(k);
            k += 1;
        }
    }
    let map: Vec<Option<usize>> = (0..n).map(|v| map[target[v]]).collect();
    let edges = m.edge_list();
    m.remap_verts(&map, k);
    add_wire_edges(m, edges.iter().filter_map(|e| Some([map[e[0]]?, map[e[1]]?])));
    let merged: Vec<usize> = groups.iter().filter_map(|(vs, _)| map[vs[0]]).collect();
    let touched: HashSet<usize> = merged.iter().copied().collect();
    let mut seen = HashSet::new();
    let dup: Vec<usize> = (0..m.faces.len())
        .filter(|&f| {
            let face = &m.faces[f].verts;
            face.iter().any(|v| touched.contains(v)) && {
                let mut key = face.clone();
                key.sort_unstable();
                !seen.insert(key)
            }
        })
        .collect();
    m.remove_faces(&dup);
    tidy_marks(m);
    merged
}

/// Deletes vertices and everything using them.
pub fn delete_verts(m: &mut Mesh, verts: &[usize]) -> Result<Sel> {
    let verts = verts_arg(m, verts, "delete")?;
    let gone: HashSet<usize> = verts.iter().copied().collect();
    let faces: Vec<usize> = (0..m.faces.len()).filter(|&f| m.faces[f].verts.iter().any(|v| gone.contains(v))).collect();
    let rim = face_edges(m, &faces);
    m.remove_faces(&faces);
    add_wire_edges(m, rim.into_iter().filter(|e| !gone.contains(&e[0]) && !gone.contains(&e[1])));
    m.remove_verts(&verts);
    tidy_marks(m);
    Ok(Sel::default())
}

/// Deletes edges and the faces using them; vertices left unused go too.
pub fn delete_edges(m: &mut Mesh, edges: &[Edge]) -> Result<Sel> {
    let t = Topology::new(m);
    let edges = edges_arg(m, &t, edges, "delete")?;
    let gone: HashSet<Edge> = edges.iter().copied().collect();
    let mut faces: Vec<usize> = edges.iter().flat_map(|e| t.edge_faces[t.edge_id[e]].iter().copied()).collect();
    faces.sort_unstable();
    faces.dedup();
    let rim = face_edges(m, &faces);
    m.remove_faces(&faces);
    m.edges.retain(|e| !gone.contains(e));
    add_wire_edges(m, rim.into_iter().filter(|e| !gone.contains(e)));
    drop_unused(m, edges.iter().flatten().copied());
    tidy_marks(m);
    Ok(Sel::default())
}

/// Deletes faces. `only_faces` keeps their edges as wire edges and their vertices; otherwise
/// edges and vertices nothing else uses are removed as well.
pub fn delete_faces(m: &mut Mesh, faces: &[usize], only_faces: bool) -> Result<Sel> {
    let faces = faces_arg(m, faces, "delete")?;
    let rim = face_edges(m, &faces);
    let corners: BTreeSet<usize> = faces.iter().flat_map(|&f| m.faces[f].verts.iter().copied()).collect();
    m.remove_faces(&faces);
    if only_faces {
        add_wire_edges(m, rim);
    } else {
        drop_unused(m, corners);
    }
    tidy_marks(m);
    Ok(Sel::default())
}

/// The distinct edges of some faces.
fn face_edges(m: &Mesh, faces: &[usize]) -> BTreeSet<Edge> {
    faces.iter().flat_map(|&f| m.faces[f].edges().map(|(a, b)| ek(a, b))).collect()
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim;

    use super::*;
    use crate::util::testing::{self, vert_at};

    fn counts(m: &Mesh) -> (usize, usize, usize) {
        let c = testing::counts(m);
        (c.0, c.1, c.2)
    }

    #[test]
    fn merging_two_corners_of_a_triangle_leaves_an_edge() {
        let mut m = Mesh::from_faces(vec![V3::ZERO, V3::X, V3::Y], vec![vec![0, 1, 2]]);
        let sel = merge_at(&mut m, &[0, 1], V3::new(0.5, 0.0, 0.0)).unwrap();
        assert_eq!(counts(&m), (2, 1, 0)); // Blender: V2 E1 F0
        assert_eq!(sel.verts, vec![0]);
        assert_eq!(m.verts[0], V3::new(0.5, 0.0, 0.0));
    }

    #[test]
    fn merging_a_grid_quad_keeps_the_rest_closed_around_it() {
        let mut m = prim::grid(3, 3, 3.0);
        let mid = (0..m.faces.len()).find(|&f| m.face_center(f).length() < 1e-9).unwrap();
        let vs = m.faces[mid].verts.clone();
        merge_at(&mut m, &vs, V3::ZERO).unwrap();
        // 16 - 3 verts; the centre quad is gone and its 4 side quads became triangles.
        assert_eq!(counts(&m), (13, 20, 8));
        assert_eq!(m.faces.iter().filter(|f| f.len() == 3).count(), 4);
        assert!((0..m.faces.len()).all(|f| m.face_normal(f).z > 0.99));
    }

    #[test]
    fn collapsing_an_l_goes_to_the_mean_of_its_midpoints() {
        let mut m = prim::grid(2, 2, 2.0); // vertices at -1, 0, 1
        let (a, b, c) = (vert_at(&m, V3::new(-1.0, 0.0, 0.0)), vert_at(&m, V3::ZERO), vert_at(&m, V3::new(0.0, 1.0, 0.0)));
        let sel = collapse_edges(&mut m, &[[a, b], [b, c]]).unwrap();
        assert_eq!(sel.verts.len(), 1);
        assert!(m.verts[sel.verts[0]].distance(V3::new(-0.25, 0.25, 0.0)) < 1e-12); // as in Blender
        // The top-left quad collapses to a wire edge; two quads become triangles.
        assert_eq!(counts(&m), (7, 9, 3));
    }

    #[test]
    fn deleting_a_vertex_or_edge_of_a_quad_keeps_wire_edges() {
        let mut m = prim::plane(2.0);
        delete_verts(&mut m, &[0]).unwrap();
        assert_eq!(counts(&m), (3, 2, 0)); // Blender: V3 E2
        let mut m = prim::plane(2.0);
        let [a, b] = [m.faces[0].verts[0], m.faces[0].verts[1]];
        delete_edges(&mut m, &[[a, b]]).unwrap();
        assert_eq!(counts(&m), (4, 3, 0)); // Blender: V4 E3
    }

    #[test]
    fn deleting_a_grid_corner_face() {
        let mut m = prim::grid(2, 2, 2.0);
        let corner = (0..4).find(|&f| m.face_center(f).x < 0.0 && m.face_center(f).y < 0.0).unwrap();
        delete_faces(&mut m, &[corner], false).unwrap();
        assert_eq!(counts(&m), (8, 10, 3)); // Blender: V8 E10 F3
        let mut m = prim::grid(2, 2, 2.0);
        delete_faces(&mut m, &[corner], true).unwrap();
        assert_eq!(counts(&m), (9, 12, 3)); // only the face goes
    }

    #[test]
    fn bad_indices_are_refused() {
        let mut m = prim::cube(2.0);
        assert!(delete_verts(&mut m, &[]).unwrap_err().contains("nothing to delete"));
        assert!(delete_faces(&mut m, &[6], false).unwrap_err().contains("does not exist"));
        assert!(delete_edges(&mut m, &[[0, 0]]).is_err());
        assert!(merge_at(&mut m, &[0, 1], V3::NAN).unwrap_err().contains("finite"));
    }
}
