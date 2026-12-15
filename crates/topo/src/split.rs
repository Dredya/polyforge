//! Cutting a mesh apart: detaching faces, separating them into a new mesh, loose parts, edge split.

use std::collections::{BTreeSet, HashMap, HashSet};

use polyforge_mesh::{Edge, Face, Mesh, Sel, Topology, ek};

use crate::Result;
use crate::util::{drop_unused, edges_arg, faces_arg, tidy_marks};

/// Detaches the faces from the rest of the mesh (Y): shared vertices are duplicated.
pub fn split_faces(m: &mut Mesh, faces: &[usize]) -> Result<Sel> {
    let faces = faces_arg(m, faces, "split")?;
    let t = Topology::new(m);
    let chosen: HashSet<usize> = faces.iter().copied().collect();
    let mut on_wire = vec![false; m.verts.len()];
    m.edges.iter().flatten().for_each(|&v| on_wire[v] = true);
    let corners: BTreeSet<usize> = faces.iter().flat_map(|&f| m.faces[f].verts.iter().copied()).collect();
    let groups = corners
        .into_iter()
        .filter(|&v| on_wire[v] || t.vert_faces[v].iter().any(|f| !chosen.contains(f)))
        .map(|v| (v, t.vert_faces[v].iter().copied().filter(|f| chosen.contains(f)).collect()))
        .collect();
    detach(m, groups);
    Ok(Sel::from_faces(m, faces))
}

/// Moves the faces out of `m` into a new mesh (P › Selection).
pub fn separate_faces(m: &mut Mesh, faces: &[usize]) -> Result<Mesh> {
    let faces = faces_arg(m, faces, "separate")?;
    let mut map = vec![None; m.verts.len()];
    let mut out = Mesh::new();
    for &f in &faces {
        let face = &m.faces[f];
        let verts = face.verts.iter().map(|&v| *map[v].get_or_insert_with(|| out.add_vert(m.verts[v]))).collect();
        out.faces.push(Face { verts, ..face.clone() });
    }
    copy_marks(m, &mut out, &map);
    let corners: Vec<usize> = (0..map.len()).filter(|&v| map[v].is_some()).collect();
    m.remove_faces(&faces);
    drop_unused(m, corners);
    tidy_marks(m);
    Ok(out)
}

/// Splits a mesh into its connected pieces (P › By Loose Parts).
pub fn loose_parts(m: &Mesh) -> Vec<Mesh> {
    let mut parent: Vec<usize> = (0..m.verts.len()).collect();
    let pairs = m.faces.iter().flat_map(|f| f.verts.windows(2).map(|w| [w[0], w[1]])).chain(m.edges.iter().copied());
    for [a, b] in pairs {
        let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
        parent[ra.max(rb)] = ra.min(rb);
    }
    // Parts in order of their lowest vertex; each vertex's index within its part.
    let (mut part, mut local, mut parts) = (vec![0; m.verts.len()], vec![0; m.verts.len()], Vec::<Mesh>::new());
    let mut part_of_root = HashMap::new();
    for v in 0..m.verts.len() {
        let p = *part_of_root.entry(find(&mut parent, v)).or_insert_with(|| {
            parts.push(Mesh::new());
            parts.len() - 1
        });
        part[v] = p;
        local[v] = parts[p].add_vert(m.verts[v]);
    }
    for f in &m.faces {
        parts[part[f.verts[0]]].faces.push(Face { verts: f.verts.iter().map(|&v| local[v]).collect(), ..f.clone() });
    }
    for &[a, b] in &m.edges {
        parts[part[a]].edges.push([local[a], local[b]]);
    }
    for (src, pick) in [(&m.sharp, 0), (&m.seams, 1), (&m.creases, 2)] {
        for &[a, b] in src.iter().filter(|e| part[e[0]] == part[e[1]]) {
            let p = &mut parts[part[a]];
            [&mut p.sharp, &mut p.seams, &mut p.creases][pick].insert(ek(local[a], local[b]));
        }
    }
    parts
}

/// Splits the mesh along the edges so faces on either side no longer share them.
pub fn edge_split(m: &mut Mesh, edges: &[Edge]) -> Result<Sel> {
    let t = Topology::new(m);
    let edges = edges_arg(m, &t, edges, "split")?;
    let cut: HashSet<Edge> = edges.iter().copied().collect();
    let ends: BTreeSet<usize> = edges.iter().flatten().copied().collect();
    let mut groups = vec![];
    for v in ends {
        // Fans of faces around v that stay joined across the edges not cut; all but the first get a copy of v.
        let fs = &t.vert_faces[v];
        let mut parent: Vec<usize> = (0..fs.len()).collect();
        for &e in t.vert_edges[v].iter().filter(|&&e| !cut.contains(&t.edges[e])) {
            let around: Vec<usize> = t.edge_faces[e].iter().filter_map(|f| fs.iter().position(|g| g == f)).collect();
            for &i in &around {
                let (ra, rb) = (find(&mut parent, around[0]), find(&mut parent, i));
                parent[ra.max(rb)] = ra.min(rb);
            }
        }
        let mut fans: Vec<(usize, Vec<usize>)> = vec![];
        for (i, &f) in fs.iter().enumerate() {
            let r = find(&mut parent, i);
            match fans.iter_mut().find(|(root, _)| *root == r) {
                Some((_, fan)) => fan.push(f),
                None => fans.push((r, vec![f])),
            }
        }
        groups.extend(fans.into_iter().skip(1).map(|(_, fan)| (v, fan)));
    }
    let copies = detach(m, groups);
    let have: HashSet<Edge> = m.edge_list().into_iter().collect();
    let all = |v: usize| std::iter::once(v).chain(copies.get(&v).into_iter().flatten().copied());
    let split: Vec<Edge> =
        edges.iter().flat_map(|&[a, b]| all(a).flat_map(move |x| all(b).map(move |y| ek(x, y)))).filter(|e| have.contains(e)).collect();
    Ok(Sel::from_edges(m, split))
}

/// Gives each `(vertex, faces)` group its own copy of the vertex in those faces. Edge marks follow onto
/// the copied edges. Returns the copies made of each vertex.
fn detach(m: &mut Mesh, groups: Vec<(usize, Vec<usize>)>) -> HashMap<usize, Vec<usize>> {
    let mut copies: HashMap<usize, Vec<usize>> = HashMap::new();
    for (v, faces) in groups {
        let c = m.add_vert(m.verts[v]);
        for f in faces {
            if let Some(i) = m.faces[f].corner_of(v) {
                m.faces[f].verts[i] = c;
            }
        }
        copies.entry(v).or_default().push(c);
    }
    let have: HashSet<Edge> = m.edge_list().into_iter().collect();
    let all = |v: usize| std::iter::once(v).chain(copies.get(&v).into_iter().flatten().copied());
    for marks in [&mut m.sharp, &mut m.seams, &mut m.creases] {
        let moved: Vec<Edge> =
            marks.iter().flat_map(|&[a, b]| all(a).flat_map(move |x| all(b).map(move |y| ek(x, y)))).filter(|e| have.contains(e)).collect();
        marks.extend(moved);
    }
    tidy_marks(m);
    copies
}

/// Copies `src`'s edge marks onto `dst` through the vertex map, where `dst` has that edge.
fn copy_marks(src: &Mesh, dst: &mut Mesh, map: &[Option<usize>]) {
    let have: HashSet<Edge> = dst.edge_list().into_iter().collect();
    let moved = |marks: &BTreeSet<Edge>| -> Vec<Edge> {
        marks.iter().filter_map(|&[a, b]| Some(ek(map[a]?, map[b]?))).filter(|e| have.contains(e)).collect()
    };
    let (sharp, seams, creases) = (moved(&src.sharp), moved(&src.seams), moved(&src.creases));
    dst.sharp.extend(sharp);
    dst.seams.extend(seams);
    dst.creases.extend(creases);
}

fn find(parent: &mut [usize], mut x: usize) -> usize {
    while parent[x] != x {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    x
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim;
    use polyforge_mesh::{V2, V3};

    use super::*;
    use crate::util::testing::{closed, counts};

    #[test]
    fn split_faces_detaches_them() {
        let mut m = prim::grid(2, 1, 2.0);
        m.faces[0].uv = vec![V2::ZERO, V2::X, V2::ONE, V2::Y];
        m.seams.insert(ek(1, 4));
        let sel = split_faces(&mut m, &[0]).unwrap();
        assert_eq!(counts(&m), (8, 8, 2, vec![4, 4])); // the shared edge 1-4 is now two edges
        assert_eq!(sel.faces, vec![0]);
        assert_eq!(m.faces[0].uv.len(), 4);
        assert_eq!(m.seams.len(), 2, "the seam is on both copies");
        assert!(m.faces[0].verts.iter().all(|v| !m.faces[1].verts.contains(v)));
    }

    #[test]
    fn separating_faces_moves_them_out() {
        let mut m = prim::cube(2.0);
        m.sharp.insert(ek(4, 5));
        let top: Vec<usize> = (0..6).filter(|&f| m.face_normal(f).z > 0.9).collect();
        m.faces[top[0]].mat = 2;
        let part = separate_faces(&mut m, &top).unwrap();
        assert_eq!(counts(&part), (4, 4, 1, vec![4]));
        assert_eq!((part.faces[0].mat, part.sharp.len()), (2, 1));
        assert!(part.face_normal(0).z > 0.9);
        assert_eq!(counts(&m), (8, 12, 5, vec![4; 5])); // the top ring stays for the sides
        assert!(separate_faces(&mut m, &[9]).is_err());
    }

    #[test]
    fn loose_parts_follow_faces_and_wire_edges() {
        let mut m = prim::cube(2.0);
        let mut other = prim::cube(1.0);
        other.translate(V3::X * 5.0);
        m.append(&other);
        let w = m.add_vert(V3::Y * 9.0);
        m.edges.push([0, w]); // a wire edge joins this vertex to the first cube
        m.add_vert(V3::Z * 9.0); // a loose vertex is a part of its own
        let parts = loose_parts(&m);
        let sizes: Vec<(usize, usize, usize, Vec<usize>)> = parts.iter().map(counts).collect();
        assert_eq!(sizes, vec![(9, 13, 6, vec![4; 6]), (8, 12, 6, vec![4; 6]), (1, 0, 0, vec![])]);
        assert!(closed(&parts[1]) && (parts[0].signed_volume() - 8.0).abs() < 1e-9 && parts[1].signed_volume() > 0.99);
        assert!(loose_parts(&Mesh::new()).is_empty());
    }

    #[test]
    fn edge_split_counts_match_blender() {
        let mut m = prim::cube(2.0);
        let all = m.edge_list();
        let sel = edge_split(&mut m, &all).unwrap();
        assert_eq!(counts(&m), (24, 24, 6, vec![4; 6])); // Blender: 24 verts
        assert_eq!(sel.edges.len(), 24);
        let mut m = prim::grid(2, 2, 2.0);
        edge_split(&mut m, &[[1, 4]]).unwrap(); // from a side's middle to the centre
        assert_eq!((m.verts.len(), m.edge_list().len()), (10, 13)); // Blender: V10 E13
        let mut m = prim::cube(2.0);
        edge_split(&mut m, &[[4, 5]]).unwrap();
        assert_eq!(m, prim::cube(2.0)); // Blender: one edge of a closed fan changes nothing
        let mut m = prim::cube(2.0);
        let top: Vec<Edge> = m.edge_list().into_iter().filter(|e| m.verts[e[0]].z > 0.0 && m.verts[e[1]].z > 0.0).collect();
        edge_split(&mut m, &top).unwrap();
        assert_eq!(m.verts.len(), 12); // Blender: 12
        assert!(m.signed_volume() > 7.99);
    }
}
