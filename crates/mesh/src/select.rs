//! Selections, and the queries that build them. All coordinates are in the mesh's own space.
//!
//! Like Blender, operators leave their result selected (an extrude selects the new cap), and
//! the next operator works on that. A [`Sel`] always holds all three element kinds, flushed
//! from whichever one it was built from.

use std::collections::BTreeSet;

use serde::{Deserialize, Serialize};

use crate::{Edge, Mesh, Topology, V3, ek, geom};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Sel {
    pub verts: Vec<usize>,
    pub edges: Vec<Edge>,
    pub faces: Vec<usize>,
}

impl Sel {
    pub fn is_empty(&self) -> bool {
        self.verts.is_empty() && self.edges.is_empty() && self.faces.is_empty()
    }

    /// Faces plus their edges and vertices.
    pub fn from_faces(m: &Mesh, faces: impl IntoIterator<Item = usize>) -> Sel {
        let faces: BTreeSet<usize> = faces.into_iter().filter(|&f| f < m.faces.len()).collect();
        let mut verts = BTreeSet::new();
        let mut edges = BTreeSet::new();
        for &f in &faces {
            verts.extend(m.faces[f].verts.iter().copied());
            edges.extend(m.faces[f].edges().map(|(a, b)| ek(a, b)));
        }
        Sel { verts: verts.into_iter().collect(), edges: edges.into_iter().collect(), faces: faces.into_iter().collect() }
    }

    /// Edges plus their vertices and the faces whose edges are all selected.
    pub fn from_edges(m: &Mesh, edges: impl IntoIterator<Item = Edge>) -> Sel {
        let edges: BTreeSet<Edge> = edges.into_iter().map(|e| ek(e[0], e[1])).collect();
        let verts: BTreeSet<usize> = edges.iter().flatten().copied().collect();
        let faces = (0..m.faces.len()).filter(|&f| m.faces[f].edges().all(|(a, b)| edges.contains(&ek(a, b)))).collect();
        Sel { verts: verts.into_iter().collect(), edges: edges.into_iter().collect(), faces }
    }

    /// Vertices plus the edges and faces whose vertices are all selected.
    pub fn from_verts(m: &Mesh, verts: impl IntoIterator<Item = usize>) -> Sel {
        let vs: BTreeSet<usize> = verts.into_iter().filter(|&v| v < m.verts.len()).collect();
        let edges = m.edge_list().into_iter().filter(|e| vs.contains(&e[0]) && vs.contains(&e[1])).collect();
        let faces = (0..m.faces.len()).filter(|&f| m.faces[f].verts.iter().all(|v| vs.contains(v))).collect();
        Sel { verts: vs.into_iter().collect(), edges, faces }
    }

    pub fn all(m: &Mesh) -> Sel {
        Sel::from_verts(m, 0..m.verts.len())
    }

    /// Drops indices the mesh no longer has (after an operator that renumbers).
    pub fn clamp(&self, m: &Mesh) -> Sel {
        let n = m.verts.len();
        Sel {
            verts: self.verts.iter().copied().filter(|&v| v < n).collect(),
            edges: self.edges.iter().copied().filter(|e| e[0] < n && e[1] < n).collect(),
            faces: self.faces.iter().copied().filter(|&f| f < m.faces.len()).collect(),
        }
    }
}

/// Faces whose normal is within `max_angle` radians of `dir`.
pub fn faces_facing(m: &Mesh, dir: V3, max_angle: f64) -> Vec<usize> {
    (0..m.faces.len()).filter(|&f| geom::angle(m.face_normal(f), dir) <= max_angle + 1e-9).collect()
}

/// Faces whose centre lies inside the box.
pub fn faces_in_box(m: &Mesh, lo: V3, hi: V3) -> Vec<usize> {
    (0..m.faces.len()).filter(|&f| inside(m.face_center(f), lo, hi)).collect()
}

/// Vertices inside the box.
pub fn verts_in_box(m: &Mesh, lo: V3, hi: V3) -> Vec<usize> {
    (0..m.verts.len()).filter(|&v| inside(m.verts[v], lo, hi)).collect()
}

fn inside(p: V3, lo: V3, hi: V3) -> bool {
    let e = 1e-9;
    p.cmpge(lo - e).all() && p.cmple(hi + e).all()
}

/// Edges whose two faces meet at more than `min_angle` radians (Blender's "Select Sharp
/// Edges"), the usual input for a bevel.
pub fn sharp_edges(m: &Mesh, t: &Topology, min_angle: f64) -> Vec<Edge> {
    (0..t.edges.len()).filter(|&e| t.dihedral(m, e).is_some_and(|a| a > min_angle)).map(|e| t.edges[e]).collect()
}

/// Edges used by exactly one face.
pub fn boundary_edges(t: &Topology) -> Vec<Edge> {
    (0..t.edges.len()).filter(|&e| t.is_boundary(e)).map(|e| t.edges[e]).collect()
}

/// Edges that are not shared by exactly two faces: boundaries, wires, and fins.
pub fn non_manifold_edges(t: &Topology) -> Vec<Edge> {
    (0..t.edges.len()).filter(|&e| !t.is_manifold(e)).map(|e| t.edges[e]).collect()
}

/// All faces connected to `seed` through shared edges (Blender's "Select Linked").
pub fn linked_faces(t: &Topology, seed: &[usize]) -> Vec<usize> {
    let mut seen: BTreeSet<usize> = seed.iter().copied().collect();
    let mut stack: Vec<usize> = seed.to_vec();
    while let Some(f) = stack.pop() {
        for g in t.face_neighbors(f) {
            if seen.insert(g) {
                stack.push(g);
            }
        }
    }
    seen.into_iter().collect()
}

/// All vertices connected to `seed` through edges.
pub fn linked_verts(t: &Topology, seed: &[usize]) -> Vec<usize> {
    let mut seen: BTreeSet<usize> = seed.iter().copied().collect();
    let mut stack: Vec<usize> = seed.to_vec();
    while let Some(v) = stack.pop() {
        for &e in &t.vert_edges[v] {
            let w = t.other_vert(e, v);
            if seen.insert(w) {
                stack.push(w);
            }
        }
    }
    seen.into_iter().collect()
}

/// Grows (steps > 0) or shrinks (steps < 0) a vertex set by edge neighbourhood, Blender's
/// Select More / Less.
pub fn grow_verts(t: &Topology, verts: &[usize], steps: i32) -> Vec<usize> {
    let mut cur: BTreeSet<usize> = verts.iter().copied().collect();
    for _ in 0..steps.unsigned_abs() {
        if steps > 0 {
            let add: Vec<usize> = cur.iter().flat_map(|&v| t.vert_edges[v].iter().map(move |&e| t.other_vert(e, v))).collect();
            cur.extend(add);
        } else {
            let keep: BTreeSet<usize> =
                cur.iter().copied().filter(|&v| t.vert_edges[v].iter().all(|&e| cur.contains(&t.other_vert(e, v)))).collect();
            cur = keep;
        }
    }
    cur.into_iter().collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::prim;

    #[test]
    fn flush_from_verts_and_faces() {
        let m = prim::cube(2.0);
        let top = faces_facing(&m, V3::Z, 0.1);
        assert_eq!(top.len(), 1);
        let s = Sel::from_faces(&m, top.clone());
        assert_eq!((s.verts.len(), s.edges.len()), (4, 4));
        let s2 = Sel::from_verts(&m, s.verts.clone());
        assert_eq!(s2.faces, top);
        assert_eq!(s2.edges.len(), 4);
    }

    #[test]
    fn cube_has_twelve_sharp_edges() {
        let m = prim::cube(2.0);
        let t = Topology::new(&m);
        assert_eq!(sharp_edges(&m, &t, 0.5).len(), 12);
        assert!(boundary_edges(&t).is_empty());
    }
}
