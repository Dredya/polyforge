//! Selectors: how an agent says which vertices, edges or faces an op works on, without
//! having to know indices. Geometry in selectors (points, directions, boxes) is world space.
//!
//! "all" | "none" | "selected" | "boundary" | "non_manifold" | "loose" | "marked_sharp" | "seams" | "creases"
//! [3, 4, 5] (indices) | [[0, 1], [1, 2]] (edges as vertex pairs)
//! {"normal": [0,0,1], "angle": 10}      faces facing a direction (degrees)
//! {"where": "z > 0.5 and x < 0"}         by element centre
//! {"box": [[x0,y0,z0], [x1,y1,z1]]}      by element centre (null = unbounded)
//! {"sphere": [[x,y,z], r]}
//! {"nearest": [x,y,z], "count": 1}
//! {"extreme": "+z", "tolerance": 0.0001} elements at the far end of an axis
//! {"material": "Glass"}                  faces using a material (name or slot)
//! {"sharp": 30}                          edges whose faces meet at more than 30°
//! {"loop": <edges>} {"ring": <edges>}    edge loops / rings through the edges
//! {"linked": <sel>}                      everything connected
//! {"grow": <sel>, "steps": 1}            more (negative steps: less)
//! {"region_boundary": <faces>}           the outline of a face region
//! {"faces": <sel>} {"edges": <sel>} {"verts": <sel>}   resolve as that kind first
//! {"and": [..]} {"or": [..]} {"not": <sel>}

use std::collections::BTreeSet;

use polyforge_mesh::{Edge, M4, Mesh, Sel, Topology, V3, ek, geom, select, topo};
use serde_json::Value;

use crate::args::{Res, to_vec3};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Want {
    Verts,
    Edges,
    Faces,
}

impl Want {
    pub fn name(self) -> &'static str {
        match self {
            Want::Verts => "verts",
            Want::Edges => "edges",
            Want::Faces => "faces",
        }
    }
}

pub struct Ctx<'a> {
    /// The mesh in object space (indices refer to it).
    pub mesh: &'a Mesh,
    /// The same mesh moved into world space.
    world: Mesh,
    pub cur: &'a Sel,
    /// The object's material slot names, for {"material": name}.
    pub slots: &'a [String],
    topo: Topology,
}

impl<'a> Ctx<'a> {
    pub fn new(mesh: &'a Mesh, matrix: &M4, cur: &'a Sel, slots: &'a [String]) -> Self {
        let mut world = mesh.clone();
        world.transform(matrix);
        Ctx { topo: Topology::new(mesh), mesh, world, cur, slots }
    }

    pub fn resolve(&self, v: &Value, want: Want) -> Res<Sel> {
        let m = self.mesh;
        Ok(match v {
            Value::String(s) => match s.as_str() {
                "all" => Sel::all(m),
                "none" => Sel::default(),
                "selected" => self.cur.clamp(m),
                "boundary" => Sel::from_edges(m, select::boundary_edges(&self.topo)),
                "non_manifold" => Sel::from_edges(m, select::non_manifold_edges(&self.topo)),
                "marked_sharp" => Sel::from_edges(m, m.sharp.iter().copied()),
                "seams" => Sel::from_edges(m, m.seams.iter().copied()),
                "creases" => Sel::from_edges(m, m.creases.iter().copied()),
                "loose" => {
                    // Vertices no face uses, and wire edges.
                    let wire: Vec<Edge> = (0..self.topo.edges.len()).filter(|&e| self.topo.is_wire(e)).map(|e| self.topo.edges[e]).collect();
                    let mut sel = Sel::from_edges(m, wire);
                    let loose = (0..m.verts.len()).filter(|&v| self.topo.vert_faces[v].is_empty());
                    sel.verts = sel.verts.iter().copied().chain(loose).collect::<BTreeSet<_>>().into_iter().collect();
                    sel
                }
                _ => return Err(format!("unknown selector \"{s}\". Use all, none, selected, boundary, non_manifold, loose, marked_sharp, seams, creases, a list of indices, or an object like {{\"normal\": [0,0,1]}}")),
            },
            Value::Array(items) => self.indices(items, want)?,
            Value::Object(o) => {
                let key = o.keys().find(|k| KEYS.contains(&k.as_str())).ok_or_else(|| {
                    format!("selector {v} has no known key. Keys: {}", KEYS.join(", "))
                })?;
                let inner = &o[key];
                match key.as_str() {
                    "normal" => {
                        let dir = to_vec3(inner).filter(|d| d.length() > 0.0).ok_or("normal: give a direction [x, y, z]")?;
                        let angle = o.get("angle").and_then(Value::as_f64).unwrap_or(10.0).to_radians();
                        Sel::from_faces(m, select::faces_facing(&self.world, dir, angle))
                    }
                    "where" => {
                        let conds = parse_where(inner.as_str().ok_or("where: give a condition like \"z > 0.5 and x < 0\"")?)?;
                        self.by_center(want, |p| conds.iter().all(|(axis, op, val)| op.test(p[*axis], *val)))
                    }
                    "box" => {
                        let corner = |i: usize| -> Res<V3> {
                            let c = inner.get(i).and_then(Value::as_array).filter(|a| a.len() == 3).ok_or("box: give [[x0,y0,z0], [x1,y1,z1]]")?;
                            let inf = if i == 0 { f64::NEG_INFINITY } else { f64::INFINITY };
                            Ok(V3::new(c[0].as_f64().unwrap_or(inf), c[1].as_f64().unwrap_or(inf), c[2].as_f64().unwrap_or(inf)))
                        };
                        let (a, b) = (corner(0)?, corner(1)?);
                        let (lo, hi) = (a.min(b), a.max(b));
                        self.by_center(want, |p| p.cmpge(lo - 1e-9).all() && p.cmple(hi + 1e-9).all())
                    }
                    "sphere" => {
                        let c = inner.get(0).and_then(to_vec3).ok_or("sphere: give [[x, y, z], radius]")?;
                        let r = inner.get(1).and_then(Value::as_f64).ok_or("sphere: give [[x, y, z], radius]")?;
                        self.by_center(want, |p| p.distance(c) <= r + 1e-9)
                    }
                    "nearest" => {
                        let p = to_vec3(inner).ok_or("nearest: give a point [x, y, z]")?;
                        let count = o.get("count").and_then(Value::as_u64).unwrap_or(1) as usize;
                        self.nearest(p, count, want)
                    }
                    "extreme" => {
                        let s = inner.as_str().unwrap_or("");
                        let (sign, axis) = match s.as_bytes() {
                            [b'+' | b'-', a @ (b'x' | b'y' | b'z')] => (if s.starts_with('+') { 1.0 } else { -1.0 }, (a - b'x') as usize),
                            _ => return Err(format!("extreme: give one of +x, -x, +y, -y, +z, -z, got \"{s}\"")),
                        };
                        let tol = o.get("tolerance").and_then(Value::as_f64).unwrap_or(1e-4);
                        let centers = self.centers(want);
                        let best = centers.iter().map(|c| c[axis] * sign).fold(f64::NEG_INFINITY, f64::max);
                        self.by_center(want, |p| p[axis] * sign >= best - tol)
                    }
                    "material" => {
                        let slot = match inner {
                            Value::Number(n) => n.as_u64().map(|n| n as usize),
                            Value::String(name) => self.slots.iter().position(|s| s == name),
                            _ => None,
                        }
                        .ok_or_else(|| format!("material: {inner} is not one of this object's slots {:?}", self.slots))?;
                        Sel::from_faces(m, (0..m.faces.len()).filter(|&f| m.faces[f].mat == slot))
                    }
                    "sharp" => {
                        let deg = inner.as_f64().ok_or("sharp: give an angle in degrees, e.g. {\"sharp\": 30}")?;
                        Sel::from_edges(m, select::sharp_edges(m, &self.topo, deg.to_radians()))
                    }
                    "loop" | "ring" => {
                        // A bare point means the edge nearest to it.
                        let base = match to_vec3(inner) {
                            Some(p) => self.nearest(p, 1, Want::Edges),
                            None => self.resolve(inner, Want::Edges)?,
                        };
                        let mut out = BTreeSet::new();
                        for e in &base.edges {
                            let Some(id) = self.topo.edge(e[0], e[1]) else { continue };
                            let ids = if key == "loop" { topo::edge_loop(m, &self.topo, id) } else { topo::edge_ring(m, &self.topo, id) };
                            out.extend(ids.into_iter().map(|i| self.topo.edges[i]));
                        }
                        Sel::from_edges(m, out)
                    }
                    "linked" => {
                        let base = self.resolve(inner, want)?;
                        let verts = select::linked_verts(&self.topo, &base.verts);
                        Sel::from_verts(m, verts)
                    }
                    "grow" => {
                        let base = self.resolve(inner, want)?;
                        let steps = o.get("steps").and_then(Value::as_i64).unwrap_or(1) as i32;
                        Sel::from_verts(m, select::grow_verts(&self.topo, &base.verts, steps))
                    }
                    "region_boundary" => {
                        let base = self.resolve(inner, Want::Faces)?;
                        Sel::from_edges(m, topo::region_boundary(m, &self.topo, &base.faces).into_iter().map(|(a, b)| ek(a, b)))
                    }
                    "faces" => Sel::from_faces(m, self.resolve(inner, Want::Faces)?.faces),
                    "edges" => Sel::from_edges(m, self.resolve(inner, Want::Edges)?.edges),
                    "verts" => Sel::from_verts(m, self.resolve(inner, Want::Verts)?.verts),
                    "and" | "or" => {
                        let parts = inner.as_array().filter(|a| !a.is_empty()).ok_or(format!("{key}: give a list of selectors"))?;
                        let mut acc = self.resolve(&parts[0], want)?;
                        for p in &parts[1..] {
                            let s = self.resolve(p, want)?;
                            acc = if key == "and" { intersect(&acc, &s) } else { union(&acc, &s) };
                        }
                        acc
                    }
                    "not" => {
                        let s = self.resolve(inner, want)?;
                        let all = Sel::all(m);
                        Sel {
                            verts: minus(&all.verts, &s.verts),
                            edges: minus(&all.edges, &s.edges),
                            faces: minus(&all.faces, &s.faces),
                        }
                    }
                    _ => unreachable!(),
                }
            }
            _ => return Err(format!("a selector can't be {v}: use \"all\", \"selected\", a list of indices or a selector object")),
        })
    }

    fn indices(&self, items: &[Value], want: Want) -> Res<Sel> {
        let m = self.mesh;
        if items.is_empty() {
            return Ok(Sel::default());
        }
        if items.iter().all(|x| x.as_array().is_some_and(|p| p.len() == 2)) {
            let mut edges = vec![];
            for p in items {
                let (a, b) = (p[0].as_u64().ok_or("edge pairs must be vertex indices")? as usize, p[1].as_u64().ok_or("edge pairs must be vertex indices")? as usize);
                if self.topo.edge(a, b).is_none() {
                    return Err(format!("there is no edge between vertices {a} and {b}"));
                }
                edges.push(ek(a, b));
            }
            return Ok(Sel::from_edges(m, edges));
        }
        let idx: Vec<usize> = items.iter().map(|x| x.as_u64().map(|n| n as usize)).collect::<Option<_>>().ok_or("indices must be non-negative integers (or [a, b] vertex pairs for edges)")?;
        match want {
            Want::Faces => {
                if let Some(&bad) = idx.iter().find(|&&f| f >= m.faces.len()) {
                    return Err(format!("face {bad} doesn't exist (the mesh has {} faces)", m.faces.len()));
                }
                Ok(Sel::from_faces(m, idx))
            }
            Want::Verts => {
                if let Some(&bad) = idx.iter().find(|&&v| v >= m.verts.len()) {
                    return Err(format!("vertex {bad} doesn't exist (the mesh has {} vertices)", m.verts.len()));
                }
                Ok(Sel::from_verts(m, idx))
            }
            Want::Edges => Err("edges are vertex pairs, e.g. [[0, 1], [1, 2]]; or use {\"faces\": [3]} for the edges of face 3".into()),
        }
    }

    /// World-space centres of the elements of one kind, in index order (edges in
    /// `Mesh::edge_list` order).
    fn centers(&self, want: Want) -> Vec<V3> {
        let w = &self.world;
        match want {
            Want::Verts => w.verts.clone(),
            Want::Edges => w.edge_list().iter().map(|e| (w.verts[e[0]] + w.verts[e[1]]) / 2.0).collect(),
            Want::Faces => (0..w.faces.len()).map(|f| w.face_center(f)).collect(),
        }
    }

    fn by_center(&self, want: Want, keep: impl Fn(V3) -> bool) -> Sel {
        let centers = self.centers(want);
        let hits = (0..centers.len()).filter(|&i| keep(centers[i]));
        self.of_kind(want, hits.collect())
    }

    fn nearest(&self, p: V3, count: usize, want: Want) -> Sel {
        let centers = self.centers(want);
        let mut order: Vec<usize> = (0..centers.len()).collect();
        order.sort_by(|&a, &b| centers[a].distance_squared(p).total_cmp(&centers[b].distance_squared(p)));
        order.truncate(count.max(1));
        self.of_kind(want, order)
    }

    fn of_kind(&self, want: Want, idx: Vec<usize>) -> Sel {
        let m = self.mesh;
        match want {
            Want::Verts => Sel::from_verts(m, idx),
            Want::Faces => Sel::from_faces(m, idx),
            Want::Edges => {
                let list = m.edge_list();
                Sel::from_edges(m, idx.into_iter().map(|i| list[i]))
            }
        }
    }
}

const KEYS: &[&str] = &[
    "normal", "where", "box", "sphere", "nearest", "extreme", "material", "sharp", "loop", "ring", "linked", "grow",
    "region_boundary", "faces", "edges", "verts", "and", "or", "not",
];

#[derive(Clone, Copy)]
enum Cmp {
    Lt,
    Le,
    Gt,
    Ge,
}

impl Cmp {
    fn test(self, a: f64, b: f64) -> bool {
        match self {
            Cmp::Lt => a < b,
            Cmp::Le => a <= b + 1e-9,
            Cmp::Gt => a > b,
            Cmp::Ge => a >= b - 1e-9,
        }
    }
}

/// "z > 0.5 and x <= 1" → [(2, Gt, 0.5), (0, Le, 1)]
fn parse_where(s: &str) -> Res<Vec<(usize, Cmp, f64)>> {
    let err = || format!("where: can't read \"{s}\"; write conditions like \"z > 0.5 and x <= 1\" (axes x, y, z; < <= > >=)");
    s.split(" and ")
        .map(|c| {
            let c = c.trim();
            let (op, at, len) = ["<=", ">=", "<", ">"]
                .iter()
                .find_map(|o| c.find(o).map(|i| (*o, i, o.len())))
                .ok_or_else(err)?;
            let axis = match c[..at].trim() {
                "x" => 0,
                "y" => 1,
                "z" => 2,
                _ => return Err(err()),
            };
            let val: f64 = c[at + len..].trim().parse().map_err(|_| err())?;
            let cmp = match op {
                "<" => Cmp::Lt,
                "<=" => Cmp::Le,
                ">" => Cmp::Gt,
                _ => Cmp::Ge,
            };
            Ok((axis, cmp, val))
        })
        .collect()
}

fn union(a: &Sel, b: &Sel) -> Sel {
    let u = |x: &[usize], y: &[usize]| x.iter().chain(y).copied().collect::<BTreeSet<_>>().into_iter().collect();
    let ue = |x: &[Edge], y: &[Edge]| x.iter().chain(y).copied().collect::<BTreeSet<_>>().into_iter().collect();
    Sel { verts: u(&a.verts, &b.verts), edges: ue(&a.edges, &b.edges), faces: u(&a.faces, &b.faces) }
}

fn intersect(a: &Sel, b: &Sel) -> Sel {
    fn i<T: Ord + Copy>(x: &[T], y: &[T]) -> Vec<T> {
        let ys: BTreeSet<T> = y.iter().copied().collect();
        x.iter().copied().filter(|v| ys.contains(v)).collect()
    }
    Sel { verts: i(&a.verts, &b.verts), edges: i(&a.edges, &b.edges), faces: i(&a.faces, &b.faces) }
}

fn minus<T: Ord + Copy>(all: &[T], gone: &[T]) -> Vec<T> {
    let g: BTreeSet<T> = gone.iter().copied().collect();
    all.iter().copied().filter(|v| !g.contains(v)).collect()
}

/// Centre of the selected vertices in world space (Blender's median point).
pub fn median(m: &Mesh, matrix: &M4, verts: &[usize]) -> V3 {
    geom::centroid(&verts.iter().map(|&v| matrix.transform_point3(m.verts[v])).collect::<Vec<_>>())
}

#[cfg(test)]
mod tests {
    use super::*;
    use polyforge_mesh::prim;
    use serde_json::json;

    fn ctx(m: &Mesh) -> Ctx<'_> {
        static EMPTY: std::sync::OnceLock<Sel> = std::sync::OnceLock::new();
        Ctx::new(m, &M4::IDENTITY, EMPTY.get_or_init(Sel::default), &[])
    }

    #[test]
    fn common_selectors_on_a_cube() {
        let m = prim::cube(2.0);
        let c = ctx(&m);
        assert_eq!(c.resolve(&json!({"normal": [0, 0, 1]}), Want::Faces).unwrap().faces.len(), 1);
        assert_eq!(c.resolve(&json!({"where": "z > 0"}), Want::Verts).unwrap().verts.len(), 4);
        assert_eq!(c.resolve(&json!({"extreme": "-x"}), Want::Verts).unwrap().verts.len(), 4);
        assert_eq!(c.resolve(&json!({"sharp": 30}), Want::Edges).unwrap().edges.len(), 12);
        assert_eq!(c.resolve(&json!({"faces": {"normal": [0, 0, 1]}}), Want::Edges).unwrap().edges.len(), 4);
        let not_top = c.resolve(&json!({"not": {"normal": [0, 0, 1]}}), Want::Faces).unwrap();
        assert_eq!(not_top.faces.len(), 5);
        let near = c.resolve(&json!({"nearest": [1, 1, 1]}), Want::Verts).unwrap();
        assert_eq!(near.verts.len(), 1);
        assert_eq!(m.verts[near.verts[0]], V3::ONE);
        assert!(c.resolve(&json!({"wher": "z > 0"}), Want::Faces).is_err());
        assert!(c.resolve(&json!([99]), Want::Faces).unwrap_err().contains("doesn't exist"));
    }

    #[test]
    fn loop_through_nearest_edge_of_a_grid() {
        let m = prim::grid(4, 4, 2.0);
        let c = ctx(&m);
        let s = c.resolve(&json!({"loop": {"nearest": [0.25, 0.0, 0.0]}}), Want::Edges).unwrap();
        assert_eq!(s.edges.len(), 4);
    }
}
