//! Primitive meshes, centred on the origin with outward normals. Defaults match Blender's
//! (cube and plane of size 2, unit radii, 32 segments), so counts agree with what agents know.

use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

use crate::{Face, Mesh, V3, ek};

/// How a circle or a cylinder cap is closed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fill {
    /// Leave it open (a circle becomes a ring of wire edges).
    None,
    /// One n-gon.
    Ngon,
    /// A triangle fan around a centre vertex.
    TriFan,
}

pub fn plane(size: f64) -> Mesh {
    grid(1, 1, size)
}

/// A flat grid in the XY plane facing +Z, `x_segments` by `y_segments` quads.
pub fn grid(x_segments: usize, y_segments: usize, size: f64) -> Mesh {
    let (xs, ys) = (x_segments.max(1), y_segments.max(1));
    let h = size / 2.0;
    let mut m = Mesh::new();
    for j in 0..=ys {
        for i in 0..=xs {
            m.add_vert(V3::new(-h + size * i as f64 / xs as f64, -h + size * j as f64 / ys as f64, 0.0));
        }
    }
    let v = |i: usize, j: usize| j * (xs + 1) + i;
    for j in 0..ys {
        for i in 0..xs {
            m.add_face(vec![v(i, j), v(i + 1, j), v(i + 1, j + 1), v(i, j + 1)]);
        }
    }
    m
}

/// Axis-aligned cube with edge length `size`.
pub fn cube(size: f64) -> Mesh {
    box_mesh(V3::splat(size))
}

/// Axis-aligned box with the given dimensions.
pub fn box_mesh(dims: V3) -> Mesh {
    let h = dims / 2.0;
    let verts = vec![
        V3::new(-h.x, -h.y, -h.z),
        V3::new(h.x, -h.y, -h.z),
        V3::new(h.x, h.y, -h.z),
        V3::new(-h.x, h.y, -h.z),
        V3::new(-h.x, -h.y, h.z),
        V3::new(h.x, -h.y, h.z),
        V3::new(h.x, h.y, h.z),
        V3::new(-h.x, h.y, h.z),
    ];
    let faces = vec![vec![0, 3, 2, 1], vec![4, 5, 6, 7], vec![0, 1, 5, 4], vec![2, 3, 7, 6], vec![3, 0, 4, 7], vec![1, 2, 6, 5]];
    Mesh::from_faces(verts, faces)
}

fn ring(m: &mut Mesh, radius: f64, n: usize, z: f64) -> Vec<usize> {
    (0..n)
        .map(|i| {
            let a = TAU * i as f64 / n as f64;
            m.add_vert(V3::new(radius * a.cos(), radius * a.sin(), z))
        })
        .collect()
}

/// Closes `ring` (counter-clockwise seen from +Z); `up` says which way the cap faces.
fn cap(m: &mut Mesh, ring: &[usize], fill: Fill, up: bool) {
    let mut r = ring.to_vec();
    if !up {
        r.reverse();
    }
    match fill {
        Fill::None => {}
        Fill::Ngon => {
            m.add_face(r);
        }
        Fill::TriFan => {
            let c = crate::geom::centroid(&r.iter().map(|&v| m.verts[v]).collect::<Vec<_>>());
            let cv = m.add_vert(c);
            for i in 0..r.len() {
                m.add_face(vec![cv, r[i], r[(i + 1) % r.len()]]);
            }
        }
    }
}

/// Circle in the XY plane. With `Fill::None` it is a ring of wire edges.
pub fn circle(radius: f64, verts: usize, fill: Fill) -> Mesh {
    let mut m = Mesh::new();
    let r = ring(&mut m, radius, verts.max(3), 0.0);
    if fill == Fill::None {
        m.edges = (0..r.len()).map(|i| ek(r[i], r[(i + 1) % r.len()])).collect();
    }
    cap(&mut m, &r, fill, true);
    m
}

/// Cylinder along Z, centred on the origin.
pub fn cylinder(radius: f64, depth: f64, verts: usize, fill: Fill) -> Mesh {
    cone(radius, radius, depth, verts, fill)
}

/// Cone along Z from `radius_bottom` at -depth/2 to `radius_top` at +depth/2. A zero radius
/// ends in a single tip vertex.
pub fn cone(radius_bottom: f64, radius_top: f64, depth: f64, verts: usize, fill: Fill) -> Mesh {
    let n = verts.max(3);
    let mut m = Mesh::new();
    let (zb, zt) = (-depth / 2.0, depth / 2.0);
    let tip = |m: &mut Mesh, z: f64| vec![m.add_vert(V3::new(0.0, 0.0, z))];
    let bottom = if radius_bottom > 0.0 { ring(&mut m, radius_bottom, n, zb) } else { tip(&mut m, zb) };
    let top = if radius_top > 0.0 { ring(&mut m, radius_top, n, zt) } else { tip(&mut m, zt) };
    for i in 0..n {
        let j = (i + 1) % n;
        match (bottom.len(), top.len()) {
            (1, _) => m.add_face(vec![bottom[0], top[j], top[i]]),
            (_, 1) => m.add_face(vec![bottom[i], bottom[j], top[0]]),
            _ => m.add_face(vec![bottom[i], bottom[j], top[j], top[i]]),
        };
    }
    if bottom.len() > 1 {
        cap(&mut m, &bottom, fill, false);
    }
    if top.len() > 1 {
        cap(&mut m, &top, fill, true);
    }
    m
}

/// Latitude-longitude sphere: `segments` around Z, `rings` from pole to pole.
pub fn uv_sphere(radius: f64, segments: usize, rings: usize) -> Mesh {
    let (s, r) = (segments.max(3), rings.max(2));
    let mut m = Mesh::new();
    let top = m.add_vert(V3::new(0.0, 0.0, radius));
    let mut rows = vec![];
    for j in 1..r {
        let phi = PI * j as f64 / r as f64;
        rows.push(ring(&mut m, radius * phi.sin(), s, radius * phi.cos()));
    }
    let bottom = m.add_vert(V3::new(0.0, 0.0, -radius));
    for i in 0..s {
        let k = (i + 1) % s;
        m.add_face(vec![top, rows[0][i], rows[0][k]]);
        for w in rows.windows(2) {
            m.add_face(vec![w[0][i], w[1][i], w[1][k], w[0][k]]);
        }
        let last = rows.last().unwrap();
        m.add_face(vec![bottom, last[k], last[i]]);
    }
    m
}

/// Geodesic sphere: an icosahedron at `subdivisions` = 1, each further level splitting every
/// triangle in four (Blender's default 2 gives 42 vertices, 80 faces).
pub fn ico_sphere(radius: f64, subdivisions: usize) -> Mesh {
    let t = (1.0 + 5f64.sqrt()) / 2.0;
    let mut verts: Vec<V3> = [
        (-1., t, 0.),
        (1., t, 0.),
        (-1., -t, 0.),
        (1., -t, 0.),
        (0., -1., t),
        (0., 1., t),
        (0., -1., -t),
        (0., 1., -t),
        (t, 0., -1.),
        (t, 0., 1.),
        (-t, 0., -1.),
        (-t, 0., 1.),
    ]
    .iter()
    .map(|&(x, y, z)| V3::new(x, y, z).normalize() * radius)
    .collect();
    let mut tris: Vec<[usize; 3]> = vec![
        [0, 11, 5],
        [0, 5, 1],
        [0, 1, 7],
        [0, 7, 10],
        [0, 10, 11],
        [1, 5, 9],
        [5, 11, 4],
        [11, 10, 2],
        [10, 7, 6],
        [7, 1, 8],
        [3, 9, 4],
        [3, 4, 2],
        [3, 2, 6],
        [3, 6, 8],
        [3, 8, 9],
        [4, 9, 5],
        [2, 4, 11],
        [6, 2, 10],
        [8, 6, 7],
        [9, 8, 1],
    ];
    for _ in 1..subdivisions.max(1) {
        let mut mid: HashMap<[usize; 2], usize> = HashMap::new();
        let mut midpoint = |a: usize, b: usize, verts: &mut Vec<V3>| {
            *mid.entry(ek(a, b)).or_insert_with(|| {
                verts.push(((verts[a] + verts[b]) / 2.0).normalize() * radius);
                verts.len() - 1
            })
        };
        let mut next = Vec::with_capacity(tris.len() * 4);
        for [a, b, c] in tris {
            let (ab, bc, ca) = (midpoint(a, b, &mut verts), midpoint(b, c, &mut verts), midpoint(c, a, &mut verts));
            next.extend([[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]);
        }
        tris = next;
    }
    let mut m = Mesh { verts, faces: tris.iter().map(|t| Face::new(t.to_vec())).collect(), ..Default::default() };
    orient_outward(&mut m);
    m
}

/// Torus around Z: `major_segments` around the ring, `minor_segments` around the tube.
pub fn torus(major_radius: f64, minor_radius: f64, major_segments: usize, minor_segments: usize) -> Mesh {
    let (ms, ns) = (major_segments.max(3), minor_segments.max(3));
    let mut m = Mesh::new();
    for i in 0..ms {
        let th = TAU * i as f64 / ms as f64;
        for j in 0..ns {
            let ph = TAU * j as f64 / ns as f64;
            let rho = major_radius + minor_radius * ph.cos();
            m.add_vert(V3::new(rho * th.cos(), rho * th.sin(), minor_radius * ph.sin()));
        }
    }
    let v = |i: usize, j: usize| (i % ms) * ns + (j % ns);
    for i in 0..ms {
        for j in 0..ns {
            m.add_face(vec![v(i, j), v(i + 1, j), v(i + 1, j + 1), v(i, j + 1)]);
        }
    }
    m
}

/// Flips faces of a star-shaped (e.g. convex) mesh that point towards its centre.
fn orient_outward(m: &mut Mesh) {
    let c = crate::geom::centroid(&m.verts);
    for f in 0..m.faces.len() {
        if m.face_normal(f).dot(m.face_center(f) - c) < 0.0 {
            m.faces[f].reverse();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn closed_and_outward(m: &Mesh) {
        m.validate().unwrap();
        let t = crate::Topology::new(m);
        assert!(t.edge_faces.iter().all(|f| f.len() == 2), "closed manifold");
        assert!(m.signed_volume() > 0.0, "normals point out");
    }

    #[test]
    fn counts_match_blender_defaults() {
        let s = |m: &Mesh| (m.verts.len(), m.faces.len());
        assert_eq!(s(&cube(2.0)), (8, 6));
        assert_eq!(s(&uv_sphere(1.0, 32, 16)), (482, 512));
        assert_eq!(s(&ico_sphere(1.0, 2)), (42, 80));
        assert_eq!(s(&cylinder(1.0, 2.0, 32, Fill::Ngon)), (64, 34));
        assert_eq!(s(&cone(1.0, 0.0, 2.0, 32, Fill::Ngon)), (33, 33));
        assert_eq!(s(&torus(1.0, 0.25, 48, 12)), (576, 576));
        assert_eq!(circle(1.0, 32, Fill::None).edges.len(), 32);
    }

    #[test]
    fn solids_are_closed_with_outward_normals() {
        for m in [
            cube(2.0),
            uv_sphere(1.0, 12, 6),
            ico_sphere(1.0, 3),
            cylinder(1.0, 2.0, 8, Fill::TriFan),
            cone(1.0, 0.5, 2.0, 8, Fill::Ngon),
            cone(0.0, 1.0, 1.0, 6, Fill::Ngon),
            torus(1.0, 0.3, 12, 6),
        ] {
            closed_and_outward(&m);
        }
    }
}
