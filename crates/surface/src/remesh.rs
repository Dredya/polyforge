//! Voxel remeshing: inside/outside by winding on a grid, then a surface net (one quad per grid
//! edge that crosses the surface, one vertex per grid cell the surface passes through).

use std::collections::HashMap;

use polyforge_mesh::{Face, Mesh, V3};

use crate::Result;

const MAX_CELLS: f64 = 16.0e6;
/// Layers of grid points kept outside the mesh's bounds on each side.
const PAD: usize = 2;
/// Fraction of a cell the grid is shifted by, so grid lines rarely run exactly through
/// axis-aligned faces, edges or vertices.
const SHIFT: f64 = 0.3719;

/// Where a grid line along one axis crosses a triangle.
struct Hit {
    /// Grid line: index along the next axis plus row length times index along the one after.
    line: usize,
    t: f64,
    /// Change of winding number when the ray passes (+1 entering, -1 leaving).
    w: i32,
    face: usize,
}

/// Grid point dimensions and layout.
struct Grid {
    n: [usize; 3],
    o: V3,
    h: f64,
}

impl Grid {
    fn idx(&self, c: [usize; 3]) -> usize {
        c[0] + self.n[0] * (c[1] + self.n[1] * c[2])
    }

    /// Point `k` along axis `d` on grid line (`iu`, `iv`) of the two following axes.
    fn on_line(d: usize, k: usize, iu: usize, iv: usize) -> [usize; 3] {
        let mut c = [0; 3];
        (c[d], c[(d + 1) % 3], c[(d + 2) % 3]) = (k, iu, iv);
        c
    }

    fn pos(&self, c: [usize; 3]) -> V3 {
        self.o + V3::new(c[0] as f64, c[1] as f64, c[2] as f64) * self.h
    }

    fn cell(&self, c: [usize; 3]) -> usize {
        c[0] + (self.n[0] - 1) * (c[1] + (self.n[1] - 1) * c[2])
    }
}

pub fn voxel_remesh(m: &Mesh, h: f64) -> Result<Mesh> {
    if !(h.is_finite() && h > 0.0) {
        return Err(format!("remesh: voxel_size must be a positive number of metres, got {h}"));
    }
    let tris = m.triangles();
    if tris.is_empty() {
        return Err("remesh: the mesh has no faces to rebuild".into());
    }
    let pts: Vec<[V3; 3]> = tris.iter().map(|(t, _)| t.map(|v| m.verts[v])).collect();
    let (lo, hi) = pts.iter().flatten().fold((V3::INFINITY, V3::NEG_INFINITY), |(lo, hi), &p| (lo.min(p), hi.max(p)));
    let dims = |h: f64| ((hi - lo) / h).to_array().map(|e| e.floor() as usize + 2 * PAD + 2);
    let cells = |h: f64| dims(h).iter().map(|&n| (n - 1) as f64).product::<f64>();
    if cells(h) > MAX_CELLS {
        let mut fit = h * (cells(h) / MAX_CELLS).cbrt();
        while cells(fit) > MAX_CELLS {
            fit *= 1.01;
        }
        let digits = (2 - fit.log10().floor() as i32).max(0) as usize;
        let step = 10f64.powi(-(digits as i32));
        let fit = (fit / step).ceil() * step;
        return Err(format!(
            "remesh: voxel_size {h} needs {:.1} million grid cells (limit 16 million); the smallest voxel_size that fits is {fit:.digits$}",
            cells(h) / 1e6
        ));
    }
    let g = Grid { n: dims(h), o: lo - V3::splat((PAD as f64 + SHIFT) * h), h };
    let faces: Vec<usize> = tris.iter().map(|t| t.1).collect();
    let (mut inside, hits) = classify(&g, &pts, &faces);
    make_manifold(&g, &mut inside);
    let (verts, quads) = surface_net(&g, &inside, &hits);
    if quads.is_empty() {
        return Err(format!(
            "remesh: nothing is enclosed at voxel_size {h} (open sheets and parts thinner than a voxel vanish); close the mesh or use a smaller voxel_size"
        ));
    }
    let faces =
        quads.into_iter().map(|(q, f)| Face { verts: q.to_vec(), mat: m.faces[f].mat, smooth: m.faces[f].smooth, uv: vec![] }).collect();
    Ok(Mesh { verts, faces, ..Default::default() })
}

/// Inside/outside at every grid point: along each axis a ray per grid line sums the signed
/// crossings (non-zero winding = inside, so overlapping parts unite), and two of the three
/// directions must agree, which papers over small holes. Also returns the crossings, sorted
/// by line and position, per axis.
fn classify(g: &Grid, pts: &[[V3; 3]], faces: &[usize]) -> (Vec<bool>, [Vec<Hit>; 3]) {
    let n = g.n;
    let mut votes = vec![0u8; n[0] * n[1] * n[2]];
    let mut all: [Vec<Hit>; 3] = Default::default();
    for (d, hits) in all.iter_mut().enumerate() {
        let (u, v) = ((d + 1) % 3, (d + 2) % 3);
        for (ti, p) in pts.iter().enumerate() {
            // Twice the projected area: the normal's component along the ray.
            let det = (p[1][u] - p[0][u]) * (p[2][v] - p[0][v]) - (p[1][v] - p[0][v]) * (p[2][u] - p[0][u]);
            if det == 0.0 {
                continue;
            }
            let span = |a: usize| {
                let (mn, mx) = p.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(mn, mx), q| (mn.min(q[a]), mx.max(q[a])));
                ((mn - g.o[a]) / g.h).ceil().max(0.0) as usize..=(((mx - g.o[a]) / g.h).floor() as usize).min(n[a] - 1)
            };
            for iv in span(v) {
                for iu in span(u) {
                    let (cu, cv) = (g.o[u] + iu as f64 * g.h, g.o[v] + iv as f64 * g.h);
                    let w = |a: V3, b: V3| ((a[u] - cu) * (b[v] - cv) - (a[v] - cv) * (b[u] - cu)) / det;
                    let (l0, l1, l2) = (w(p[1], p[2]), w(p[2], p[0]), w(p[0], p[1]));
                    if l0 >= 0.0 && l1 >= 0.0 && l2 >= 0.0 {
                        let t = (l0 * p[0][d] + l1 * p[1][d] + l2 * p[2][d]) / (l0 + l1 + l2);
                        hits.push(Hit { line: iu + n[u] * iv, t, w: if det > 0.0 { -1 } else { 1 }, face: faces[ti] });
                    }
                }
            }
        }
        hits.sort_unstable_by(|a, b| a.line.cmp(&b.line).then(a.t.total_cmp(&b.t)));
        for line in hits.chunk_by(|a, b| a.line == b.line) {
            let (iu, iv) = (line[0].line % n[u], line[0].line / n[u]);
            let (mut wind, mut j) = (0, 0);
            // The last point stays outside even where an open mesh never closes the winding.
            for k in 0..n[d] - 1 {
                let t = g.o[d] + k as f64 * g.h;
                while j < line.len() && line[j].t < t {
                    wind += line[j].w;
                    j += 1;
                }
                if wind != 0 {
                    votes[g.idx(Grid::on_line(d, k, iu, iv))] += 1;
                }
            }
        }
    }
    (votes.into_iter().map(|v| v >= 2).collect(), all)
}

/// Corners of a cell face, in order around it (corner bit 0 = +x, 1 = +y, 2 = +z).
const CELL_FACES: [[usize; 4]; 6] = [[0, 2, 6, 4], [1, 3, 7, 5], [0, 1, 5, 4], [2, 3, 7, 6], [0, 1, 3, 2], [4, 5, 7, 6]];

/// For each inside-mask of a cell's corners, the outside corner to turn inside when the cell
/// holds a configuration whose voxel boundary is not a manifold (Latecki's critical
/// configurations): a face with two inside corners only diagonal to each other, or a cell
/// whose two inside (or two outside) corners are only opposite each other.
fn fix_table() -> [Option<usize>; 256] {
    let mut table = [None; 256];
    for (mask, fix) in table.iter_mut().enumerate() {
        let ins = |c: usize| mask >> c & 1 == 1;
        let count = mask.count_ones();
        *fix = match CELL_FACES.iter().find(|f| ins(f[0]) == ins(f[2]) && ins(f[1]) == ins(f[3]) && ins(f[0]) != ins(f[1])) {
            Some(f) => Some(if ins(f[0]) { f[1] } else { f[0] }),
            None if count == 2 => (0..8).find(|&c| ins(c) && ins(c ^ 7)).map(|c| c ^ 1),
            None if count == 6 => (0..8).find(|&c| !ins(c) && !ins(c ^ 7)),
            None => None,
        };
    }
    table
}

/// Turns grid points inside until no critical configuration is left. Only ever adds, so it
/// ends; the border layer never qualifies, so the surface stays closed.
fn make_manifold(g: &Grid, inside: &mut [bool]) {
    let table = fix_table();
    let cn = g.n.map(|n| n - 1);
    let corner = |c: [usize; 3], k: usize| [c[0] + (k & 1), c[1] + (k >> 1 & 1), c[2] + (k >> 2)];
    let fix = |inside: &[bool], c: [usize; 3]| table[(0..8).filter(|&k| inside[g.idx(corner(c, k))]).fold(0, |m, k| m | 1 << k)];
    let mut queue = vec![];
    for z in 0..cn[2] {
        for y in 0..cn[1] {
            for x in 0..cn[0] {
                if fix(inside, [x, y, z]).is_some() {
                    queue.push([x, y, z]);
                }
            }
        }
    }
    while let Some(c) = queue.pop() {
        let Some(k) = fix(inside, c) else { continue };
        let p = corner(c, k);
        inside[g.idx(p)] = true;
        // Re-check every cell that has this point as a corner.
        for k in 0..8 {
            let q = [p[0].wrapping_sub(k & 1), p[1].wrapping_sub(k >> 1 & 1), p[2].wrapping_sub(k >> 2)];
            if (0..3).all(|a| q[a] < cn[a]) {
                queue.push(q);
            }
        }
    }
}

/// One vertex per cell the surface passes through, at the mean of where its edges cross the
/// surface; one quad per crossing grid edge, wound to face from inside to outside. Each quad
/// remembers the face its edge crossed.
fn surface_net(g: &Grid, inside: &[bool], hits: &[Vec<Hit>; 3]) -> (Vec<V3>, Vec<([usize; 4], usize)>) {
    let n = g.n;
    let mut cell_vert: HashMap<usize, usize> = HashMap::new();
    let mut sums: Vec<(V3, f64)> = vec![];
    let mut quads = vec![];
    for d in 0..3 {
        let (u, v) = ((d + 1) % 3, (d + 2) % 3);
        let stride = g.idx(Grid::on_line(d, 1, 0, 0));
        // Crossing edges never touch the outer layer, so the four cells around one all exist.
        for iv in 1..n[v] - 1 {
            for iu in 1..n[u] - 1 {
                let line = iu + n[u] * iv;
                let row = &hits[d][hits[d].partition_point(|x| x.line < line)..hits[d].partition_point(|x| x.line <= line)];
                for k in 0..n[d] - 1 {
                    let a = g.idx(Grid::on_line(d, k, iu, iv));
                    if inside[a] == inside[a + stride] {
                        continue;
                    }
                    // The crossing nearest the outside end bounds the union of overlapping parts.
                    let (t0, t1) = (g.o[d] + k as f64 * g.h, g.o[d] + (k + 1) as f64 * g.h);
                    let within = &row[row.partition_point(|x| x.t < t0)..row.partition_point(|x| x.t < t1)];
                    let hit = if inside[a] { within.last() } else { within.first() };
                    let mut p = g.pos(Grid::on_line(d, k, iu, iv));
                    p[d] = hit.map_or((t0 + t1) / 2.0, |x| x.t);
                    let mid = (t0 + t1) / 2.0;
                    let face =
                        hit.or_else(|| row.iter().min_by(|x, y| (x.t - mid).abs().total_cmp(&(y.t - mid).abs()))).map_or(0, |x| x.face);
                    let mut q = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(du, dv)| {
                        let cell = g.cell(Grid::on_line(d, k, iu + du - 1, iv + dv - 1));
                        let id = *cell_vert.entry(cell).or_insert_with(|| {
                            sums.push((V3::ZERO, 0.0));
                            sums.len() - 1
                        });
                        sums[id].0 += p;
                        sums[id].1 += 1.0;
                        id
                    });
                    if inside[a + stride] {
                        q.reverse();
                    }
                    quads.push((q, face));
                }
            }
        }
    }
    // shortcut: the mean rounds sharp edges and corners within a voxel (a cube loses ~0.7% volume
    // at 20 voxels across, Blender's keeps it), place each vertex by the crossed faces' planes (a
    // QEF, dual contouring) if hard edges must survive.
    (sums.into_iter().map(|(s, c)| s / c).collect(), quads)
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim::{self, Fill};
    use polyforge_mesh::{Mesh, Topology, V3, select};

    use super::*;

    /// Closed, every edge on two faces, every vertex's faces one fan, normals out.
    fn closed_manifold(m: &Mesh) -> std::result::Result<(), String> {
        m.validate()?;
        let t = Topology::new(m);
        if !select::non_manifold_edges(&t).is_empty() {
            return Err(format!("{} non-manifold edges", select::non_manifold_edges(&t).len()));
        }
        for v in 0..m.verts.len() {
            let fs = &t.vert_faces[v];
            let (mut seen, mut stack) = (vec![fs[0]], vec![fs[0]]);
            while let Some(f) = stack.pop() {
                for &e in t.face_edges[f].iter().filter(|&&e| t.edges[e].contains(&v)) {
                    for &g in &t.edge_faces[e] {
                        if !seen.contains(&g) {
                            seen.push(g);
                            stack.push(g);
                        }
                    }
                }
            }
            if seen.len() != fs.len() {
                return Err(format!("vertex {v} joins {} separate fans", fs.len()));
            }
        }
        Ok(())
    }

    #[test]
    fn sphere_is_closed_outward_and_keeps_its_volume() {
        let s = prim::uv_sphere(1.0, 32, 16);
        let r = voxel_remesh(&s, 0.05).unwrap();
        closed_manifold(&r).unwrap();
        assert!(r.faces.iter().all(|f| f.len() == 4));
        let (v0, v1) = (s.signed_volume(), r.signed_volume());
        assert!((v1 / v0 - 1.0).abs() < 0.005, "volume {v1} vs {v0}");
        // Blender 5.3's voxel remesh of the same sphere at 0.05 makes 7434 faces.
        assert!((r.faces.len() as f64 / 7434.0 - 1.0).abs() < 0.05, "{} faces", r.faces.len());
        // Vertices sit on the surface, not on a staircase.
        let off = r.verts.iter().map(|p| (p.length() - 1.0).abs()).fold(0.0, f64::max);
        assert!(off < 0.02, "furthest vertex {off} off the sphere");
    }

    #[test]
    fn overlapping_and_open_parts_become_one_solid() {
        // Two cubes overlapping by half: the union is 1.5 m³, one piece with no inner walls.
        let mut m = prim::cube(1.0);
        let mut b = prim::cube(1.0);
        b.translate(V3::new(0.5, 0.0, 0.0));
        m.append(&b);
        let r = voxel_remesh(&m, 0.05).unwrap();
        closed_manifold(&r).unwrap();
        assert!((r.signed_volume() - 1.5).abs() < 0.03, "union volume {}", r.signed_volume());
        assert_eq!(r.verts.len(), r.faces.len() + 2, "one sphere-like piece (Euler: V - E + F = 2)");
        // A box with its lid missing still remeshes to a closed box.
        let mut open = prim::cube(2.0);
        let top = (0..6).find(|&f| open.face_normal(f).z > 0.9).unwrap();
        open.remove_faces(&[top]);
        let r = voxel_remesh(&open, 0.1).unwrap();
        closed_manifold(&r).unwrap();
        assert!((r.signed_volume() - 8.0).abs() < 0.2, "closed box volume {}", r.signed_volume());
        // Inside-out input still gives outward faces.
        let mut inv = prim::cylinder(1.0, 2.0, 16, Fill::Ngon);
        inv.flip();
        let r = voxel_remesh(&inv, 0.1).unwrap();
        closed_manifold(&r).unwrap();
        assert!(r.signed_volume() > 5.5);
    }

    #[test]
    fn faces_take_material_and_shading_from_the_face_they_cross() {
        let mut m = prim::cube(2.0);
        let top = (0..6).find(|&f| m.face_normal(f).z > 0.9).unwrap();
        m.faces[top].mat = 3;
        m.faces.iter_mut().for_each(|f| f.smooth = true);
        let r = voxel_remesh(&m, 0.1).unwrap();
        assert!(r.faces.iter().all(|f| f.smooth));
        for f in 0..r.faces.len() {
            if r.face_center(f).z > 0.9 && r.face_normal(f).z > 0.9 {
                assert_eq!(r.faces[f].mat, 3);
            } else if r.face_center(f).z < 0.5 {
                assert_eq!(r.faces[f].mat, 0);
            }
        }
    }

    #[test]
    fn random_grids_give_manifold_surfaces_after_repair() {
        let mut seed = 0x9e3779b97f4a7c15u64;
        let mut rand = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let g = Grid { n: [10, 9, 8], o: V3::ZERO, h: 1.0 };
        let mut unrepaired_bad = 0;
        for round in 0..60 {
            let density = [0.2, 0.5, 0.8][round % 3];
            let mut inside: Vec<bool> = (0..g.n.iter().product()).map(|_| rand() < density).collect();
            for z in 0..g.n[2] {
                for y in 0..g.n[1] {
                    for x in 0..g.n[0] {
                        if x == 0 || y == 0 || z == 0 || x == g.n[0] - 1 || y == g.n[1] - 1 || z == g.n[2] - 1 {
                            inside[g.idx([x, y, z])] = false;
                        }
                    }
                }
            }
            let mesh = |inside: &[bool]| {
                let (verts, quads) = surface_net(&g, inside, &Default::default());
                Mesh::from_faces(verts, quads.into_iter().map(|(q, _)| q.to_vec()).collect())
            };
            unrepaired_bad += closed_manifold(&mesh(&inside)).is_err() as usize;
            make_manifold(&g, &mut inside);
            closed_manifold(&mesh(&inside)).unwrap();
        }
        assert!(unrepaired_bad > 50, "the random grids do exercise the repair");
    }

    #[test]
    fn bad_sizes_and_empty_meshes_are_errors() {
        let cube = prim::cube(2.0);
        for bad in [0.0, -0.1, f64::NAN, f64::INFINITY] {
            assert!(voxel_remesh(&cube, bad).is_err());
        }
        let err = voxel_remesh(&cube, 0.001).unwrap_err();
        let fit: f64 = err.rsplit(' ').next().unwrap().parse().unwrap();
        assert!(fit > 0.001 && fit < 0.01, "{err}");
        voxel_remesh(&cube, fit).unwrap();
        assert!(voxel_remesh(&Mesh::from_faces(vec![V3::ZERO], vec![]), 0.1).is_err());
        assert!(voxel_remesh(&prim::plane(2.0), 0.1).unwrap_err().contains("nothing is enclosed"));
    }
}
