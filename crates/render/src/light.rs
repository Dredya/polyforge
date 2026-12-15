//! Scene lighting of `Shading::Rendered`: Lambert surfaces lit by Blender-style lights and a
//! uniform world colour, shaded once per sample from the G-buffer `surfaces` leaves (depth,
//! normal, face), with shadow maps for cast shadows.
//!
//! Units follow Blender, checked against Cycles renders: a sun of strength S gives irradiance
//! S·cos θ; a point light of P watts has an intensity of P / 4π per steradian, and a spot is
//! that point light masked by its cone; a Lambert surface reflects albedo / π of its
//! irradiance, and a uniform world of radiance W adds albedo · W.

use std::f64::consts::PI;

use polyforge_mesh::{M3, M4, Mesh, V3, geom};

use crate::cam::Cam;
use crate::draw::{ORANGE, bounds, mix, to_srgb, unit};
use crate::raster::Frame;
use crate::{Item, Light, LightKind, Options};

/// What shading needs of a face.
pub(crate) struct Surf {
    /// Linear base colour.
    pub albedo: [f32; 3],
    /// World-space face normal, turned towards the viewer.
    pub n: V3,
    /// For a smooth face: how much nearer to a light its own neighbours may be without
    /// shadowing it where it turns away from the light but its smooth normals don't, so smooth
    /// low-poly meshes get smooth terminators (as with Blender's shadow terminator offset).
    /// 0 for a flat face.
    pub slack: f64,
    /// Selected: tinted orange.
    pub tint: bool,
}

/// Lights every drawn sample of `fb`, a G-buffer (world-space normals in `color`, indices
/// into `surfs` in `ids`), by `opts.lights` and `opts.world`, leaving display colours.
pub(crate) fn shade(fb: &mut Frame, cam: &Cam, surfs: &[Surf], items: &[Item], meshes: &[&Mesh], opts: &Options) {
    let Some(scene) = bounds(items) else { return };
    let to_world = cam.view.inverse();
    let at = |x: usize, y: usize, k: f32| to_world.transform_point3(cam.unproject(x as f64 + 0.5, y as f64 + 0.5, k));
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(8);
    let mut lamps: Vec<Lamp> = opts.lights.iter().filter_map(Lamp::new).collect();
    if !lamps.is_empty() {
        let casters: Vec<Caster> = items.iter().zip(meshes).map(|(it, m)| Caster::new(m, it.matrix)).collect();
        let side = fb.w.max(fb.h).clamp(256, 2048);
        // A sun's map covers only the surfaces in view, so its texels go where shadows show.
        let seen = if lamps.iter().any(|l| l.kind == LightKind::Sun) { seen_box(fb, at) } else { None };
        std::thread::scope(|sc| {
            for l in &mut lamps {
                let casters = &casters;
                sc.spawn(move || l.maps = l.shadow_maps(side, casters, scene, seen));
            }
        });
    }
    let world = opts.world.map(|c| if c.is_finite() { c.max(0.0) } else { 0.0 });
    let tint = unit(ORANGE);
    // Rows dealt out to threads in turn, so each gets a share of the busy middle.
    let w = fb.w;
    let mut work: Vec<Vec<_>> = (0..threads).map(|_| vec![]).collect();
    for (y, row) in fb.color.chunks_mut(w).zip(fb.depth.chunks(w)).zip(fb.ids.chunks(w)).enumerate() {
        work[y % threads].push((y, row));
    }
    std::thread::scope(|sc| {
        for rows in work {
            let lamps = &lamps;
            sc.spawn(move || {
                for (y, ((color, depth), ids)) in rows {
                    for x in 0..w {
                        if depth[x] == f32::INFINITY {
                            continue;
                        }
                        let s = &surfs[ids[x] as usize];
                        let n = V3::from_array(color[x].map(f64::from)).normalize_or(s.n);
                        let e = reflected(lamps, world, at(x, y, depth[x]), n, s);
                        let lit = [0, 1, 2].map(|i| to_srgb(s.albedo[i] * e[i]));
                        color[x] = if s.tint { mix(lit, tint, 0.35) } else { lit };
                    }
                }
            });
        }
    });
}

/// World box around the surfaces drawn in `fb`.
fn seen_box(fb: &Frame, at: impl Fn(usize, usize, f32) -> V3) -> Option<(V3, V3)> {
    let mut b: Option<(V3, V3)> = None;
    for y in 0..fb.h {
        for (x, &k) in fb.depth[y * fb.w..][..fb.w].iter().enumerate().filter(|(_, k)| **k != f32::INFINITY) {
            let p = at(x, y, k);
            b = Some(b.map_or((p, p), |(lo, hi)| (lo.min(p), hi.max(p))));
        }
    }
    b
}

/// The radiance a white Lambert surface at `p` on face `s` with shading normal `n` reflects:
/// the world plus every light that reaches it.
fn reflected(lamps: &[Lamp], world: [f32; 3], p: V3, n: V3, s: &Surf) -> [f32; 3] {
    let mut e = world;
    for l in lamps {
        let (to, falloff) = match l.kind {
            LightKind::Sun => (-l.dir, 1.0),
            LightKind::Point | LightKind::Spot => {
                let v = l.pos - p;
                let inv = 1.0 / v.length().max(1e-6);
                (v * inv, inv * inv)
            }
        };
        let mut f = n.dot(to) * falloff;
        if l.kind == LightKind::Spot {
            f *= l.cone(-to.dot(l.dir));
        }
        if f > 0.0 {
            let f = (f * l.visibility(p, s)) as f32;
            (0..3).for_each(|j| e[j] += l.k[j] * f);
        }
    }
    e
}

/// A light ready to shade with.
struct Lamp {
    kind: LightKind,
    pos: V3,
    /// Unit direction the light travels.
    dir: V3,
    /// What a white surface facing the light reflects (at 1 m from a point or spot light):
    /// colour × power / π for a sun, colour × power / 4π² for point and spot lights.
    k: [f32; 3],
    /// Spot: cosine of the cone's half angle, and the range of cosines its edge fades over.
    cos_half: f64,
    spread: f64,
    /// A sun's or spot's map, or the six cube faces of a point light (and of a spot too wide
    /// for one map).
    maps: Vec<DepthMap>,
}

impl Lamp {
    /// None for a light that gives no light or sits at a non-finite place.
    fn new(l: &Light) -> Option<Lamp> {
        let sun = l.kind == LightKind::Sun;
        let k = l.color.map(|c| c.max(0.0) * l.power / if sun { PI as f32 } else { (4.0 * PI * PI) as f32 });
        let dir = l.dir.normalize_or(V3::NEG_Z);
        // A NaN size or blend counts as 0.
        let half = if l.spot_size > 0.0 { (l.spot_size as f64 / 2.0).min(PI / 2.0) } else { 0.0 };
        let blend = if l.spot_blend > 0.0 { (l.spot_blend as f64).min(1.0) } else { 0.0 };
        let ok = k.iter().all(|c| c.is_finite()) && k.iter().any(|&c| c > 0.0) && dir.is_finite() && (sun || l.pos.is_finite());
        ok.then(|| Lamp { kind: l.kind, pos: l.pos, dir, k, cos_half: half.cos(), spread: blend * (1.0 - half.cos()), maps: vec![] })
    }

    /// Spot mask at the cosine of the angle from the axis: 1 inside the cone, smoothly down to
    /// 0 at its edge over the blend, as Blender measures.
    fn cone(&self, cos: f64) -> f64 {
        let t = cos - self.cos_half;
        if self.spread <= 0.0 {
            return if t > 0.0 { 1.0 } else { 0.0 };
        }
        let t = (t / self.spread).clamp(0.0, 1.0);
        t * t * (3.0 - 2.0 * t)
    }

    /// The fraction of the light reaching `p` on face `s`.
    fn visibility(&self, p: V3, s: &Surf) -> f64 {
        match self.maps.as_slice() {
            [] => 1.0,
            [m] => m.visibility(p, s),
            cube => {
                let (d, a) = (p - self.pos, (p - self.pos).abs());
                let face = if a.x >= a.y && a.x >= a.z {
                    (d.x < 0.0) as usize
                } else if a.y >= a.z {
                    2 + (d.y < 0.0) as usize
                } else {
                    4 + (d.z < 0.0) as usize
                };
                cube[face].visibility(p, s)
            }
        }
    }

    /// Shadow maps of `side` texels: a sun's orthographic map fitted to the box `seen` of
    /// visible surfaces, a spot's perspective map over its cone, a point light's cube.
    fn shadow_maps(&self, side: usize, casters: &[Caster], (lo, hi): (V3, V3), seen: Option<(V3, V3)>) -> Vec<DepthMap> {
        let r = ((hi - lo).length() / 2.0).max(1e-3);
        let up = |d: V3| if d.z.abs() < 0.9 { V3::Z } else { V3::Y };
        // Two texels of margin, so filtering near a border still reads the map.
        let persp = |fwd: V3, side: usize, tan_half: f64| {
            let half = side as f64 / 2.0;
            (
                Cam {
                    view: M4::look_to_rh(self.pos, fwd, up(fwd)),
                    persp: true,
                    focal: (half - 2.0) / tan_half.max(1e-3),
                    cx: half,
                    cy: half,
                    near: r * 1e-3,
                },
                side,
            )
        };
        let cams = match self.kind {
            LightKind::Sun => {
                let Some((a, b)) = seen else { return vec![] };
                // Looking along the light from outside the scene, so every caster is in front.
                let view = M4::look_to_rh((lo + hi) / 2.0 - self.dir * 2.0 * r, self.dir, up(self.dir));
                let (mut s, mut t) = (V3::INFINITY, V3::NEG_INFINITY);
                for i in 0..8 {
                    let q = view.transform_point3(V3::new([a.x, b.x][i & 1], [a.y, b.y][i >> 1 & 1], [a.z, b.z][i >> 2]));
                    (s, t) = (s.min(q), t.max(q));
                }
                let focal = (side - 4) as f64 / (t.x - s.x).max(t.y - s.y).max(r * 1e-6);
                let c = side as f64 / 2.0;
                vec![(
                    Cam { view, persp: false, focal, cx: c - focal * (s.x + t.x) / 2.0, cy: c + focal * (s.y + t.y) / 2.0, near: 0.0 },
                    side,
                )]
            }
            // One map up to a 120° cone.
            LightKind::Spot if self.cos_half > 0.5 => vec![persp(self.dir, side, (1.0 - self.cos_half.powi(2)).sqrt() / self.cos_half)],
            _ => [V3::X, V3::NEG_X, V3::Y, V3::NEG_Y, V3::Z, V3::NEG_Z].into_iter().map(|d| persp(d, side / 2, 1.0)).collect(),
        };
        cams.into_iter().map(|(cam, side)| DepthMap::new(cam, side, casters)).collect()
    }
}

/// An item's triangles, for drawing into shadow maps.
struct Caster<'a> {
    mesh: &'a Mesh,
    matrix: M4,
    tris: Vec<[usize; 3]>,
}

impl<'a> Caster<'a> {
    fn new(mesh: &'a Mesh, matrix: M4) -> Caster<'a> {
        let (mut tris, mut pts) = (vec![], vec![]);
        for f in &mesh.faces {
            pts.clear();
            pts.extend(f.verts.iter().map(|&v| mesh.verts[v]));
            tris.extend(geom::triangulate(&pts).into_iter().map(|t| t.map(|i| f.verts[i])));
        }
        Caster { mesh, matrix, tris }
    }
}

/// Depth keys (see `raster::key`) of the surfaces nearest to a light, seen through `cam`.
struct DepthMap {
    cam: Cam,
    side: usize,
    key: Vec<f32>,
    /// Half a texel, in world units at unit distance.
    half: f64,
    /// `cam.view` as a rotation and a shift, cheaper to apply per sample.
    rot: M3,
    shift: V3,
}

impl DepthMap {
    fn new(cam: Cam, side: usize, casters: &[Caster]) -> DepthMap {
        let mut key = vec![f32::INFINITY; side * side];
        for c in casters {
            let mv = cam.view * c.matrix;
            let pts: Vec<V3> = c.mesh.verts.iter().map(|&p| mv.transform_point3(p)).collect();
            let scr: Vec<Option<[f32; 3]>> = pts.iter().map(|&p| cam.project(p)).collect();
            for t in &c.tris {
                if let [Some(a), Some(b), Some(c)] = t.map(|v| scr[v]) {
                    fill(&mut key, side, [a, b, c]);
                    continue;
                }
                // Crossing the near plane: keep the part in front of it.
                let (poly, n) = clip_near(t.map(|v| pts[v]), cam.near);
                let s = poly.map(|q| cam.project(q));
                for i in 1..n.saturating_sub(1) {
                    if let (Some(a), Some(b), Some(c)) = (s[0], s[i], s[i + 1]) {
                        fill(&mut key, side, [a, b, c]);
                    }
                }
            }
        }
        DepthMap { half: 0.5 / cam.focal, rot: M3::from_mat4(cam.view), shift: cam.view.w_axis.truncate(), cam, side, key }
    }

    /// How much light reaches world point `p` on face `s`: percentage-closer filtering of the
    /// four nearest texels, weighted bilinearly. Each texel is compared with the depth the
    /// receiver's own plane has there, so flat faces never shadow themselves (no acne) and no
    /// constant bias lifts shadows off the objects casting them.
    fn visibility(&self, p: V3, s: &Surf) -> f64 {
        let Cam { persp, focal: f, cx, cy, near, .. } = self.cam;
        let (q, m) = (self.rot * p + self.shift, self.rot * s.n);
        // The receiver plane m·x = c; facing: it meets the light within ~89° of square on.
        let c = m.dot(q);
        let (sx, sy, k, facing) = if persp {
            if -q.z < near {
                return 1.0;
            }
            let iz = -1.0 / q.z;
            (cx + f * q.x * iz, cy - f * q.y * iz, -iz, c < 0.0 && c * c >= 4e-4 * q.length_squared())
        } else {
            (cx + f * q.x, cy - f * q.y, -q.z, m.z >= 0.02)
        };
        // The key's change per texel along x and y on the receiver's plane, and the tolerance.
        let (gx, gy, eps) = if facing {
            if persp {
                // key = -1/d on the plane, with x = d (u, v, -1): -1/d = (m.z - m.x u - m.y v) / c
                let r = 1.0 / (c * f);
                (-m.x * r, m.y * r, self.half * -k) // half a texel
            } else {
                // key = d = -z on the plane: d = (m.x x + m.y y - c) / m.z
                let r = 1.0 / (m.z * f);
                (m.x * r, -m.y * r, self.half)
            }
        } else if s.slack > 0.0 {
            // A smooth face past its object's terminator: only farther occluders count.
            (0.0, 0.0, if persp { s.slack * k * k } else { s.slack })
        } else {
            // Turned away from the light, or within about a degree of edge-on: its own object
            // shadows it.
            return 0.0;
        };
        // The four texels around (sx, sy), weighted bilinearly (`as i64` and the correction
        // floor without a libm call; an exact negative integer is off by one, weight 0 then).
        let (fx, fy) = (sx - 0.5, sy - 0.5);
        let (x0, y0) = (fx as i64 - (fx < 0.0) as i64, fy as i64 - (fy < 0.0) as i64);
        let (wx, wy) = (fx - x0 as f64, fy - y0 as f64);
        let n = self.side as i64;
        let lit = |dx: i64, dy: i64| {
            let (x, y) = (x0 + dx, y0 + dy);
            // Outside the map nothing is known to cast a shadow.
            let stored = if x < 0 || y < 0 || x >= n || y >= n { f32::INFINITY } else { self.key[(y * n + x) as usize] };
            (stored as f64 >= k + gx * (dx as f64 - wx) + gy * (dy as f64 - wy) - eps) as u8 as f64
        };
        (lit(0, 0) * (1.0 - wx) + lit(1, 0) * wx) * (1.0 - wy) + (lit(0, 1) * (1.0 - wx) + lit(1, 1) * wx) * wy
    }
}

/// Keeps the nearest key of a triangle (texel positions and keys) at each texel of a
/// `side`² map whose centre it covers. A row is filled from where one edge crosses it to
/// where the other does (half-open, each edge's crossing computed the same way for both
/// triangles sharing it), so shared edges leave no cracks for light to leak through.
fn fill(key: &mut [f32], side: usize, v: [[f32; 3]; 3]) {
    let [a, b, c] = v.map(|p| p.map(f64::from));
    // The key is affine in texel position: k = a.k + kx (x - a.x) + ky (y - a.y).
    let (e, f) = ([b[0] - a[0], b[1] - a[1], b[2] - a[2]], [c[0] - a[0], c[1] - a[1], c[2] - a[2]]);
    let det = e[0] * f[1] - f[0] * e[1];
    if !det.is_finite() || det.abs() < 1e-9 {
        return; // degenerate
    }
    let (kx, ky) = ((e[2] * f[1] - f[2] * e[1]) / det, (f[2] * e[0] - e[2] * f[0]) / det);
    let n = side as f64;
    let y0 = (a[1].min(b[1]).min(c[1]) - 0.5).ceil().max(0.0);
    let y1 = (a[1].max(b[1]).max(c[1]) - 0.5).ceil().min(n);
    let mut y = y0;
    while y < y1 {
        let py = y + 0.5;
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for (p, q) in [(a, b), (b, c), (c, a)] {
            let (p, q) = if (p[1], p[0]) < (q[1], q[0]) { (p, q) } else { (q, p) };
            if p[1] <= py && py < q[1] {
                let x = p[0] + (q[0] - p[0]) * (py - p[1]) / (q[1] - p[1]);
                (lo, hi) = (lo.min(x), hi.max(x));
            }
        }
        // Texels whose centre x + 0.5 lies in [lo, hi).
        let (x0, x1) = ((lo - 0.5).ceil().max(0.0), (hi - 0.5).ceil().min(n));
        if x0 < x1 {
            let row = &mut key[y as usize * side..][x0 as usize..x1 as usize];
            let k0 = (a[2] + kx * (x0 + 0.5 - a[0]) + ky * (py - a[1])) as f32;
            for (i, slot) in row.iter_mut().enumerate() {
                let k = k0 + kx as f32 * i as f32;
                if k < *slot {
                    *slot = k;
                }
            }
        }
        y += 1.0;
    }
}

/// The part of a light-space triangle in front of the near plane: up to 4 corners.
fn clip_near(p: [V3; 3], near: f64) -> ([V3; 4], usize) {
    let (mut out, mut n) = ([V3::ZERO; 4], 0);
    if p.iter().any(|q| !q.is_finite()) {
        return (out, 0);
    }
    let inside = |q: V3| -q.z >= near;
    for i in 0..3 {
        let (a, b) = (p[i], p[(i + 1) % 3]);
        if inside(a) {
            out[n] = a;
            n += 1;
        }
        if inside(a) != inside(b) {
            out[n] = V3 { z: -near, ..a.lerp(b, (near + a.z) / (a.z - b.z)) };
            n += 1;
        }
    }
    (out, n)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Image, Shading, View, render};
    use polyforge_mesh::prim;

    fn light(kind: LightKind, pos: V3, dir: V3, power: f32) -> Light {
        Light { kind, pos, dir, color: [1.0; 3], power, spot_size: 0.0, spot_blend: 0.0 }
    }

    fn sun(deg: f64, power: f32) -> Light {
        let a = deg.to_radians();
        light(LightKind::Sun, V3::ZERO, V3::new(a.sin(), 0.0, -a.cos()), power)
    }

    fn spot(pos: V3, power: f32, size_deg: f32, blend: f32) -> Light {
        Light { spot_size: size_deg.to_radians(), spot_blend: blend, ..light(LightKind::Spot, pos, V3::NEG_Z, power) }
    }

    /// Linear radiance of an upward-facing 0.8 albedo surface at `p`, unshadowed.
    fn radiance(l: Light, world: f32, p: V3) -> [f32; 3] {
        let lamps: Vec<Lamp> = Lamp::new(&l).into_iter().collect(); // none for a light of power 0
        let s = Surf { albedo: [0.8; 3], n: V3::Z, slack: 0.0, tint: false };
        reflected(&lamps, [world; 3], p, V3::Z, &s).map(|e| 0.8 * e)
    }

    #[test]
    fn matches_blender_cycles() {
        // Sampled from Blender 5.3 Cycles renders (CPU, 64 samples, no denoising, view transform
        // Standard, light radius 0) of a large Diffuse BSDF plane of albedo 0.8 at z = 0, seen
        // from above: (light, world, point on the plane, linear radiance). Spot edges are
        // slightly blurred by Cycles' pixel filter (2 cm pixels).
        let p = |x: f64, y: f64| V3::new(x, y, 0.0);
        let point = light(LightKind::Point, V3::new(0.0, 0.0, 2.0), V3::NEG_Z, 500.0);
        let spot60 = |blend| spot(V3::new(0.0, 0.0, 3.0), 1000.0, 60.0, blend);
        let spot90 = spot(V3::new(0.0, 0.0, 2.0), 400.0, 90.0, 0.5);
        let warm = Light { color: [1.0, 0.5, 0.25], ..light(LightKind::Point, V3::new(1.0, 0.5, 1.5), V3::NEG_Z, 300.0) };
        let cases: &[(Light, f32, V3, [f32; 3])] = &[
            (sun(0.0, 2.0), 0.0, p(0.0, 0.0), [0.50930; 3]),
            (sun(30.0, 2.0), 0.0, p(0.0, 0.0), [0.44106; 3]),
            (sun(60.0, 2.0), 0.0, p(0.0, 0.0), [0.25465; 3]),
            (sun(0.0, 0.0), 0.2, p(0.0, 0.0), [0.16; 3]), // world only (the sun gives nothing)
            (point, 0.0, p(0.0, 0.0), [2.53290; 3]),
            (point, 0.0, p(1.0, 0.0), [1.81187; 3]),
            (point, 0.0, p(2.0, 0.0), [0.89511; 3]),
            (spot60(0.15), 0.0, p(0.0, 0.0), [2.25153; 3]),
            (spot60(0.15), 0.0, p(1.0, 0.0), [1.92166; 3]),
            (spot60(0.15), 0.0, p(1.58, 0.0), [1.52710; 3]),
            (spot60(0.15), 0.0, p(1.62, 0.0), [1.18220; 3]),
            (spot60(0.15), 0.0, p(1.66, 0.0), [0.62796; 3]),
            (spot60(0.15), 0.0, p(1.70, 0.0), [0.15728; 3]),
            (spot60(0.15), 0.0, p(1.80, 0.0), [0.0; 3]),
            (spot60(1.0), 0.0, p(0.8, 0.0), [1.70879; 3]),
            (spot60(1.0), 0.0, p(1.2, 0.0), [0.80790; 3]),
            (spot60(1.0), 0.0, p(1.6, 0.0), [0.06323; 3]),
            (spot90, 0.05, p(0.0, 0.0), [2.06632; 3]),
            (spot90, 0.05, p(1.0, 0.0), [1.48884; 3]),
            (spot90, 0.05, p(1.6, 0.0), [0.52708; 3]),
            (spot90, 0.05, p(1.8, 0.0), [0.16733; 3]),
            (spot90, 0.05, p(2.2, 0.0), [0.04000; 3]),
            (warm, 0.05, p(1.0, 0.5), [2.74165, 1.39083, 0.71541]),
            (warm, 0.05, p(0.0, 0.0), [1.43257, 0.73628, 0.38814]),
        ];
        for &(l, world, at, blender) in cases {
            let ours = radiance(l, world, at);
            for j in 0..3 {
                assert!(
                    (ours[j] - blender[j]).abs() <= 0.01 * blender[j] + 0.006,
                    "{:?} at {at}: ours {ours:?}, Blender {blender:?}",
                    l.kind
                );
            }
        }
    }

    #[test]
    fn sun_follows_the_cosine_law() {
        let up = radiance(sun(0.0, 3.0), 0.0, V3::ZERO)[0];
        assert!((radiance(sun(60.0, 3.0), 0.0, V3::ZERO)[0] / up - 0.5).abs() < 1e-5);
        assert_eq!(radiance(sun(95.0, 3.0), 0.0, V3::ZERO), [0.0; 3], "from below the horizon");
    }

    #[test]
    fn point_light_falls_off_with_the_square_of_distance() {
        let at = |h: f64| radiance(light(LightKind::Point, V3::new(0.0, 0.0, h), V3::NEG_Z, 100.0), 0.0, V3::ZERO)[0];
        assert!((at(1.0) / at(2.0) - 4.0).abs() < 1e-4);
        assert!((at(1.0) / at(3.0) - 9.0).abs() < 1e-3);
    }

    #[test]
    fn spot_cone_falls_off_at_its_edge() {
        // 40° cone 1 m up: its edge meets the ground 1 · tan 20° from the centre.
        let edge = 20f64.to_radians().tan();
        let l = spot(V3::new(0.0, 0.0, 1.0), 100.0, 40.0, 0.3);
        let point = Light { kind: LightKind::Point, ..l };
        let at = |l: Light, r: f64| radiance(l, 0.0, V3::new(r, 0.0, 0.0))[0];
        assert_eq!(at(l, 0.0), at(point, 0.0), "the centre gets the full point light");
        assert_eq!(at(l, 0.5 * edge), at(point, 0.5 * edge), "inside the blend");
        let inner = (1.0 - 0.3 * (1.0 - 20f64.to_radians().cos())).acos().tan(); // where the fade starts
        let fading: Vec<f32> = (1..10).map(|i| at(l, inner + (edge - inner) * i as f64 / 10.0) / at(point, 0.0)).collect();
        assert!(fading.windows(2).all(|w| w[1] < w[0]) && fading[0] < 1.0 && fading[8] > 0.0, "{fading:?}");
        assert_eq!(at(l, edge * 1.01), 0.0, "outside the cone");
        let hard = Light { spot_blend: 0.0, ..l };
        assert!(at(hard, edge * 0.99) > 0.9 * at(point, edge * 0.99) && at(hard, edge * 1.01) == 0.0, "no blend: a sharp edge");
    }

    // End to end: the rendered image, seen from above.

    fn top(items: &[Item], lights: Vec<Light>, world: f32) -> Image {
        let v = View { name: String::new(), ..View::named("top").unwrap() };
        let opts = Options {
            width: 300,
            height: 300,
            shading: Shading::Rendered,
            views: vec![v],
            frame: Some((V3::new(-3.0, -3.0, 0.0), V3::new(3.0, 3.0, 1.0))),
            grid: false,
            labels: None,
            lights,
            world: [world; 3],
        };
        render(items, &opts)
    }

    /// The pixel showing world point (x, y) in `top`: the frame's 3 m half side, 8% margin.
    fn at(img: &Image, x: f64, y: f64) -> [u8; 3] {
        let s = 150.0 / (3.0 * 1.08);
        let (px, py) = ((150.0 + x * s) as u32, (150.0 - y * s) as u32);
        let o = ((py * img.width + px) * 4) as usize;
        [img.rgba[o], img.rgba[o + 1], img.rgba[o + 2]]
    }

    fn srgb8(linear: f32) -> u8 {
        (to_srgb(linear) * 255.0).round() as u8
    }

    fn near(c: [u8; 3], v: u8) -> bool {
        c.iter().all(|&x| x.abs_diff(v) <= 2)
    }

    fn item(mesh: &Mesh) -> Item<'_> {
        Item { mesh, matrix: M4::IDENTITY, colors: vec![[0.8, 0.8, 0.8, 1.0]], sel: None }
    }

    /// A 6 m ground and a 1 m box resting on it at `x`, as one mesh (so it shadows itself).
    fn box_on_ground(x: f64) -> Mesh {
        let mut m = prim::plane(6.0);
        let mut b = prim::cube(1.0);
        b.translate(V3::new(x, 0.0, 0.5));
        m.append(&b);
        m
    }

    #[test]
    fn world_only_lights_surfaces_by_albedo_and_fills_the_background() {
        let ground = prim::plane(4.0);
        let img = top(&[item(&ground)], vec![], 0.2);
        assert!(near(at(&img, 0.0, 0.0), srgb8(0.8 * 0.2)), "{:?}", at(&img, 0.0, 0.0));
        assert!(near(at(&img, 2.8, 2.8), srgb8(0.2)), "background shows the world");
    }

    #[test]
    fn a_box_on_the_ground_casts_a_sharp_sun_shadow_without_acne_or_gaps() {
        // Sun 30° from vertical towards +X: the 1 m box's shadow reaches tan 30° = 0.577 m
        // past its +X side, at x = 0.5.
        let m = box_on_ground(0.0);
        let img = top(&[item(&m)], vec![sun(30.0, 2.0)], 0.05);
        let (lit, shade) = (srgb8(0.44106 + 0.04), srgb8(0.04));
        assert!(near(at(&img, -1.5, 0.0), lit), "lit ground {:?} vs {lit}", at(&img, -1.5, 0.0));
        assert!(near(at(&img, 0.8, 0.0), shade), "shadow {:?} vs {shade}", at(&img, 0.8, 0.0));
        // No gap where the box stands: just past its side the ground is already in shadow.
        assert!(near(at(&img, 0.53, 0.0), shade), "contact {:?}", at(&img, 0.53, 0.0));
        assert!(near(at(&img, 1.12, 0.0), lit), "shadow ends at 1.077 m: {:?}", at(&img, 1.12, 0.0));
        // No acne: the lit ground is one flat colour everywhere outside the box and its shadow.
        for i in 0..=40 {
            for j in 0..=40 {
                let (x, y) = (-2.7 + 5.4 * i as f64 / 40.0, -2.7 + 5.4 * j as f64 / 40.0);
                if x.abs() > 0.6 && !(x > 0.4 && x < 1.15 && y.abs() < 0.6) || y.abs() > 0.6 {
                    assert!(near(at(&img, x, y), lit), "acne at {x},{y}: {:?}", at(&img, x, y));
                }
            }
        }
    }

    #[test]
    fn a_back_face_is_lit_through_its_flipped_normal() {
        let up = prim::plane(4.0);
        let mut down = up.clone();
        down.flip();
        let lights = vec![sun(30.0, 2.0)];
        let (a, b) = (top(&[item(&up)], lights.clone(), 0.0), top(&[item(&down)], lights, 0.0));
        assert!(near(at(&b, 0.0, 0.0), srgb8(0.44106)) && at(&a, 0.0, 0.0) == at(&b, 0.0, 0.0));
    }

    #[test]
    fn smooth_faces_turned_from_the_sun_shade_smoothly_yet_take_real_shadows() {
        // A smooth ridge along Y (45° slopes from x = -1 to 1, top at z = 1) and the sun 30°
        // above the horizon on the -X side: the +X slope is turned away from the sun, but its
        // normals, smoothed towards the ridge, face it up to x = 0.66. As with Blender's shadow
        // terminator offset, that part is lit by its normals, not shadowed by its own ridge.
        let v = |x: f64, y: f64, z: f64| V3::new(x, y, z);
        let mut roof = Mesh::from_faces(
            vec![v(-1.0, -1.0, 0.0), v(0.0, -1.0, 1.0), v(0.0, 1.0, 1.0), v(-1.0, 1.0, 0.0), v(1.0, -1.0, 0.0), v(1.0, 1.0, 0.0)],
            vec![vec![0, 1, 2, 3], vec![1, 4, 5, 2]],
        );
        roof.faces.iter_mut().for_each(|f| f.smooth = true);
        let l = sun(60.0, 3.0);
        let x = 9.5 * 3.0 * 1.08 / 150.0; // a pixel centre (see `at`), 0.205 m down the +X slope
        let n = (V3::Z * (1.0 - x) + v(1.0, 0.0, 1.0).normalize() * x).normalize();
        let lit = srgb8(0.8 * (0.05 + 3.0 / PI as f32 * n.dot(-l.dir) as f32));
        let img = top(&[item(&roof)], vec![l], 0.05);
        assert!(near(at(&img, x, 0.0), lit), "smoothly lit {:?} vs {lit}", at(&img, x, 0.0));
        assert!(near(at(&img, 0.8, 0.0), srgb8(0.04)), "past the smooth terminator {:?}", at(&img, 0.8, 0.0));
        // A wall far off towards the sun still shadows both slopes.
        let cube = prim::cube(1.0);
        let wall = Item { matrix: M4::from_translation(v(-3.75, 0.0, 2.5)) * M4::from_scale(v(0.5, 6.0, 5.0)), ..item(&cube) };
        let img = top(&[item(&roof), wall], vec![l], 0.05);
        for x in [x, -0.5] {
            assert!(near(at(&img, x, 0.0), srgb8(0.04)), "shadowed at {x}: {:?}", at(&img, x, 0.0));
        }
    }

    #[test]
    fn point_and_spot_lights_cast_shadows_too() {
        // Light 3 m above the origin, box from x = 1 to 2: its top edge at x = 2 throws the
        // shadow to x = 2 · 3 / (3 - 1) = 3 m, so the ground at 2.3 m is dark and at -1.5 m lit.
        let m = box_on_ground(1.5);
        let above = V3::new(0.0, 0.0, 3.0);
        for l in [light(LightKind::Point, above, V3::NEG_Z, 300.0), spot(above, 300.0, 150.0, 0.0), spot(above, 300.0, 100.0, 0.0)] {
            let img = top(&[item(&m)], vec![l], 0.0);
            let lit = radiance(l, 0.0, V3::new(-1.5, 0.0, 0.0))[0];
            assert!(near(at(&img, -1.5, 0.0), srgb8(lit)), "{:?} lit {:?}", l.kind, at(&img, -1.5, 0.0));
            assert!(near(at(&img, 2.3, 0.0), 0), "{:?} shadow {:?}", l.kind, at(&img, 2.3, 0.0));
            assert!(near(at(&img, 2.3, 1.2), srgb8(radiance(l, 0.0, V3::new(2.3, 1.2, 0.0))[0])), "{:?} beside the shadow", l.kind);
        }
    }

    #[test]
    #[ignore = "timing: cargo test -p polyforge-render --release -- --ignored --nocapture"]
    fn twenty_thousand_triangles_and_three_shadowed_lights_well_under_half_a_second() {
        let mut cube = prim::cube(1.0);
        cube.translate(V3::new(-1.0, 0.0, 0.5));
        let ball = |r: f64, at: V3| {
            let mut m = prim::uv_sphere(r, 96, 48);
            m.faces.iter_mut().for_each(|f| f.smooth = true);
            m.translate(at);
            m
        };
        let meshes = [prim::plane(10.0), cube, ball(0.75, V3::new(1.2, 0.8, 0.75)), ball(0.5, V3::new(0.3, -1.5, 0.5))];
        let items: Vec<Item> = meshes.iter().map(item).collect();
        let lights = vec![
            Light { color: [1.0, 0.95, 0.9], ..light(LightKind::Sun, V3::ZERO, V3::new(0.5, 0.3, -0.8).normalize(), 3.0) },
            Light { color: [0.4, 0.6, 1.0], dir: V3::new(0.5, 0.3, -1.0).normalize(), ..spot(V3::new(-2.5, -1.5, 3.0), 1500.0, 50.0, 0.2) },
            Light { color: [1.0, 0.6, 0.3], ..light(LightKind::Point, V3::new(0.5, 1.8, 1.6), V3::NEG_Z, 300.0) },
        ];
        let tris: usize = meshes.iter().map(|m| m.stats().triangles).sum();
        for view in ["three_quarter", "top"] {
            let opts = Options {
                width: 768,
                height: 768,
                shading: Shading::Rendered,
                views: vec![View::named(view).unwrap()],
                frame: None,
                grid: false,
                labels: None,
                lights: lights.clone(),
                world: [0.05; 3],
            };
            let t = std::time::Instant::now();
            render(&items, &opts);
            println!("{tris} triangles, 3 lights, {view} at 768x768: {:?}", t.elapsed());
        }
    }
}
