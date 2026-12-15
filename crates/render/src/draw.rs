//! Drawing one view: surfaces, ground grid and edges at supersampled resolution, then vertex
//! dots and labels at final resolution.

use std::borrow::Cow;
use std::sync::LazyLock;

use polyforge_mesh::{M3, Mesh, Sel, V3, ek, geom};

use crate::cam::Cam;
use crate::font::{Tile, draw_text, text_size};
use crate::light::{self, Surf};
use crate::raster::{Frame, Pen, SS, Sv};
use crate::{Item, Labels, Options, Shading, View};

/// Background, display (sRGB) values: mid grey so dark and light materials both read.
pub(crate) const BG: [f32; 3] = [0.40, 0.40, 0.40];
const MISSING: [f32; 3] = [0.8; 3];
const EDGE: [u8; 3] = [12, 12, 14];
pub(crate) const ORANGE: [u8; 3] = [255, 140, 20];
const BACKFACE: [f32; 3] = [0.85, 0.08, 0.08];
const GRID: [u8; 3] = [150, 150, 150];
const AXIS_X: [u8; 3] = [225, 60, 60];
const AXIS_Y: [u8; 3] = [120, 200, 40];
const TEXT: [u8; 3] = [245, 245, 245];
const XRAY_ALPHA: f32 = 0.3;
const MAX_DOTS: usize = 5000;
const MAX_LABELS: usize = 400;

/// Lights in camera space (+X right, +Y up, +Z towards the viewer), unit length.
const KEY: V3 = V3::new(-0.4534, 0.6549, 0.6046);
const FILL: V3 = V3::new(0.6046, -0.2519, 0.7557);

/// World-space bounds of every item's vertices.
pub(crate) fn bounds(items: &[Item]) -> Option<(V3, V3)> {
    items
        .iter()
        .flat_map(|it| it.mesh.verts.iter().map(|&p| it.matrix.transform_point3(p)))
        .filter(|p| p.is_finite())
        .fold(None, |acc, p| Some(acc.map_or((p, p), |(lo, hi): (V3, V3)| (lo.min(p), hi.max(p)))))
}

/// Renders one view into a `tw`×`th` tile.
pub(crate) fn tile(items: &[Item], opts: &Options, view: &View, target: (V3, V3), tw: usize, th: usize) -> Vec<[u8; 3]> {
    let (sw, sh) = (tw * SS, th * SS);
    let cam = Cam::new(view, target, sw as f64, sh as f64);
    let rendered = opts.shading == Shading::Rendered;
    let mut fb = Frame::new(sw, sh, cam.persp, cam.focal, if rendered { opts.world.map(to_srgb) } else { BG });
    let preps: Vec<Prep> = items.iter().map(|it| Prep::new(it, &cam)).collect();
    // Rendered draws a G-buffer first (world normals in `color`, faces in `ids`), then lights it.
    let mut surfs = vec![];
    if rendered {
        fb.ids = vec![0; sw * sh];
    }
    for (it, p) in items.iter().zip(&preps) {
        surfaces(&mut fb, &cam, it, p, opts.shading, &mut surfs);
    }
    if rendered {
        let meshes: Vec<&Mesh> = preps.iter().map(|p| &*p.mesh).collect();
        light::shade(&mut fb, &cam, &surfs, items, &meshes, opts);
    }
    if opts.grid {
        grid(&mut fb, &cam, target);
    }
    for (it, p) in items.iter().zip(&preps) {
        edges(&mut fb, &cam, it, p, opts.shading);
    }
    fb.composite();
    let mut out = Tile { w: tw, h: th, px: fb.downsample() };
    let xray = opts.shading == Shading::Xray;
    let scale = 1 + th / 450;
    for (it, p) in items.iter().zip(&preps) {
        if let Some(sel) = it.sel {
            dots(&mut out, &fb, p, sel, xray, scale);
        }
    }
    let mut taken = vec![false; tw * th];
    let (nw, nh) = text_size(&view.name, scale);
    mark(&mut taken, tw, 3, 3, nw, nh);
    if let Some(kind) = opts.labels {
        labels(&mut out, &mut taken, &fb, &cam, items, &preps, kind, xray, scale);
    }
    draw_text(&mut out, 3, 3, &view.name, scale, TEXT);
    out.px
}

/// An item seen from the camera.
struct Prep<'a> {
    mesh: Cow<'a, Mesh>,
    /// Vertices in camera space.
    pts: Vec<V3>,
    /// Their sample positions and depth keys (None when clipped by the near plane).
    scr: Vec<Option<[f32; 3]>>,
    /// The object matrix mirrors, so windings (and winding-based normals) are reversed.
    flip: bool,
    /// Camera-space normals per face corner (split at sharp edges), when some face is smooth.
    normals: Option<Vec<Vec<V3>>>,
    sel_faces: Vec<bool>,
}

impl<'a> Prep<'a> {
    fn new(it: &Item<'a>, cam: &Cam) -> Prep<'a> {
        let mesh = sanitize(it.mesh);
        let mv = cam.view * it.matrix;
        let pts: Vec<V3> = mesh.verts.iter().map(|&p| mv.transform_point3(p)).collect();
        let scr = pts.iter().map(|&p| cam.project(p)).collect();
        let normals = mesh.faces.iter().any(|f| f.smooth).then(|| {
            let nm = M3::from_mat4(mv).inverse().transpose();
            let cam_space = |n: V3| (nm * n).normalize_or_zero();
            mesh.corner_normals().into_iter().map(|f| f.into_iter().map(cam_space).collect()).collect()
        });
        let mut sel_faces = vec![false; if it.sel.is_some() { mesh.faces.len() } else { 0 }];
        for &f in it.sel.map_or(&[][..], |s| &s.faces) {
            if let Some(s) = sel_faces.get_mut(f) {
                *s = true;
            }
        }
        Prep { flip: it.matrix.determinant() < 0.0, mesh, pts, scr, normals, sel_faces }
    }
}

/// The mesh itself, or a copy without faces and edges that point at missing vertices, so a
/// broken mesh still renders instead of panicking.
fn sanitize(m: &Mesh) -> Cow<'_, Mesh> {
    let n = m.verts.len();
    let ok = |vs: &[usize]| vs.iter().all(|&v| v < n);
    if m.faces.iter().all(|f| ok(&f.verts)) && m.edges.iter().all(|e| ok(e)) {
        return Cow::Borrowed(m);
    }
    let mut c = m.clone();
    c.faces.retain(|f| ok(&f.verts));
    c.edges.retain(|e| ok(e));
    Cow::Owned(c)
}

pub(crate) fn to_srgb(c: f32) -> f32 {
    static LUT: LazyLock<Vec<f32>> = LazyLock::new(|| {
        (0..4096)
            .map(|i| {
                let c = i as f32 / 4095.0;
                if c <= 0.003_130_8 { c * 12.92 } else { 1.055 * c.powf(1.0 / 2.4) - 0.055 }
            })
            .collect()
    });
    LUT[(c.clamp(0.0, 1.0) * 4095.0) as usize]
}

/// Linear base colour lit by the view's lights, as display colour.
fn lit(base: [f32; 3], n: V3) -> [f32; 3] {
    let l = 0.3 + 0.65 * n.dot(KEY).max(0.0) as f32 + 0.25 * n.dot(FILL).max(0.0) as f32;
    base.map(|c| to_srgb(c * l))
}

pub(crate) fn mix(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    [0, 1, 2].map(|i| a[i] + (b[i] - a[i]) * t)
}

pub(crate) fn unit(c: [u8; 3]) -> [f32; 3] {
    c.map(|v| v as f32 / 255.0)
}

/// Fills the item's faces; `Shading::Rendered` writes world-space normals as colours and adds
/// each face to `surfs` (its index goes to `fb.ids`).
fn surfaces(fb: &mut Frame, cam: &Cam, it: &Item, p: &Prep, shading: Shading, surfs: &mut Vec<Surf>) {
    let alpha = if shading == Shading::Xray { XRAY_ALPHA } else { 1.0 };
    let to_world = M3::from_mat4(cam.view).transpose(); // the view is a rotation and a shift
    let (mut pts, mut tris) = (Vec::new(), Vec::new());
    for (fi, f) in p.mesh.faces.iter().enumerate() {
        pts.clear();
        pts.extend(f.verts.iter().map(|&v| p.pts[v]));
        let n = geom::polygon_normal(&pts) * if p.flip { -1.0 } else { 1.0 };
        if f.verts.len() < 3 || n == V3::ZERO {
            continue; // degenerate face
        }
        let front = if cam.persp { n.dot(pts[0]) < 0.0 } else { n.z > 0.0 };
        let base = it.colors.get(f.mat).map_or(MISSING, |c| [c[0], c[1], c[2]]);
        let tint = p.sel_faces.get(fi).copied().unwrap_or(false);
        let shade = |nv: V3| {
            let nv = if front { nv } else { -nv };
            let c = match shading {
                Shading::Normals if !front => BACKFACE,
                Shading::Normals => [nv.x, nv.y, nv.z].map(|v| v as f32 * 0.5 + 0.5),
                Shading::Wireframe => mix(BG, lit(base, nv), 0.3),
                Shading::Solid | Shading::Xray => lit(base, nv),
                // The world-space normal, lit (and tinted) per sample once all surfaces are drawn.
                Shading::Rendered => return (to_world * nv).as_vec3().to_array(),
            };
            if tint { mix(c, unit(ORANGE), 0.35) } else { c }
        };
        // shortcut: smooth faces are lit per corner and the colours interpolated (Gouraud),
        // not per pixel; fine for diffuse light, revisit if highlights are added.
        let flat = shade(n);
        let normals = p.normals.as_ref().filter(|_| f.smooth).map(|ns| &ns[fi]);
        let corner = |c: usize| normals.map(|ns| ns[c]).filter(|nv| *nv != V3::ZERO).map_or(flat, shade);
        if shading == Shading::Rendered {
            // Twice the longest edge the smooth normals bend along (see `Surf::slack`).
            let k = pts.len();
            let bent = |i: usize| normals.is_some_and(|ns| ns[i].dot(ns[(i + 1) % k]) < 0.9999);
            let slack = 2.0 * (0..k).filter(|&i| bent(i)).map(|i| pts[i].distance(pts[(i + 1) % k])).fold(0.0, f64::max);
            fb.face = surfs.len() as u32;
            surfs.push(Surf { albedo: base, n: to_world * if front { n } else { -n }, slack, tint });
        }
        tris.clear();
        if f.verts.len() == 3 {
            tris.push([0, 1, 2]);
        } else {
            tris.extend(geom::triangulate(&pts));
        }
        for t in &tris {
            let vs = t.map(|i| f.verts[i]);
            let cs = t.map(corner);
            match vs.map(|v| p.scr[v]) {
                [Some(a), Some(b), Some(c)] => {
                    let sv = |s: [f32; 3], c: [f32; 3]| Sv { x: s[0], y: s[1], k: s[2], c };
                    fb.tri([sv(a, cs[0]), sv(b, cs[1]), sv(c, cs[2])], alpha)
                }
                _ => clipped_tri(fb, cam, vs.map(|v| p.pts[v]), cs, alpha),
            }
        }
    }
}

/// A triangle crossing the near plane: keeps the part in front of it.
fn clipped_tri(fb: &mut Frame, cam: &Cam, p: [V3; 3], c: [[f32; 3]; 3], alpha: f32) {
    if p.iter().any(|q| !q.is_finite()) {
        return;
    }
    let inside = |q: V3| -q.z >= cam.near;
    let mut poly = Vec::with_capacity(4);
    for i in 0..3 {
        let (a, b) = (i, (i + 1) % 3);
        if inside(p[a]) {
            poly.push((p[a], c[a]));
        }
        if inside(p[a]) != inside(p[b]) {
            let t = (cam.near + p[a].z) / (p[a].z - p[b].z);
            let mut q = p[a].lerp(p[b], t);
            q.z = -cam.near;
            poly.push((q, mix(c[a], c[b], t as f32)));
        }
    }
    let sv: Vec<Sv> = poly.iter().filter_map(|&(q, c)| cam.project(q).map(|s| Sv { x: s[0], y: s[1], k: s[2], c })).collect();
    for i in 1..sv.len().saturating_sub(1) {
        fb.tri([sv[0], sv[i], sv[i + 1]], alpha);
    }
}

/// A camera-space segment, clipped by the near plane and depth-tested with `tol` (see
/// `Frame::line`). `fade` > 0 fades lines shorter than that many samples and drops those
/// under 3, so dense meshes don't turn into a dark smudge.
fn segment(fb: &mut Frame, cam: &Cam, a: V3, b: V3, pen: Pen, fade: f32, tol: f32) {
    let (za, zb) = (-a.z, -b.z);
    if !(a.is_finite() && b.is_finite()) || (za < cam.near && zb < cam.near) {
        return;
    }
    let (mut a, mut b, mut pen) = (a, b, pen);
    if za < cam.near || zb < cam.near {
        let t = (cam.near - za) / (zb - za); // where the segment crosses the near plane
        let q = V3 { z: -cam.near, ..a.lerp(b, t) };
        let at = pen.alpha[0] + (pen.alpha[1] - pen.alpha[0]) * t as f32;
        if za < cam.near {
            (a, pen.alpha[0]) = (q, at);
        } else {
            (b, pen.alpha[1]) = (q, at);
        }
    }
    let (Some(sa), Some(sb)) = (cam.project(a), cam.project(b)) else { return };
    if fade > 0.0 {
        let f = (((sa[0] - sb[0]).hypot(sa[1] - sb[1]) - 3.0) / fade).clamp(0.0, 1.0);
        pen.alpha = pen.alpha.map(|x| x * f);
        if pen.alpha[0].max(pen.alpha[1]) < 0.02 {
            return;
        }
    }
    fb.line(sa, sb, &pen, tol);
}

fn edges(fb: &mut Frame, cam: &Cam, it: &Item, p: &Prep, shading: Shading) {
    let edit = it.sel.is_some();
    let (alpha, width, fade, hidden) = match shading {
        Shading::Solid | Shading::Normals if edit => (0.7, 2, 3.0, 0.0),
        Shading::Solid | Shading::Normals => (0.45, 1, 12.0, 0.0),
        Shading::Wireframe => (0.9, 2, 0.0, 0.0),
        Shading::Xray => (0.85, 2, 0.0, 0.3),
        Shading::Rendered => (0.0, 1, 0.0, 0.0), // only the selection
    };
    let pen = Pen { rgb: EDGE, alpha: [alpha; 2], width, hidden };
    if shading != Shading::Rendered {
        // Shared edges are drawn once per face: the ink layer keeps the strongest, so that's free.
        for f in &p.mesh.faces {
            for (a, b) in f.edges() {
                segment(fb, cam, p.pts[a], p.pts[b], pen, fade, 3.0);
            }
        }
        let wire = Pen { alpha: [0.9; 2], width: 2, ..pen };
        for e in &p.mesh.edges {
            segment(fb, cam, p.pts[e[0]], p.pts[e[1]], wire, 0.0, 3.0);
        }
    }
    if let Some(sel) = it.sel {
        let pen = Pen { rgb: ORANGE, alpha: [1.0; 2], width: 3, hidden: hidden.max(0.0) * 1.5 };
        for e in &sel.edges {
            if let (Some(&a), Some(&b)) = (p.pts.get(e[0]), p.pts.get(e[1])) {
                segment(fb, cam, a, b, pen, 0.0, 3.0);
            }
        }
    }
}

/// Ground grid on z = 0 around the target: 1 m lines, stepped ×10 for large scenes (÷10 for
/// tiny ones), fading towards its border, with the X axis red and the Y axis green.
fn grid(fb: &mut Frame, cam: &Cam, (lo, hi): (V3, V3)) {
    let size = (hi - lo).max_element().max(1e-6);
    let mut s = 1.0;
    while size / s > 20.0 {
        s *= 10.0;
    }
    while size / s < 0.5 {
        s /= 10.0;
    }
    let c = ((lo + hi) / 2.0 / s).round() * s;
    let n = (size * 0.75 / s).ceil() as i64 + 2;
    let r = n as f64 * s;
    let w = |x: f64, y: f64| cam.view.transform_point3(V3::new(x, y, 0.0));
    for i in -n..=n {
        let o = i as f64 * s;
        let strength = 0.45 * (1.0 - i.abs() as f32 / (n + 1) as f32);
        for along_x in [true, false] {
            let fixed = if along_x { c.y + o } else { c.x + o };
            let axis = fixed.abs() < s * 1e-6;
            let (rgb, a) = match (axis, along_x) {
                (true, true) => (AXIS_X, 0.9),
                (true, false) => (AXIS_Y, 0.9),
                _ => (GRID, strength),
            };
            let pen = Pen { rgb, alpha: [a, 0.0], width: 2, hidden: 0.0 };
            let mid = if along_x { c.x } else { c.y };
            let pt = |t: f64| if along_x { w(t, fixed) } else { w(fixed, t) };
            // Negative tolerance: a surface lying on the ground hides the grid.
            segment(fb, cam, pt(mid), pt(mid - r), pen, 0.0, -2.0);
            segment(fb, cam, pt(mid), pt(mid + r), pen, 0.0, -2.0);
        }
    }
}

/// Whether a camera-space point at sample position (x, y) is in front of the surfaces there.
/// The farthest of the 3×3 neighbourhood counts, so points on silhouettes stay visible.
fn visible(fb: &Frame, x: f32, y: f32, z: f32) -> bool {
    let (xi, yi) = (x.floor() as i64, y.floor() as i64);
    if xi < 0 || yi < 0 || xi as usize >= fb.w || yi as usize >= fb.h {
        return false;
    }
    let far = (-1..=1).flat_map(|dy| (-1..=1).map(move |dx| (dx, dy))).map(|(dx, dy)| fb.z_at(xi + dx, yi + dy)).fold(0.0f32, f32::max);
    z <= far + 4.0 * fb.pix(z)
}

/// Vertex dots of an item in edit mode: all of them (unless the mesh is dense), then the
/// selected ones in orange.
fn dots(out: &mut Tile, fb: &Frame, p: &Prep, sel: &Sel, xray: bool, scale: usize) {
    let mut dot = |v: usize, r: i64, c: [u8; 3]| {
        let Some(Some(s)) = p.scr.get(v) else { return };
        if !xray && !visible(fb, s[0], s[1], -p.pts[v].z as f32) {
            return;
        }
        let (x, y) = ((s[0] / SS as f32) as i64, (s[1] / SS as f32) as i64);
        for dy in -r..=r {
            for dx in -r..=r {
                out.put(x + dx, y + dy, c);
            }
        }
    };
    if p.pts.len() <= MAX_DOTS {
        (0..p.pts.len()).for_each(|v| dot(v, 1, [10; 3]));
    }
    sel.verts.iter().take(MAX_DOTS).for_each(|&v| dot(v, 1 + scale as i64 / 2, ORANGE));
}

fn mark(taken: &mut [bool], tw: usize, x: usize, y: usize, w: usize, h: usize) {
    for yy in y..(y + h).min(taken.len() / tw.max(1)) {
        for xx in x..(x + w).min(tw) {
            taken[yy * tw + xx] = true;
        }
    }
}

/// Element numbers of items in edit mode: the selected elements, or all when nothing is
/// selected. Only elements in front (all of them in X-ray), nearest first, never overlapping.
#[allow(clippy::too_many_arguments)]
fn labels(
    out: &mut Tile,
    taken: &mut [bool],
    fb: &Frame,
    cam: &Cam,
    items: &[Item],
    preps: &[Prep],
    kind: Labels,
    xray: bool,
    scale: usize,
) {
    let mut cand: Vec<(f32, [f32; 3], usize)> = vec![];
    for (it, p) in items.iter().zip(preps) {
        let Some(sel) = it.sel else { continue };
        let (m, all) = (&*p.mesh, sel.is_empty());
        let mut push = |i: usize, q: V3| {
            if let Some(s) = cam.project(q) {
                let z = -q.z as f32;
                if xray || visible(fb, s[0], s[1], z) {
                    cand.push((z, s, i));
                }
            }
        };
        match kind {
            Labels::Verts => {
                let ids: Vec<usize> = if all { (0..m.verts.len()).collect() } else { sel.verts.clone() };
                ids.into_iter().filter(|&v| v < p.pts.len()).for_each(|v| push(v, p.pts[v]));
            }
            Labels::Edges => {
                // Numbered as in `Mesh::edge_list` (sorted vertex pairs).
                let list = m.edge_list();
                let ids: Vec<usize> = if all {
                    (0..list.len()).collect()
                } else {
                    sel.edges.iter().filter_map(|e| list.binary_search(&ek(e[0], e[1])).ok()).collect()
                };
                ids.into_iter().for_each(|i| push(i, (p.pts[list[i][0]] + p.pts[list[i][1]]) / 2.0));
            }
            Labels::Faces => {
                let ids: Vec<usize> = if all { (0..m.faces.len()).collect() } else { sel.faces.clone() };
                for f in ids.into_iter().filter(|&f| f < m.faces.len() && m.faces[f].verts.len() >= 3) {
                    let vs = &m.faces[f].verts;
                    push(f, vs.iter().map(|&v| p.pts[v]).sum::<V3>() / vs.len() as f64);
                }
            }
        }
    }
    cand.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut placed = 0;
    for (_, s, i) in cand {
        let text = i.to_string();
        let (w, h) = text_size(&text, scale);
        if placed >= MAX_LABELS || w > out.w || h > out.h {
            break;
        }
        let x = ((s[0] / SS as f32) as i64 - w as i64 / 2).clamp(0, (out.w - w) as i64) as usize;
        let y = ((s[1] / SS as f32) as i64 - h as i64 / 2).clamp(0, (out.h - h) as i64) as usize;
        if (y..y + h).any(|yy| taken[yy * out.w + x..][..w].iter().any(|&t| t)) {
            continue;
        }
        mark(taken, out.w, x, y, w, h);
        draw_text(out, x as i64, y as i64, &text, scale, TEXT);
        placed += 1;
    }
}
