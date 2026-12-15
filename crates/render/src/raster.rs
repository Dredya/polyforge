//! Supersampled sample buffers: z-buffered triangles, and depth-tested lines kept in an ink
//! layer that is composited over the surfaces at the end.

/// Samples per pixel along each axis.
pub(crate) const SS: usize = 2;

/// Depth key stored per sample: linear in screen space and smaller when nearer.
pub(crate) fn key(z: f64, persp: bool) -> f32 {
    (if persp { -1.0 / z } else { z }) as f32
}

/// View distance from a depth key (infinite where nothing was drawn).
pub(crate) fn z_of(k: f32, persp: bool) -> f32 {
    if persp && k != f32::INFINITY { -1.0 / k } else { k }
}

/// A projected triangle corner: sample position, depth key and display colour.
#[derive(Clone, Copy)]
pub(crate) struct Sv {
    pub x: f32,
    pub y: f32,
    pub k: f32,
    pub c: [f32; 3],
}

/// How a line is drawn.
#[derive(Clone, Copy)]
pub(crate) struct Pen {
    pub rgb: [u8; 3],
    /// Opacity at the start and the end of the line.
    pub alpha: [f32; 2],
    /// Width in samples.
    pub width: usize,
    /// Opacity factor where the line is behind a surface (0 hides it).
    pub hidden: f32,
}

pub(crate) struct Frame {
    pub w: usize,
    pub h: usize,
    persp: bool,
    focal: f32,
    pub color: Vec<[f32; 3]>,
    pub depth: Vec<f32>,
    /// Strongest line per sample (RGB + coverage).
    ink: Vec<[u8; 4]>,
    /// Per sample, the `face` of the opaque triangle drawn there; empty unless a caller
    /// fills it (`Shading::Rendered` looks surfaces up by it).
    pub ids: Vec<u32>,
    pub face: u32,
}

impl Frame {
    /// A cleared frame; `persp` and `focal` give the camera's depth keys and sample size.
    pub fn new(w: usize, h: usize, persp: bool, focal: f64, bg: [f32; 3]) -> Frame {
        Frame {
            w,
            h,
            persp,
            focal: focal as f32,
            color: vec![bg; w * h],
            depth: vec![f32::INFINITY; w * h],
            ink: vec![[0; 4]; w * h],
            ids: vec![],
            face: 0,
        }
    }

    /// View distance of the nearest surface at a sample (infinite when empty or outside).
    pub fn z_at(&self, x: i64, y: i64) -> f32 {
        if x < 0 || y < 0 || x as usize >= self.w || y as usize >= self.h {
            return f32::INFINITY;
        }
        z_of(self.depth[y as usize * self.w + x as usize], self.persp)
    }

    /// World size of one sample at view distance `z`.
    pub fn pix(&self, z: f32) -> f32 {
        if self.persp { z / self.focal } else { 1.0 / self.focal }
    }

    /// Fills a triangle. `alpha` 1 is opaque and depth-tested; below 1 the triangle is
    /// blended over whatever is there (X-ray) and only records the nearest depth.
    pub fn tri(&mut self, v: [Sv; 3], alpha: f32) {
        let [a, mut b, mut c] = v;
        // Measured from the same end of an edge whichever way it runs, so two triangles sharing
        // it get exactly opposite values (in f32 too) and the top-left rule leaves no crack.
        let edge = |p: &Sv, q: &Sv| {
            let (o, e, s) = if (p.y, p.x) <= (q.y, q.x) { (*p, *q, 1.0) } else { (*q, *p, -1.0) };
            let (dx, dy) = (e.x - o.x, e.y - o.y);
            move |x: f32, y: f32| s * (dx * (y - o.y) - dy * (x - o.x))
        };
        let mut area = edge(&a, &b)(c.x, c.y);
        if area.is_nan() || area.abs() <= 1e-6 {
            return; // degenerate
        }
        if area < 0.0 {
            std::mem::swap(&mut b, &mut c);
            area = -area;
        }
        let x0 = a.x.min(b.x).min(c.x).floor().max(0.0) as usize;
        let y0 = a.y.min(b.y).min(c.y).floor().max(0.0) as usize;
        let x1 = (a.x.max(b.x).max(c.x).ceil() as usize).min(self.w);
        let y1 = (a.y.max(b.y).max(c.y).ceil() as usize).min(self.h);
        // Top-left rule: samples exactly on a shared edge belong to one triangle only, so
        // translucent surfaces show no seams.
        let top_left = |p: &Sv, q: &Sv| (q.y == p.y && q.x > p.x) || q.y < p.y;
        let tl = [top_left(&b, &c), top_left(&c, &a), top_left(&a, &b)];
        let inside = |w: f32, tl: bool| w > 0.0 || (w == 0.0 && tl);
        let flat = a.c == b.c && b.c == c.c;
        let (e0, e1, e2) = (edge(&b, &c), edge(&c, &a), edge(&a, &b));
        for y in y0..y1 {
            let py = y as f32 + 0.5;
            for x in x0..x1 {
                let px = x as f32 + 0.5;
                let (w0, w1, w2) = (e0(px, py), e1(px, py), e2(px, py));
                if !(inside(w0, tl[0]) && inside(w1, tl[1]) && inside(w2, tl[2])) {
                    continue;
                }
                let (l0, l1, l2) = (w0 / area, w1 / area, w2 / area);
                let k = l0 * a.k + l1 * b.k + l2 * c.k;
                let i = y * self.w + x;
                let col = if flat { a.c } else { [0, 1, 2].map(|j| l0 * a.c[j] + l1 * b.c[j] + l2 * c.c[j]) };
                if alpha >= 1.0 {
                    if k < self.depth[i] {
                        self.depth[i] = k;
                        self.color[i] = col;
                        if let Some(id) = self.ids.get_mut(i) {
                            *id = self.face;
                        }
                    }
                } else {
                    self.depth[i] = self.depth[i].min(k);
                    let d = &mut self.color[i];
                    *d = [0, 1, 2].map(|j| d[j] + (col[j] - d[j]) * alpha);
                }
            }
        }
    }

    /// Draws a line between sample positions with depth keys `[x, y, k]`, depth-tested with
    /// a tolerance of `tol` samples' world size: positive keeps edges lying on a surface
    /// visible, negative hides lines lying on one.
    pub fn line(&mut self, a: [f32; 3], b: [f32; 3], pen: &Pen, tol: f32) {
        // Clip to the frame first so a line projected far off-screen costs nothing (in f64:
        // near the near plane endpoints land millions of samples away).
        let (a, b) = (a.map(f64::from), b.map(f64::from));
        let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let (mut t0, mut t1) = (0.0f64, 1.0f64);
        for (ax, hi) in [(0, self.w as f64 + 2.0), (1, self.h as f64 + 2.0)] {
            if d[ax].abs() < 1e-9 {
                if !(a[ax] >= -2.0 && a[ax] <= hi) {
                    return;
                }
                continue;
            }
            let (ta, tb) = ((-2.0 - a[ax]) / d[ax], (hi - a[ax]) / d[ax]);
            t0 = t0.max(ta.min(tb));
            t1 = t1.min(ta.max(tb));
        }
        if t0 > t1 {
            return;
        }
        // Steps just under one sample long, so rounding can never skip a sample.
        let n = (d[0].abs().max(d[1].abs()) * (t1 - t0)).ceil() as usize + 1;
        let major_x = d[0].abs() >= d[1].abs();
        let off = ((pen.width.max(1) - 1) / 2) as f32;
        for s in 0..=n {
            let t = t0 + (t1 - t0) * s as f64 / n as f64;
            let (x, y, k) = ((a[0] + d[0] * t) as f32, (a[1] + d[1] * t) as f32, (a[2] + d[2] * t) as f32);
            let alpha = pen.alpha[0] + (pen.alpha[1] - pen.alpha[0]) * t as f32;
            for j in 0..pen.width.max(1) {
                let o = j as f32 - off;
                let (px, py) = if major_x { (x, y + o) } else { (x + o, y) };
                self.plot(px, py, k, alpha, pen, tol);
            }
        }
    }

    fn plot(&mut self, x: f32, y: f32, k: f32, alpha: f32, pen: &Pen, tol: f32) {
        if !(x >= 0.0 && y >= 0.0) || x as usize >= self.w || y as usize >= self.h {
            return;
        }
        let i = y as usize * self.w + x as usize;
        let z = z_of(k, self.persp);
        let seen = z <= z_of(self.depth[i], self.persp) + tol * self.pix(z);
        let a = ((if seen { alpha } else { alpha * pen.hidden }) * 255.0) as u8;
        if a > self.ink[i][3] {
            self.ink[i] = [pen.rgb[0], pen.rgb[1], pen.rgb[2], a];
        }
    }

    /// Blends the ink layer over the surfaces.
    pub fn composite(&mut self) {
        for (c, ink) in self.color.iter_mut().zip(&self.ink) {
            if ink[3] > 0 {
                let a = ink[3] as f32 / 255.0;
                *c = [0, 1, 2].map(|j| c[j] + (ink[j] as f32 / 255.0 - c[j]) * a);
            }
        }
    }

    /// Averages each SS×SS block into one RGB8 pixel.
    pub fn downsample(&self) -> Vec<[u8; 3]> {
        let (tw, th) = (self.w / SS, self.h / SS);
        let mut out = Vec::with_capacity(tw * th);
        for y in 0..th {
            for x in 0..tw {
                let mut acc = [0.0f32; 3];
                for sy in 0..SS {
                    for c in &self.color[(y * SS + sy) * self.w + x * SS..][..SS] {
                        (0..3).for_each(|j| acc[j] += c[j]);
                    }
                }
                out.push(acc.map(|v| (v / (SS * SS) as f32 * 255.0 + 0.5) as u8));
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sv(x: f32, y: f32, k: f32) -> Sv {
        Sv { x, y, k, c: [1.0; 3] }
    }

    #[test]
    fn nearer_triangle_wins_and_shared_edges_are_filled_once() {
        let mut f = Frame::new(8, 8, false, 1.0, [0.0; 3]);
        // Two halves of a square: every sample is covered exactly once.
        f.tri([sv(0., 0., 5.), sv(8., 0., 5.), sv(8., 8., 5.)], 0.5);
        f.tri([sv(0., 0., 5.), sv(8., 8., 5.), sv(0., 8., 5.)], 0.5);
        assert!(f.color.iter().all(|c| c[0] == 0.5), "no double blending on the diagonal");
        f.tri([sv(0., 0., 1.), sv(0., 8., 1.), sv(8., 0., 1.)], 1.0);
        assert_eq!(f.depth[0], 1.0);
        assert_eq!(f.depth[63], 5.0);
        // Degenerate and NaN triangles are skipped.
        f.tri([sv(0., 0., 0.), sv(1., 1., 0.), sv(2., 2., 0.)], 1.0);
        f.tri([sv(f32::NAN, 0., 0.), sv(1., 1., 0.), sv(2., 0., 0.)], 1.0);
    }

    #[test]
    fn lines_are_depth_tested_and_clipped() {
        let mut f = Frame::new(16, 16, false, 1.0, [0.0; 3]);
        f.tri([sv(0., 0., 1.), sv(0., 16., 1.), sv(16., 0., 1.)], 1.0);
        let pen = Pen { rgb: [255; 3], alpha: [1.0; 2], width: 1, hidden: 0.0 };
        f.line([0., 10.5, 10.], [15., 10.5, 10.], &pen, 1.0); // behind the triangle where it covers
        f.line([-1e9, 2.5, 0.], [1e9, 2.5, 0.], &pen, 1.0); // far off-screen ends
        assert_eq!(f.ink[10 * 16][3], 0, "hidden behind the triangle");
        assert_eq!(f.ink[10 * 16 + 15][3], 255, "drawn where nothing covers it");
        assert!(f.ink[2 * 16..3 * 16].iter().all(|i| i[3] == 255));
        f.composite();
        assert_eq!(f.downsample().len(), 64);
    }
}
