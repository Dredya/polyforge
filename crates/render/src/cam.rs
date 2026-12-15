//! Framing and projection of one view.

use polyforge_mesh::{M4, V3};

use crate::raster::key;
use crate::{Eye, View};

/// Vertical field of view of `Eye::Dir` views.
const FOV_DEG: f64 = 40.0;

pub(crate) struct Cam {
    /// World to camera space (the camera looks down -Z with +Y up).
    pub view: M4,
    pub persp: bool,
    /// Samples per unit of x/z (perspective) or of x (orthographic).
    pub focal: f64,
    pub cx: f64,
    pub cy: f64,
    /// Nearest view distance drawn; geometry in front of it is clipped.
    pub near: f64,
}

impl Cam {
    /// Frames the box `(lo, hi)` in a `w`×`h` sample frame as `v` asks.
    pub fn new(v: &View, (lo, hi): (V3, V3), w: f64, h: f64) -> Cam {
        let c = (lo + hi) * 0.5;
        let r = ((hi - lo).length() * 0.5).max(1e-3);
        let aspect = w / h;
        let t = (FOV_DEG.to_radians() / 2.0).tan();
        let dist = v.distance.filter(|d| d.is_finite() && *d > 0.0);
        let (eye, fwd, up, tan_half, ortho_half) = match &v.eye {
            Eye::Dir(d) => {
                let back = d.normalize_or(V3::new(1.0, -1.0, 0.8).normalize());
                // Looking straight down shows +Y up (Blender's top view); straight up keeps +X
                // on the right like Blender's bottom view.
                let up = if back.z > 0.999 {
                    V3::Y
                } else if back.z < -0.999 {
                    V3::NEG_Y
                } else {
                    V3::Z
                };
                // Perspective fits the bounding sphere in the narrower field of view; an
                // orthographic eye stays outside the box and `distance` sets only its zoom.
                let fit = r / t.min(t * aspect).atan().sin() * 1.05;
                let eye_dist = if v.ortho { 3.0 * r + dist.unwrap_or(0.0) } else { dist.unwrap_or(fit) };
                (c + back * eye_dist, -back, up, t, dist.map(|d| d * t))
            }
            Eye::Camera { matrix, fov_deg } => {
                let fov = if fov_deg.is_finite() { fov_deg.clamp(1.0, 170.0) } else { FOV_DEG };
                let half = (fov.to_radians() / 2.0).tan();
                (matrix.transform_point3(V3::ZERO), -matrix.transform_vector3(V3::Z), matrix.transform_vector3(V3::Y), half, None)
            }
        };
        let fwd = fwd.normalize_or(V3::Y);
        let up = if up.cross(fwd).length_squared() > 1e-12 {
            up
        } else if fwd.z.abs() < 0.9 {
            V3::Z
        } else {
            V3::Y
        };
        let view = M4::look_to_rh(eye, fwd, up);
        let half_h = if v.ortho {
            ortho_half.unwrap_or_else(|| {
                // Fit the projected box with an 8% margin.
                let (mut ex, mut ey) = (0.0f64, 0.0f64);
                for i in 0..8 {
                    let p = V3::new([lo.x, hi.x][i & 1], [lo.y, hi.y][i >> 1 & 1], [lo.z, hi.z][i >> 2]);
                    let q = view.transform_point3(p);
                    (ex, ey) = (ex.max(q.x.abs()), ey.max(q.y.abs()));
                }
                ey.max(ex / aspect) * 1.08
            })
        } else {
            tan_half
        };
        Cam { view, persp: !v.ortho, focal: h / 2.0 / half_h.max(1e-12), cx: w / 2.0, cy: h / 2.0, near: (r * 1e-4).max(1e-9) }
    }

    /// Sample position and depth key of a camera-space point, None when it is clipped.
    pub fn project(&self, p: V3) -> Option<[f32; 3]> {
        let z = -p.z;
        if !p.is_finite() || z < self.near {
            return None;
        }
        let (x, y) = if self.persp { (p.x / z, p.y / z) } else { (p.x, p.y) };
        Some([(self.cx + self.focal * x) as f32, (self.cy - self.focal * y) as f32, key(z, self.persp)])
    }

    /// The camera-space point at sample position (x, y) with depth key `k`: `project` undone.
    pub fn unproject(&self, x: f64, y: f64, k: f32) -> V3 {
        let (u, v) = ((x - self.cx) / self.focal, (self.cy - y) / self.focal);
        if self.persp {
            let z = -1.0 / k as f64;
            V3::new(u * z, v * z, -z)
        } else {
            V3::new(u, v, -(k as f64))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cam(name: &str) -> Cam {
        Cam::new(&View::named(name).unwrap(), (V3::splat(-1.0), V3::splat(1.0)), 100.0, 100.0)
    }

    fn screen(c: &Cam, p: V3) -> (f32, f32) {
        let s = c.project(c.view.transform_point3(p)).unwrap();
        (s[0] - 50.0, s[1] - 50.0)
    }

    #[test]
    fn axis_views_match_blender() {
        // (screen x right, screen y down) of +X, +Y, +Z.
        let right = |c: &Cam, p: V3| screen(c, p).0 > 1.0;
        let above = |c: &Cam, p: V3| screen(c, p).1 < -1.0;
        let front = cam("front");
        assert!(right(&front, V3::X) && above(&front, V3::Z));
        let top = cam("top");
        assert!(right(&top, V3::X) && above(&top, V3::Y));
        let bottom = cam("bottom");
        assert!(right(&bottom, V3::X) && above(&bottom, V3::NEG_Y));
        let r = cam("right");
        assert!(right(&r, V3::Y) && above(&r, V3::Z));
        let left = cam("left");
        assert!(right(&left, V3::NEG_Y));
        let back = cam("back");
        assert!(right(&back, V3::NEG_X));
    }

    #[test]
    fn framing_keeps_the_box_inside_with_a_margin() {
        for name in ["front", "top", "three_quarter"] {
            let c = cam(name);
            for i in 0..8 {
                let p = V3::new([-1., 1.][i & 1], [-1., 1.][i >> 1 & 1], [-1., 1.][i >> 2]);
                let (x, y) = screen(&c, p);
                assert!(x.abs() < 50.0 && y.abs() < 50.0, "{name}: corner {p} at {x},{y}");
            }
        }
        // Orthographic fit uses ~92% of the frame for a cube seen face-on.
        let (x, _) = screen(&cam("front"), V3::new(1.0, -1.0, 1.0));
        assert!((x - 50.0 / 1.08).abs() < 0.5, "{x}");
    }

    #[test]
    fn camera_eye_looks_down_its_minus_z() {
        let m = M4::from_rotation_translation(polyforge_mesh::Quat::from_rotation_x(std::f64::consts::FRAC_PI_2), V3::new(0., -10., 0.));
        let v = View { name: "cam".into(), eye: Eye::Camera { matrix: m, fov_deg: 50.0 }, ortho: false, distance: None };
        let c = Cam::new(&v, (V3::splat(-1.0), V3::splat(1.0)), 100.0, 100.0);
        let (x, y) = screen(&c, V3::ZERO);
        assert!(x.abs() < 1e-3 && y.abs() < 1e-3);
        assert!(screen(&c, V3::Z).1 < 0.0, "+Z is up on screen");
        assert!(c.project(c.view.transform_point3(V3::new(0., -20., 0.))).is_none(), "behind the camera is clipped");
    }

    #[test]
    fn unproject_undoes_project() {
        for c in [cam("front"), cam("three_quarter")] {
            let p = c.view.transform_point3(V3::new(0.3, -0.2, 0.7));
            let s = c.project(p).unwrap();
            let q = c.unproject(s[0] as f64, s[1] as f64, s[2]);
            assert!(p.distance(q) < 1e-5, "{p} vs {q}");
        }
    }
}
