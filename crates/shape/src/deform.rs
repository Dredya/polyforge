//! Simple Deform (twist, bend, taper, stretch) and noise displacement.

use std::collections::BTreeSet;

use polyforge_mesh::{Mesh, Sel, V3};

use crate::{Deform, Result};

fn unique_verts(m: &Mesh, verts: &[usize]) -> Result<Vec<usize>> {
    if let Some(v) = verts.iter().find(|&&v| v >= m.verts.len()) {
        return Err(format!("vertex {v} does not exist (the mesh has {})", m.verts.len()));
    }
    Ok(verts.iter().copied().collect::<BTreeSet<_>>().into_iter().collect())
}

pub fn simple_deform(m: &mut Mesh, verts: &[usize], deform: Deform, axis: usize, origin: V3) -> Result<Sel> {
    if axis > 2 {
        return Err(format!("axis must be 0 (x), 1 (y) or 2 (z), got {axis}"));
    }
    let verts = unique_verts(m, verts)?;
    let sel = Sel::from_verts(m, verts.iter().copied());
    let (amount, name) = match deform {
        Deform::Twist { angle } | Deform::Bend { angle } => (angle, "angle"),
        Deform::Taper { factor } | Deform::Stretch { factor } => (factor, "factor"),
    };
    if !amount.is_finite() {
        return Err(format!("{name} must be a finite number"));
    }
    // Bend follows Blender: it curls around `axis`, so the length runs along another axis.
    // For z the length is x and it curls toward +y; for x and y the length is z (toward +y, +x).
    let (len_axis, side) = match axis {
        2 => (0, 1),
        0 => (2, 1),
        _ => (2, 0),
    };
    let along = if matches!(deform, Deform::Bend { .. }) { len_axis } else { axis };
    let (lo, hi) = verts.iter().map(|&v| (m.verts[v] - origin)[along]).fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(x), hi.max(x)));
    let extent = hi - lo;
    if verts.is_empty() || (extent < 1e-12 && !matches!(deform, Deform::Stretch { .. })) {
        return Ok(sel);
    }
    let (b, c) = ((axis + 1) % 3, (axis + 2) % 3);
    for &v in &verts {
        let mut p = m.verts[v] - origin;
        match deform {
            Deform::Twist { angle } => {
                let (s, co) = (p[axis] * angle / extent).sin_cos();
                let (x, y) = (p[b], p[c]);
                p[b] = x * co - y * s;
                p[c] = x * s + y * co;
            }
            Deform::Bend { angle } => {
                let f = angle / extent;
                if f.abs() > 1e-12 {
                    let (s, co) = (p[len_axis] * f).sin_cos();
                    let (r, h) = (1.0 / f, p[side] - 1.0 / f);
                    p[len_axis] = -h * s;
                    p[side] = h * co + r;
                }
            }
            Deform::Taper { factor } => {
                let k = 1.0 + factor * (p[axis] - lo) / extent;
                p[b] *= k;
                p[c] *= k;
            }
            Deform::Stretch { factor } => {
                if factor <= -1.0 {
                    return Err(format!("stretch factor must be greater than -1, got {factor}"));
                }
                let k = 1.0 / (1.0 + factor).sqrt();
                p[axis] *= 1.0 + factor;
                p[b] *= k;
                p[c] *= k;
            }
        }
        m.verts[v] = p + origin;
    }
    Ok(sel)
}

pub fn displace(m: &mut Mesh, verts: &[usize], strength: f64, scale: f64, seed: u64) -> Result<Sel> {
    if !(scale > 0.0 && scale.is_finite()) {
        return Err(format!("scale must be greater than 0, got {scale}"));
    }
    if !strength.is_finite() {
        return Err("strength must be a finite number".into());
    }
    let verts = unique_verts(m, verts)?;
    let normals = m.vertex_normals();
    let noise = Noise::new(seed);
    for &v in &verts {
        let n = noise.fbm(m.verts[v] / scale);
        m.verts[v] += normals[v] * (strength * n);
    }
    Ok(Sel::from_verts(m, verts))
}

/// Gradient noise on the integer lattice (Perlin's improved noise), seeded by shuffling the
/// permutation table.
struct Noise {
    perm: [u8; 512],
}

impl Noise {
    fn new(seed: u64) -> Self {
        let mut p: Vec<u8> = (0..=255).collect();
        let mut s = seed;
        for i in (1..256).rev() {
            // splitmix64
            s = s.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = s;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^= z >> 31;
            p.swap(i, (z % (i as u64 + 1)) as usize);
        }
        let mut perm = [0; 512];
        for i in 0..512 {
            perm[i] = p[i & 255];
        }
        Noise { perm }
    }

    /// About -1..1.
    fn get(&self, p: V3) -> f64 {
        let f = p.floor();
        let (x, y, z) = (p.x - f.x, p.y - f.y, p.z - f.z);
        let (xi, yi, zi) = ((f.x as i64 & 255) as usize, (f.y as i64 & 255) as usize, (f.z as i64 & 255) as usize);
        let fade = |t: f64| t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
        let (u, v, w) = (fade(x), fade(y), fade(z));
        let h = |i: usize, j: usize, k: usize| self.perm[self.perm[self.perm[xi + i] as usize + yi + j] as usize + zi + k];
        let grad = |h: u8, x: f64, y: f64, z: f64| {
            let h = h & 15;
            let a = if h < 8 { x } else { y };
            let b = if h < 4 {
                y
            } else if h == 12 || h == 14 {
                x
            } else {
                z
            };
            (if h & 1 == 0 { a } else { -a }) + (if h & 2 == 0 { b } else { -b })
        };
        let lerp = |t: f64, a: f64, b: f64| a + t * (b - a);
        let x0 = lerp(u, grad(h(0, 0, 0), x, y, z), grad(h(1, 0, 0), x - 1.0, y, z));
        let x1 = lerp(u, grad(h(0, 1, 0), x, y - 1.0, z), grad(h(1, 1, 0), x - 1.0, y - 1.0, z));
        let x2 = lerp(u, grad(h(0, 0, 1), x, y, z - 1.0), grad(h(1, 0, 1), x - 1.0, y, z - 1.0));
        let x3 = lerp(u, grad(h(0, 1, 1), x, y - 1.0, z - 1.0), grad(h(1, 1, 1), x - 1.0, y - 1.0, z - 1.0));
        lerp(w, lerp(v, x0, x1), lerp(v, x2, x3))
    }

    /// Four octaves, each half the size and strength of the last, normalised back to about -1..1.
    fn fbm(&self, p: V3) -> f64 {
        let (mut sum, mut amp, mut freq) = (0.0, 1.0, 1.0);
        for o in 0..4 {
            // offset each octave so lattice points don't line up
            sum += amp * self.get(p * freq + V3::splat(o as f64 * 17.13));
            amp *= 0.5;
            freq *= 2.0;
        }
        sum / 1.875
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use polyforge_mesh::prim;

    fn column() -> Mesh {
        // a 0.2 × 0.2 × 2 box standing on the origin
        let mut m = prim::cube(1.0);
        for p in &mut m.verts {
            *p = (*p + V3::splat(0.5)) * V3::new(0.2, 0.2, 2.0) - V3::new(0.1, 0.1, 0.0);
        }
        m
    }

    #[test]
    fn twist_turns_the_top_by_the_whole_angle() {
        let mut m = column();
        let all: Vec<usize> = (0..m.verts.len()).collect();
        let before = m.clone();
        simple_deform(&mut m, &all, Deform::Twist { angle: std::f64::consts::FRAC_PI_2 }, 2, V3::ZERO).unwrap();
        for (a, b) in before.verts.iter().zip(&m.verts) {
            if a.z > 1.9 {
                assert!((V3::new(-a.y, a.x, a.z) - *b).length() < 1e-9, "{a} → {b}");
            } else {
                assert!((*a - *b).length() < 1e-9);
            }
        }
    }

    #[test]
    fn bend_half_turn_makes_a_half_circle() {
        let l = 2.0;
        let mut m = Mesh::new();
        for k in 0..=10 {
            m.add_vert(V3::new(l * k as f64 / 10.0, 0.0, 0.0));
        }
        let all: Vec<usize> = (0..m.verts.len()).collect();
        simple_deform(&mut m, &all, Deform::Bend { angle: std::f64::consts::PI }, 2, V3::ZERO).unwrap();
        let r = l / std::f64::consts::PI;
        assert!((m.verts[10] - V3::new(0.0, 2.0 * r, 0.0)).length() < 1e-9, "{}", m.verts[10]);
        for p in &m.verts {
            assert!(((*p - V3::new(0.0, r, 0.0)).length() - r).abs() < 1e-9, "{p} is off the circle");
        }
    }

    #[test]
    fn taper_and_stretch() {
        let mut m = column();
        let all: Vec<usize> = (0..m.verts.len()).collect();
        simple_deform(&mut m, &all, Deform::Taper { factor: -1.0 }, 2, V3::ZERO).unwrap();
        for p in m.verts.iter().filter(|p| p.z > 1.9) {
            assert!(p.truncate().length() < 1e-9, "top should collapse to the axis: {p}");
        }
        let mut m = column();
        let v = m.signed_volume();
        simple_deform(&mut m, &all, Deform::Stretch { factor: 1.0 }, 2, V3::ZERO).unwrap();
        assert!((m.signed_volume() - v).abs() < 1e-9 && (m.bbox().unwrap().1.z - 4.0).abs() < 1e-9);
        assert!(simple_deform(&mut m, &all, Deform::Stretch { factor: -1.0 }, 2, V3::ZERO).is_err());
    }

    #[test]
    fn displace_is_bounded_and_seeded() {
        let base = prim::ico_sphere(1.0, 3);
        let all: Vec<usize> = (0..base.verts.len()).collect();
        let run = |seed| {
            let mut m = base.clone();
            displace(&mut m, &all, 0.1, 0.3, seed).unwrap();
            m
        };
        let (a, b, c) = (run(1), run(1), run(2));
        assert_eq!(a.verts, b.verts);
        assert_ne!(a.verts, c.verts);
        let moved: Vec<f64> = a.verts.iter().zip(&base.verts).map(|(p, q)| (*p - *q).length()).collect();
        assert!(moved.iter().all(|&d| d <= 0.1 + 1e-9));
        assert!(moved.iter().any(|&d| d > 0.02), "noise should actually move vertices");
        assert!(displace(&mut a.clone(), &all, 0.1, 0.0, 0).is_err());
    }
}
