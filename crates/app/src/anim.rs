//! Keyframe animation: curves on the location, rotation and scale of objects and pose bones,
//! and on shape key values.
//!
//! Curves behave like Blender's defaults for new keyframes: auto-clamped Bezier handles with
//! "continuous acceleration" smoothing. Handles reach a third of the way to each neighbouring
//! key, so each Bezier segment is a cubic Hermite in the frame number. The slopes at the keys
//! make the curve's second derivative continuous. The first and last keys, and every local
//! extreme, stay flat, and no handle overshoots its neighbouring keys. Before the first key and
//! after the last, the value holds (constant extrapolation).

use polyforge_mesh::{M4, V3};
use serde::{Deserialize, Serialize};

use crate::scene::{Data, Object, Scene, euler_matrix};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Interp {
    Bezier,
    Linear,
    Constant,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Channel {
    Location,
    Rotation,
    Scale,
}

pub const CHANNELS: [Channel; 3] = [Channel::Location, Channel::Rotation, Channel::Scale];

impl Channel {
    pub fn name(self) -> &'static str {
        match self {
            Channel::Location => "location",
            Channel::Rotation => "rotation",
            Channel::Scale => "scale",
        }
    }

    pub fn parse(s: &str) -> Result<Channel, String> {
        CHANNELS.into_iter().find(|c| c.name() == s).ok_or_else(|| format!("unknown channel '{s}': use location, rotation or scale"))
    }
}

/// A key's interpolation shapes the segment from it to the next key.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Key {
    pub frame: f64,
    pub value: V3,
    pub interp: Interp,
}

/// The keys of one channel, sorted by frame, at most one per frame.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Track {
    pub channel: Channel,
    pub keys: Vec<Key>,
}

/// Keys closer than this are on the same frame.
const SAME_FRAME: f64 = 1e-6;

impl Track {
    pub fn insert(&mut self, key: Key) {
        insert_key(&mut self.keys, key);
    }

    pub fn remove(&mut self, frame: Option<f64>) -> usize {
        remove_keys(&mut self.keys, frame)
    }

    pub fn eval(&self, frame: f64) -> V3 {
        eval_keys(&self.keys, frame)
    }
}

/// Adds a key to sorted `keys`, replacing one already on that frame.
pub fn insert_key(keys: &mut Vec<Key>, key: Key) {
    match keys.iter().position(|k| (k.frame - key.frame).abs() < SAME_FRAME) {
        Some(i) => keys[i] = key,
        None => {
            let i = keys.partition_point(|k| k.frame < key.frame);
            keys.insert(i, key);
        }
    }
}

/// Removes the key on `frame` (every key when None); returns how many went.
pub fn remove_keys(keys: &mut Vec<Key>, frame: Option<f64>) -> usize {
    let before = keys.len();
    keys.retain(|k| frame.is_some_and(|f| (k.frame - f).abs() >= SAME_FRAME));
    before - keys.len()
}

/// The curve through sorted `keys` at `frame`.
pub fn eval_keys(keys: &[Key], frame: f64) -> V3 {
    let (x, n) = (keys.iter().map(|k| k.frame).collect::<Vec<_>>(), keys.len());
    if n == 0 {
        return V3::ZERO;
    }
    if frame <= x[0] {
        return keys[0].value;
    }
    if frame >= x[n - 1] {
        return keys[n - 1].value;
    }
    let i = x.partition_point(|&k| k <= frame) - 1;
    let (k0, k1) = (&keys[i], &keys[i + 1]);
    let (h, t) = (x[i + 1] - x[i], (frame - x[i]) / (x[i + 1] - x[i]));
    match k0.interp {
        Interp::Constant => k0.value,
        Interp::Linear => k0.value.lerp(k1.value, t),
        Interp::Bezier => V3::from_array(std::array::from_fn(|c| {
            let y: Vec<f64> = keys.iter().map(|k| k.value[c]).collect();
            let m = slopes(&x, &y);
            hermite(y[i], y[i + 1], m[i] * h, m[i + 1] * h, t)
        })),
    }
}

fn hermite(y0: f64, y1: f64, d0: f64, d1: f64, t: f64) -> f64 {
    let (t2, t3) = (t * t, t * t * t);
    (2.0 * t3 - 3.0 * t2 + 1.0) * y0 + (t3 - 2.0 * t2 + t) * d0 + (3.0 * t2 - 2.0 * t3) * y1 + (t3 - t2) * d1
}

/// Slope (value per frame) of the curve at each key; see the module docs.
fn slopes(x: &[f64], y: &[f64]) -> Vec<f64> {
    let n = x.len();
    let mut m = vec![0.0; n];
    // Ends and extremes (flat spots included) are flat; they split the curve into chains whose
    // inner keys are solved together.
    let flat = |i: usize| i == 0 || i == n - 1 || (y[i - 1] - y[i]) * (y[i + 1] - y[i]) >= 0.0;
    let mut start = 0;
    for end in 1..n {
        if flat(end) {
            if end - start > 1 {
                smooth_chain(&x[start..=end], &y[start..=end], &mut m[start + 1..end]);
            }
            start = end;
        }
    }
    m
}

/// Solves the slopes of a chain's inner keys (its two ends are flat) so the second derivative
/// is continuous, keeping each slope in the range where neither handle overshoots a neighbour:
/// slopes that leave it are pinned to its edge and the rest solved again.
fn smooth_chain(x: &[f64], y: &[f64], out: &mut [f64]) {
    let k = out.len();
    let (mut a, mut b, mut c, mut r) = (vec![0.0; k], vec![0.0; k], vec![0.0; k], vec![0.0; k]);
    let (mut lo, mut hi) = (vec![0.0; k], vec![0.0; k]);
    for j in 0..k {
        let i = j + 1;
        let (hp, hn) = (x[i] - x[i - 1], x[i + 1] - x[i]);
        let (dp, dn) = (y[i] - y[i - 1], y[i + 1] - y[i]);
        // C2 at key i between Hermite segments of widths hp and hn (end slopes are 0)
        (a[j], b[j], c[j], r[j]) = (1.0 / hp, 2.0 * (1.0 / hp + 1.0 / hn), 1.0 / hn, 3.0 * (dp / (hp * hp) + dn / (hn * hn)));
        // a handle a third of the way over spans a third of the width: 3× the secant at most
        let cap = 3.0 * (dp / hp).abs().min((dn / hn).abs());
        (lo[j], hi[j]) = if dp > 0.0 { (0.0, cap) } else { (-cap, 0.0) };
    }
    let mut pinned: Vec<Option<f64>> = vec![None; k];
    let mut unpins = vec![0; k];
    loop {
        let rows = |j: usize| match pinned[j] {
            Some(v) => (0.0, 1.0, 0.0, v),
            None => (a[j], b[j], c[j], r[j]),
        };
        let m = tridiagonal(k, rows);
        let over: Vec<(usize, f64)> =
            (0..k).filter(|&j| pinned[j].is_none() && (m[j] < lo[j] || m[j] > hi[j])).map(|j| (j, m[j].clamp(lo[j], hi[j]))).collect();
        if !over.is_empty() {
            // Pin the ones held off a non-flat edge first, as Blender does; flat pins only
            // when there are no others.
            let some_steep = over.iter().any(|o| o.1 != 0.0);
            for (j, v) in over.into_iter().filter(|o| o.1 != 0.0 || !some_steep) {
                pinned[j] = Some(v);
            }
            continue;
        }
        // Release a pin whose own equation pulls it back into range (twice at most, so this ends).
        let mut released = false;
        for j in 0..k {
            if pinned[j].is_none() || unpins[j] >= 2 {
                continue;
            }
            let pull = r[j] - a[j] * if j > 0 { m[j - 1] } else { 0.0 } - b[j] * m[j] - c[j] * m.get(j + 1).copied().unwrap_or(0.0);
            if (pull > 0.0 && m[j] < hi[j]) || (pull < 0.0 && m[j] > lo[j]) {
                pinned[j] = None;
                unpins[j] += 1;
                released = true;
            }
        }
        if !released {
            out.copy_from_slice(&m);
            return;
        }
    }
}

/// Thomas algorithm; `row(j)` = (sub, diagonal, super, right-hand side). The systems here are
/// diagonally dominant, so no pivoting is needed.
fn tridiagonal(k: usize, row: impl Fn(usize) -> (f64, f64, f64, f64)) -> Vec<f64> {
    let (mut cp, mut dp) = (vec![0.0; k], vec![0.0; k]);
    for j in 0..k {
        let (a, b, c, r) = row(j);
        let (pc, pd) = if j > 0 { (cp[j - 1], dp[j - 1]) } else { (0.0, 0.0) };
        let den = b - a * pc;
        (cp[j], dp[j]) = (c / den, (r - a * pd) / den);
    }
    let mut m = vec![0.0; k];
    for j in (0..k).rev() {
        m[j] = dp[j] - cp[j] * m.get(j + 1).copied().unwrap_or(0.0);
    }
    m
}

/// Location, rotation (Euler XYZ degrees) and scale with keyframes: objects and pose bones.
pub trait Animated {
    fn trs(&self) -> [V3; 3];
    fn trs_mut(&mut self) -> [&mut V3; 3];
    fn tracks(&self) -> &[Track];
    fn tracks_mut(&mut self) -> &mut Vec<Track>;

    fn channel(&self, c: Channel) -> V3 {
        self.trs()[c as usize]
    }

    fn set_channel(&mut self, c: Channel, v: V3) {
        *self.trs_mut()[c as usize] = v;
    }

    fn track(&self, c: Channel) -> Option<&Track> {
        self.tracks().iter().find(|t| t.channel == c && !t.keys.is_empty())
    }

    fn insert_key(&mut self, c: Channel, key: Key) {
        match self.tracks_mut().iter_mut().find(|t| t.channel == c) {
            Some(t) => t.insert(key),
            None => self.tracks_mut().push(Track { channel: c, keys: vec![key] }),
        }
    }

    /// A channel's value at `frame`: from its keys if it has any, else as stored.
    fn channel_at(&self, c: Channel, frame: f64) -> V3 {
        self.track(c).map_or(self.channel(c), |t| t.eval(frame))
    }

    /// Puts every animated channel at its value on `frame`.
    fn show_frame(&mut self, frame: f64) {
        for c in CHANNELS {
            let v = self.channel_at(c, frame);
            self.set_channel(c, v);
        }
    }

    /// Location · rotation · scale at `frame` (None: as the channels stand).
    fn trs_matrix(&self, at: Option<f64>) -> M4 {
        let [l, r, s] = CHANNELS.map(|c| at.map_or(self.channel(c), |f| self.channel_at(c, f)));
        M4::from_translation(l) * M4::from_mat3(euler_matrix(r)) * M4::from_scale(s)
    }

    fn local_matrix_at(&self, frame: f64) -> M4 {
        self.trs_matrix(Some(frame))
    }
}

impl Animated for Object {
    fn trs(&self) -> [V3; 3] {
        [self.location, self.rotation, self.scale]
    }

    fn trs_mut(&mut self) -> [&mut V3; 3] {
        [&mut self.location, &mut self.rotation, &mut self.scale]
    }

    fn tracks(&self) -> &[Track] {
        &self.anim
    }

    fn tracks_mut(&mut self) -> &mut Vec<Track> {
        &mut self.anim
    }
}

/// What a frame change moves on one object: its channels, its bones' and its shape key values.
#[derive(Clone)]
pub struct PoseState {
    trs: [V3; 3],
    bones: Vec<[V3; 3]>,
    shapes: Vec<f64>,
}

impl Object {
    pub fn pose_state(&self) -> PoseState {
        let bones = match &self.data {
            Data::Armature { bones } => bones.iter().map(|b| b.trs()).collect(),
            _ => vec![],
        };
        PoseState { trs: self.trs(), bones, shapes: self.shape_keys.iter().map(|k| k.value).collect() }
    }

    pub fn restore_pose(&mut self, p: &PoseState) {
        CHANNELS.iter().zip(p.trs).for_each(|(&c, v)| self.set_channel(c, v));
        if let Data::Armature { bones } = &mut self.data {
            for (b, t) in bones.iter_mut().zip(&p.bones) {
                CHANNELS.iter().zip(t).for_each(|(&c, &v)| b.set_channel(c, v));
            }
        }
        self.shape_keys.iter_mut().zip(&p.shapes).for_each(|(k, &v)| k.value = v);
    }

    /// Puts everything animated on the object (channels, bones, shape key values) at `frame`.
    pub fn go_to(&mut self, frame: f64) {
        self.show_frame(frame);
        if let Data::Armature { bones } = &mut self.data {
            bones.iter_mut().for_each(|b| b.show_frame(frame));
        }
        for k in &mut self.shape_keys {
            k.value = k.value_at(Some(frame));
        }
    }

    /// Whether anything on the object has keyframes.
    pub fn has_keys(&self) -> bool {
        let bones = matches!(&self.data, Data::Armature { bones } if bones.iter().any(|b| !b.anim.is_empty()));
        !self.anim.is_empty() || bones || self.shape_keys.iter().any(|k| !k.keys.is_empty())
    }

    /// Every keyframe's frame on the object, its bones and shape keys.
    pub fn key_frames(&self) -> Vec<f64> {
        let mut out: Vec<f64> = self.anim.iter().flat_map(|t| t.keys.iter().map(|k| k.frame)).collect();
        if let Data::Armature { bones } = &self.data {
            out.extend(bones.iter().flat_map(|b| &b.anim).flat_map(|t| t.keys.iter().map(|k| k.frame)));
        }
        out.extend(self.shape_keys.iter().flat_map(|k| k.keys.iter().map(|k| k.frame)));
        out
    }
}

/// The timeline, as in Blender's scene settings.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Timeline {
    /// Current frame: animated objects show their pose at it.
    pub frame: f64,
    pub frame_start: f64,
    /// None: the last keyframe in the scene.
    pub frame_end: Option<f64>,
    pub fps: f64,
}

impl Default for Timeline {
    fn default() -> Self {
        Timeline { frame: 1.0, frame_start: 1.0, frame_end: None, fps: 24.0 }
    }
}

impl Scene {
    /// Goes to `frame`: every animated channel takes its value there.
    pub fn set_frame(&mut self, frame: f64) {
        self.timeline.frame = frame;
        self.objects.iter_mut().for_each(|o| o.go_to(frame));
    }

    pub fn world_matrix_at(&self, i: usize, frame: f64) -> M4 {
        self.chain_matrix(i, Some(frame))
    }

    /// Whether the object's world transform changes over time: it or a parent has keyframes,
    /// or it hangs from a bone with them.
    pub fn moves(&self, i: usize) -> bool {
        self.lineage(i).iter().any(|&k| {
            let o = &self.objects[k];
            !o.anim.is_empty() || (o.parent_bone.is_some() && o.parent.as_ref().and_then(|p| self.index(p)).is_some_and(|p| self.objects[p].has_keys()))
        })
    }

    /// First and last frame of the animation: the timeline's range, its end defaulting to the
    /// last keyframe.
    pub fn frame_range(&self) -> (f64, f64) {
        let t = &self.timeline;
        let last = self.objects.iter().flat_map(|o| o.key_frames()).fold(f64::NEG_INFINITY, f64::max);
        (t.frame_start, t.frame_end.unwrap_or(last).max(t.frame_start))
    }

    /// Every whole frame of the range.
    pub fn frames(&self) -> Result<Vec<f64>, String> {
        let (a, b) = self.frame_range();
        let n = (b - a).floor() as usize + 1;
        if n > 100_000 {
            return Err(format!("the animation runs {n} frames ({a} to {b}); set_scene frame_end to shorten it"));
        }
        Ok((0..n).map(|k| a + k as f64).collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn track(frames: &[f64], values: &[[f64; 3]], interp: &[Interp]) -> Track {
        let keys = frames.iter().zip(values).zip(interp).map(|((&frame, v), &interp)| Key { frame, value: V3::from_array(*v), interp }).collect();
        Track { channel: Channel::Location, keys }
    }

    fn close(got: V3, want: [f64; 3], what: &str) {
        assert!((got - V3::from_array(want)).abs().max_element() < 2e-6, "{what}: got {got}, Blender {want:?}");
    }

    // Expected values below were sampled from Blender 5.3 (fcurve.evaluate) with the same keys.

    #[test]
    fn two_keys_ease_in_and_out() {
        let t = track(&[1.0, 25.0], &[[0.0; 3], [1.0, 0.0, 0.0]], &[Interp::Bezier; 2]);
        for (f, x) in [(4.0, 0.0429688), (7.0, 0.15625), (13.0, 0.5), (22.0, 0.9570312), (0.0, 0.0), (30.0, 1.0)] {
            close(t.eval(f), [x, 0.0, 0.0], &format!("frame {f}"));
        }
    }

    #[test]
    fn mixed_interpolation_matches_blender() {
        use Interp::*;
        let t = track(
            &[1.0, 10.0, 14.0, 40.0, 45.0, 60.0],
            &[[0.0, 1.0, 0.0], [2.0, 1.0, 10.0], [2.5, 0.0, 0.0], [-1.0, 5.0, 10.0], [3.0, 4.9, 0.0], [3.0, 0.0, 10.0]],
            &[Bezier, Bezier, Bezier, Linear, Constant, Bezier],
        );
        let want = [
            (2.5, [0.0997374, 1.0, 0.7407408]),
            (5.0, [0.6045162, 1.0, 4.1700964]),
            (11.0, [2.2088342, 0.8437499, 8.4375]),
            (20.0, [2.0268548, 0.6759217, 1.3518434]),
            (33.0, [-0.3755121, 4.1078749, 8.2157497]),
            (42.0, [0.6, 4.96, 6.0]),
            (50.0, [3.0, 4.9000001, 0.0]),
            (60.0, [3.0, 0.0, 10.0]),
        ];
        for (f, v) in want {
            close(t.eval(f), v, &format!("frame {f}"));
        }
    }

    #[test]
    fn long_chains_are_smoothed_and_clamped_like_blender() {
        let t = track(
            &[1.0, 5.0, 6.0, 20.0, 22.0, 40.0],
            &[[0.0, 0.0, 0.0], [1.0, 3.0, -1.0], [1.1, 3.2, -1.5], [5.0, 3.3, -4.0], [9.0, 8.0, -4.1], [10.0, 8.1, -10.0]],
            &[Interp::Bezier; 6],
        );
        for (f, v) in RAMP {
            close(t.eval(f), v, &format!("ramp frame {f}"));
        }
        let t = track(
            &[0.0, 7.0, 9.0, 18.0, 30.0, 31.0, 33.0, 50.0],
            &[[0.0, 5.0, 1.0], [4.0, 6.0, 2.0], [4.5, 6.5, 4.0], [4.6, 12.0, 4.2], [9.0, 12.5, 8.0], [9.2, 1.0, 8.1], [9.3, 0.0, 8.15], [12.0, -3.0, 12.0]],
            &[Interp::Bezier; 8],
        );
        for (f, v) in WAVE {
            close(t.eval(f), v, &format!("wave frame {f}"));
        }
    }

    const WAVE: [(f64, [f64; 3]); 7] = [
        (3.0, [1.2296404, 5.2541695, 1.0787172]),
        (8.0, [4.3589621, 6.2013178, 3.0904768]),
        (13.5, [4.5500002, 9.5419283, 4.0999999]),
        (25.0, [6.9499512, 12.4638309, 6.4024782]),
        (30.5, [9.1152020, 6.9375000, 8.0612621]),
        (32.0, [9.2755632, 0.1319657, 8.1280584]),
        (45.0, [11.4700050, -2.4030337, 11.2425594]),
    ];

    const RAMP: [(f64, [f64; 3]); 6] = [
        (3.0, [0.4145492, 1.2717857, -0.2613881]),
        (5.5, [1.0638320, 3.1543751, -1.2478479]),
        (12.0, [1.5250299, 3.2498541, -3.4212639]),
        (21.0, [7.1672621, 5.6511903, -4.0285802]),
        (30.0, [9.8285322, 8.0828543, -6.8246775]),
        (39.5, [9.9999781, 8.0999985, -9.9880400]),
    ];

    #[test]
    fn insert_replaces_and_sorts() {
        let mut t = track(&[10.0], &[[1.0; 3]], &[Interp::Bezier]);
        t.insert(Key { frame: 1.0, value: V3::ZERO, interp: Interp::Linear });
        t.insert(Key { frame: 10.0, value: V3::splat(2.0), interp: Interp::Bezier });
        assert_eq!(t.keys.iter().map(|k| k.frame).collect::<Vec<_>>(), [1.0, 10.0]);
        assert_eq!(t.keys[1].value, V3::splat(2.0));
        close(t.eval(5.5), [1.0; 3], "linear halfway");
        assert_eq!(t.remove(Some(1.0)), 1);
        assert_eq!(t.remove(None), 1);
    }
}

