//! `look`: renders the scene to a PNG so an agent can see what it built, at the current frame,
//! as a strip of animation frames, or (for `render`) as an animated PNG.

use std::borrow::Cow;

use polyforge_mesh::{M4, Mesh, V3};
use polyforge_render::{self as render, Eye, Image, Item, Labels, Shading, View};
use serde_json::{Map, Value};

use crate::args::{Args, Res, round};
use crate::rig;
use crate::scene::{Data, Eval, LightKind, Scene};

pub const LOOK_SPEC: &str = "
    target: list -- objects to frame (default: every visible object)
    views: json = [\"three_quarter\"] -- up to 6, tiled: front, back, left, right, top, bottom, three_quarter, \"camera\", or [x, y, z] directions from the target towards the eye
    shading: enum(solid|wireframe|xray|normals|rendered) = solid -- normals shows back-facing (flipped) faces in red; rendered lights the scene with its own lights, shadows and world colour (Blender's rendered view, diffuse only)
    labels: enum(none|verts|edges|faces) = none -- print element indices of the edited object (its selection, or all)
    object: str -- object whose edit selection and labels are shown (default: the active object)
    selection: bool = false -- highlight the edit selection in orange
    isolate: bool = false -- draw only the targets
    distance: num -- eye distance from the target centre in metres
    grid: bool = true -- ground grid and axes
    bones: bool = true -- draw armatures' bones (blue-grey octahedra; xray shows them inside meshes; never in rendered shading)
    frames: json -- animation frames side by side, e.g. [1, 12, 24] (up to 16, with one view); the framing covers them all
    max_size: int = 768 -- longest image side in pixels; images cost context, go smaller for quick checks
    path: str -- also write the PNG to this file";

/// Bones' colour: blue-grey, apart from the default material grey.
const BONE_COLOR: [f32; 4] = [0.55, 0.62, 0.75, 1.0];

/// What a look draws: meshes evaluated at the current frame (again at others when they change
/// shape) and armatures' bones, posed at any frame.
struct Shot<'a> {
    s: &'a Scene,
    targets: Vec<usize>,
    drawn: Vec<usize>,
    meshes: Vec<Mesh>,
    edited: Option<usize>,
    isolate: bool,
    views: Vec<Value>,
    distance: Option<f64>,
    /// World box around the targets over every frame shown, so the view holds still.
    frame: Option<(V3, V3)>,
    shading: Shading,
    grid: bool,
    labels: Option<Labels>,
}

impl<'a> Shot<'a> {
    /// `frames`: the frames to be shown (none: the scene as it is).
    fn new(s: &'a Scene, a: &Args, frames: &[f64]) -> Res<Shot<'a>> {
        let targets: Vec<usize> = match a.value("target") {
            Some(_) => a.names("target")?.iter().map(|n| s.find(Some(n))).collect::<Res<_>>()?,
            None => (0..s.objects.len()).filter(|&i| s.objects[i].visible).collect(),
        };
        let isolate = a.bool("isolate")?;
        let labels = match a.choice("labels")?.as_str() {
            "verts" => Some(Labels::Verts),
            "edges" => Some(Labels::Edges),
            "faces" => Some(Labels::Faces),
            _ => None,
        };
        let edited = if a.bool("selection")? || labels.is_some() {
            let name = a.opt_str("object")?;
            if name.is_none() && s.active.is_none() {
                return Err("look: no active object to show the selection of; pass object".into());
            }
            Some(s.find(name.as_deref())?)
        } else {
            None
        };
        // a render never shows bones, and they'd cast shadows
        let bones = a.bool("bones")? && a.choice("shading")? != "rendered";
        let drawn: Vec<usize> = (0..s.objects.len())
            .filter(|&i| s.objects[i].mesh().is_some() || (bones && matches!(s.objects[i].data, Data::Armature { .. })))
            .filter(|&i| if isolate { targets.contains(&i) } else { s.objects[i].visible || targets.contains(&i) })
            .collect();
        // The edited object shows its base mesh, so labels and selection match the indices ops take.
        let meshes: Vec<Mesh> = drawn
            .iter()
            .map(|&i| match &s.objects[i].data {
                Data::Armature { bones } => Ok(rig::bone_mesh(bones, &rig::pose_matrices(bones, None))),
                Data::Mesh(m) if Some(i) == edited => Ok(m.clone()),
                _ => s.evaluated(i),
            })
            .collect::<Res<_>>()?;
        let views: Vec<Value> = match a.value("views") {
            Some(Value::Array(v)) if v.len() == 3 && v.iter().all(Value::is_number) => vec![Value::Array(v)],
            Some(Value::Array(v)) => v,
            Some(v @ Value::String(_)) => vec![v],
            other => return Err(format!("look: views must be a list, got {other:?}")),
        };
        if views.is_empty() || views.len() > 6 {
            return Err("look: give 1 to 6 views".into());
        }
        let mut shot = Shot {
            s,
            targets,
            drawn,
            meshes,
            edited,
            isolate,
            views,
            distance: a.opt_f64("distance")?,
            frame: None,
            shading: match a.choice("shading")?.as_str() {
                "wireframe" => Shading::Wireframe,
                "xray" => Shading::Xray,
                "normals" => Shading::Normals,
                "rendered" => Shading::Rendered,
                _ => Shading::Solid,
            },
            grid: a.bool("grid")?,
            labels,
        };
        let poses: Vec<Option<f64>> = if frames.is_empty() { vec![None] } else { frames.iter().map(|&f| Some(f)).collect() };
        for &i in &shot.targets {
            let Some(k) = shot.drawn.iter().position(|&d| d == i) else { continue };
            for &f in &poses {
                let mut m = shot.mesh_at(k, f)?.into_owned();
                m.transform(&shot.world(i, f));
                if let Some((lo, hi)) = m.bbox() {
                    shot.frame = Some(shot.frame.map_or((lo, hi), |(a, b)| (a.min(lo), b.max(hi))));
                }
            }
        }
        Ok(shot)
    }

    fn world(&self, i: usize, frame: Option<f64>) -> M4 {
        frame.map_or_else(|| self.s.world_matrix(i), |f| self.s.world_matrix_at(i, f))
    }

    /// Drawn object `k`'s mesh at `frame`: evaluated there again when it changes shape over time.
    fn mesh_at(&self, k: usize, frame: Option<f64>) -> Res<Cow<'_, Mesh>> {
        let (s, i) = (self.s, self.drawn[k]);
        Ok(match (&s.objects[i].data, frame) {
            (Data::Armature { bones }, Some(f)) if bones.iter().any(|b| !b.anim.is_empty()) => Cow::Owned(rig::bone_mesh(bones, &rig::pose_matrices(bones, Some(f)))),
            (Data::Mesh(_), Some(f)) if Some(i) != self.edited && s.deforms(i) => Cow::Owned(s.evaluated_with(i, &Eval { at: Some(f), ..Default::default() })?),
            _ => Cow::Borrowed(&self.meshes[k]),
        })
    }

    fn meshes_at(&self, frame: Option<f64>) -> Res<Vec<Cow<'_, Mesh>>> {
        (0..self.drawn.len()).map(|k| self.mesh_at(k, frame)).collect()
    }

    fn items<'m>(&'m self, meshes: &'m [Cow<'m, Mesh>], frame: Option<f64>) -> Vec<Item<'m>> {
        let s = self.s;
        self.drawn
            .iter()
            .zip(meshes)
            .map(|(&i, mesh)| {
                let colors = if matches!(s.objects[i].data, Data::Armature { .. }) { vec![BONE_COLOR] } else { s.slot_colors(i) };
                Item { mesh, matrix: self.world(i, frame), colors, sel: (Some(i) == self.edited).then_some(&s.objects[i].sel) }
            })
            .collect()
    }

    /// The views as posed at `frame` (a camera view follows its camera), named with the frame.
    fn views_at(&self, frame: Option<f64>) -> Res<Vec<View>> {
        let s = self.s;
        let mut views = vec![];
        for v in &self.views {
            let view = match v {
                Value::String(name) if name == "camera" => {
                    let cam = s.camera.as_ref().and_then(|c| s.index(c)).ok_or("look: no scene camera; add_camera first (or set_scene camera=...)")?;
                    let Data::Camera { lens } = s.objects[cam].data else { unreachable!() };
                    let (_, rot, pos) = self.world(cam, frame).to_scale_rotation_translation();
                    let fov_deg = 2.0 * (12.0 / lens).atan().to_degrees();
                    View { name: format!("camera {}", s.objects[cam].name), eye: Eye::Camera { matrix: M4::from_rotation_translation(rot, pos), fov_deg }, ortho: false, distance: None }
                }
                Value::String(name) => View::named(name)
                    .ok_or_else(|| format!("look: unknown view '{name}'. Use front, back, left, right, top, bottom, three_quarter, camera, or [x, y, z]"))?,
                other => {
                    let d = crate::args::to_vec3(other).filter(|d| d.length() > 0.0).ok_or_else(|| format!("look: a view direction is [x, y, z], not all zero; got {other}"))?;
                    View { name: format!("[{}, {}, {}]", round(d.x), round(d.y), round(d.z)), eye: Eye::Dir(d), ortho: false, distance: None }
                }
            };
            let name = match frame {
                Some(f) if self.views.len() == 1 => format!("frame {f}"),
                Some(f) => format!("{} {f}", view.name),
                None => view.name.clone(),
            };
            views.push(View { name, distance: self.distance.or(view.distance), ..view });
        }
        Ok(views)
    }

    /// The scene's visible lights at `frame`, for rendered shading.
    fn lights(&self, frame: Option<f64>) -> Vec<render::Light> {
        let s = self.s;
        (0..s.objects.len())
            .filter(|&i| s.objects[i].visible)
            .filter_map(|i| {
                let Data::Light { kind, color, power, spot_size, spot_blend } = s.objects[i].data else { return None };
                let w = self.world(i, frame);
                let kind = match kind {
                    LightKind::Point => render::LightKind::Point,
                    LightKind::Sun => render::LightKind::Sun,
                    LightKind::Spot => render::LightKind::Spot,
                };
                let dir = w.transform_vector3(-V3::Z).normalize_or_zero();
                let (color, power, spot_size, spot_blend) = (color.map(|c| c as f32), power as f32, spot_size.to_radians() as f32, spot_blend as f32);
                Some(render::Light { kind, pos: w.transform_point3(V3::ZERO), dir, color, power, spot_size, spot_blend })
            })
            .collect()
    }

    fn options(&self, tiles: usize, size: u32) -> render::Options {
        let cols = (tiles as f64).sqrt().ceil() as u32;
        let rows = (tiles as u32).div_ceil(cols);
        let tile = size / cols.max(rows);
        let world = self.s.world.unwrap_or([0.05; 3]).map(|c| c as f32);
        let (shading, frame, grid, labels) = (self.shading, self.frame, self.grid, self.labels);
        render::Options { width: tile * cols, height: tile * rows, shading, views: vec![], frame, grid, labels, lights: vec![], world }
    }

    /// Every view, tiled, at `frame`.
    fn image(&self, frame: Option<f64>, size: u32) -> Res<Image> {
        let views = self.views_at(frame)?;
        let meshes = self.meshes_at(frame)?;
        let lights = self.lights(frame);
        Ok(render::render(&self.items(&meshes, frame), &render::Options { views, lights, ..self.options(self.views.len(), size) }))
    }

    /// One tile per frame, from the single view.
    fn strip(&self, frames: &[f64], size: u32) -> Res<Image> {
        if self.views.len() != 1 {
            return Err("look: with frames, give one view (each frame becomes a tile)".into());
        }
        let meshes: Vec<Vec<Cow<Mesh>>> = frames.iter().map(|&f| self.meshes_at(Some(f))).collect::<Res<_>>()?;
        let posed: Vec<(Vec<Item>, View, Vec<render::Light>)> = frames
            .iter()
            .zip(&meshes)
            .map(|(&f, m)| Ok((self.items(m, Some(f)), self.views_at(Some(f))?.remove(0), self.lights(Some(f)))))
            .collect::<Res<_>>()?;
        let tiles: Vec<(&[Item], &View, &[render::Light])> = posed.iter().map(|(items, view, lights)| (&items[..], view, &lights[..])).collect();
        Ok(render::render_tiles(&tiles, &self.options(frames.len(), size)))
    }

    fn caption(&self, img: &Image, shown: &str) -> String {
        let s = self.s;
        let names: Vec<&str> = self.targets.iter().map(|&i| s.objects[i].name.as_str()).collect();
        let mut caption = format!("{}×{} px, {shown}. Framed: {}", img.width, img.height, if names.is_empty() { "(nothing)".to_string() } else { names.join(", ") });
        if let Some((lo, hi)) = self.frame {
            let d = hi - lo;
            caption += &format!(" — box {}..{} m, size {} × {} × {} m", fmt(lo), fmt(hi), round(d.x), round(d.y), round(d.z));
        }
        let hidden: Vec<&str> = s.objects.iter().filter(|o| !o.visible && o.mesh().is_some()).map(|o| o.name.as_str()).collect();
        if !hidden.is_empty() && !self.isolate {
            caption += &format!(". Hidden: {}", hidden.join(", "));
        }
        if self.shading == Shading::Rendered && self.lights(None).is_empty() {
            caption += ". No visible lights: rendered shading shows only the dim world light (add_light, or set_scene world)";
        }
        if let Some(i) = self.edited {
            let sel = &s.objects[i].sel;
            caption += &format!(". '{}' selection: {} verts, {} edges, {} faces (orange)", s.objects[i].name, sel.verts.len(), sel.edges.len(), sel.faces.len());
        }
        caption
    }

    fn view_list(&self) -> String {
        self.views.iter().map(|v| v.as_str().map(String::from).unwrap_or_else(|| v.to_string())).collect::<Vec<_>>().join(", ")
    }
}

fn frame_list(v: &Value) -> Res<Vec<f64>> {
    let list: Option<Vec<f64>> = match v {
        Value::Array(a) => a.iter().map(|x| x.as_f64().filter(|f| f.is_finite())).collect(),
        x => x.as_f64().filter(|f| f.is_finite()).map(|f| vec![f]),
    };
    match list {
        Some(l) if !l.is_empty() && l.len() <= 16 => Ok(l),
        _ => Err(format!("look: frames must be 1 to 16 frame numbers, e.g. [1, 12, 24]; got {v}")),
    }
}

/// Renders according to `params` (LOOK_SPEC); returns the PNG and a caption.
pub fn look(s: &Scene, params: &Map<String, Value>) -> Res<(Vec<u8>, String)> {
    let a = Args::new("look", params, LOOK_SPEC)?;
    let frames = a.value("frames").map(|v| frame_list(&v)).transpose()?;
    let shot = Shot::new(s, &a, frames.as_deref().unwrap_or(&[]))?;
    let size = a.count("max_size", 2048)?.clamp(128, 2048) as u32;
    let (img, shown) = match &frames {
        None => (shot.image(None, size)?, format!("{} view(s): {}", shot.views.len(), shot.view_list())),
        Some(f) => (shot.strip(f, size)?, format!("{} frames ({}) from {}", f.len(), f.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(", "), shot.view_list())),
    };
    let png = render::encode_png(&img);
    if let Some(p) = a.opt_str("path")? {
        std::fs::write(&p, &png).map_err(|e| format!("look: can't write {p}: {e}"))?;
    }
    Ok((png, shot.caption(&img, &shown)))
}

/// Every `step`-th frame of the animation range as one animated PNG.
pub fn animation(s: &Scene, params: &Map<String, Value>, step: usize) -> Res<(Vec<u8>, String)> {
    let a = Args::new("render", params, LOOK_SPEC)?;
    if a.has("frames") {
        return Err("render: animation covers the whole frame range; frames is for a still strip".into());
    }
    let frames: Vec<f64> = s.frames()?.into_iter().step_by(step).collect();
    let shot = Shot::new(s, &a, &frames)?;
    // an animation holds many images: smaller by default than a still
    let size = if a.has("max_size") { a.count("max_size", 2048)?.clamp(128, 2048) as u32 } else { 384 };
    let images: Vec<Image> = frames.iter().map(|&f| shot.image(Some(f), size)).collect::<Res<_>>()?;
    let fps = s.timeline.fps / step as f64;
    let apng = render::encode_apng(&images, fps);
    let shown = format!(
        "animated PNG of {} frames ({} to {}, every {step}) at {} fps, {} KB, {}",
        frames.len(),
        frames[0],
        frames[frames.len() - 1],
        round(fps),
        apng.len() / 1024,
        shot.view_list()
    );
    let caption = shot.caption(&images[0], &shown);
    Ok((apng, caption))
}

fn fmt(p: V3) -> String {
    format!("({}, {}, {})", round(p.x), round(p.y), round(p.z))
}
