//! Software rasterizer for previews: turns posed meshes into an image an agent can look at.
//! No GPU and no window, so it runs anywhere the server runs.

use polyforge_mesh::{M4, Mesh, Sel, V3};

mod cam;
mod draw;
mod font;
mod light;
mod raster;

/// Largest image side `render` produces; bigger requests are clamped.
pub const MAX_SIDE: u32 = 4096;

/// One mesh to draw.
pub struct Item<'a> {
    pub mesh: &'a Mesh,
    /// Object to world.
    pub matrix: M4,
    /// Linear RGBA per material slot (`Face::mat` indexes it); missing slots draw light grey.
    pub colors: Vec<[f32; 4]>,
    /// Elements to highlight, as in Blender's edit mode.
    pub sel: Option<&'a Sel>,
}

/// How surfaces and edges are drawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shading {
    /// Lit surfaces in material colours, with edges drawn faintly.
    Solid,
    /// Edges only, over a faint surface so depth stays readable.
    Wireframe,
    /// See-through surfaces with all edges, hidden ones included.
    Xray,
    /// Surfaces coloured by normal direction (also shows flipped faces in red).
    Normals,
    /// Blender's "Rendered" viewport: surfaces lit only by `Options::lights` and the world
    /// colour, with cast shadows and no edges; the background shows the world colour.
    Rendered,
}

/// Kind of a [`Light`], as in Blender.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LightKind {
    /// Shines from `pos` in every direction.
    Point,
    /// Parallel light from infinitely far away, travelling along `dir`.
    Sun,
    /// A point light limited to a cone around `dir`.
    Spot,
}

/// A scene light of [`Shading::Rendered`], in Blender's units (lights are points, so shadows
/// are sharp, like a Blender light of radius 0).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Light {
    pub kind: LightKind,
    /// World position (point, spot).
    pub pos: V3,
    /// Unit world direction the light travels (sun, spot).
    pub dir: V3,
    /// Linear RGB.
    pub color: [f32; 3],
    /// Watts for point and spot lights, W/m² (Blender's "strength") for a sun.
    pub power: f32,
    /// Spot: full cone angle in radians (Blender's spot_size).
    pub spot_size: f32,
    /// Spot: edge softness 0..1 (Blender's spot_blend).
    pub spot_blend: f32,
}

/// Which element numbers to print on the image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Labels {
    Verts,
    Edges,
    Faces,
}

/// Where a view looks from.
#[derive(Clone, Debug, PartialEq)]
pub enum Eye {
    /// Direction from the framed target towards the eye; distance chosen to fit unless given.
    Dir(V3),
    /// A camera's world matrix (looking down its local -Z with +Y up, like Blender) and its
    /// vertical field of view in degrees.
    Camera { matrix: M4, fov_deg: f64 },
}

/// One tile of the image.
#[derive(Clone, Debug, PartialEq)]
pub struct View {
    /// Printed in the tile's corner.
    pub name: String,
    pub eye: Eye,
    /// Orthographic instead of perspective.
    pub ortho: bool,
    /// Eye distance from the target centre, overriding auto-fit.
    pub distance: Option<f64>,
}

impl View {
    /// front, back, left, right, top, bottom, three_quarter (front-right, from above).
    /// Axis views are orthographic, three_quarter is perspective.
    pub fn named(name: &str) -> Option<View> {
        let dir = match name {
            "front" => V3::new(0.0, -1.0, 0.0),
            "back" => V3::new(0.0, 1.0, 0.0),
            "left" => V3::new(-1.0, 0.0, 0.0),
            "right" => V3::new(1.0, 0.0, 0.0),
            "top" => V3::new(0.0, 0.0, 1.0),
            "bottom" => V3::new(0.0, 0.0, -1.0),
            "three_quarter" => V3::new(1.0, -1.0, 0.8),
            _ => return None,
        };
        Some(View { name: name.into(), eye: Eye::Dir(dir), ortho: name != "three_quarter", distance: None })
    }
}

/// What to render and how.
#[derive(Clone, Debug, PartialEq)]
pub struct Options {
    /// Size of the whole image; several views are tiled into it.
    pub width: u32,
    pub height: u32,
    pub shading: Shading,
    pub views: Vec<View>,
    /// World-space box to frame; None frames every item.
    pub frame: Option<(V3, V3)>,
    /// Ground grid on z = 0 (1 m lines) and the X/Y axes.
    pub grid: bool,
    /// Print element indices of selected elements (all elements when nothing is selected) of
    /// items that have `sel`.
    pub labels: Option<Labels>,
    /// Scene lights of [`Shading::Rendered`].
    pub lights: Vec<Light>,
    /// Linear RGB of the uniform world light of [`Shading::Rendered`], which is also its
    /// background (Blender's default world is 0.05 grey).
    pub world: [f32; 3],
}

/// A rendered RGBA8 image.
pub struct Image {
    pub width: u32,
    pub height: u32,
    /// Row-major RGBA8, top row first.
    pub rgba: Vec<u8>,
}

/// Draws the items into one image, the views tiled in a grid (one three-quarter view when
/// `views` is empty). Sides are clamped to 1..=[`MAX_SIDE`].
pub fn render(items: &[Item], opts: &Options) -> Image {
    let default = [View::named("three_quarter").expect("built-in view")];
    let views: &[View] = if opts.views.is_empty() { &default } else { &opts.views };
    render_tiles(&views.iter().map(|v| (items, v, &opts.lights[..])).collect::<Vec<_>>(), opts)
}

/// Like [`render`], but every tile draws its own items from its own view, lit by its own
/// lights (an animation's frames side by side); `opts.views` and `opts.lights` are not used.
pub fn render_tiles(tiles: &[(&[Item], &View, &[Light])], opts: &Options) -> Image {
    let (w, h) = (opts.width.clamp(1, MAX_SIDE), opts.height.clamp(1, MAX_SIDE));
    let cols = (tiles.len().max(1) as f64).sqrt().ceil() as u32;
    let rows = (tiles.len().max(1) as u32).div_ceil(cols);
    let (tw, th) = (w / cols, h / rows);
    let bg = draw::BG.map(|c| (c * 255.0).round() as u8);
    let mut rgba: Vec<u8> = (0..w * h).flat_map(|_| [bg[0], bg[1], bg[2], 255]).collect();
    let frame = opts.frame.map(|(a, b)| (a.min(b), a.max(b))).filter(|(a, b)| a.is_finite() && b.is_finite());
    let target = frame.or_else(|| tiles.first().and_then(|t| draw::bounds(t.0))).unwrap_or((V3::splat(-1.0), V3::splat(1.0)));
    let mut put = |x: u32, y: u32, c: [u8; 3]| {
        let o = ((y * w + x) * 4) as usize;
        rgba[o..o + 3].copy_from_slice(&c);
    };
    for (i, (items, view, lights)) in tiles.iter().enumerate().filter(|_| tw > 0 && th > 0) {
        let opts = Options { lights: lights.to_vec(), ..opts.clone() };
        let tile = draw::tile(items, &opts, view, target, tw as usize, th as usize);
        let (ox, oy) = (i as u32 % cols * tw, i as u32 / cols * th);
        for (j, &c) in tile.iter().enumerate() {
            put(ox + j as u32 % tw, oy + j as u32 / tw, c);
        }
    }
    // Thin dividers between tiles.
    for x in (1..cols).map(|c| c * tw) {
        (0..h).for_each(|y| put(x, y, [40; 3]));
    }
    for y in (1..rows).map(|r| r * th) {
        (0..w).for_each(|x| put(x, y, [40; 3]));
    }
    Image { width: w, height: h, rgba }
}

/// Compressed RGBA8 PNG of the image. A malformed image (pixel data of the wrong length) is
/// padded or cut to its size rather than refused.
pub fn encode_png(img: &Image) -> Vec<u8> {
    let (w, h) = (img.width.max(1), img.height.max(1));
    let mut data = img.rgba.clone();
    data.resize(w as usize * h as usize * 4, 0);
    let mut out = Vec::new();
    let mut enc = png::Encoder::new(&mut out, w, h);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    enc.set_compression(png::Compression::Fast);
    // Writing into a Vec only fails on a size mismatch, which the resize rules out.
    let mut wr = enc.write_header().expect("png header");
    wr.write_image_data(&data).expect("png data");
    wr.finish().expect("png end");
    out
}

/// An animated PNG (APNG) that loops forever at `fps`; browsers and most viewers play it.
/// Frames should share the first one's size (others are padded or cut to it).
pub fn encode_apng(frames: &[Image], fps: f64) -> Vec<u8> {
    let (w, h) = frames.first().map_or((1, 1), |f| (f.width.max(1), f.height.max(1)));
    let mut out = Vec::new();
    let mut enc = png::Encoder::new(&mut out, w, h);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    enc.set_compression(png::Compression::Fast);
    // Delays are a u16 fraction: whole frame rates are exact, others rounded to milliseconds.
    let delay = if fps.fract() == 0.0 && (1.0..=65535.0).contains(&fps) { (1, fps as u16) } else { ((1000.0 / fps).round().clamp(1.0, 65535.0) as u16, 1000) };
    // Fails only for zero frames (callers pass at least one) or a zero delay denominator.
    enc.set_animated(frames.len().max(1) as u32, 0).expect("apng frame count");
    enc.set_frame_delay(delay.0, delay.1).expect("apng delay");
    let mut wr = enc.write_header().expect("png header");
    for f in frames {
        let mut data = f.rgba.clone();
        data.resize(w as usize * h as usize * 4, 0);
        wr.write_image_data(&data).expect("apng frame");
    }
    wr.finish().expect("png end");
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use polyforge_mesh::{Quat, prim};

    fn opts(views: &[&str]) -> Options {
        let views = views.iter().map(|n| View::named(n).unwrap()).collect();
        Options {
            width: 256,
            height: 256,
            shading: Shading::Solid,
            views,
            frame: None,
            grid: false,
            labels: None,
            lights: vec![],
            world: [0.05; 3],
        }
    }

    fn item(mesh: &Mesh) -> Item<'_> {
        Item { mesh, matrix: M4::IDENTITY, colors: vec![[0.8, 0.2, 0.1, 1.0]], sel: None }
    }

    fn px(img: &Image, x: u32, y: u32) -> [u8; 3] {
        let o = ((y * img.width + x) * 4) as usize;
        [img.rgba[o], img.rgba[o + 1], img.rgba[o + 2]]
    }

    fn bg() -> [u8; 3] {
        draw::BG.map(|c| (c * 255.0).round() as u8)
    }

    /// A sun straight down, for `Shading::Rendered`.
    fn sun() -> Light {
        Light { kind: LightKind::Sun, pos: V3::ZERO, dir: V3::NEG_Z, color: [1.0; 3], power: 3.0, spot_size: 0.0, spot_blend: 0.0 }
    }

    #[test]
    fn cube_covers_the_centre() {
        let cube = prim::cube(2.0);
        let img = render(&[item(&cube)], &opts(&[]));
        assert_eq!((img.width, img.height, img.rgba.len()), (256, 256, 256 * 256 * 4));
        let c = px(&img, 128, 128);
        assert_ne!(c, bg());
        assert!(c[0] > c[1], "material colour shows: {c:?}");
        assert_eq!(px(&img, 255, 255), bg(), "corner stays background");
    }

    #[test]
    fn png_has_the_signature_and_decodes_to_the_image_size() {
        let cube = prim::cube(2.0);
        let mut o = opts(&["front"]);
        (o.width, o.height) = (200, 120);
        let png = encode_png(&render(&[item(&cube)], &o));
        assert_eq!(&png[..8], b"\x89PNG\r\n\x1a\n");
        let mut r = png::Decoder::new(std::io::Cursor::new(&png)).read_info().unwrap();
        let mut buf = vec![0; r.output_buffer_size().unwrap()];
        let info = r.next_frame(&mut buf).unwrap();
        assert_eq!((info.width, info.height, info.color_type), (200, 120, png::ColorType::Rgba));
        // A malformed image still encodes.
        assert!(encode_png(&Image { width: 0, height: 3, rgba: vec![1, 2] }).starts_with(b"\x89PNG"));
    }

    #[test]
    fn every_shading_draws_selection_labels_and_grid() {
        let mut m = prim::uv_sphere(1.0, 12, 6);
        m.faces.iter_mut().for_each(|f| f.smooth = true);
        m.edges.push([0, 3]);
        let sel = Sel::from_faces(&m, [0, 1, 2]);
        let empty = Sel::default();
        for shading in [Shading::Solid, Shading::Wireframe, Shading::Xray, Shading::Normals, Shading::Rendered] {
            // Rendered shows the world (0.05 grey by default) behind the surfaces.
            let back = if shading == Shading::Rendered { [(draw::to_srgb(0.05) * 255.0 + 0.5) as u8; 3] } else { bg() };
            for labels in [None, Some(Labels::Verts), Some(Labels::Edges), Some(Labels::Faces)] {
                for s in [&sel, &empty] {
                    let it = Item { sel: Some(s), ..item(&m) };
                    let o = Options { shading, labels, grid: true, lights: vec![sun()], ..opts(&["three_quarter", "top"]) };
                    let img = render(&[it], &o);
                    assert_ne!(px(&img, 64, 128), back, "{shading:?}");
                }
            }
        }
    }

    #[test]
    fn selection_is_orange_and_labels_are_light() {
        let cube = prim::cube(2.0);
        let sel = Sel::from_faces(&cube, [1]); // the top face
        for shading in [Shading::Solid, Shading::Rendered] {
            let it = Item { sel: Some(&sel), colors: vec![[0.5; 4]], ..item(&cube) };
            let img = render(&[it], &Options { shading, labels: Some(Labels::Faces), lights: vec![sun()], ..opts(&["top"]) });
            let orange = |c: [u8; 3]| c[0] > 150 && c[0] as i32 - c[2] as i32 > 80;
            assert!(orange(px(&img, 100, 100)), "{shading:?}: selected top face tinted: {:?}", px(&img, 100, 100));
            // The label "1" of the top face sits at the centre.
            let near: Vec<[u8; 3]> = (120..136).flat_map(|y| (120..136).map(move |x| (x, y))).map(|(x, y)| px(&img, x, y)).collect();
            assert!(near.contains(&[245; 3]) && near.contains(&[0; 3]), "{shading:?}: label drawn with an outline");
        }
    }

    #[test]
    fn a_ground_plane_shows_no_seam_along_its_diagonal() {
        // Its two triangles share a diagonal that passes through sample centres, far from the
        // corners: each such sample must go to exactly one of them.
        let ground = prim::plane(10.0);
        let v = View { name: String::new(), ..View::named("top").unwrap() };
        for shading in [Shading::Solid, Shading::Rendered] {
            let o = Options {
                shading,
                views: vec![v.clone()],
                frame: Some((V3::new(-2.5, -2.5, 0.0), V3::new(2.5, 2.5, 1.5))),
                width: 512,
                height: 512,
                ..opts(&[])
            };
            let img = render(&[item(&ground)], &o);
            let seam = img.rgba.chunks(4).filter(|p| *p != &img.rgba[..4]).count();
            assert_eq!(seam, 0, "{shading:?}");
        }
    }

    #[test]
    fn normals_mode_shows_flipped_faces_red() {
        let mut cube = prim::cube(2.0);
        cube.flip();
        let img = render(&[item(&cube)], &Options { shading: Shading::Normals, ..opts(&["front"]) });
        let c = px(&img, 128, 128);
        assert!(c[0] > 180 && c[1] < 60 && c[2] < 60, "{c:?}");
    }

    #[test]
    fn many_views_tile_the_image() {
        let cube = prim::cube(2.0);
        let names = ["front", "back", "left", "right", "top"];
        let mut o = opts(&names);
        (o.width, o.height) = (300, 200);
        let img = render(&[item(&cube)], &o);
        // 5 views: 3 columns of 100 px, 2 rows of 100 px; the sixth cell stays empty.
        for (x, y) in [(50, 50), (150, 50), (250, 50), (50, 150), (150, 150)] {
            assert_ne!(px(&img, x, y), bg(), "tile at {x},{y}");
        }
        assert_eq!(px(&img, 250, 150), bg());
    }

    #[test]
    fn camera_eye_sees_what_it_points_at() {
        let cube = prim::cube(2.0);
        let matrix = M4::from_rotation_translation(Quat::from_rotation_x(std::f64::consts::FRAC_PI_2), V3::new(0.0, -10.0, 0.0));
        let ahead = View { name: "cam".into(), eye: Eye::Camera { matrix, fov_deg: 40.0 }, ortho: false, distance: None };
        let img = render(&[item(&cube)], &Options { views: vec![ahead], ..opts(&[]) });
        assert_ne!(px(&img, 128, 128), bg());
        let away = M4::from_rotation_translation(Quat::from_rotation_x(-std::f64::consts::FRAC_PI_2), V3::new(0.0, -10.0, 0.0));
        let behind = View { name: String::new(), eye: Eye::Camera { matrix: away, fov_deg: 40.0 }, ortho: false, distance: None };
        let img = render(&[item(&cube)], &Options { views: vec![behind], ..opts(&[]) });
        assert!(img.rgba.chunks(4).all(|p| p[..3] == bg()), "cube behind the camera is not drawn");
    }

    #[test]
    fn views_are_oriented_like_blender() {
        // A small cube at +X and +Z (front) / +X and +Y (top) must land in the upper right.
        let check = |name: &str, at: V3| {
            let mut m = prim::cube(0.5);
            m.translate(at);
            let v = View { name: String::new(), ..View::named(name).unwrap() };
            let o = Options { views: vec![v], frame: Some((V3::splat(-3.0), V3::splat(3.0))), ..opts(&[]) };
            let img = render(&[item(&m)], &o);
            let hits = |x0: u32, y0: u32| {
                (y0..y0 + 128).flat_map(|y| (x0..x0 + 128).map(move |x| (x, y))).filter(|&(x, y)| px(&img, x, y) != bg()).count()
            };
            assert!(hits(128, 0) > 0 && hits(0, 0) + hits(0, 128) + hits(128, 128) == 0, "{name}");
        };
        check("front", V3::new(2.0, 0.0, 2.0));
        check("top", V3::new(2.0, 2.0, 0.0));
        check("bottom", V3::new(2.0, -2.0, 0.0));
        check("right", V3::new(0.0, 2.0, 2.0));
    }

    #[test]
    fn empty_broken_and_degenerate_input_never_panics() {
        let img = render(&[], &Options { grid: true, labels: Some(Labels::Verts), ..opts(&[]) });
        assert_eq!(img.rgba.len(), 256 * 256 * 4);
        let mut m = Mesh::from_faces(
            vec![V3::ZERO, V3::X, V3::X * 2.0, V3::new(f64::NAN, 0.0, 0.0)],
            vec![vec![0, 1, 2], vec![0, 1], vec![0, 1, 9]],
        );
        m.faces.push(polyforge_mesh::Face::new(vec![0, 1, 3]));
        m.edges.push([2, 7]);
        let sel = Sel { verts: vec![0, 99], edges: vec![[0, 99]], faces: vec![0, 99] };
        let nan = V3::splat(f64::NAN);
        let lights = vec![
            sun(),
            Light { kind: LightKind::Point, pos: V3::new(1.0, -2.0, 3.0), dir: V3::ZERO, ..sun() },
            Light { kind: LightKind::Spot, pos: V3::X, dir: V3::X, spot_size: 9.0, spot_blend: 2.0, ..sun() },
            Light { kind: LightKind::Spot, pos: nan, dir: nan, power: f32::INFINITY, spot_size: f32::NAN, spot_blend: -1.0, ..sun() },
            Light { kind: LightKind::Sun, dir: V3::ZERO, color: [-1.0, f32::NAN, 0.0], ..sun() },
        ];
        for shading in [Shading::Solid, Shading::Xray, Shading::Rendered] {
            let it = Item { sel: Some(&sel), colors: vec![], ..item(&m) };
            render(
                &[it],
                &Options {
                    shading,
                    grid: true,
                    labels: Some(Labels::Edges),
                    width: 0,
                    height: 9,
                    lights: lights.clone(),
                    ..opts(&["front", "top"])
                },
            );
        }
        render(&[], &Options { shading: Shading::Rendered, lights: lights.clone(), ..opts(&[]) });
        let singular = Item { matrix: M4::ZERO, ..item(&m) };
        render(&[singular], &opts(&["front"]));
        let singular = Item { matrix: M4::ZERO, ..item(&m) };
        render(&[singular], &Options { shading: Shading::Rendered, lights, ..opts(&["front"]) });
    }

    #[test]
    #[ignore = "timing: cargo test -p polyforge-render --release -- --ignored --nocapture"]
    fn million_triangles_in_about_a_second() {
        let mut m = prim::uv_sphere(1.0, 1000, 500);
        m.faces.iter_mut().for_each(|f| f.smooth = true);
        let tris = m.stats().triangles;
        let t = std::time::Instant::now();
        let img = render(&[item(&m)], &Options { width: 768, height: 768, grid: true, ..opts(&[]) });
        println!("{tris} triangles at 768x768: {:?}", t.elapsed());
        let t = std::time::Instant::now();
        let png = encode_png(&img);
        println!("png {} bytes: {:?}", png.len(), t.elapsed());
    }
}
