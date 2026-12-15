//! Modifier stack: non-destructive operations replayed on a copy of the mesh whenever the
//! object is evaluated (look, export, modifier_apply). Each one reuses an edit operator.

use polyforge_edit as edit;
use polyforge_mesh::{Mesh, Sel, Topology, V3, select};
use polyforge_shape as shape;
use polyforge_surface as surface;
use polyforge_topo as topo;

use crate::args::{Args, Res};
use crate::scene::{Data, Eval, Modifier, Scene};

pub struct ModDef {
    pub kind: &'static str,
    pub doc: &'static str,
    pub params: &'static str,
}

pub const MODIFIERS: &[ModDef] = &[
    ModDef {
        kind: "array",
        doc: "Repeats the mesh: copy k is moved by k × (relative_offset × the mesh's size + constant_offset).",
        params: "count: int = 2 -- number of copies including the original
            relative_offset: vec3 = [1, 0, 0] -- offset in multiples of the mesh's bounding-box size
            constant_offset: vec3 = [0, 0, 0] -- extra offset in metres (object space)
            merge: bool = false -- weld vertices of neighbouring copies that touch
            merge_distance: num = 0.01 -- weld distance",
    },
    ModDef {
        kind: "mirror",
        doc: "Mirrors the mesh across the object's local axis planes and welds the seam. Model one half.",
        params: "axes: json = [\"x\"] -- any of \"x\", \"y\", \"z\"
            merge_distance: num = 0.001 -- vertices this close to the plane are welded to their mirror (0 = no weld)
            bisect: bool = false -- first cut away geometry on the negative side of the plane",
    },
    ModDef {
        kind: "solidify",
        doc: "Gives surfaces thickness.",
        params: "thickness: num = 0.1 -- wall thickness
            offset: num = -1 -- -1 grows inwards (behind the normals), 0 centred, 1 outwards
            rim: bool = true -- close open borders",
    },
    ModDef {
        kind: "bevel",
        doc: "Bevels edges sharper than an angle (all edges at angle 0).",
        params: "width: num = 0.1 -- distance from each old edge to the new edges
            segments: int = 1 -- faces across each bevel (more = rounder)
            profile: num = 0.5 -- 0.5 round, higher bulges out, lower caves in
            angle: num = 30 -- only edges whose faces meet sharper than this (degrees); 0 = every edge",
    },
    ModDef {
        kind: "boolean",
        doc: "Cuts, joins or intersects with another object's evaluated mesh. The cutter object is hidden when the modifier is added.",
        params: "with: str -- the other object (required)
            operation: enum(difference|union|intersect) = difference -- what to keep",
    },
    ModDef {
        kind: "screw",
        doc: "Spins the whole mesh around an axis through the origin (lathe a profile into a solid, or a screw thread).",
        params: "axis: enum(x|y|z) = z -- local axis to spin around
            angle: num = 360 -- degrees
            steps: int = 16 -- segments around
            advance: num = 0 -- distance moved along the axis per full turn (thread pitch)
            smooth: bool = false -- shade the result smooth (a profile has no faces for shade to reach)",
    },
    ModDef { kind: "triangulate", doc: "Splits every face into triangles.", params: "" },
    ModDef { kind: "weld", doc: "Merges vertices closer than a distance.", params: "distance: num = 0.001 -- merge distance" },
    ModDef {
        kind: "smooth",
        doc: "Laplacian smoothing of vertex positions.",
        params: "factor: num = 0.5 -- how far each step moves vertices to their neighbours' average
            iterations: int = 1 -- repeats",
    },
    ModDef { kind: "wireframe", doc: "Turns edges into beams.", params: "thickness: num = 0.02 -- beam thickness" },
    ModDef {
        kind: "edge_split",
        doc: "Splits edges sharper than an angle (and edges marked sharp) for crisp flat shading on smooth objects.",
        params: "angle: num = 30 -- split edges whose faces meet sharper than this (degrees)",
    },
    ModDef {
        kind: "subdivision",
        doc: "Catmull-Clark subdivision surface: rounds the mesh (the cage) into a smooth surface. Keep edges hard with \
              creases (mark mark=crease) or by adding support loops close to them (loop_cut, bevel).",
        params: "levels: int = 2 -- times to subdivide; each level makes about 4× the faces",
    },
    ModDef {
        kind: "decimate",
        doc: "Reduces the face count while keeping the shape (removes the least visible detail first). The result is triangles.",
        params: "ratio: num = 0.5 -- fraction of the triangles to keep, 0..1",
    },
    ModDef {
        kind: "remesh",
        doc: "Rebuilds the mesh as one watertight surface of evenly sized faces. Fixes holes, overlaps and messy booleans; \
              loses sharp edges and UVs.",
        params: "voxel_size: num = 0.05 -- size of the new faces in metres (smaller = more detail, much slower)",
    },
    ModDef {
        kind: "simple_deform",
        doc: "Twists, bends, tapers or stretches the mesh along a local axis through the object's origin. Needs \
              geometry along that axis to bend smoothly: loop cut or subdivide first.",
        params: "mode: enum(twist|bend|taper|stretch) = twist
            axis: enum(x|y|z) = z -- local axis to twist, taper or stretch along; bend curls around it: z bends a mesh lying \
            along x toward +y, x and y bend a mesh standing along z toward +y and +x
            angle: num = 45 -- twist and bend: total degrees over the mesh's length along the axis
            factor: num = 0.5 -- taper: extra scale at the top end (-1 makes a point); stretch: extra length",
    },
    ModDef {
        kind: "armature",
        doc: "Bends the mesh with an armature's bones (Blender's Armature modifier). Weights are automatic: bone heat as \
              Blender's \"With Automatic Weights\", or rigid (each vertex follows its nearest bone, for mechanical parts). \
              The skin op adds it and parents the mesh in one step. It stays last in the stack (modifier_add puts \
              new modifiers before it), so previews bend the finished mesh, as the GLB does.",
        params: "armature: str -- the armature (required)
            weights: enum(auto|rigid) = auto -- auto: smooth bone-heat weights; rigid: each vertex fully on its nearest bone",
    },
    ModDef {
        kind: "displace",
        doc: "Pushes vertices along their normals by smooth noise: rocks, terrain, organic wobble. Needs enough \
              vertices (subdivide or subdivision first).",
        params: "strength: num = 0.05 -- largest displacement in metres
            scale: num = 0.25 -- size of the noise features in metres
            seed: int = 0 -- noise variant",
    },
];

pub fn def(kind: &str) -> Res<&'static ModDef> {
    MODIFIERS.iter().find(|d| d.kind == kind).ok_or_else(|| {
        format!("unknown modifier type '{kind}'. Types: {}", MODIFIERS.iter().map(|d| d.kind).collect::<Vec<_>>().join(", "))
    })
}

fn axis_index(s: &str) -> Res<usize> {
    match s {
        "x" => Ok(0),
        "y" => Ok(1),
        "z" => Ok(2),
        _ => Err(format!("axis must be x, y or z, got '{s}'")),
    }
}

/// Applies one modifier to `m` (the mesh of object `i` as evaluated so far) at frame `at`
/// (None: as the scene stands).
pub fn apply(s: &Scene, i: usize, md: &Modifier, m: &mut Mesh, depth: usize, at: Option<f64>) -> Res<()> {
    let d = def(&md.kind)?;
    let a = Args::new(&md.kind, &md.params, d.params)?;
    // nothing to work on (an empty or wire-only mesh) is not an error: the object must still evaluate
    let needs_faces = matches!(d.kind, "solidify" | "triangulate" | "wireframe" | "remesh" | "decimate" | "bevel" | "edge_split" | "subdivision");
    if (m.verts.is_empty() && d.kind != "boolean") || (needs_faces && m.faces.is_empty()) {
        return Ok(());
    }
    let all_faces: Vec<usize> = (0..m.faces.len()).collect();
    match d.kind {
        "array" => {
            let count = a.count("count", 1000)?;
            let size = m.bbox().map(|(lo, hi)| hi - lo).unwrap_or(V3::ZERO);
            let step = a.vec3("relative_offset")? * size + a.vec3("constant_offset")?;
            let one = m.clone();
            for k in 1..count {
                let mut c = one.clone();
                c.translate(step * k as f64);
                m.append(&c);
            }
            if a.bool("merge")? {
                m.weld(a.f64("merge_distance")?, None);
            }
        }
        "mirror" => {
            let axes = a.value("axes").unwrap_or_default();
            let axes: Vec<String> = match axes {
                serde_json::Value::String(s) => vec![s],
                serde_json::Value::Array(v) => v.iter().filter_map(|x| x.as_str().map(String::from)).collect(),
                _ => return Err("axes must be a list like [\"x\"]".into()),
            };
            let dist = a.f64("merge_distance")?;
            for ax in axes {
                let k = axis_index(&ax)?;
                if a.bool("bisect")? {
                    topo::symmetrize(m, k, true, dist)?;
                } else {
                    topo::mirror(m, k, 0.0, dist)?;
                }
            }
        }
        "solidify" => {
            edit::solidify(m, &all_faces, a.f64("thickness")?, a.f64("offset")?, a.bool("rim")?)?;
        }
        "bevel" => {
            let t = Topology::new(m);
            let angle = a.f64("angle")?;
            let edges = if angle <= 0.0 { m.edge_list() } else { select::sharp_edges(m, &t, angle.to_radians()) };
            if !edges.is_empty() {
                edit::bevel_edges(m, &edges, a.f64("width")?, a.count("segments", 64)?.max(1), a.f64("profile")?)?;
            }
        }
        "boolean" => {
            let name = a.str("with")?;
            let j = s.index(&name).ok_or_else(|| format!("boolean: no object named '{name}'"))?;
            if j == i {
                return Err("boolean: an object can't cut itself".into());
            }
            let mut other = s.evaluated_depth(j, &Eval { at, ..Default::default() }, depth + 1)?;
            other.transform(&(s.chain_matrix(i, at).inverse() * s.chain_matrix(j, at)));
            let op = match a.choice("operation")?.as_str() {
                "union" => topo::BoolOp::Union,
                "intersect" => topo::BoolOp::Intersect,
                _ => topo::BoolOp::Difference,
            };
            *m = topo::boolean(m, &other, op)?;
        }
        "screw" => {
            let mut axis = V3::ZERO;
            axis[axis_index(&a.choice("axis")?)?] = 1.0;
            let all = Sel::all(m);
            edit::spin(m, &all, V3::ZERO, axis, a.f64("angle")?.to_radians(), a.count("steps", 4096)?.max(1), a.f64("advance")?)?;
            if a.bool("smooth")? {
                m.faces.iter_mut().for_each(|f| f.smooth = true);
            }
        }
        "triangulate" => {
            topo::triangulate(m, &all_faces)?;
        }
        "weld" => {
            m.weld(a.f64("distance")?, None);
        }
        "smooth" => {
            let all: Vec<usize> = (0..m.verts.len()).collect();
            topo::smooth_verts(m, &all, a.f64("factor")?, a.count("iterations", 1000)?)?;
        }
        "wireframe" => {
            edit::wireframe(m, &all_faces, a.f64("thickness")?)?;
        }
        "edge_split" => {
            let t = Topology::new(m);
            let mut edges = select::sharp_edges(m, &t, a.f64("angle")?.to_radians());
            edges.extend(m.sharp.iter().copied());
            if !edges.is_empty() {
                topo::edge_split(m, &edges)?;
            }
        }
        "subdivision" => *m = surface::subdivision_surface(m, a.count("levels", 6)?)?,
        "decimate" => *m = surface::decimate(m, a.f64("ratio")?.clamp(0.0, 1.0))?,
        "remesh" => *m = surface::voxel_remesh(m, a.f64("voxel_size")?)?,
        "simple_deform" => {
            let deform = match a.choice("mode")?.as_str() {
                "twist" => shape::Deform::Twist { angle: a.f64("angle")?.to_radians() },
                "bend" => shape::Deform::Bend { angle: a.f64("angle")?.to_radians() },
                "taper" => shape::Deform::Taper { factor: a.f64("factor")? },
                _ => shape::Deform::Stretch { factor: a.f64("factor")? },
            };
            let all: Vec<usize> = (0..m.verts.len()).collect();
            shape::simple_deform(m, &all, deform, axis_index(&a.choice("axis")?)?, V3::ZERO)?;
        }
        "displace" => {
            let all: Vec<usize> = (0..m.verts.len()).collect();
            shape::displace(m, &all, a.f64("strength")?, a.f64("scale")?, a.int("seed")? as u64)?;
        }
        "armature" => {
            let name = a.str("armature")?;
            let j = s.index(&name).ok_or_else(|| format!("armature: no object named '{name}'"))?;
            let Data::Armature { bones } = &s.objects[j].data else { return Err(format!("armature: '{name}' is not an armature")) };
            if bones.is_empty() {
                return Ok(());
            }
            let w = crate::rig::mesh_weights(s, i, j, m, at, a.choice("weights")? == "rigid")?;
            let to_arm = s.chain_matrix(j, at).inverse() * s.chain_matrix(i, at);
            crate::rig::deform(m, &w, &crate::rig::skin_matrices(bones, at), to_arm);
        }
        _ => unreachable!("every MODIFIERS entry is handled"),
    }
    Ok(())
}
