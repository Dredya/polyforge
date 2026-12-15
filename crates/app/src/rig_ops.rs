//! Rigging ops: bones, posing, skinning meshes to an armature, and shape keys.

use polyforge_mesh::{M4, V3};
use serde_json::{Map, Value, json};

use crate::anim::{Animated, CHANNELS};
use crate::args::{Args, Res, round, to_vec3, vec3_json};
use crate::ops::{OpDef, mesh_of, run_op, set_world, target};
use crate::rig::{Bone, ShapeKey, bone_index, parent_of};
use crate::scene::{Data, Eval, Modifier, Scene};

macro_rules! obj {
    () => {
        "object: str -- object to work on (default: the active object, i.e. the last one added or edited)\n"
    };
}

/// Adds bones to `bones`, or changes the ones named, from specs like
/// `{"name": "arm", "head": [..], "tail": [..], "roll": 0, "parent": "spine"}`.
/// Nothing changes unless every spec is valid; returns the names touched.
pub fn apply_bone_specs(bones: &mut Vec<Bone>, specs: &Value) -> Res<Vec<String>> {
    let list = specs.as_array().ok_or("bones must be a list like [{\"name\": \"spine\", \"head\": [0, 0, 1], \"tail\": [0, 0, 1.5]}]")?;
    let mut out = bones.clone();
    let mut touched = vec![];
    for spec in list {
        let o = spec.as_object().ok_or_else(|| format!("each bone is an object with name, head and tail; got {spec}"))?;
        if let Some(k) = o.keys().find(|k| !["name", "head", "tail", "roll", "parent"].contains(&k.as_str())) {
            return Err(format!("bone: unknown field '{k}'; use name, head, tail, roll, parent"));
        }
        let name = o.get("name").and_then(Value::as_str).filter(|n| !n.is_empty()).ok_or_else(|| format!("each bone needs a name; got {spec}"))?.to_string();
        if touched.contains(&name) {
            return Err(format!("bone '{name}' is listed twice; each bone needs its own name"));
        }
        let v3 = |k: &str| o.get(k).map(|v| to_vec3(v).ok_or_else(|| format!("bone '{name}': {k} must be [x, y, z], got {v}"))).transpose();
        let i = match bone_index(&out, &name) {
            Some(i) => i,
            None if o.contains_key("head") && o.contains_key("tail") => {
                out.push(Bone { name: name.clone(), ..Default::default() });
                out.len() - 1
            }
            None => return Err(format!("new bone '{name}' needs head and tail")),
        };
        if let Some(h) = v3("head")? {
            out[i].head = h;
        }
        if let Some(t) = v3("tail")? {
            out[i].tail = t;
        }
        if let Some(r) = o.get("roll") {
            out[i].roll = r.as_f64().ok_or_else(|| format!("bone '{name}': roll is in degrees, got {r}"))?;
        }
        if let Some(p) = o.get("parent") {
            let p = p.as_str().ok_or_else(|| format!("bone '{name}': parent is a bone name"))?;
            out[i].parent = (!p.is_empty()).then(|| p.to_string());
        }
        touched.push(name);
    }
    check_bones(&out)?;
    *bones = out;
    Ok(touched)
}

fn check_bones(bones: &[Bone]) -> Res<()> {
    for (i, b) in bones.iter().enumerate() {
        if b.length() < 1e-6 {
            return Err(format!("bone '{}': head and tail are the same point", b.name));
        }
        if let Some(p) = b.parent.as_deref().filter(|p| bone_index(bones, p).is_none()) {
            return Err(format!("bone '{}': no bone '{p}' to parent to. Bones: {}", b.name, names(bones).join(", ")));
        }
        let mut cur = parent_of(bones, i);
        for _ in 0..=bones.len() {
            match cur {
                Some(c) if c == i => return Err(format!("bone '{}' would be its own ancestor", b.name)),
                Some(c) => cur = parent_of(bones, c),
                None => break,
            }
        }
    }
    Ok(())
}

fn names(bones: &[Bone]) -> Vec<&str> {
    bones.iter().map(|b| b.name.as_str()).collect()
}

/// The armature object's bones, or an error naming what the object is.
pub fn bones_of(s: &Scene, i: usize) -> Res<&Vec<Bone>> {
    match &s.objects[i].data {
        Data::Armature { bones } => Ok(bones),
        _ => Err(format!("'{}' is not an armature (type: {}); add one with add_armature", s.objects[i].name, s.objects[i].kind())),
    }
}

pub fn bone_of(s: &Scene, i: usize, name: &str) -> Res<usize> {
    let bones = bones_of(s, i)?;
    bone_index(bones, name).ok_or_else(|| format!("'{}' has no bone '{name}'. Bones: {}", s.objects[i].name, names(bones).join(", ")))
}

fn bones_mut(s: &mut Scene, i: usize) -> &mut Vec<Bone> {
    match &mut s.objects[i].data {
        Data::Armature { bones } => bones,
        _ => unreachable!("checked by bones_of"),
    }
}

/// World head and tail of each bone as posed now.
fn posed_ends(s: &Scene, i: usize) -> Map<String, Value> {
    let w = s.world_matrix(i);
    let Ok(bones) = bones_of(s, i) else { return Map::new() };
    let poses = crate::rig::pose_matrices(bones, None);
    bones
        .iter()
        .zip(poses)
        .map(|(b, p)| {
            let m = w * p;
            (b.name.clone(), json!({ "head": vec3_json(m.transform_point3(V3::ZERO)), "tail": vec3_json(m.transform_point3(V3::new(0.0, b.length(), 0.0))) }))
        })
        .collect()
}

fn op_edit_bones(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let mut bones = bones_of(s, i)?.clone();
    let changed = match a.value("bones") {
        Some(v) => apply_bone_specs(&mut bones, &v)?,
        None => vec![],
    };
    let mut deleted = vec![];
    for n in if a.has("delete") { a.names("delete")? } else { vec![] } {
        let k = bone_index(&bones, &n).ok_or_else(|| format!("edit_bones: no bone '{n}' to delete. Bones: {}", names(&bones).join(", ")))?;
        // children move up to the deleted bone's parent, as in Blender
        let up = bones[k].parent.clone();
        bones.iter_mut().filter(|b| b.parent.as_deref() == Some(&n)).for_each(|b| b.parent = up.clone());
        bones.remove(k);
        deleted.push(n);
    }
    // objects hanging from a deleted bone stay where they are, on the armature itself
    let arm = s.objects[i].name.clone();
    let hung: Vec<usize> = (0..s.objects.len())
        .filter(|&c| s.objects[c].parent.as_deref() == Some(&arm) && s.objects[c].parent_bone.as_ref().is_some_and(|b| deleted.contains(b)))
        .collect();
    let worlds: Vec<M4> = hung.iter().map(|&c| s.world_matrix(c)).collect();
    let keyed: Vec<String> = hung.iter().filter(|&&c| !s.objects[c].anim.is_empty()).map(|&c| s.objects[c].name.clone()).collect();
    *bones_mut(s, i) = bones;
    for (c, w) in hung.into_iter().zip(worlds) {
        s.objects[c].parent_bone = None;
        set_world(s, c, &w)?;
    }
    s.active = Some(arm.clone());
    let mut v = json!({ "object": arm, "bones": posed_ends(s, i), "changed": changed, "deleted": deleted });
    if !keyed.is_empty() {
        v["note"] = json!(crate::ops::rekey_note(&keyed, &format!("'{arm}'")));
    }
    Ok(v)
}

fn op_pose(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    bones_of(s, i)?;
    let which: Vec<usize> = match a.opt_str("bone")? {
        Some(b) => vec![bone_of(s, i, &b)?],
        None if a.bool("reset")? => (0..bones_of(s, i)?.len()).collect(),
        None => return Err("pose: name the bone (or pass reset: true to put every bone back at rest)".into()),
    };
    let reset = a.bool("reset")?;
    let given: Vec<_> = CHANNELS.iter().map(|c| a.opt_vec3(c.name())).collect::<Res<_>>()?;
    let bones = bones_mut(s, i);
    let mut keyed = vec![];
    for &k in &which {
        let b = &mut bones[k];
        for (&c, v) in CHANNELS.iter().zip(&given) {
            let v = if reset { Some([V3::ZERO, V3::ZERO, V3::ONE][c as usize]) } else { *v };
            if let Some(v) = v {
                if b.track(c).is_some() {
                    keyed.push(format!("{} {}", b.name, c.name()));
                }
                b.set_channel(c, v);
            }
        }
    }
    s.active = Some(s.objects[i].name.clone());
    let mut v = json!({ "object": s.objects[i].name, "bones": posed_ends(s, i) });
    if !keyed.is_empty() {
        v["note"] = json!(format!("{} have keyframes: this pose lasts until the frame changes; keyframe it to keep it", keyed.join(", ")));
    }
    Ok(v)
}

fn op_skin(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    mesh_of(s, i)?;
    let arm = a.str("armature")?;
    let j = s.find(Some(&arm))?;
    let arm = s.objects[j].name.clone();
    bones_of(s, j)?;
    if s.lineage(j).contains(&i) {
        return Err(format!("skin: '{arm}' hangs below '{}'; the armature can't move with the mesh it bends", s.objects[i].name));
    }
    let rigid = a.choice("weights")? == "rigid";
    let name = s.objects[i].name.clone();
    // Last in the stack: the GLB can only bend the finished mesh, so previews bend that too.
    let params: Map<String, Value> = [("armature".to_string(), json!(arm)), ("weights".to_string(), json!(if rigid { "rigid" } else { "auto" }))].into_iter().collect();
    let o = &mut s.objects[i];
    o.modifiers.retain(|m| m.kind != "armature");
    o.modifiers.push(Modifier { name: "Armature".into(), kind: "armature".into(), params, enabled: true });
    let (mut parented, mut notes) = (None, vec![]);
    // a mesh hanging from one of the bones would move twice: by the bone and by its weights
    if a.bool("parent")? && (o.parent.as_deref() != Some(&arm) || o.parent_bone.is_some()) {
        if o.anim.is_empty() {
            let wm = s.world_matrix(i);
            s.objects[i].parent = Some(arm.clone());
            s.objects[i].parent_bone = None;
            set_world(s, i, &wm)?;
            parented = Some(true);
        } else {
            parented = Some(false);
            notes.push(format!(
                "'{name}' has its own keyframes, so it wasn't parented to '{arm}' (that would shift them); a GLB skin needs the mesh to move with its armature, so animate '{arm}' instead"
            ));
        }
    }
    // The weights the modifier will use (worked out now and kept), counted per bone.
    let input = s.evaluated_with(i, &Eval { rest: true, ..Default::default() })?;
    let w = crate::rig::mesh_weights(s, i, j, &input, None, rigid)?;
    let bones = bones_of(s, j)?;
    let mut count = vec![0usize; bones.len()];
    w.iter().filter_map(|vw| vw.first()).for_each(|&(b, _)| count[b] += 1);
    let per_bone: Map<String, Value> = bones.iter().zip(&count).map(|(b, &n)| (b.name.clone(), json!(n))).collect();
    let idle: Vec<&str> = bones.iter().zip(&count).filter(|(_, n)| **n == 0).map(|(b, _)| b.name.as_str()).collect();
    if !idle.is_empty() {
        notes.insert(0, format!("no vertex follows {} mainly; check those bones sit inside the mesh", idle.join(", ")));
    }
    let mut v = json!({ "object": name, "armature": arm, "weights": if rigid { "rigid" } else { "auto" }, "verts_per_bone": per_bone });
    if let Some(p) = parented {
        v["parented"] = json!(p);
    }
    if !notes.is_empty() {
        v["note"] = json!(notes.join("; "));
    }
    s.active = Some(name);
    Ok(v)
}

fn op_shape_key(s: &mut Scene, a: &Args) -> Res {
    let i = target(s, a)?;
    let base = mesh_of(s, i)?.clone();
    let obj = s.objects[i].name.clone();
    let name = a.str("name")?;
    let k = s.objects[i].shape_keys.iter().position(|k| k.name == name);
    if a.bool("delete")? {
        let k = k.ok_or_else(|| format!("shape_key: '{obj}' has no shape key '{name}'"))?;
        s.objects[i].shape_keys.remove(k);
        return Ok(json!({ "object": obj, "deleted": name, "shape_keys": key_list(s, i) }));
    }
    if a.has("ops") && a.has("from") {
        return Err("shape_key: give ops or from, not both".into());
    }
    let offsets: Option<Vec<V3>> = if let Some(ops) = a.value("ops") {
        let ops = ops.as_array().ok_or("shape_key: ops is a list of edit ops, e.g. [{\"op\": \"move\", \"verts\": {\"where\": \"z > 1\"}, \"by\": [0, 0, 0.1]}]")?;
        // The ops run on a copy of the scene in which the mesh shows this key in full, so a
        // second call refines the key; whatever else they change is dropped.
        let mut copy = s.clone();
        if let (Some(k), Data::Mesh(m)) = (k, &mut copy.objects[i].data) {
            let off = &s.objects[i].shape_keys[k].offsets;
            if off.len() == m.verts.len() {
                m.verts.iter_mut().zip(off).for_each(|(p, d)| *p += *d);
            }
        }
        copy.objects[i].shape_keys.clear();
        for (n, op) in ops.iter().enumerate() {
            copy.active = Some(obj.clone());
            let what = op.get("op").and_then(Value::as_str).unwrap_or("?");
            run_op(&mut copy, op).map_err(|e| format!("shape_key '{name}': op #{n} {what}: {e}"))?;
            let j = copy.find(Some(&obj)).map_err(|_| format!("shape_key '{name}': op #{n} {what} removed '{obj}'"))?;
            let now = mesh_of(&copy, j)?.verts.len();
            if now != base.verts.len() {
                return Err(format!(
                    "shape_key '{name}': op #{n} {what} changed the vertex count ({} to {now}); a shape key only moves vertices (move, rotate, scale, smooth, shrink_fatten, randomize…)",
                    base.verts.len()
                ));
            }
        }
        let j = copy.find(Some(&obj))?;
        Some(mesh_of(&copy, j)?.verts.iter().zip(&base.verts).map(|(p, q)| *p - *q).collect())
    } else if let Some(from) = a.opt_str("from")? {
        let j = s.find(Some(&from))?;
        let other = mesh_of(s, j)?;
        if other.verts.len() != base.verts.len() {
            return Err(format!(
                "shape_key: '{from}' has {} vertices and '{obj}' {}; from takes a copy of this mesh with its vertices moved (duplicate, edit the copy, then use it)",
                other.verts.len(),
                base.verts.len()
            ));
        }
        Some(other.verts.iter().zip(&base.verts).map(|(p, q)| *p - *q).collect())
    } else {
        None
    };
    let o = &mut s.objects[i];
    let k = k.unwrap_or_else(|| {
        o.shape_keys.push(ShapeKey { name: name.clone(), offsets: vec![V3::ZERO; base.verts.len()], ..Default::default() });
        o.shape_keys.len() - 1
    });
    let sk = &mut o.shape_keys[k];
    if let Some(off) = offsets {
        sk.offsets = off;
    }
    let mut note = None;
    if let Some(v) = a.opt_f64("value")? {
        sk.value = crate::rig::key_value(v)?;
        if !sk.keys.is_empty() {
            note = Some("this value has keyframes: it lasts until the frame changes; keyframe it to keep it");
        }
    }
    let moved = sk.offsets.iter().filter(|d| d.length() > 1e-9).count();
    let max = sk.offsets.iter().map(|d| d.length()).fold(0.0, f64::max);
    s.active = Some(obj.clone());
    let mut v = json!({ "object": obj, "shape_key": name, "moved_verts": moved, "max_offset": round(max), "shape_keys": key_list(s, i) });
    if moved == 0 {
        v["note"] = json!("the key moves nothing yet: shape it with ops (or from) to give it an effect");
    } else if let Some(n) = note {
        v["note"] = json!(n);
    }
    Ok(v)
}

fn key_list(s: &Scene, i: usize) -> Map<String, Value> {
    s.objects[i].shape_keys.iter().map(|k| (k.name.clone(), json!(round(k.value)))).collect()
}

pub const RIG_OPS: &[OpDef] = &[
    OpDef {
        name: "edit_bones",
        cat: "rig",
        doc: "Adds bones to an armature or changes them (Blender's edit mode on bones), and deletes bones. Head and tail are in the \
              armature's own space: the world when it sits at the origin unrotated. Returns each bone's posed world head and tail.",
        params: concat!(
            obj!(),
            "bones: json -- bones to add, or to change by name: [{\"name\": \"forearm.L\", \"head\": [0.5, 0, 1.4], \"tail\": [0.8, 0, 1.4], \"roll\": 0, \"parent\": \"upper_arm.L\"}]; a new bone needs head and tail
            delete: list -- bones to delete (their children move up to the deleted bone's parent)"
        ),
        run: op_edit_bones,
    },
    OpDef {
        name: "pose",
        cat: "rig",
        doc: "Poses a bone (Blender's pose mode): location, rotation (Euler XYZ degrees) and scale relative to its rest, in the bone's \
              own axes (Y runs along the bone). Children follow. Use keyframe with bone to animate. Returns each bone's world head and tail.",
        params: concat!(
            obj!(),
            "bone: str -- the bone to pose
            location: vec3 -- offset from rest, in the bone's axes
            rotation: vec3 -- Euler XYZ degrees about the bone's own axes: X and Z bend it, Y twists it
            scale: vec3
            reset: bool = false -- back to the rest pose (the bone, or every bone when none is named)"
        ),
        run: op_pose,
    },
    OpDef {
        name: "skin",
        cat: "rig",
        doc: "Binds a mesh to an armature so its bones bend it: Blender's Ctrl+P \"With Automatic Weights\". Adds an armature modifier \
              (last in the stack, after mirror or subdivision, so the GLB bends the same mesh) and parents the mesh to the armature. Pose the bones and look to check the bends. Returns how many \
              vertices follow each bone.",
        params: concat!(
            obj!(),
            "armature: str -- the armature (required)
            weights: enum(auto|rigid) = auto -- auto: smooth bone-heat weights for bodies and cloth; rigid: each vertex fully on its nearest bone, for mechanical parts
            parent: bool = true -- also parent the mesh to the armature (keeps its place)"
        ),
        run: op_skin,
    },
    OpDef {
        name: "shape_key",
        cat: "rig",
        doc: "Adds or reshapes a shape key (Blender's relative shape keys: blinks, smiles, squash): a stored set of vertex offsets mixed in \
              by value 0..1. Shape it with edit ops that only move vertices, run on the mesh with this key in full, or from a copy of \
              the mesh. Animate value with keyframe shape_key=... value=....",
        params: concat!(
            obj!(),
            "name: str -- the key (required); new names add a key
            ops: json -- edit ops that shape the key, e.g. [{\"op\": \"move\", \"verts\": {\"where\": \"z > 1.6\"}, \"by\": [0, 0, -0.05]}]
            from: str -- a mesh with the same vertices in other places (Blender's Join as Shapes)
            value: num -- how much of the key shows now (0 = none, 1 = all)
            delete: bool = false -- remove the key"
        ),
        run: op_shape_key,
    },
];
