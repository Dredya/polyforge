//! The scene as a glTF tree: objects keep their parents, armatures become skin joints, shape
//! keys become morph targets, and whatever moves is sampled every frame.

use std::collections::HashMap;

use polyforge_io::{Anim, Doc, Morph, NodeKind, Object as Node, Skin};
use polyforge_mesh::{M4, V3};
use serde_json::{Value, json};

use crate::anim::Animated;
use crate::args::{Res, round};
use crate::rig;
use crate::scene::{Data, Eval, LightKind, Scene};

/// What a node of the file stands for: a scene object, or bone `.1` of armature `.0`.
#[derive(Clone, Copy)]
enum Part {
    Obj(usize),
    Bone(usize, usize),
}

/// The glTF document for scene objects `picked`, every coordinate times `unit`, and a report.
/// Their parents come along (bare nodes unless picked too), and so do the armatures bending
/// picked meshes, with a node per bone.
pub fn gltf(s: &Scene, picked: &[usize], unit: f64) -> Res<(Doc, Value)> {
    let unit_m = M4::from_scale(V3::splat(unit));
    let bones = |a: usize| match &s.objects[a].data {
        Data::Armature { bones } => bones.as_slice(),
        _ => &[],
    };
    // The armature bending a mesh (its first armature modifier's) and whether weights are rigid.
    let rig_of = |i: usize| {
        s.objects[i].modifiers.iter().filter(|m| m.enabled && m.kind == "armature").find_map(|m| {
            let a = m.params.get("armature").and_then(Value::as_str).and_then(|n| s.index(n))?;
            (!bones(a).is_empty()).then(|| (a, m.params.get("weights").and_then(Value::as_str) == Some("rigid")))
        })
    };
    let skinned = |i: usize| picked.contains(&i) && s.objects[i].mesh().is_some() && rig_of(i).is_some();

    // Parents before children: objects by depth, each armature followed by its bones.
    let mut all: Vec<usize> = vec![];
    for i in picked.iter().copied().chain(picked.iter().filter_map(|&i| rig_of(i).map(|r| r.0))) {
        for k in s.lineage(i) {
            if !all.contains(&k) {
                all.push(k);
            }
        }
    }
    all.sort_by_key(|&i| s.lineage(i).len());
    let mut parts: Vec<(Part, Option<usize>)> = vec![];
    let (mut slot, mut bone_slot) = (HashMap::new(), HashMap::new());
    for &i in &all {
        let o = &s.objects[i];
        // a skinned mesh sits at the root without its transform, so its children go to the root too
        let p = o.parent.as_ref().and_then(|n| s.index(n)).filter(|&p| !skinned(p));
        let bone = |p: usize| o.parent_bone.as_ref().and_then(|b| rig::bone_index(bones(p), b)).and_then(|b| bone_slot.get(&(p, b)).copied());
        let parent = p.and_then(|p| bone(p).or(slot.get(&p).copied()));
        slot.insert(i, parts.len());
        parts.push((Part::Obj(i), parent));
        let bs = bones(i);
        let depth = |b: usize| (0..bs.len()).scan(b, |c, _| rig::parent_of(bs, *c).map(|p| *c = p)).count();
        let mut order: Vec<usize> = (0..bs.len()).collect();
        order.sort_by_key(|&b| depth(b));
        for b in order {
            let parent = rig::parent_of(bs, b).and_then(|p| bone_slot.get(&(i, p)).copied()).unwrap_or(slot[&i]);
            bone_slot.insert((i, b), parts.len());
            parts.push((Part::Bone(i, b), Some(parent)));
        }
    }

    // Each node's transform relative to its parent node, at a frame or as the scene stands.
    let local = |(part, parent): (Part, Option<usize>), at: Option<f64>| match part {
        Part::Bone(a, b) => {
            let bs = bones(a);
            rig::parent_of(bs, b).map_or(M4::IDENTITY, |p| bs[p].rest().inverse()) * bs[b].rest() * bs[b].trs_matrix(at)
        }
        Part::Obj(i) if skinned(i) => M4::IDENTITY,
        Part::Obj(i) if parent.is_none() => unit_m * s.chain_matrix(i, at),
        Part::Obj(i) => s.objects[i].trs_matrix(at),
    };
    let moves = |(part, parent): (Part, Option<usize>)| match part {
        Part::Bone(a, b) => !bones(a)[b].anim.is_empty(),
        Part::Obj(i) if skinned(i) => false,
        Part::Obj(i) if parent.is_none() => s.moves(i),
        Part::Obj(i) => !s.objects[i].anim.is_empty(),
    };
    let keyed = |i: usize| s.objects[i].shape_keys.iter().any(|k| !k.keys.is_empty());
    let frames = if parts.iter().any(|&p| moves(p)) || picked.iter().any(|&i| keyed(i)) { s.frames()? } else { vec![] };

    let mut doc = Doc { materials: s.materials.clone(), ..Default::default() };
    let (mut notes, mut weights) = (vec![], vec![]);
    for &(part, parent) in &parts {
        let mut node = Node { parent, matrix: local((part, parent), None), ..Default::default() };
        let mut morph_frames = vec![];
        match part {
            Part::Bone(a, b) => node.name = bones(a)[b].name.clone(),
            Part::Obj(i) => {
                let o = &s.objects[i];
                node.name = o.name.clone();
                match o.data {
                    _ if !picked.contains(&i) => {}
                    Data::Mesh(_) => {
                        let rigged = rig_of(i);
                        let n = o.shape_keys.len();
                        let eval = |shapes: Option<Vec<f64>>| s.evaluated_with(i, &Eval { at: None, shapes, rest: rigged.is_some() });
                        // morph targets add to the mesh with every key off
                        let mut mesh = eval((n > 0).then(|| vec![0.0; n]))?;
                        let mut used = vec![];
                        for (k, key) in o.shape_keys.iter().enumerate() {
                            let full = eval(Some((0..n).map(|j| if j == k { 1.0 } else { 0.0 }).collect()))?;
                            if full.verts.len() != mesh.verts.len() {
                                notes.push(format!("shape key '{}' of '{}' was left out: its modifiers change the vertex count", key.name, o.name));
                                continue;
                            }
                            let offsets: Vec<V3> = full.verts.iter().zip(&mesh.verts).map(|(a, b)| *a - *b).collect();
                            // glTF mixes a morph target in a straight line; modifiers may not
                            if o.modifiers.iter().any(|m| m.enabled && m.kind != "armature") {
                                let half = eval(Some((0..n).map(|j| if j == k { 0.5 } else { 0.0 }).collect()))?;
                                let off = half.verts.iter().zip(&mesh.verts).zip(&offsets).map(|((h, b), d)| (*h - *b - *d * 0.5).length()).fold(0.0, f64::max);
                                if off > 1e-6 {
                                    notes.push(format!(
                                        "shape key '{}' of '{}' goes through modifiers that don't follow it evenly: the GLB mixes it in a straight line, so values between 0 and 1 are up to {} m off the preview (0 and 1 match)",
                                        key.name, o.name, round(off)
                                    ));
                                }
                            }
                            node.morphs.push(Morph { name: key.name.clone(), offsets, weight: key.value });
                            used.push(k);
                        }
                        if keyed(i) && !used.is_empty() {
                            morph_frames = frames.iter().map(|&f| used.iter().map(|&k| o.shape_keys[k].value_at(Some(f))).collect()).collect();
                        }
                        if let Some((a, rigid)) = rigged {
                            // the Armature modifier's own weights: it is last, so its input is this mesh
                            let w = rig::mesh_weights(s, i, a, &mesh, None, rigid)?;
                            // glTF ignores a skinned mesh's own transform: its vertices go in world
                            // space, bound to the bones at rest
                            let arm = unit_m * s.world_matrix(a);
                            let mut joints: Vec<(usize, M4)> =
                                bones(a).iter().enumerate().map(|(b, bone)| (bone_slot[&(a, b)], (arm * bone.rest()).inverse())).collect();
                            let free = joints.len();
                            if w.iter().any(Vec::is_empty) {
                                joints.push((slot[&a], arm.inverse())); // vertices no bone holds ride on the armature
                            }
                            let weights = w.iter().map(|v| if v.is_empty() { vec![(free, 1.0)] } else { v.clone() }).collect();
                            let to_world = unit_m * s.world_matrix(i);
                            mesh.transform(&to_world);
                            node.morphs.iter_mut().flat_map(|k| &mut k.offsets).for_each(|d| *d = to_world.transform_vector3(*d));
                            node.skin = Some(Skin { joints, weights });
                            let rel = s.world_matrix(a).inverse() * s.world_matrix(i);
                            if frames.iter().any(|&f| !(s.world_matrix_at(a, f).inverse() * s.world_matrix_at(i, f)).abs_diff_eq(rel, 1e-9)) {
                                notes.push(format!(
                                    "'{}' moves apart from its armature '{}', which a glTF skin can't follow: the file keeps them as at frame {} (parent the mesh to the armature)",
                                    o.name, s.objects[a].name, s.timeline.frame
                                ));
                            }
                        } else if s.deforms(i) && !keyed(i) {
                            notes.push(format!("'{}' changes shape in a way glTF can't hold (an animated boolean): frame {} was exported", o.name, s.timeline.frame));
                        }
                        node.materials = o.materials.iter().filter_map(|m| s.material_index(m)).collect();
                        node.mesh = mesh;
                    }
                    Data::Camera { lens } => node.kind = Some(NodeKind::Camera { yfov: 2.0 * (12.0 / lens).atan() }),
                    Data::Light { kind, color, power, spot_size, spot_blend } => {
                        // Blender's glTF units: 683 lm/W, spread over 4π sr for point and spot
                        // (candela); the sun's W/m² become lux.
                        let (k, intensity) = match kind {
                            LightKind::Sun => ("directional", power * 683.0),
                            LightKind::Point => ("point", power * 683.0 / (4.0 * std::f64::consts::PI)),
                            LightKind::Spot => ("spot", power * 683.0 / (4.0 * std::f64::consts::PI)),
                        };
                        let outer = (spot_size / 2.0).to_radians();
                        let cone = (kind == LightKind::Spot).then_some((outer * (1.0 - spot_blend), outer));
                        node.kind = Some(NodeKind::Light { kind: k, color, intensity, cone });
                    }
                    Data::Empty | Data::Armature { .. } => {}
                }
            }
        }
        weights.push(morph_frames);
        doc.objects.push(node);
    }

    let mut moving: Vec<&str> = vec![];
    let mut sampled = vec![];
    for (k, &p) in parts.iter().enumerate() {
        let owner = match p.0 {
            Part::Obj(i) | Part::Bone(i, _) => s.objects[i].name.as_str(),
        };
        let m = moves(p);
        if (m || !weights[k].is_empty()) && !moving.contains(&owner) {
            moving.push(owner);
        }
        sampled.push(if m { frames.iter().map(|&f| local(p, Some(f))).collect() } else { vec![] });
    }
    let fps = s.timeline.fps;
    if !moving.is_empty() {
        doc.anim = Some(Anim { fps, objects: sampled, weights });
    }
    let names = |f: &dyn Fn(&Node) -> bool| doc.objects.iter().filter(|o| f(o)).map(|o| o.name.as_str()).collect::<Vec<_>>();
    let objects: Vec<&str> = parts.iter().filter_map(|p| if let Part::Obj(i) = p.0 { Some(s.objects[i].name.as_str()) } else { None }).collect();
    let mut v = json!({ "objects": objects, "triangles": doc.objects.iter().map(|o| o.mesh.stats().triangles).sum::<usize>() });
    for (key, list) in [("cameras_and_lights", names(&|o| o.kind.is_some())), ("skinned", names(&|o| o.skin.is_some())), ("shape_keys", names(&|o| !o.morphs.is_empty()))] {
        if !list.is_empty() {
            v[key] = json!(list);
        }
    }
    let bone_count = parts.iter().filter(|p| matches!(p.0, Part::Bone(..))).count();
    if bone_count > 0 {
        v["bones"] = json!(bone_count);
    }
    if !moving.is_empty() {
        let (start, end) = s.frame_range();
        v["animation"] = json!({ "frames": [start, end], "fps": fps, "seconds": round((end - start) / fps), "moving": moving });
    }
    if !notes.is_empty() {
        v["notes"] = json!(notes);
    }
    Ok((doc, v))
}
