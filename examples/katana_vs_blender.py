"""Builds examples/katana.json again in Blender, with Blender's own bmesh operators and
modifiers, then measures polyforge's export against it and renders both the same way.

    cd out/katana && polyforge run ../../examples/katana.json      # writes katana_polyforge.glb
    blender -b --factory-startup --python ../../examples/katana_vs_blender.py -- .

Writes katana_blender.glb, katana_compare.blend, compare.json and PNG renders into the folder.
"""

import json
import math
import sys
import time

import bmesh
import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

OUT = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else "."
rad = math.radians
scene = bpy.context.scene


# ---------- the katana, step by step as in katana.json ----------

def material(name, color, metallic=0.0, roughness=0.5):
    m = bpy.data.materials.new(name)
    bsdf = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    return m


def new_object(name, bm, mat, location=(0, 0, 0)):
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    if mat:
        me.materials.append(mat)
    ob = bpy.data.objects.new(name, me)
    ob.location = location
    scene.collection.objects.link(ob)
    return ob


def cylinder(name, radius, depth, segments, location, mat, scale=None):
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=segments, radius1=radius, radius2=radius, depth=depth)
    if scale:
        bmesh.ops.scale(bm, vec=scale, verts=bm.verts)
    return new_object(name, bm, mat, location)


def bevel(ob, width, segments):
    md = ob.modifiers.new("Bevel", "BEVEL")
    md.width, md.segments = width, segments
    md.limit_method, md.angle_limit = "ANGLE", rad(30)


def apply_modifiers(ob):
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    ob.modifiers.clear()
    ob.data = me


def shade_auto(ob, angle):
    ob.data.shade_smooth()
    ob.data.set_sharp_from_angle(angle=rad(angle))


def extrude_up(bm, face, d):
    # with its edges, as the E key passes them, so an inner cap is removed (a lone face stays)
    geom = bmesh.ops.extrude_face_region(bm, geom=[face, *face.edges, *face.verts])["geom"]
    top = next(g for g in geom if isinstance(g, bmesh.types.BMFace))
    bmesh.ops.translate(bm, vec=(0, 0, d), verts=top.verts)
    return top


def ito(name, angle, mat):
    bm = bmesh.new()
    bmesh.ops.create_circle(bm, cap_ends=False, segments=12, radius=0.0028)
    bmesh.ops.rotate(bm, cent=(0, 0, 0), matrix=Matrix.Rotation(rad(90), 3, "X"), verts=bm.verts)
    bmesh.ops.scale(bm, vec=(0.6, 1, 2), verts=bm.verts)
    bmesh.ops.translate(bm, vec=(0.0172, 0, 0), verts=bm.verts)
    ob = new_object(name, bm, mat, (0, 0, -0.269))
    md = ob.modifiers.new("Screw", "SCREW")
    md.axis, md.angle, md.iterations, md.screw_offset, md.steps, md.render_steps = "Z", rad(angle), 8, 0.0305, 24, 24
    md.use_normal_flip = angle < 0  # Blender turns a negative-angle screw inside out; polyforge doesn't
    apply_modifiers(ob)
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    bmesh.ops.holes_fill(bm, edges=bm.edges, sides=0)
    bmesh.ops.scale(bm, vec=(0.78, 1, 1), verts=bm.verts)
    bm.to_mesh(ob.data)
    bm.free()
    shade_auto(ob, 30)
    return ob


def build_katana():
    steel = material("Steel", (0.78, 0.79, 0.8), 1, 0.22)
    brass = material("Brass", (0.75, 0.52, 0.2), 1, 0.35)
    iron = material("Iron", (0.04, 0.04, 0.045), 0.7, 0.45)
    same = material("Samegawa", (0.82, 0.79, 0.7), 0, 0.75)
    silk = material("Silk", (0.02, 0.025, 0.06), 0, 0.55)

    # Blade: shinogi-zukuri section, extruded, loop cut, kissaki in three steps.
    bm = bmesh.new()
    profile = [(0, -0.016, 0), (0.00375, 0.006, 0), (0.0022, 0.014, 0), (0, 0.016, 0), (-0.0022, 0.014, 0), (-0.00375, 0.006, 0)]
    top = extrude_up(bm, bm.faces.new([bm.verts.new(p) for p in profile]), 0.64)
    # bmesh stores float32, so compare lengths loosely
    long_edges = [e for e in bm.edges if abs(abs(e.verts[0].co.z - e.verts[1].co.z) - 0.64) < 1e-6]
    bmesh.ops.subdivide_edges(bm, edges=long_edges, cuts=15, use_grid_fill=True)
    top = extrude_up(bm, top, 0.025)
    bmesh.ops.scale(bm, vec=(0.85, 0.72, 1), space=Matrix.Translation((0, -0.016, -0.665)), verts=top.verts)
    top = extrude_up(bm, top, 0.02)
    bmesh.ops.scale(bm, vec=(0.7, 0.55, 1), space=Matrix.Translation((0, -0.016, -0.685)), verts=top.verts)
    top = extrude_up(bm, top, 0.015)
    bmesh.ops.pointmerge(bm, verts=list(top.verts), merge_co=(0, 0.0145, 0.7))
    blade = new_object("Blade", bm, steel)
    md = blade.modifiers.new("Taper", "SIMPLE_DEFORM")
    # Blender tapers from the origin, polyforge from the lowest vertex: the same for a blade
    # that starts at its origin.
    md.deform_method, md.deform_axis, md.factor = "TAPER", "Z", -0.3
    md = blade.modifiers.new("Sori", "SIMPLE_DEFORM")
    md.deform_method, md.deform_axis, md.angle = "BEND", "X", rad(12)
    shade_auto(blade, 15)

    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=(0.0105, 0.037, 0.032), verts=bm.verts)
    habaki = new_object("Habaki", bm, brass, (0, 0, 0.016))
    bevel(habaki, 0.0012, 2)

    seppa_top = cylinder("SeppaTop", 0.019, 0.002, 32, (0, 0, -0.001), brass, (0.6, 1, 1))
    seppa_bottom = cylinder("SeppaBottom", 0.019, 0.002, 32, (0, 0, -0.009), brass, (0.6, 1, 1))

    tsuba = cylinder("Tsuba", 0.039, 0.006, 64, (0, 0, -0.005), iron)
    origin = Vector((0.0175, 0, -0.005))
    bm = bmesh.new()
    for loc, r, sc in [((0.0175, 0, -0.005), 0.0045, (1, 2, 1)), ((-0.0175, 0, -0.005), 0.0045, (1, 2, 1)),
                       ((0.0198, 0.0198, -0.005), 0.003, (1, 1, 1)), ((-0.0198, 0.0198, -0.005), 0.003, (1, 1, 1)),
                       ((0.0198, -0.0198, -0.005), 0.003, (1, 1, 1)), ((-0.0198, -0.0198, -0.005), 0.003, (1, 1, 1))]:
        m = Matrix.Translation(Vector(loc) - origin) @ Matrix.Diagonal((*sc, 1))
        bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=16, radius1=r, radius2=r, depth=0.02, matrix=m)
    cutter = new_object("TsubaCutter", bm, None, origin)
    cutter.hide_render = True
    md = tsuba.modifiers.new("Boolean", "BOOLEAN")
    md.operation, md.object = "DIFFERENCE", cutter
    bevel(tsuba, 0.0006, 2)

    fuchi = cylinder("Fuchi", 0.0195, 0.012, 32, (0, 0, -0.016), iron, (0.78, 1, 1))
    bevel(fuchi, 0.001, 2)
    tsuka = cylinder("Tsuka", 0.016, 0.25, 32, (0, 0, -0.147), same, (0.78, 1, 1))
    kashira = cylinder("Kashira", 0.0195, 0.014, 32, (0, 0, -0.279), iron, (0.78, 1, 1))
    bevel(kashira, 0.004, 3)
    ito_a, ito_b = ito("ItoA", 360, silk), ito("ItoB", -360, silk)

    katana = bpy.data.objects.new("Katana", None)
    scene.collection.objects.link(katana)
    parts = [blade, habaki, seppa_top, seppa_bottom, tsuba, fuchi, tsuka, kashira, ito_a, ito_b]
    for ob in parts + [cutter]:
        ob.parent = katana
    katana.location, katana.rotation_euler = (-0.207, 0, 0.12), (rad(90), 0, rad(90))
    return parts


# ---------- measuring ----------

def world_tris(ob):
    ev = ob.evaluated_get(bpy.context.evaluated_depsgraph_get())
    me = ev.to_mesh()
    me.calc_loop_triangles()
    verts = [ob.matrix_world @ v.co for v in me.vertices]
    tris = [tuple(t.vertices) for t in me.loop_triangles]
    faces = len(me.polygons)
    ev.to_mesh_clear()
    return verts, tris, faces


def surface_samples(verts, tris):
    # every vertex, plus the centre and edge midpoints of every triangle
    pts = list(verts)
    for a, b, c in tris:
        pa, pb, pc = verts[a], verts[b], verts[c]
        pts += [(pa + pb + pc) / 3, (pa + pb) / 2, (pb + pc) / 2, (pc + pa) / 2]
    return pts


def deviation(src, dst, verts_only=False):
    """Distances (m) from samples of mesh `src` (or only its vertices) to the surface of `dst`."""
    tree = BVHTree.FromPolygons(dst[0], dst[1])
    pts = src[0] if verts_only else surface_samples(src[0], src[1])
    return [(tree.find_nearest(p)[0] - p).length for p in pts]


def area(verts, tris):
    return sum((verts[b] - verts[a]).cross(verts[c] - verts[a]).length / 2 for a, b, c in tris)


def volume(verts, tris):
    return sum(verts[a].dot(verts[b].cross(verts[c])) / 6 for a, b, c in tris)


# ---------- rendering ----------

def setup_render():
    try:
        scene.render.engine = "BLENDER_EEVEE"
    except TypeError:
        scene.render.engine = "CYCLES"
    scene.render.film_transparent = True
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA"
    world = bpy.data.worlds.new("Studio")
    scene.world = world
    nt = world.node_tree
    env = nt.nodes.new("ShaderNodeTexEnvironment")
    env.image = bpy.data.images.load(bpy.utils.system_resource("DATAFILES", path="studiolights/world") + "/interior.exr")
    bg = next(n for n in nt.nodes if n.type == "BACKGROUND")
    nt.links.new(env.outputs["Color"], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = 1.2
    key = bpy.data.objects.new("Key", bpy.data.lights.new("Key", "AREA"))
    key.data.energy, key.data.size = 60, 0.6
    key.location, key.rotation_euler = (0.2, -0.6, 0.9), (rad(40), 0, rad(15))
    scene.collection.objects.link(key)


def camera(name, location, look_at, ortho_scale=None, lens=50):
    cam = bpy.data.objects.new(name, bpy.data.cameras.new(name))
    scene.collection.objects.link(cam)
    cam.location = location
    cam.rotation_euler = (Vector(look_at) - Vector(location)).to_track_quat("-Z", "Y").to_euler()
    if ortho_scale:
        cam.data.type, cam.data.ortho_scale = "ORTHO", ortho_scale
    cam.data.lens = lens
    return cam


def render(cam, objects, path, size):
    for ob in scene.objects:
        if ob.type == "MESH":
            ob.hide_render = ob not in objects
    scene.camera = cam
    scene.render.resolution_x, scene.render.resolution_y = size
    scene.render.filepath = path
    bpy.ops.render.render(write_still=True)


def heat_material():
    """Lit colour from the 'deviation' attribute: blue 0 mm → green 0.025 mm → red ≥ 0.05 mm."""
    m = bpy.data.materials.new("Deviation")
    nt = m.node_tree
    out = next(n for n in nt.nodes if n.type == "OUTPUT_MATERIAL")
    for n in [n for n in nt.nodes if n.type != "OUTPUT_MATERIAL"]:
        nt.nodes.remove(n)
    attr = nt.nodes.new("ShaderNodeAttribute")
    attr.attribute_name = "deviation"
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    els = ramp.color_ramp.elements
    els[0].color, els[1].color = (0.05, 0.2, 1, 1), (1, 0.05, 0.02, 1)
    mid = els.new(0.5)
    mid.color = (0.1, 1, 0.2, 1)
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Roughness"].default_value = 0.6
    nt.links.new(attr.outputs["Fac"], ramp.inputs["Fac"])
    nt.links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return m


# ---------- main ----------

def main():
    global scene
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    bpy.ops.import_scene.gltf(filepath=f"{OUT}/katana_polyforge.glb")
    pf = {}
    for ob in list(scene.objects):
        if ob.type == "MESH":
            pf[ob.name] = ob
            ob.name = ob.data.name = "PF_" + ob.name
    for m in bpy.data.materials:
        m.name = "PF_" + m.name

    t0 = time.perf_counter()
    parts = build_katana()
    bpy.context.view_layer.update()
    for ob in parts:  # evaluate every modifier stack, as polyforge's run does when it reports
        world_tris(ob)
    build_s = time.perf_counter() - t0

    report = {"blender": bpy.app.version_string, "blender_build_s": build_s, "parts": []}
    heat = heat_material()
    for ob in parts:
        b = world_tris(ob)
        p = world_tris(pf[ob.name])
        pb, bp = deviation(p, b), deviation(b, p)
        report["parts"].append({
            "name": ob.name,
            "blender": {"verts": len(b[0]), "faces": b[2], "tris": len(b[1]), "area": area(b[0], b[1]), "volume": volume(b[0], b[1])},
            "polyforge": {"tris": len(p[1]), "area": area(p[0], p[1]), "volume": volume(p[0], p[1])},
            "max_dev_mm": max(max(pb), max(bp)) * 1000,
            # the modelled points alone, free of how each tool splits non-flat quads
            "max_vert_dev_mm": max(max(deviation(p, b, True)), max(deviation(b, p, True))) * 1000,
            "mean_dev_mm": (sum(pb) + sum(bp)) / (len(pb) + len(bp)) * 1000,
        })
        # per-vertex heat on polyforge's mesh: distance to Blender's surface, 0.05 mm = full red
        me = pf[ob.name].data
        tree = BVHTree.FromPolygons(b[0], b[1])
        attr = me.color_attributes.new("deviation", "FLOAT_COLOR", "POINT")
        mw = pf[ob.name].matrix_world
        for i, v in enumerate(me.vertices):
            q = mw @ v.co
            d = min((tree.find_nearest(q)[0] - q).length / 0.00005, 1.0)
            attr.data[i].color = (d, d, d, 1)
        pf[ob.name]["heat_mat"] = heat.name

    bpy.ops.object.select_all(action="DESELECT")
    for ob in parts:
        ob.select_set(True)
    bpy.ops.export_scene.gltf(filepath=f"{OUT}/katana_blender.glb", export_format="GLB", use_selection=True)

    setup_render()
    side = camera("Side", (0, -2, 0.142), (0, 0, 0.142), ortho_scale=1.04)
    detail = camera("Detail", (-0.06, -0.42, 0.3), (-0.29, 0, 0.12), lens=50)
    render(side, parts, f"{OUT}/blender_side.png", (2000, 400))
    render(side, list(pf.values()), f"{OUT}/polyforge_side.png", (2000, 400))
    render(detail, parts, f"{OUT}/blender_detail.png", (1200, 800))
    render(detail, list(pf.values()), f"{OUT}/polyforge_detail.png", (1200, 800))
    for ob in pf.values():
        ob.data.materials.clear()
        ob.data.materials.append(heat)
    render(detail, list(pf.values()), f"{OUT}/deviation_detail.png", (1200, 800))

    with open(f"{OUT}/compare.json", "w") as f:
        json.dump(report, f, indent=1)
    bpy.ops.wm.save_as_mainfile(filepath=f"{OUT}/katana_compare.blend")


if __name__ == "__main__":
    main()
