# Isophote ("zebra") renders of a .blend's meshes: the surface-fairness check. Stripes are bands of constant
# N.L for a few fixed body-frame light directions, so they are view-independent and sit on the skin. On a fair
# (curvature-continuous) surface they run as smooth, evenly spaced curves; ripples show as wobbles,
# creases as kinks or sudden stripe crowding, and facets as zig-zags.
# Usage: blender -b file.blend -P tools/blender/zebra.py -- <outPrefix> [stripes=10] [objectNameRegex]
import bpy, math, os, re, sys
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
prefix = argv[0]
K = float(argv[1]) if len(argv) > 1 else 10.0
pat = re.compile(argv[2]) if len(argv) > 2 else None
os.makedirs(os.path.dirname(os.path.abspath(prefix)), exist_ok=True)
sc = bpy.context.scene

# hide everything that is not a jet mesh
for ob in sc.objects:
    is_mesh = ob.type == "MESH" and not ob.name.startswith("ref_")
    ob.hide_render = not (is_mesh and (pat is None or pat.search(ob.name)))

L = Vector((0.35, -0.45, 0.82)).normalized()
mat = bpy.data.materials.new("zebra"); mat.use_nodes = True
nt = mat.node_tree; nt.nodes.clear()
geo = nt.nodes.new("ShaderNodeNewGeometry")
dotn = nt.nodes.new("ShaderNodeVectorMath"); dotn.operation = "DOT_PRODUCT"; dotn.inputs[1].default_value = L
mul = nt.nodes.new("ShaderNodeMath"); mul.operation = "MULTIPLY"; mul.inputs[1].default_value = K * math.pi
sn = nt.nodes.new("ShaderNodeMath"); sn.operation = "SINE"
# soft-edged stripes: smoothstep of the sine, so the stripe boundary is antialiased but crisp
ramp = nt.nodes.new("ShaderNodeValToRGB")
ramp.color_ramp.elements[0].position = 0.46; ramp.color_ramp.elements[0].color = (0.02, 0.02, 0.02, 1)
ramp.color_ramp.elements[1].position = 0.54; ramp.color_ramp.elements[1].color = (0.95, 0.95, 0.95, 1)
remap = nt.nodes.new("ShaderNodeMapRange"); remap.inputs["From Min"].default_value = -1; remap.inputs["From Max"].default_value = 1
# shade a little by facing so form still reads between stripes
lw = nt.nodes.new("ShaderNodeLayerWeight"); lw.inputs["Blend"].default_value = 0.35
mix = nt.nodes.new("ShaderNodeMix"); mix.data_type = "RGBA"; mix.blend_type = "MULTIPLY"; mix.inputs["Factor"].default_value = 0.35
inv = nt.nodes.new("ShaderNodeMath"); inv.operation = "SUBTRACT"; inv.inputs[0].default_value = 1
em = nt.nodes.new("ShaderNodeEmission"); out = nt.nodes.new("ShaderNodeOutputMaterial")
nt.links.new(geo.outputs["Normal"], dotn.inputs[0]); nt.links.new(dotn.outputs["Value"], mul.inputs[0])
nt.links.new(mul.outputs[0], sn.inputs[0]); nt.links.new(sn.outputs[0], remap.inputs["Value"])
nt.links.new(remap.outputs["Result"], ramp.inputs["Fac"])
nt.links.new(ramp.outputs["Color"], mix.inputs["A"])
nt.links.new(lw.outputs["Facing"], inv.inputs[1]); nt.links.new(inv.outputs[0], mix.inputs["B"])
nt.links.new(mix.outputs["Result"], em.inputs["Color"]); nt.links.new(em.outputs[0], out.inputs["Surface"])
for ob in sc.objects:
    if ob.type == "MESH" and not ob.hide_render:
        ob.data.materials.clear(); ob.data.materials.append(mat)
        for p in ob.data.polygons: p.material_index = 0

sc.render.engine = "BLENDER_EEVEE"
sc.view_settings.view_transform = "Standard"
if sc.world is None: sc.world = bpy.data.worlds.new("w")
sc.world.color = (0.5, 0.52, 0.55)
cam = bpy.data.cameras.new("zcam"); camob = bpy.data.objects.new("zcam", cam); sc.collection.objects.link(camob); sc.camera = camob

VIEWS = {  # name: (camera position, target, lens)
    "3q_front": ((-3.5, -7.5, 4.5), (6.5, 0, 0.3), 35),
    "side": ((8.0, -17, 0.5), (8.0, 0, 0.3), 40),
    "top": ((8.0, 0, 20), (8.0, 0, 0.3), 32),
    "belly": ((7.0, -5.0, -6.0), (8.5, 0, -0.2), 30),
    "rear_high": ((19.0, -4.5, 4.5), (11.5, 0, 0.8), 35),
    "fwd_close": ((1.5, -3.2, 2.0), (4.5, 0, 0.7), 35),
    "intake": ((5.5, -3.5, -0.6), (9.2, -0.9, 0.0), 35),
    "deck": ((15.5, -2.5, 3.0), (12.0, 0, 0.8), 30),
}
sc.render.resolution_x, sc.render.resolution_y = 1500, 950
for name, (pos, tgt, lens) in VIEWS.items():
    cam.lens = lens
    camob.location = Vector(pos)
    camob.rotation_euler = (Vector(tgt) - Vector(pos)).to_track_quat("-Z", "Y").to_euler()
    sc.render.filepath = f"{prefix}_{name}.png"
    bpy.ops.render.render(write_still=True)
print("zebra done", prefix)
