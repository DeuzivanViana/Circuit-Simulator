"""Generate the detailed part models (glTF binary) used by the 3D view.

Run headless with Blender 4.x:

    blender -b --factory-startup -P tools/blender/make_models.py -- assets/models crates/library/src/models.rs

Every model is built procedurally here (no hand-made .blend files), in the part's own
footprint coordinates: millimetres, Z up, origin at the footprint origin. The exporter
keeps Z up (export_yup=False) and one Blender unit is one millimetre. The second
argument receives the bounding boxes as Rust source so the library knows each model's
extents (picking, height, placement) without opening the files.
"""

import math
import os
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

argv = sys.argv[sys.argv.index("--") + 1:]
OUT = argv[0]
RS = argv[1] if len(argv) > 1 else None
os.makedirs(OUT, exist_ok=True)

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = "NONE"

BBOXES = {}
_mats = {}


def mat(name, srgb, metal=0.0, rough=0.5):
    """Principled material from an sRGB colour (0-255)."""
    if name in _mats:
        return _mats[name]
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    lin = [(c / 255.0) ** 2.2 for c in srgb]
    b.inputs["Base Color"].default_value = (lin[0], lin[1], lin[2], 1.0)
    b.inputs["Metallic"].default_value = metal
    b.inputs["Roughness"].default_value = rough
    _mats[name] = m
    return m


# Shared materials.
TIN = lambda: mat("tin", (205, 206, 210), 1.0, 0.28)
GOLD = lambda: mat("gold", (235, 186, 90), 1.0, 0.22)
COPPER = lambda: mat("copper", (214, 128, 86), 1.0, 0.3)
STEEL = lambda: mat("steel", (190, 192, 196), 1.0, 0.25)
BLACK = lambda: mat("black_plastic", (22, 22, 24), 0.0, 0.55)
CARBON = lambda: mat("carbon", (26, 26, 29), 0.15, 0.32)
EPOXY = lambda: mat("epoxy", (24, 24, 26), 0.0, 0.62)
CERAMIC = lambda: mat("mlcc", (176, 150, 112), 0.0, 0.4)
RESISTOR = lambda: mat("chip_res", (20, 20, 20), 0.0, 0.5)

_objects = []


def link(bm, name, m, smooth_angle=None):
    me = bpy.data.meshes.new(name)
    bm.normal_update()
    bm.to_mesh(me)
    bm.free()
    if smooth_angle is not None:
        for p in me.polygons:
            p.use_smooth = True
        me.use_auto_smooth = True
        me.auto_smooth_angle = math.radians(smooth_angle)
    me.materials.append(m)
    ob = bpy.data.objects.new(name, me)
    scene.collection.objects.link(ob)
    _objects.append(ob)
    return ob


def box(c, s, m, bevel=0.0, seg=2, name="box"):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=s, verts=bm.verts)
    if bevel > 0:
        bmesh.ops.bevel(bm, geom=list(bm.edges), offset=min(bevel, min(s) * 0.45), segments=seg, affect="EDGES", profile=0.5, clamp_overlap=True)
    bmesh.ops.translate(bm, vec=c, verts=bm.verts)
    return link(bm, name, m, 40 if bevel > 0 else None)


def cyl(c, d, h, m, axis="Z", seg=32, bevel=0.0, d2=None, name="cyl"):
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=seg, radius1=d * 0.5, radius2=(d2 if d2 is not None else d) * 0.5, depth=h)
    if bevel > 0:
        rims = [e for e in bm.edges if len(e.link_faces) == 2 and abs(e.link_faces[0].normal.dot(e.link_faces[1].normal)) < 0.5]
        bmesh.ops.bevel(bm, geom=rims, offset=bevel, segments=2, affect="EDGES", profile=0.5, clamp_overlap=True)
    if axis == "X":
        bmesh.ops.rotate(bm, cent=(0, 0, 0), matrix=Matrix.Rotation(math.pi / 2, 3, "Y"), verts=bm.verts)
    elif axis == "Y":
        bmesh.ops.rotate(bm, cent=(0, 0, 0), matrix=Matrix.Rotation(math.pi / 2, 3, "X"), verts=bm.verts)
    bmesh.ops.translate(bm, vec=c, verts=bm.verts)
    return link(bm, name, m, 35)


def outline_rounded(w, h, r, seg=6):
    """Rounded rectangle centred on the origin, counter-clockwise."""
    pts = []
    r = min(r, w * 0.5, h * 0.5)
    for cx, cy, a0 in ((w / 2 - r, h / 2 - r, 0), (-w / 2 + r, h / 2 - r, 90), (-w / 2 + r, -h / 2 + r, 180), (w / 2 - r, -h / 2 + r, 270)):
        for k in range(seg + 1):
            a = math.radians(a0 + 90 * k / seg)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def prism(pts, z0, z1, m, name="prism", smooth=None):
    """Extrude a closed 2D outline (counter-clockwise) between z0 and z1."""
    bm = bmesh.new()
    bot = [bm.verts.new((x, y, z0)) for x, y in pts]
    top = [bm.verts.new((x, y, z1)) for x, y in pts]
    bm.faces.new(list(reversed(bot)))
    bm.faces.new(top)
    n = len(pts)
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new((bot[i], bot[j], top[j], top[i]))
    return link(bm, name, m, smooth)


def cut(ob, cutters):
    """Boolean difference, applied right away (cutters are removed)."""
    for c in cutters:
        mod = ob.modifiers.new("cut", "BOOLEAN")
        mod.operation = "DIFFERENCE"
        mod.solver = "EXACT"
        mod.object = c
        bpy.context.view_layer.objects.active = ob
        bpy.ops.object.modifier_apply(modifier=mod.name)
        _objects.remove(c)
        bpy.data.objects.remove(c, do_unlink=True)
    return ob


def holes(ob, pts, d, z0, z1):
    cs = [cyl((x, y, (z0 + z1) / 2), d, (z1 - z0) + 2, BLACK(), seg=20) for x, y in pts]
    return cut(ob, cs)


def pcb(w, h, t, r, center, color, holes_at=(), hole_d=3.0, upright=False, name="pcb"):
    """Board with rounded corners and drilled holes. Flat in XY, or standing in XZ."""
    m = mat("pcb_%d_%d_%d" % color, color, 0.0, 0.42)
    ob = prism(outline_rounded(w, h, r), 0.0, t, m, name)
    if holes_at:
        holes(ob, holes_at, hole_d, 0.0, t)
    # Thin FR4 edge colour shows the board core.
    if upright:
        ob.matrix_world = Matrix.Translation(Vector(center)) @ Matrix.Rotation(math.pi / 2, 4, "X") @ Matrix.Translation((0, 0, -t / 2))
    else:
        ob.matrix_world = Matrix.Translation(Vector(center))
    apply_transform(ob)
    return ob


def apply_transform(ob):
    me = ob.data
    me.transform(ob.matrix_world)
    ob.matrix_world = Matrix.Identity(4)


def helix(center, d, length, turns, wire, m, axis="Z", lead=None, name="helix"):
    """Coil of round wire (air-core inductor, spring antenna)."""
    cu = bpy.data.curves.new(name, "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = wire * 0.5
    cu.bevel_resolution = 3
    sp = cu.splines.new("POLY")
    n = int(turns * 24)
    pts = []
    if lead is not None:
        pts.append((d / 2, 0.0, lead))
    for i in range(n + 1):
        a = 2 * math.pi * turns * i / n
        pts.append((d / 2 * math.cos(a), d / 2 * math.sin(a), length * i / n))
    sp.points.add(len(pts) - 1)
    for p, q in zip(sp.points, pts):
        p.co = (q[0], q[1], q[2], 1.0)
    ob = bpy.data.objects.new(name, cu)
    scene.collection.objects.link(ob)
    if axis == "Y":
        rot = Matrix.Rotation(-math.pi / 2, 4, "X")
    elif axis == "X":
        rot = Matrix.Rotation(math.pi / 2, 4, "Y")
    else:
        rot = Matrix.Identity(4)
    ob.matrix_world = Matrix.Translation(Vector(center)) @ rot
    # Convert to a mesh so it exports like everything else.
    bpy.context.view_layer.objects.active = ob
    for o in scene.objects:
        o.select_set(False)
    ob.select_set(True)
    bpy.ops.object.convert(target="MESH")
    ob = bpy.context.view_layer.objects.active
    apply_transform(ob)
    for p in ob.data.polygons:
        p.use_smooth = True
    ob.data.materials.clear()
    ob.data.materials.append(m)
    _objects.append(ob)
    return ob


def chip(c, code, m, rot=0.0):
    """SMD chip resistor / capacitor with tinned end caps."""
    L, W, H = {"0603": (1.6, 0.8, 0.45), "0805": (2.0, 1.25, 0.5), "1206": (3.2, 1.6, 0.55)}[code]
    ca, sa = math.cos(rot), math.sin(rot)
    box(c, (L * 0.7, W, H), m, 0.05, name="chip")
    for s in (-1, 1):
        dx = s * L * 0.42
        box((c[0] + dx * ca, c[1] + dx * sa, c[2]), (L * 0.18 if ca else W, W if ca else L * 0.18, H * 1.02), TIN(), 0.05, name="cap")


def export(name):
    for o in scene.objects:
        o.select_set(False)
    lo = Vector((1e9, 1e9, 1e9))
    hi = Vector((-1e9, -1e9, -1e9))
    for ob in _objects:
        ob.select_set(True)
        for v in ob.data.vertices:
            p = ob.matrix_world @ v.co
            lo = Vector(map(min, lo, p))
            hi = Vector(map(max, hi, p))
    bpy.context.view_layer.objects.active = _objects[0]
    path = os.path.join(OUT, name + ".glb")
    bpy.ops.export_scene.gltf(filepath=path, export_format="GLB", use_selection=True, export_yup=False, export_apply=True, export_normals=True, export_materials="EXPORT", export_texcoords=False, export_animations=False, export_cameras=False, export_lights=False)
    BBOXES[name] = (tuple((lo + hi) / 2), tuple(hi - lo))
    for ob in list(_objects):
        bpy.data.objects.remove(ob, do_unlink=True)
    _objects.clear()
    print("model", name, BBOXES[name])


# =====================================================================================
# ESP32 DevKit V1 (30 pin): board, WROOM module PCB, antenna, USB, buttons, passives.
# =====================================================================================
LIFT = 2.5
TOP = LIFT + 1.6
pin_xy = [(17.78 - i * 2.54, y) for y in (12.7, -12.7) for i in range(15)]
pcb(51.5, 28.3, 1.6, 1.2, (0, 0, LIFT), (22, 22, 26), name="devkit_pcb")
# Annular rings around the header holes (top and bottom).
for x, y in pin_xy:
    for z in (TOP + 0.02, LIFT - 0.02):
        r = cyl((x, y, z), 1.75, 0.05, TIN(), seg=20)
# Silkscreen frame lines (white ink) along both header rows.
ink = mat("silk", (230, 230, 225), 0.0, 0.7)
for y in (10.6, -10.6):
    box((0.0, y, TOP + 0.015), (39.0, 0.18, 0.03), ink, name="silk")
# WROOM-32 module carrier: castellated edges, gold antenna meander on the overhang.
mod = pcb(25.5, 18.0, 0.8, 0.3, (7.5, 0, TOP), (28, 30, 34), name="wroom_pcb")
for k in range(14):
    x = 7.5 - 12.75 + 1.5 + k * 1.27
    for y in (9.0, -9.0):
        box((x, y, TOP + 0.4), (0.9, 0.5, 0.82), GOLD(), name="castellation")
for k in range(10):
    y = -5.715 + k * 1.27
    box((7.5 - 12.75, y, TOP + 0.4), (0.5, 0.9, 0.82), GOLD(), name="castellation")
zt = TOP + 0.8 + 0.02
mx0, mx1 = 14.6, 19.6
for k in range(7):
    y = -6.5 + k * 2.0
    box(((mx0 + mx1) / 2, y, zt), (mx1 - mx0, 0.45, 0.04), GOLD(), name="ant")
    if k < 6:
        x = mx1 if k % 2 == 0 else mx0
        box((x, y + 1.0, zt), (0.45, 2.0, 0.04), GOLD(), name="ant")
box((mx0 - 0.6, -6.5, zt), (1.6, 0.45, 0.04), GOLD(), name="ant_feed")
# Micro-USB receptacle: stamped shell with the trapezoid opening facing -x.
shell = box((-23.6, 0.0, TOP + 1.4), (5.6, 7.6, 2.8), STEEL(), 0.35)
mouth = box((-26.0, 0.0, TOP + 1.45), (4.0, 6.8, 1.9), BLACK())
cut(shell, [mouth])
box((-24.6, 0.0, TOP + 1.25), (3.0, 4.6, 0.55), BLACK(), 0.1, name="usb_tongue")
for y in (-3.2, 3.2):
    box((-21.5, y, TOP + 0.15), (1.2, 1.2, 0.3), STEEL(), name="usb_tab")
# EN / BOOT tactile switches: steel frame with the black round actuator.
for x, y in ((-19.5, 8.5), (-19.5, -8.5)):
    box((x, y, TOP + 0.75), (4.0, 3.0, 1.5), STEEL(), 0.2)
    cyl((x, y, TOP + 1.9), 1.6, 0.9, BLACK(), bevel=0.15)
    for dx in (-2.3, 2.3):
        box((x + dx, y, TOP + 0.15), (0.8, 0.6, 0.3), TIN(), name="sw_leg")
# Passives around the regulator and the USB bridge.
for c, code, m, rot in (((-11.0, -3.0, TOP + 0.25), "0805", CERAMIC(), 0.0), ((-11.0, -9.0, TOP + 0.25), "1206", mat("tant", (200, 150, 40), 0.0, 0.5), 0.0), ((-18.0, 3.0, TOP + 0.22), "0603", RESISTOR(), math.pi / 2), ((-6.0, 6.0, TOP + 0.22), "0603", RESISTOR(), 0.0), ((-6.0, -6.0, TOP + 0.22), "0603", CERAMIC(), 0.0), ((-12.0, 9.0, TOP + 0.22), "0603", RESISTOR(), 0.0), ((-3.5, 0.0, TOP + 0.22), "0603", CERAMIC(), math.pi / 2)):
    chip(c, code, m, rot)
# Schottky diode (SOD-123) next to the USB.
box((-19.0, -3.5, TOP + 0.55), (2.7, 1.6, 1.1), EPOXY(), 0.15)
export("esp32_devkit_pcb")

# The WROOM-32 shield can: stamped steel with rounded edges.
box((4.5, 0.0, TOP + 0.8 + 1.6), (17.6, 15.8, 3.2), mat("shield", (196, 198, 202), 1.0, 0.24), 0.45, seg=3)
export("esp32_shield")

# =====================================================================================
# 5" propellers (2 and 3 blades, both directions) and the motor bells.
# =====================================================================================


def blade_mesh(bm, R, n_blades, ccw, hub_r):
    pitch = 4.5 * 25.4
    stations = 18
    ring = 14
    for b in range(n_blades):
        rot = Matrix.Rotation(2 * math.pi * b / n_blades, 3, "Z")
        rings = []
        for i in range(stations + 1):
            t = i / stations
            r = hub_r * 0.8 + (R - hub_r * 0.8) * t
            chord = (8.0 + 12.0 * math.sin(min(t * 1.25, 1.0) * math.pi * 0.62)) * (1.0 - 0.55 * t ** 3)
            if i == stations:
                chord *= 0.35
            thick = 2.6 * (1 - t) + 0.7 * t
            theta = math.atan(pitch / (2 * math.pi * max(r, 4.0)))
            pts = []
            for k in range(ring):
                s = 2 * math.pi * k / ring
                u = 0.5 * chord * math.cos(s)
                camber = 0.06 * chord * (1 - (2 * u / max(chord, 1e-3)) ** 2)
                v = 0.5 * thick * math.sin(s) * (0.35 + 0.65 * (1 - (u / max(chord, 1e-3) + 0.15) ** 2)) + camber
                # Leading edge (u > 0) raised: pushes air down when turning.
                y = u * math.cos(theta) - v * math.sin(theta)
                z = u * math.sin(theta) + v * math.cos(theta)
                if not ccw:
                    y = -y
                pts.append(rot @ Vector((r, y, z)))
            rings.append([bm.verts.new(p) for p in pts])
        for i in range(stations):
            a, c = rings[i], rings[i + 1]
            for k in range(ring):
                j = (k + 1) % ring
                f = (a[k], a[j], c[j], c[k]) if ccw else (a[k], c[k], c[j], a[j])
                bm.faces.new(f)
        tip = rings[-1]
        bm.faces.new(tip if ccw else list(reversed(tip)))
        root = rings[0]
        bm.faces.new(list(reversed(root)) if ccw else root)


for blades in (2, 3):
    for ccw in (False, True):
        bm = bmesh.new()
        blade_mesh(bm, 63.5, blades, ccw, 6.0)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        color = (30, 160, 220) if ccw else (235, 120, 30)
        m = mat("prop_%s" % ("ccw" if ccw else "cw"), color, 0.0, 0.35)
        link(bm, "blades", m, 50)
        hub = cyl((0, 0, 0), 12.5, 6.0, m, seg=40, bevel=0.6)
        cut(hub, [cyl((0, 0, 0), 5.0, 8.0, BLACK(), seg=24)])
        export("prop5_%db_%s" % (blades, "ccw" if ccw else "cw"))

for h in (18, 20):
    red = mat("bell", (180, 40, 40), 1.0, 0.3)
    bell = cyl((0, 0, 4.0 + h * 0.5), 28.0, h, red, seg=64, bevel=0.8)
    # Cooling windows in the top cap and the groove above the magnets.
    vents = []
    for k in range(6):
        a = 2 * math.pi * k / 6 + math.pi / 6
        vents.append(cyl((7.8 * math.cos(a), 7.8 * math.sin(a), 4.0 + h), 5.6, 3.0, BLACK(), seg=20))
    cut(bell, vents)
    groove = cyl((0, 0, 4.0 + h - 4.0), 29.0, 0.8, BLACK(), seg=64)
    inner = cyl((0, 0, 4.0 + h - 4.0), 27.2, 1.0, BLACK(), seg=64)
    cut(groove, [inner])
    cut(bell, [groove])
    # Dark stator windings visible through the windows.
    cyl((0, 0, 4.0 + h - 1.6), 20.0, 1.0, mat("winding", (120, 60, 30), 1.0, 0.45), seg=48)
    export("motor_bell_%d" % h)

# Motor base: stator mount with screws.
base = cyl((0, 0, 2.0), 30.0, 4.0, mat("motor_base", (40, 40, 44), 1.0, 0.4), seg=64, bevel=0.5)
for k in range(4):
    a = math.pi / 4 + k * math.pi / 2
    cyl((9.5 * math.cos(a), 9.5 * math.sin(a), 4.05), 3.2, 0.5, STEEL(), seg=16, bevel=0.15)
export("motor_base")

# =====================================================================================
# 250 mm carbon frame: one-piece arm plate with round motor mounts and slots, bottom
# plate. Legs, standoffs and the strap stay parametric in the library.
# =====================================================================================
ARM = 125.0
Z_ARM = -1.6 - 2.2
outline = []
# Union of four arms as a single polygon: walk around the + shape with round ends.
w = 6.0
segs = 14
for k in range(4):
    a = k * math.pi / 2
    ca, sa = math.cos(a), math.sin(a)
    # Along the arm's right edge to the mount, around the mount, back on the left edge.
    def P(x, y):
        return (x * ca - y * sa, x * sa + y * ca)
    outline.append(P(w + 4.0, -w))
    outline.append(P(ARM - 12.0, -w))
    for j in range(segs + 1):
        t = -math.pi / 2 + math.pi * j / segs
        outline.append(P(ARM + 14.0 * math.cos(t) * 0.999, 14.0 * math.sin(t)))
    outline.append(P(ARM - 12.0, w))
    outline.append(P(w + 4.0, w))
frame = prism(outline, Z_ARM - 2.0, Z_ARM + 2.0, CARBON(), "arms")
centre = prism(outline_rounded(36.0, 36.0, 6.0), Z_ARM - 2.0, Z_ARM + 2.0, CARBON(), "centre")
cutters = []
for k in range(4):
    a = k * math.pi / 2
    ca, sa = math.cos(a), math.sin(a)
    for (x, y, d) in [(ARM, 0.0, 6.0)] + [(ARM + 8.0 * math.cos(b), 8.0 * math.sin(b), 3.2) for b in (math.pi / 4, 3 * math.pi / 4, 5 * math.pi / 4, 7 * math.pi / 4)]:
        cutters.append(cyl((x * ca - y * sa, x * sa + y * ca, Z_ARM), d, 6.0, BLACK(), seg=24))
    # Lightening slot along the arm.
    sl = box(((60.0) * ca, (60.0) * sa, Z_ARM), ((60.0 if ca else 4.0) if abs(ca) > 0.5 else 4.0, (4.0 if abs(ca) > 0.5 else 60.0), 6.0), BLACK(), 1.9, seg=4)
    cutters.append(sl)
cut(frame, cutters)
# Bottom plate under the arms, with the battery strap slots.
bottom = pcb(70.0, 70.0, 2.0, 8.0, (0, 0, Z_ARM - 4.0), (26, 26, 29), name="bottom")
bottom.data.materials[0] = CARBON()
cut(bottom, [box((0.0, y, Z_ARM - 3.0), (22.0, 3.0, 4.0), BLACK(), 1.4) for y in (-26.0, 26.0)])
export("frame250")

# =====================================================================================
# 433 MHz modules (standing on their pins) and the GY-521 IMU board.
# =====================================================================================
green = (24, 110, 60)
# FS1000A transmitter: 19 x 19 board, coiled antenna soldered to ANT.
pcb(19.0, 19.0, 1.2, 1.0, (0, 0, LIFT + 9.5), green, holes_at=[(7.5, 7.5)], hole_d=1.2, upright=True, name="fs1000a")
for x in (-2.54, 0.0, 2.54):
    box((x, -0.62, LIFT + 1.2), (1.6, 0.06, 1.6), TIN(), name="pad")
helix((8.0, -2.2, LIFT + 19.0 + 0.5), 4.0, 17.5, 15, 0.55, COPPER(), lead=-2.0)
cyl((4.0, -0.9, LIFT + 13.0), 2.2, 0.6, COPPER(), axis="Y")
for c in ((-6.0, -0.85, LIFT + 5.0), (6.0, -0.85, LIFT + 4.0), (-6.5, -0.85, LIFT + 9.0)):
    chip(c, "0805", RESISTOR(), 0.0)
export("fs1000a_board")

# XY-MK-5V receiver: 30 x 14 board, air-core tuning coil and the coiled antenna.
pcb(30.0, 14.0, 1.2, 0.8, (0, 0, LIFT + 7.0), green, upright=True, name="xymk5v")
helix((5.0, -0.7, LIFT + 9.0), 3.4, 2.8, 5, 0.5, COPPER(), axis="Y")
helix((13.5, -2.2, LIFT + 14.0 + 0.5), 4.0, 17.5, 15, 0.55, COPPER(), lead=-2.0)
for c in ((-1.0, -0.85, LIFT + 4.0), (1.5, -0.85, LIFT + 4.0), (-12.0, -0.85, LIFT + 10.0), (-2.0, -0.85, LIFT + 11.0)):
    chip(c, "0805", RESISTOR(), math.pi / 2)
for c in ((-11.0, -0.85, LIFT + 4.5), (3.0, -0.85, LIFT + 12.0)):
    chip(c, "0805", CERAMIC(), 0.0)
export("xymk5v_board")

# GY-521: blue board with the two mounting holes.
pcb(21.0, 16.0, 1.6, 0.8, (0, 2.0, LIFT), (20, 50, 140), holes_at=[(-7.5, 7.0), (7.5, 7.0)], hole_d=3.0, name="gy521")
for x in (-7.5, 7.5):
    r = cyl((x, 9.0, LIFT + 1.62), 4.6, 0.04, TIN(), seg=28)
    cut(r, [cyl((x, 9.0, LIFT + 1.62), 3.1, 1.0, BLACK(), seg=28)])
for i in range(8):
    x = (i - 3.5) * 2.54
    cyl((x, -4.5, LIFT + 1.62), 1.75, 0.05, TIN(), seg=20)
for c, code, m, rot in (((-3.5, 6.5, LIFT + 1.82), "0603", RESISTOR(), 0.0), ((3.5, 7.0, LIFT + 1.82), "0603", RESISTOR(), 0.0), ((-4.0, 0.5, LIFT + 1.82), "0603", CERAMIC(), math.pi / 2), ((4.0, 0.5, LIFT + 1.82), "0603", CERAMIC(), math.pi / 2), ((0.0, -1.0, LIFT + 1.82), "0805", CERAMIC(), 0.0)):
    chip(c, code, m, rot)
export("gy521_board")

# =====================================================================================
if RS:
    with open(RS, "w") as f:
        f.write("//! Bounding boxes of the generated part models (assets/models/*.glb).\n")
        f.write("//! Written by tools/blender/make_models.py: do not edit by hand.\n\n")
        f.write("/// (name, bounding-box centre, size) in footprint millimetres.\n")
        f.write("pub const MODELS: &[(&str, [f32; 3], [f32; 3])] = &[\n")
        for name, (c, s) in sorted(BBOXES.items()):
            f.write("    (\"%s\", [%.3f, %.3f, %.3f], [%.3f, %.3f, %.3f]),\n" % (name, c[0], c[1], c[2], s[0], s[1], s[2]))
        f.write("];\n\n")
        f.write("/// Bounding box (centre, size) of a model.\n")
        f.write("pub fn bbox(name: &str) -> Option<([f32; 3], [f32; 3])> {\n")
        f.write("    MODELS.iter().find(|m| m.0 == name).map(|m| (m.1, m.2))\n")
        f.write("}\n")
