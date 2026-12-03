"""Animate the path-traced rig over the 50 mm bump with a simulated trajectory.

Run:  blender -b rig_scene.blend -P rig_anim.py -- <csv> <ctrl> <out_dir> [samples] [exag] [first] [last]

<ctrl> is a column suffix of animation/anim_bump.csv (passive | afc | afc_aw).
Road plate <- z_r, wheel carrier and everything on it <- z_u, body <- z_s; the
spring, spring guide and shaker rod stretch between their end points and the
tyre flattens on the plate through its geometry-nodes contact modifier.
Motion is exaggerated by <exag> (default 2.5) and the 4 s record is played at
half speed (8 s at 25 fps). Frames are written as PNG; make_videos.m encodes them.
"""
import bpy, csv, math, os, sys
from mathutils import Vector, Matrix

a = sys.argv[sys.argv.index('--') + 1:]
CSV, CTRL, OUT = a[0], a[1], a[2]
SAMPLES = int(a[3]) if len(a) > 3 else 256
E = float(a[4]) if len(a) > 4 else 2.5
os.makedirs(OUT, exist_ok=True)
scn = bpy.context.scene

TITLE = {'passive': 'Passive suspension',
         'afc': 'AFC of the paper\n(sampled at 50 Hz)',
         'afc_aw': 'AFC-AW\n(envelope relaxation)'}[CTRL]

BZ0, BZ1, CZ, WZ = 1.46, 1.62, 1.02, 0.625
ZT, ZB = CZ + 0.045, BZ0
FRAME = ('column', 'rail', 'foot', 'gusset', 'endcap', 'colcap', 'topbeam', 'base', 'cyclorama',
         'shaker_flange', 'shaker_barrel', 'shaker_cap')
PARTIAL = {'hose_P': 'u', 'hose_T': 'u', 'valve_cable': 'u', 'accel_cable': 's'}
STRETCH = {'spring': (ZT + 0.012, 'u', 's'), 'spring_guide': (ZT + 0.015, 'u', 's'),
           'shaker_rod': (0.265, None, 'r')}

with open(CSV, newline='') as fh:
    rows = list(csv.DictReader(fh))
T = [float(r['t']) for r in rows]
ZR = [float(r['zr']) for r in rows]
ZU = [float(r['zu_' + CTRL]) for r in rows]
ZS = [float(r['zs_' + CTRL]) for r in rows]


def centre_z(o):
    if o.type not in ('MESH', 'CURVE'):
        return None
    bb = [o.matrix_world @ Vector(c) for c in o.bound_box]
    return sum(v.z for v in bb) / 8, sum(v.x for v in bb) / 8, sum(v.y for v in bb) / 8


groups = {'r': [], 'u': [], 's': []}
for o in scn.objects:
    if o.type not in ('MESH', 'CURVE') or o.name.startswith(FRAME):
        continue
    if o.name in PARTIAL or o.name.split('.')[0] in STRETCH:
        continue
    z, x, y = centre_z(o)
    if abs(x) > 0.70 and y > -0.04 and o.name.startswith('Cylinder'):
        continue  # rail screws
    if z < 0.26:
        continue  # base, base bolts, shaker body bolts
    if z < 0.345:
        groups['r'].append(o)
    elif z < 1.375:
        groups['u'].append(o)
    elif z < 1.80:
        groups['s'].append(o)
print({k: len(v) for k, v in groups.items()})

# stretchable parts: move origin to the fixed (lower) end
for name, (zb, lo, hi) in STRETCH.items():
    o = scn.objects[name]
    if o.type == 'MESH':
        o.data.transform(Matrix.Translation((0, 0, o.location.z - zb)))
    else:
        o.data.transform(Matrix.Translation((0, 0, -zb)))
    o.location.z = zb
    bb = [Vector(c).z for c in o.bound_box]
    o['L0'] = max(bb) - min(bb)
    o['zb'] = zb

base = {o.name: o.location.z for g in groups.values() for o in g}

# partial curves: the first two control points follow their group
pbase = {}
for name in PARTIAL:
    sp = scn.objects[name].data.splines[0]
    for p in sp.bezier_points:
        p.handle_left_type = p.handle_right_type = 'FREE'
    pbase[name] = [(p.co.copy(), p.handle_left.copy(), p.handle_right.copy()) for p in sp.bezier_points]

# camera for the video (landscape) and on-screen captions
co = scn.camera; cam = co.data
co.location = (2.75, -4.25, 1.55)
tgt = Vector((0.02, 0.0, 1.04))
co.rotation_euler = (tgt - co.location).to_track_quat('-Z', 'Y').to_euler()
cam.lens = 37; cam.dof.use_dof = False
cam.shift_x = -0.15  # rig on the right, text column on the left
scn.render.resolution_x, scn.render.resolution_y = 1280, 720
scn.render.resolution_percentage = 100


def text(name, body, loc, size, rgb, bold=False):
    cu = bpy.data.curves.new(name, 'FONT'); cu.body = body; cu.size = size
    o = bpy.data.objects.new(name, cu); scn.collection.objects.link(o)
    o.parent = co; o.location = loc
    m = bpy.data.materials.new(name + '_m'); m.use_nodes = True
    nt = m.node_tree; nt.nodes.clear()
    em = nt.nodes.new('ShaderNodeEmission'); em.inputs['Color'].default_value = (*rgb, 1)
    em.inputs['Strength'].default_value = 1.0
    out = nt.nodes.new('ShaderNodeOutputMaterial'); nt.links.new(em.outputs[0], out.inputs[0])
    cu.materials.append(m)
    o.visible_shadow = False
    return o


# the shifted frame shows more of the backdrop on the left: light it evenly
L = bpy.data.lights.new('bg_fill', 'AREA'); L.energy = 1400; L.size = 5.0; L.color = (1.0, 0.99, 0.97)
lo = bpy.data.objects.new('bg_fill', L); scn.collection.objects.link(lo)
lo.location = (-1.6, -2.0, 3.2)
lo.rotation_euler = (Vector((-4.5, 3.5, 0.8)) - lo.location).to_track_quat('-Z', 'Y').to_euler()
lo.visible_glossy = False; lo.visible_camera = False

hw = 18 / cam.lens  # half width of the view at unit distance
hh = hw * 720 / 1280
sx = 2 * hw * cam.shift_x  # the frame is shifted, so is the text column
x0 = -hw + sx + 0.035
title = text('title', TITLE, (x0, hh - 0.075, -1), 0.030, (0.02, 0.02, 0.03))
note = text('note', f'50 mm bump at 20 km/h\nmotion x{E:g}, half speed', (x0, hh - 0.175, -1), 0.019,
            (0.16, 0.17, 0.19))
info = text('info', '', (x0, -hh + 0.170, -1), 0.021, (0.03, 0.03, 0.04))

scn.render.fps = 25
N = len(T)
scn.frame_start, scn.frame_end = 1, N
first = int(a[5]) if len(a) > 5 else 1
last = int(a[6]) if len(a) > 6 else N


def pose(f):
    k = f - 1
    d = {'r': E * ZR[k], 'u': E * ZU[k], 's': E * ZS[k]}
    for g, objs in groups.items():
        for o in objs:
            o.location.z = base[o.name] + d[g]
    for name, (zb, lo, hi) in STRETCH.items():
        o = scn.objects[name]
        dl = d[lo] if lo else 0.0
        o.location.z = zb + dl
        o.scale.z = max(0.05, (o['L0'] + d[hi] - dl) / o['L0'])
    for name, g in PARTIAL.items():
        sp = scn.objects[name].data.splines[0]
        for i, (c, hl, hr) in enumerate(pbase[name]):
            dz = d[g] if i < 2 else 0.0
            p = sp.bezier_points[i]
            p.co = c + Vector((0, 0, dz)); p.handle_left = hl + Vector((0, 0, dz)); p.handle_right = hr + Vector((0, 0, dz))
    info.data.body = (f't = {T[k]:4.2f} s\n'
                      f'body   z_s = {1000 * ZS[k]:+5.1f} mm\n'
                      f'wheel  z_u = {1000 * ZU[k]:+5.1f} mm\n'
                      f'road   z_r = {1000 * ZR[k]:+5.1f} mm')


# GPU device selection lives in the user preferences, not in the .blend file,
# so it must be set again in every new Blender process.
pref = bpy.context.preferences.addons['cycles'].preferences
for dev in ('OPTIX', 'CUDA'):
    try:
        pref.compute_device_type = dev; pref.get_devices()
        if any(d.type == dev for d in pref.devices):
            for d in pref.devices:
                d.use = (d.type == dev)
            scn.cycles.device = 'GPU'
            print('GPU', dev, [d.name for d in pref.devices if d.use])
            break
    except Exception:
        continue
else:
    raise SystemExit('no GPU device found')
scn.cycles.samples = SAMPLES
scn.cycles.adaptive_threshold = 0.01
scn.render.use_persistent_data = True
scn.render.image_settings.file_format = 'PNG'
for f in range(first, last + 1):
    scn.frame_set(f)
    pose(f)
    bpy.context.view_layer.update()
    scn.render.filepath = os.path.join(OUT, f'f{f:04d}.png')
    bpy.ops.render.render(write_still=True)
print('ANIM_DONE', CTRL)
