"""Photorealistic 3D illustration of the electro-hydraulic quarter-car test rig.

Run:  blender -b -P rig_scene.py -- <out_dir> [samples]
Builds the scene procedurally (no external assets), renders with Cycles and
writes rig_render.png plus rig_labels.json (2-D image coordinates of the
annotated parts, used by the LaTeX overlay in the paper).
"""
import bpy, bmesh, math, json, sys, os
from mathutils import Vector
from bpy_extras.object_utils import world_to_camera_view

argv = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
OUT = argv[0] if argv else os.path.dirname(os.path.abspath(__file__))
SAMPLES = int(argv[1]) if len(argv) > 1 else 384
RES = (1800, 2200)

bpy.ops.wm.read_factory_settings(use_empty=True)
scn = bpy.context.scene

# ------------------------------------------------------------------ materials
def mat(name, rgb, metal=0.0, rough=0.4, coat=0.0, bump=None, spec=0.5, aniso=0.0, rvar=0.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    b = nt.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value = (*rgb, 1)
    b.inputs['Metallic'].default_value = metal
    b.inputs['Roughness'].default_value = rough
    b.inputs['Coat Weight'].default_value = coat
    b.inputs['Coat Roughness'].default_value = 0.08
    if aniso:
        b.inputs['Anisotropic'].default_value = aniso
    if rvar:
        # subtle roughness variation (handling marks, uneven finish)
        nz = nt.nodes.new('ShaderNodeTexNoise')
        nz.inputs['Scale'].default_value = 14.0
        nz.inputs['Detail'].default_value = 6
        mr = nt.nodes.new('ShaderNodeMapRange')
        mr.inputs['To Min'].default_value = rough * (1 - rvar)
        mr.inputs['To Max'].default_value = rough * (1 + rvar)
        nt.links.new(nz.outputs['Fac'], mr.inputs['Value'])
        nt.links.new(mr.outputs['Result'], b.inputs['Roughness'])
    if bump:
        tex = nt.nodes.new('ShaderNodeTexNoise')
        tex.inputs['Scale'].default_value = bump[0]
        tex.inputs['Detail'].default_value = 8
        bn = nt.nodes.new('ShaderNodeBump')
        bn.inputs['Strength'].default_value = bump[1]
        bn.inputs['Distance'].default_value = 0.002
        nt.links.new(tex.outputs['Fac'], bn.inputs['Height'])
        nt.links.new(bn.outputs['Normal'], b.inputs['Normal'])
    return m

def tyre_mat():
    m = mat('rubber', (0.025, 0.025, 0.027), 0.0, 0.78, bump=(180, 0.25))
    nt = m.node_tree
    b = nt.nodes['Principled BSDF']
    # circumferential tread: wave texture driven by the angle around the axle (y)
    tc = nt.nodes.new('ShaderNodeTexCoord')
    sep = nt.nodes.new('ShaderNodeSeparateXYZ')
    nt.links.new(tc.outputs['Object'], sep.inputs['Vector'])
    at = nt.nodes.new('ShaderNodeMath'); at.operation = 'ARCTAN2'
    nt.links.new(sep.outputs['Z'], at.inputs[0]); nt.links.new(sep.outputs['X'], at.inputs[1])
    mul = nt.nodes.new('ShaderNodeMath'); mul.operation = 'MULTIPLY'; mul.inputs[1].default_value = 36.0
    nt.links.new(at.outputs[0], mul.inputs[0])
    sn = nt.nodes.new('ShaderNodeMath'); sn.operation = 'SINE'
    nt.links.new(mul.outputs[0], sn.inputs[0])
    # only on the running surface: |y| small and radius large
    ln = nt.nodes.new('ShaderNodeVectorMath'); ln.operation = 'LENGTH'
    cmb = nt.nodes.new('ShaderNodeCombineXYZ')
    nt.links.new(sep.outputs['X'], cmb.inputs['X']); nt.links.new(sep.outputs['Z'], cmb.inputs['Z'])
    nt.links.new(cmb.outputs['Vector'], ln.inputs[0])
    gt = nt.nodes.new('ShaderNodeMath'); gt.operation = 'GREATER_THAN'; gt.inputs[1].default_value = 0.296
    nt.links.new(ln.outputs['Value'], gt.inputs[0])
    m2 = nt.nodes.new('ShaderNodeMath'); m2.operation = 'MULTIPLY'
    nt.links.new(sn.outputs[0], m2.inputs[0]); nt.links.new(gt.outputs[0], m2.inputs[1])
    bn = nt.nodes.new('ShaderNodeBump'); bn.inputs['Strength'].default_value = 0.9; bn.inputs['Distance'].default_value = 0.01
    nt.links.new(m2.outputs[0], bn.inputs['Height'])
    old = [l for l in nt.links if l.to_socket == b.inputs['Normal']]
    if old:
        nb = old[0].from_node
        nt.links.new(nb.outputs['Normal'], bn.inputs['Normal'])
    nt.links.new(bn.outputs['Normal'], b.inputs['Normal'])
    return m

M = dict(
    body=mat('body_paint', (0.0, 0.13, 0.18), 0.25, 0.30, coat=0.8, rvar=0.08),
    carrier=mat('carrier_paint', (0.30, 0.40, 0.48), 0.1, 0.38, coat=0.4, rvar=0.08),
    alu=mat('aluminium', (0.86, 0.87, 0.89), 1.0, 0.26, bump=(400, 0.05), aniso=0.55, rvar=0.35),
    steel=mat('dark_steel', (0.07, 0.075, 0.08), 0.7, 0.42, rvar=0.4),
    chrome=mat('chrome', (0.96, 0.96, 0.97), 1.0, 0.06, rvar=0.5),
    zinc=mat('zinc_bolt', (0.72, 0.73, 0.75), 1.0, 0.32, rvar=0.3),
    spring=mat('spring_coat', (0.42, 0.025, 0.02), 0.0, 0.32, coat=0.7),
    act=mat('actuator_anod', (0.60, 0.13, 0.01), 0.35, 0.28, coat=0.6),
    blackp=mat('black_plastic', (0.02, 0.02, 0.022), 0.0, 0.45),
    hose=mat('hose', (0.015, 0.015, 0.017), 0.0, 0.55),
    valve_top=mat('valve_blue', (0.02, 0.18, 0.75), 0.8, 0.3),
    road=mat('road', (0.06, 0.06, 0.065), 0.0, 0.9, bump=(90, 0.6)),
    sensor=mat('sensor', (0.55, 0.04, 0.03), 0.0, 0.35, coat=0.5),
    brass=mat('brass', (0.92, 0.70, 0.35), 1.0, 0.25),
    rubber=tyre_mat(),
)

def assign(o, m):
    o.data.materials.clear(); o.data.materials.append(m)
    return o

def smooth(o, angle=35):
    try:
        o.data.shade_smooth()
    except Exception:
        pass
    mod = o.modifiers.new('ws', 'WEIGHTED_NORMAL') if False else None
    o.modifiers.new('as', 'EDGE_SPLIT').split_angle = math.radians(angle)

def box(name, c, size, m, bevel=0.006):
    bpy.ops.mesh.primitive_cube_add(location=c)
    o = bpy.context.object; o.name = name
    o.scale = (size[0] / 2, size[1] / 2, size[2] / 2)
    bpy.ops.object.transform_apply(scale=True)
    if bevel:
        bv = o.modifiers.new('bv', 'BEVEL'); bv.width = bevel; bv.segments = 3; bv.limit_method = 'ANGLE'
    smooth(o)
    return assign(o, m)

def cyl(name, c, r, h, m, axis='Z', verts=64, bevel=0.002):
    rot = {'Z': (0, 0, 0), 'Y': (math.pi / 2, 0, 0), 'X': (0, math.pi / 2, 0)}[axis]
    bpy.ops.mesh.primitive_cylinder_add(vertices=verts, radius=r, depth=h, location=c, rotation=rot)
    o = bpy.context.object; o.name = name
    if bevel:
        bv = o.modifiers.new('bv', 'BEVEL'); bv.width = bevel; bv.segments = 2; bv.limit_method = 'ANGLE'
    smooth(o, 30)
    return assign(o, m)

def tube_curve(name, pts, r, m, closed=False, res=24):
    cu = bpy.data.curves.new(name, 'CURVE'); cu.dimensions = '3D'
    cu.bevel_depth = r; cu.bevel_resolution = 6; cu.resolution_u = res; cu.use_fill_caps = True
    sp = cu.splines.new('BEZIER'); sp.bezier_points.add(len(pts) - 1)
    for p, q in zip(sp.bezier_points, pts):
        p.co = q; p.handle_left_type = p.handle_right_type = 'AUTO'
    o = bpy.data.objects.new(name, cu); scn.collection.objects.link(o)
    cu.materials.append(m)
    return o

def helix(name, x, y, z0, z1, R, wire, turns, m):
    cu = bpy.data.curves.new(name, 'CURVE'); cu.dimensions = '3D'
    cu.bevel_depth = wire; cu.bevel_resolution = 8; cu.use_fill_caps = True
    sp = cu.splines.new('POLY')
    n = int(turns * 72)
    pts = []
    dead = 0.9  # closed (ground) end turns
    for i in range(n + 1):
        th = 2 * math.pi * turns * i / n
        s = i / n
        # pitch profile: flat close-wound ends, uniform in the middle
        a = 2 * math.pi * dead
        T = 2 * math.pi * turns
        if th < a:
            h = 2 * wire * th / a
        elif th > T - a:
            h = (z1 - z0) - 2 * wire * (T - th) / a
        else:
            h = 2 * wire + (z1 - z0 - 4 * wire) * (th - a) / (T - 2 * a)
        pts.append((x + R * math.cos(th), y + R * math.sin(th), z0 + wire + h * (z1 - z0 - 2 * wire) / (z1 - z0)))
    sp.points.add(len(pts) - 1)
    for p, q in zip(sp.points, pts):
        p.co = (*q, 1)
    o = bpy.data.objects.new(name, cu); scn.collection.objects.link(o)
    cu.materials.append(m)
    return o

def extrusion(name, c, length, axis, m, a=0.045, s=0.0055, d=0.010, lip=0.003):
    """80/20-style aluminium profile with a T-slot in the middle of each face."""
    pts = []
    for k in range(4):  # side k: from corner k to corner k+1 (CCW)
        ang = math.pi / 4 + k * math.pi / 2
        c0 = Vector((math.sqrt(2) * a * math.cos(ang), math.sqrt(2) * a * math.sin(ang), 0))
        ang1 = ang + math.pi / 2
        c1 = Vector((math.sqrt(2) * a * math.cos(ang1), math.sqrt(2) * a * math.sin(ang1), 0))
        t = (c1 - c0).normalized(); n = Vector((-t.y, t.x, 0))  # inward normal
        mid = (c0 + c1) / 2
        pts += [c0, mid - t * s, mid - t * s + n * lip, mid - t * (s + 0.004) + n * lip,
                mid - t * (s + 0.004) + n * d, mid + t * (s + 0.004) + n * d,
                mid + t * (s + 0.004) + n * lip, mid + t * s + n * lip, mid + t * s]
    bm = bmesh.new()
    vs = [bm.verts.new((p.x, p.y, -length / 2)) for p in pts]
    f = bm.faces.new(vs)
    ext = bmesh.ops.extrude_face_region(bm, geom=[f])
    for v in [e for e in ext['geom'] if isinstance(e, bmesh.types.BMVert)]:
        v.co.z += length
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    o = bpy.data.objects.new(name, me); scn.collection.objects.link(o)
    o.location = c
    o.rotation_euler = {'Z': (0, 0, 0), 'X': (0, math.pi / 2, 0), 'Y': (math.pi / 2, 0, 0)}[axis]
    bv = o.modifiers.new('bv', 'BEVEL'); bv.width = 0.0012; bv.segments = 2; bv.limit_method = 'ANGLE'
    me.shade_smooth(); o.modifiers.new('es', 'EDGE_SPLIT').split_angle = math.radians(30)
    return assign(o, m)

def bolt(c, axis='-Y', r=0.0075, m=None):
    """Hex socket-head-like bolt with washer, facing along axis."""
    rot = {'-Y': (math.pi / 2, 0, 0), 'Y': (math.pi / 2, 0, 0), 'Z': (0, 0, 0), 'X': (0, math.pi / 2, 0), '-X': (0, math.pi / 2, 0)}[axis]
    sg = -1 if axis.startswith('-') else 1
    ax = Vector({'Y': (0, 1, 0), 'Z': (0, 0, 1), 'X': (1, 0, 0)}[axis[-1]]) * sg
    bpy.ops.mesh.primitive_cylinder_add(vertices=32, radius=r * 1.45, depth=r * 0.25, location=Vector(c) + ax * r * 0.12, rotation=rot)
    w = bpy.context.object; smooth(w, 40); assign(w, m or M['zinc'])
    bpy.ops.mesh.primitive_cylinder_add(vertices=6, radius=r, depth=r * 0.8, location=Vector(c) + ax * r * 0.65, rotation=rot)
    h = bpy.context.object
    bv = h.modifiers.new('bv', 'BEVEL'); bv.width = r * 0.12; bv.segments = 2; bv.limit_method = 'ANGLE'
    smooth(h, 40); assign(h, m or M['zinc'])

def lathe_tyre(name, c, Ro=0.31, Rr=0.165, w=0.17, flat_z=None):
    """Tyre built by revolving a section with three circumferential grooves; the
    bottom is flattened onto the road to give a realistic contact patch."""
    hw = w / 2
    prof = [(Rr, -hw + 0.012), (Rr + 0.02, -hw - 0.004)]
    for i in range(1, 9):  # bulged sidewall
        t = i / 9; r = Rr + 0.02 + (Ro - 0.035 - Rr - 0.02) * t
        prof.append((r, -hw - 0.004 - 0.010 * math.sin(math.pi * t)))
    for i in range(0, 7):  # rounded shoulder
        a = (math.pi / 2) * i / 6
        prof.append((Ro - 0.035 + 0.035 * math.sin(a), -hw + 0.03 - 0.034 * math.cos(a)))
    # tread with grooves at y = -0.045, 0, +0.045
    ys = [-hw + 0.03]
    tread = []
    for g in (-0.045, 0.0, 0.045):
        tread += [(Ro, g - 0.006), (Ro - 0.009, g - 0.0045), (Ro - 0.009, g + 0.0045), (Ro, g + 0.006)]
    prof += tread
    for i in range(0, 7):
        a = (math.pi / 2) * (6 - i) / 6
        prof.append((Ro - 0.035 + 0.035 * math.sin(a), hw - 0.03 + 0.034 * math.cos(a)))
    for i in range(8, 0, -1):
        t = i / 9; r = Rr + 0.02 + (Ro - 0.035 - Rr - 0.02) * t
        prof.append((r, hw + 0.004 + 0.010 * math.sin(math.pi * t)))
    prof += [(Rr + 0.02, hw + 0.004), (Rr, hw - 0.012)]
    bm = bmesh.new()
    vs = [bm.verts.new((r, y, 0)) for r, y in prof]
    es = [bm.edges.new((vs[i], vs[i + 1])) for i in range(len(vs) - 1)]
    bmesh.ops.spin(bm, geom=vs + es, cent=(0, 0, 0), axis=(0, 1, 0), angle=2 * math.pi, steps=256, use_duplicate=False)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    if flat_z is not None:
        zf = flat_z - c[2]
        for v in bm.verts:
            if v.co.z < zf:
                # flatten the contact patch and let the sidewall bulge slightly
                dz = zf - v.co.z
                v.co.z = zf
                v.co.y *= 1 + 0.6 * dz / 0.01 * 0.02
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    o = bpy.data.objects.new(name, me); scn.collection.objects.link(o)
    o.location = c; me.shade_smooth()
    o.modifiers.new('es', 'EDGE_SPLIT').split_angle = math.radians(50)
    return assign(o, M['rubber'])

# ------------------------------------------------------------------ geometry
Y0 = 0.0
# studio cyclorama
bpy.ops.mesh.primitive_plane_add(size=1, location=(0, 0, 0))
cyc = bpy.context.object; cyc.name = 'cyclorama'
bm = bmesh.new(); bm.from_mesh(cyc.data); bm.clear()
W, D, H, Rc = 40, 12, 14, 3.0
rows = []
prof = []
for i in range(25):
    prof.append((-D / 2 + (D - Rc) * i / 24, 0.0))
for i in range(1, 25):
    a = (math.pi / 2) * i / 24
    prof.append((D / 2 - Rc + Rc * math.sin(a), Rc - Rc * math.cos(a)))
for i in range(1, 12):
    prof.append((D / 2, Rc + (H - Rc) * i / 11))
for xi in (-W / 2, W / 2):
    rows.append([bm.verts.new((xi, py, pz)) for py, pz in prof])
for j in range(len(prof) - 1):
    bm.faces.new((rows[0][j], rows[1][j], rows[1][j + 1], rows[0][j + 1]))
bm.to_mesh(cyc.data); bm.free()
cyc.location = (0, -2.0, 0); cyc.data.shade_smooth()
assign(cyc, mat('backdrop', (0.80, 0.81, 0.83), 0.0, 0.55, rvar=0.25))

# base and frame
box('base', (0, 0, 0.035), (1.85, 0.95, 0.07), M['steel'], 0.01)
for sx in (-1, 1):
    extrusion(f'column{sx}', (sx * 0.80, 0, 1.09), 1.97, 'Z', M['alu'])
    box(f'rail{sx}', (sx * 0.745, -0.0, 1.10), (0.02, 0.045, 1.9), M['chrome'], 0.002)
    for zr in (0.30, 0.75, 1.25, 1.75, 1.98):
        bolt((sx * 0.745, -0.0226, zr), '-Y', 0.0045, M['steel'])
    box(f'foot{sx}', (sx * 0.80, 0, 0.09), (0.22, 0.24, 0.04), M['alu'], 0.006)
    for fx in (-0.08, 0.08):
        for fy in (-0.09, 0.09):
            bolt((sx * 0.80 + fx, fy, 0.11), 'Z', 0.008)
    # corner gussets column / top beam
    box(f'gusset{sx}', (sx * 0.72, -0.046, 2.03), (0.07, 0.006, 0.07), M['alu'], 0.002)
    for gx, gz in ((0.705, 2.045), (0.735, 2.015)):
        bolt((sx * gx, -0.049, gz), '-Y', 0.005)
extrusion('topbeam', (0, 0, 2.12), 1.69, 'X', M['alu'])
for sx in (-1, 1):
    box(f'endcap{sx}', (sx * 0.8455, 0, 2.12), (0.003, 0.09, 0.09), M['blackp'], 0.001)
    box(f'colcap{sx}', (sx * 0.80, 0, 2.0755), (0.09, 0.09, 0.003), M['blackp'], 0.001)
for bx in (-0.85, 0.85):
    for by in (-0.40, 0.40):
        bolt((bx * 0.62, by, 0.07), 'Z', 0.009)

# road shaker (road input z_r)
cyl('shaker_flange', (0, 0, 0.08), 0.11, 0.02, M['steel'], bevel=0.003)
for k in range(6):
    a = 2 * math.pi * k / 6 + 0.3
    bolt((0.092 * math.cos(a), 0.092 * math.sin(a), 0.09), 'Z', 0.006)
cyl('shaker_barrel', (0, 0, 0.17), 0.075, 0.16, M['act'], bevel=0.004)
cyl('shaker_cap', (0, 0, 0.255), 0.08, 0.02, M['alu'], bevel=0.003)
cyl('shaker_rod', (0, 0, 0.285), 0.03, 0.04, M['chrome'])
road = box('road_plate', (0, 0, 0.31), (0.56, 0.42, 0.03), M['road'], 0.004)
for rx in (-0.25, 0.25):
    for ry in (-0.18, 0.18):
        bolt((rx, ry, 0.325), 'Z', 0.007)

# wheel: tyre, rim, hub, axle  (wheel centre z = 0.625, tyre radius 0.31, 1 cm static deflection)
WZ = 0.625
tyre = lathe_tyre('tyre', (0, 0, WZ))

def tyre_contact(tyre, plate, half=0.015, bulge=1.5):
    """Geometry nodes: the tyre flattens on the road plate wherever it would
    penetrate it, and the sidewalls bulge in proportion; works when animated."""
    ng = bpy.data.node_groups.new('tyre_contact', 'GeometryNodeTree')
    ng.interface.new_socket('Geometry', in_out='INPUT', socket_type='NodeSocketGeometry')
    ng.interface.new_socket('Geometry', in_out='OUTPUT', socket_type='NodeSocketGeometry')
    N, L = ng.nodes, ng.links
    gi = N.new('NodeGroupInput'); go = N.new('NodeGroupOutput')
    sp = N.new('GeometryNodeSetPosition'); pos = N.new('GeometryNodeInputPosition')
    sep = N.new('ShaderNodeSeparateXYZ'); comb = N.new('ShaderNodeCombineXYZ')
    oi_r = N.new('GeometryNodeObjectInfo'); oi_r.inputs['Object'].default_value = plate
    so = N.new('GeometryNodeSelfObject'); oi_s = N.new('GeometryNodeObjectInfo')
    L.new(so.outputs[0], oi_s.inputs['Object'])
    sr = N.new('ShaderNodeSeparateXYZ'); ss = N.new('ShaderNodeSeparateXYZ')
    L.new(oi_r.outputs['Location'], sr.inputs[0]); L.new(oi_s.outputs['Location'], ss.inputs[0])
    def op(o, a, b):
        n = N.new('ShaderNodeMath'); n.operation = o
        for i, v in enumerate((a, b)):
            if isinstance(v, (int, float)):
                n.inputs[i].default_value = v
            else:
                L.new(v, n.inputs[i])
        return n.outputs[0]
    k = op('SUBTRACT', op('ADD', sr.outputs['Z'], half), ss.outputs['Z'])  # plate top in tyre space
    L.new(pos.outputs[0], sep.inputs[0])
    dz = op('MAXIMUM', op('SUBTRACT', k, sep.outputs['Z']), 0.0)
    L.new(sep.outputs['X'], comb.inputs['X'])
    L.new(op('MULTIPLY', sep.outputs['Y'], op('ADD', 1.0, op('MULTIPLY', dz, bulge))), comb.inputs['Y'])
    L.new(op('MAXIMUM', sep.outputs['Z'], k), comb.inputs['Z'])
    L.new(gi.outputs[0], sp.inputs['Geometry']); L.new(comb.outputs[0], sp.inputs['Position'])
    L.new(sp.outputs['Geometry'], go.inputs[0])
    md = tyre.modifiers.new('contact', 'NODES'); md.node_group = ng
    tyre.modifiers.move(len(tyre.modifiers) - 1, 0)

tyre_contact(tyre, road)
cyl('rim', (0, 0, WZ), 0.165, 0.17, M['alu'], 'Y', 96, 0.006)
for sy in (-1, 1):
    cyl(f'rim_lip{sy}', (0, sy * 0.083, WZ), 0.178, 0.012, M['alu'], 'Y', 96, 0.004)
cyl('rim_face', (0, -0.086, WZ), 0.135, 0.008, M['steel'], 'Y', 96, 0.002)
cyl('hub', (0, -0.092, WZ), 0.05, 0.02, M['alu'], 'Y', 48, 0.004)
for k in range(5):
    a = 2 * math.pi * k / 5
    cyl(f'lug{k}', (0.085 * math.cos(a), -0.097, WZ + 0.085 * math.sin(a)), 0.011, 0.014, M['chrome'], 'Y', 24, 0.001)
cyl('axle', (0, 0, WZ), 0.022, 0.34, M['chrome'], 'Y')

# unsprung carrier (m_u): fork + cross-beam guided on the rails
CZ = 1.02
box('carrier_beam', (0, 0, CZ), (1.40, 0.16, 0.09), M['carrier'], 0.008)
for sy in (1,):
    box(f'fork{sy}', (0, sy * 0.13, (CZ + WZ) / 2), (0.08, 0.035, CZ - WZ + 0.06), M['carrier'], 0.006)
for sx in (-1, 1):
    box(f'carrier_bearing{sx}', (sx * 0.71, 0, CZ), (0.10, 0.12, 0.13), M['blackp'], 0.008)

# sprung body (m_s) guided on the rails
BZ0, BZ1 = 1.46, 1.62
body = box('body', (0, 0, (BZ0 + BZ1) / 2), (1.30, 0.36, BZ1 - BZ0), M['body'], 0.012)
for sx in (-1, 1):
    box(f'body_bearing{sx}', (sx * 0.71, 0, (BZ0 + BZ1) / 2), (0.10, 0.14, 0.18), M['blackp'], 0.008)
# ballast plates on the body
for i, dz in enumerate((0.03, 0.065)):
    box(f'ballast{i}', (-0.28, 0, BZ1 + dz - 0.012), (0.42, 0.26, 0.03), M['steel'], 0.004)
for bx in (-0.46, -0.10):
    for by in (-0.10, 0.10):
        bolt((bx, by, BZ1 + 0.068), 'Z', 0.009)
# fasteners on the front faces of body, carrier and the linear bearings
for sx in (-1, 1):
    for bz in (-0.05, 0.05):
        bolt((sx * 0.71 + 0.03, -0.0705, (BZ0 + BZ1) / 2 + bz), '-Y', 0.006)
        bolt((sx * 0.71 - 0.03, -0.0705, (BZ0 + BZ1) / 2 + bz), '-Y', 0.006)
    for bz in (-0.035, 0.035):
        bolt((sx * 0.71 + 0.03, -0.0605, CZ + bz), '-Y', 0.0055)
        bolt((sx * 0.71 - 0.03, -0.0605, CZ + bz), '-Y', 0.0055)
    bolt((sx * 0.60, -0.1805, (BZ0 + BZ1) / 2), '-Y', 0.008)
    bolt((sx * 0.60, -0.0805, CZ), '-Y', 0.007)

ZT, ZB = CZ + 0.045, BZ0  # suspension between carrier top and body bottom
# coil spring k_s with seats (left)
SX = -0.42
cyl('seat_low', (SX, 0, ZT + 0.006), 0.085, 0.012, M['alu'])
cyl('seat_up', (SX, 0, ZB - 0.006), 0.085, 0.012, M['alu'])
helix('spring', SX, 0, ZT + 0.012, ZB - 0.012, 0.065, 0.0115, 7.5, M['spring'])
cyl('spring_guide', (SX, 0, (ZT + ZB) / 2), 0.018, ZB - ZT - 0.03, M['chrome'])

# passive damper b_s (centre)
DX = -0.12
cyl('damper_body', (DX, 0, ZT + 0.12), 0.034, 0.24, M['blackp'], bevel=0.004)
cyl('damper_cap', (DX, 0, ZT + 0.245), 0.036, 0.012, M['alu'])
cyl('damper_rod', (DX, 0, (ZT + 0.25 + ZB) / 2), 0.011, ZB - ZT - 0.25, M['chrome'])
cyl('damper_eye_low', (DX, 0, ZT + 0.006), 0.045, 0.012, M['alu'])
cyl('damper_eye_up', (DX, 0, ZB - 0.006), 0.04, 0.012, M['alu'])

# hydraulic actuator F = A P_L (right) with servo-valve and hoses
AX = 0.30
cyl('act_barrel', (AX, 0, ZT + 0.135), 0.055, 0.25, M['act'], bevel=0.004)
cyl('act_cap_low', (AX, 0, ZT + 0.012), 0.062, 0.024, M['alu'])
cyl('act_cap_up', (AX, 0, ZT + 0.265), 0.062, 0.024, M['alu'])
cyl('act_rod', (AX, 0, (ZT + 0.277 + ZB) / 2), 0.017, ZB - ZT - 0.277, M['chrome'])
for zp in (ZT + 0.05, ZT + 0.22):
    cyl(f'port{zp:.2f}', (AX + 0.065, 0, zp), 0.014, 0.03, M['brass'], 'X')
VX, VZ = 0.53, ZT + 0.135
box('valve_body', (VX, 0, VZ), (0.11, 0.12, 0.16), M['alu'], 0.006)
box('valve_manifold', (VX, 0, (ZT + VZ - 0.08) / 2), (0.13, 0.14, VZ - 0.08 - ZT), M['steel'], 0.005)
for bx in (-0.045, 0.045):
    cyl(f'mbolt{bx}', (VX + bx, -0.072, VZ - 0.11), 0.007, 0.006, M['chrome'], 'Y', 16, 0.001)
box('valve_motor', (VX, 0, VZ + 0.11), (0.09, 0.10, 0.07), M['valve_top'], 0.008)
cyl('valve_conn', (VX, 0, VZ + 0.16), 0.016, 0.04, M['blackp'])
tube_curve('hose_a', [(AX + 0.08, 0, ZT + 0.05), (AX + 0.125, -0.012, ZT + 0.06), (VX - 0.055, 0, VZ - 0.05)], 0.009, M['hose'])
tube_curve('hose_b', [(AX + 0.08, 0, ZT + 0.22), (AX + 0.125, -0.012, ZT + 0.21), (VX - 0.055, 0, VZ + 0.05)], 0.009, M['hose'])
# supply / return lines to the power unit (off frame, behind)
tube_curve('hose_P', [(VX + 0.03, 0.06, VZ - 0.08), (VX + 0.05, 0.12, VZ - 0.45), (0.95, 0.35, 0.10), (1.6, 0.8, 0.012)], 0.011, M['hose'])
tube_curve('hose_T', [(VX - 0.02, 0.06, VZ - 0.08), (VX - 0.03, 0.16, VZ - 0.5), (0.85, 0.42, 0.10), (1.4, 0.95, 0.012)], 0.011, M['hose'])
# hex fittings at every hose end
for (fx, fz) in ((AX + 0.083, ZT + 0.05), (AX + 0.083, ZT + 0.22), (VX - 0.058, VZ - 0.05), (VX - 0.058, VZ + 0.05)):
    bpy.ops.mesh.primitive_cylinder_add(vertices=6, radius=0.015, depth=0.016, location=(fx, 0, fz), rotation=(0, math.pi / 2, 0))
    o = bpy.context.object; bv = o.modifiers.new('bv', 'BEVEL'); bv.width = 0.0015; bv.segments = 2; bv.limit_method = 'ANGLE'
    smooth(o, 40); assign(o, M['brass'])
for hx in (VX + 0.03, VX - 0.02):
    cyl(f'fit_ps{hx:.2f}', (hx, 0.075, VZ - 0.085), 0.016, 0.03, M['brass'], 'Y', 6, 0.0015)
tube_curve('valve_cable', [(VX, 0, VZ + 0.18), (VX + 0.02, 0, VZ + 0.32), (0.62, 0.1, 1.95), (0.70, 0.05, 2.07)], 0.004, M['blackp'])

# sensors: accelerometer on body, displacement sensor on carrier
box('accel', (0.20, -0.05, BZ1 + 0.02), (0.05, 0.05, 0.04), M['sensor'], 0.004)
tube_curve('accel_cable', [(0.20, -0.025, BZ1 + 0.03), (0.30, 0.05, BZ1 + 0.08), (0.62, 0.05, 1.98), (0.70, 0.0, 2.07)], 0.0035, M['blackp'])
box('lvdt_body', (-0.62, -0.10, 1.25), (0.035, 0.035, 0.26), M['alu'], 0.003)
cyl('lvdt_rod', (-0.62, -0.10, 1.42), 0.006, 0.09, M['chrome'])

# ------------------------------------------------------------------ lights and world
def area(name, loc, size, power, color, target=(0, 0, 1.0), shape='RECTANGLE', sy=None):
    L = bpy.data.lights.new(name, 'AREA'); L.energy = power; L.color = color
    L.shape = shape; L.size = size; L.size_y = sy or size
    o = bpy.data.objects.new(name, L); scn.collection.objects.link(o)
    o.location = loc
    d = Vector(target) - Vector(loc)
    o.rotation_euler = d.to_track_quat('-Z', 'Y').to_euler()
    return o

area('key', (-2.6, -3.0, 3.6), 2.2, 780, (1.0, 0.95, 0.88), sy=1.6)
area('fill', (3.4, -2.2, 1.6), 3.0, 200, (0.86, 0.92, 1.0))
area('rim', (0.6, 2.6, 3.8), 1.6, 650, (0.92, 0.96, 1.0))
area('top', (0, -0.6, 4.2), 2.5, 140, (1.0, 1.0, 1.0))
# large soft strip boxes: invisible to the camera, but they give the chrome and
# brushed aluminium the long highlights seen in studio product photography
for nm, loc, tgt in (('strip_L', (-3.2, -1.2, 1.4), (0, 0, 1.1)), ('strip_R', (3.0, -0.4, 1.6), (0, 0, 1.1))):
    s = area(nm, loc, 0.5, 260, (1.0, 0.98, 0.95), target=tgt, sy=3.6)
    s.data.cycles.is_caustics_light = False
w = bpy.data.worlds.new('world'); scn.world = w; w.use_nodes = True
bg = w.node_tree.nodes['Background']; bg.inputs['Color'].default_value = (0.62, 0.64, 0.68, 1); bg.inputs['Strength'].default_value = 0.22

# ------------------------------------------------------------------ camera
cam = bpy.data.cameras.new('cam'); cam.lens = 62; cam.sensor_width = 36
co = bpy.data.objects.new('cam', cam); scn.collection.objects.link(co); scn.camera = co
co.location = (2.75, -3.85, 1.85)
tgt = Vector((0.02, 0.0, 1.06))
co.rotation_euler = (tgt - co.location).to_track_quat('-Z', 'Y').to_euler()
cam.dof.use_dof = True; cam.dof.focus_distance = (tgt - co.location).length; cam.dof.aperture_fstop = 11

# ------------------------------------------------------------------ render
scn.render.engine = 'CYCLES'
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
scn.cycles.samples = SAMPLES
scn.cycles.use_adaptive_sampling = True
scn.cycles.adaptive_threshold = 0.006
scn.cycles.use_denoising = True
scn.cycles.denoiser = 'OPENIMAGEDENOISE'
try:
    scn.cycles.denoising_use_gpu = True
except Exception:
    pass
scn.cycles.max_bounces = 12
scn.cycles.glossy_bounces = 8
scn.render.resolution_x, scn.render.resolution_y = RES
scn.render.resolution_percentage = int(argv[2]) if len(argv) > 2 else 100
scn.view_settings.view_transform = 'AgX'
try:
    scn.view_settings.look = 'AgX - Punchy'
except Exception:
    pass
scn.render.film_transparent = False
scn.render.image_settings.file_format = 'PNG'

def shoot(tag, loc, tgt, lens, res, fstop, anchors):
    co.location = loc
    tv = Vector(tgt)
    co.rotation_euler = (tv - co.location).to_track_quat('-Z', 'Y').to_euler()
    cam.lens = lens
    cam.dof.focus_distance = (tv - co.location).length; cam.dof.aperture_fstop = fstop
    scn.render.resolution_x, scn.render.resolution_y = res
    bpy.context.view_layer.update()
    lab = {k: list(world_to_camera_view(scn, co, Vector(v))[:2]) for k, v in anchors.items()}
    with open(os.path.join(OUT, f'rig_{tag}_labels.json'), 'w') as f:
        json.dump(lab, f, indent=1)
    scn.render.filepath = os.path.join(OUT, f'rig_{tag}.png')
    bpy.ops.render.render(write_still=True)
    print('RENDER_DONE', scn.render.filepath)

full = {
    'body': (0.50, -0.18, (BZ0 + BZ1) / 2),
    'carrier': (0.50, -0.08, CZ),
    'tyre': (-0.20, -0.08, WZ - 0.10),
    'road': (-0.22, -0.21, 0.31),
    'shaker': (0.0, -0.075, 0.18),
    'rail': (-0.745, -0.022, 1.85),
    'accel': (0.20, -0.075, BZ1 + 0.02),
    'ballast': (-0.40, -0.13, BZ1 + 0.05),
    'hoseP': (0.95, 0.35, 0.10),
    'susp': (-0.10, -0.1, (ZT + ZB) / 2),
}
close = {
    'body': (-0.05, -0.18, BZ0 + 0.05),
    'carrier': (0.05, -0.08, CZ - 0.02),
    'spring': (SX - 0.07, -0.02, (ZT + ZB) / 2),
    'damper': (DX, -0.034, ZT + 0.12),
    'rod': (AX, -0.017, ZB - 0.07),
    'actuator': (AX, -0.055, ZT + 0.16),
    'hoses': (0.43, -0.01, ZT + 0.22),
    'valve': (VX + 0.04, -0.06, VZ - 0.03),
    'torque': (VX + 0.04, -0.05, VZ + 0.11),
    'lvdt': (-0.62, -0.118, 1.22),
    'ports': (AX + 0.08, -0.01, ZT + 0.05),
}
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, 'rig_scene.blend'))
which = argv[3] if len(argv) > 3 else 'both'
if which in ('both', 'full'):
    shoot('full', (2.65, -3.75, 1.95), (0.03, 0.0, 1.10), 60, (1800, 2250), 11, full)
if which in ('both', 'close'):
    shoot('close', (1.15, -1.75, 1.52), (0.06, 0.0, 1.24), 50, (2000, 1700), 5.6, close)
