"""Project label anchors through the saved cameras (no rendering).
Run: blender -b rig_scene.blend -P project_anchors.py -- <dir>"""
import bpy, json, sys, os
from mathutils import Vector
from bpy_extras.object_utils import world_to_camera_view
D = sys.argv[sys.argv.index('--') + 1]
scn = bpy.context.scene; co = scn.camera; cam = co.data
BZ0, BZ1, CZ, WZ = 1.46, 1.62, 1.02, 0.625
ZT, ZB = CZ + 0.045, BZ0
SX, DX, AX, VX = -0.42, -0.12, 0.30, 0.53
VZ = ZT + 0.135

def shoot(tag, loc, tgt, lens, res, anchors):
    co.location = loc
    co.rotation_euler = (Vector(tgt) - Vector(loc)).to_track_quat('-Z', 'Y').to_euler()
    cam.lens = lens
    scn.render.resolution_x, scn.render.resolution_y = res
    bpy.context.view_layer.update()
    lab = {k: list(world_to_camera_view(scn, co, Vector(v))[:2]) for k, v in anchors.items()}
    json.dump(lab, open(os.path.join(D, f'rig_{tag}_labels.json'), 'w'), indent=1)

shoot('full', (2.65, -3.75, 1.95), (0.03, 0.0, 1.10), 60, (1800, 2250), {
    'rail': (-0.745, -0.022, 1.80),
    'ballast': (-0.40, -0.13, BZ1 + 0.05),
    'accel': (0.20, -0.075, BZ1 + 0.02),
    'body': (-0.50, -0.18, (BZ0 + BZ1) / 2),
    'susp': (SX - 0.06, -0.03, (ZT + ZB) / 2),
    'carrier': (-0.50, -0.08, CZ),
    'tyre': (-0.20, -0.08, WZ - 0.10),
    'road': (-0.22, -0.21, 0.31),
    'shaker': (-0.07, -0.03, 0.16),
})
shoot('close', (1.15, -1.75, 1.52), (0.06, 0.0, 1.24), 50, (2000, 1700), {
    'body': (-0.25, -0.18, BZ0 + 0.05),
    'lvdt': (-0.62, -0.118, 1.22),
    'spring': (SX - 0.07, -0.02, (ZT + ZB) / 2),
    'damper': (DX - 0.03, -0.02, ZT + 0.12),
    'carrier': (-0.25, -0.08, CZ - 0.02),
    'rod': (AX, -0.017, ZB - 0.07),
    'torque': (VX + 0.04, -0.05, VZ + 0.11),
    'hoses': (0.43, -0.01, ZT + 0.22),
    'actuator': (AX + 0.03, -0.05, ZT + 0.16),
    'ports': (AX + 0.08, -0.01, ZT + 0.05),
    'valve': (VX + 0.04, -0.06, VZ - 0.03),
})
print('PROJ_DONE')
