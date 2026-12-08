"""
Optimus AMR model, measured from the SolidWorks views in O1_design/Images.

  blender --background --factory-startup --python tools/blender/make_robot.py

Writes public/models/robot.glb (ROS axes: x forward, y left, z up, origin on the
floor) and robot.blend beside this script. Each mesh carries two custom
properties the web app reads: "part" (which card it belongs to) and "explode"
(offset in the "Look inside" view). The electronics inside the body are not in
the CAD views, so their positions are illustrative.
"""

import math
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1] / 'public' / 'models'

LENGTH, WIDTH, HEIGHT = 0.600, 0.400, 0.300
FLOOR = 0.092            # underside of the body above the ground
SEAM = 0.100             # seam between lower and upper shell
WHEEL_R, WHEEL_W, WHEEL_Y = 0.085, 0.058, 0.160
LIDAR_X = 0.228
TOP = FLOOR + HEIGHT


def colour(code):
    def linear(c):
        return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4
    return tuple(linear(((code >> s) & 255) / 255) for s in (16, 8, 0)) + (1.0,)


def material(name, code, metal=0.5, rough=0.4):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    shader = mat.node_tree.nodes['Principled BSDF']
    shader.inputs['Base Color'].default_value = colour(code)
    shader.inputs['Metallic'].default_value = metal
    shader.inputs['Roughness'].default_value = rough
    return mat


bpy.ops.wm.read_factory_settings(use_empty=True)
RED = material('red', 0xc8142a)
BLUE = material('blue', 0x1b45b8)
SILVER = material('silver', 0xcfd6e4, 0.8, 0.3)
GREY = material('grey', 0x7f8694, 0.7, 0.4)
DARK = material('dark', 0x1a1e2b, 0.3, 0.55)
RUBBER = material('rubber', 0x15161c, 0.0, 0.9)
NAVY = material('navy', 0x101250, 0.2, 0.5)
GLOW = material('window', 0x4fd8ff, 0.2, 0.2)
BOARD = material('board', 0x1e8f52, 0.2, 0.6)
PURPLE = material('sensor', 0x7b2ff7, 0.2, 0.6)
CELL = material('cell', 0x39465f, 0.3, 0.6)


def empty(name, location):
    obj = bpy.data.objects.new(name, None)
    obj.location = location
    bpy.context.collection.objects.link(obj)
    return obj


def finish(bm, name, location, mat, part, explode=(0, 0, 0), parent=None, bevel=0.0):
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    mesh.materials.append(mat)
    obj = bpy.data.objects.new(name, mesh)
    obj.location = location
    obj['part'] = part
    obj['explode'] = list(explode)
    bpy.context.collection.objects.link(obj)
    if parent:
        obj.parent = parent
    if bevel:
        mod = obj.modifiers.new('bevel', 'BEVEL')
        mod.width, mod.segments, mod.limit_method = bevel, 3, 'ANGLE'
    return obj


def box(name, size, location, mat, part, **kw):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0, matrix=Matrix.Diagonal((*size, 1.0)))
    return finish(bm, name, location, mat, part, **kw)


def cylinder(name, radius, depth, location, mat, part, axis='Z', segments=40, **kw):
    turn = {'X': Matrix.Rotation(math.pi / 2, 4, 'Y'),
            'Y': Matrix.Rotation(math.pi / 2, 4, 'X'),
            'Z': Matrix.Identity(4)}[axis]
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=segments, radius1=radius,
                          radius2=radius, depth=depth, matrix=turn)
    return finish(bm, name, location, mat, part, **kw)


def cut(target, size, centre):
    """Remove a box-shaped pocket from a body shell."""
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0, matrix=Matrix.Diagonal((*size, 1.0)))
    mesh = bpy.data.meshes.new('cutter')
    bm.to_mesh(mesh)
    bm.free()
    cutter = bpy.data.objects.new('cutter', mesh)
    cutter.location = centre
    bpy.context.collection.objects.link(cutter)
    mod = target.modifiers.new('pocket', 'BOOLEAN')
    mod.object, mod.operation, mod.solver = cutter, 'DIFFERENCE', 'EXACT'
    # the pocket has to be cut before the edges are rounded
    target.modifiers.move(len(target.modifiers) - 1, 0)
    bpy.context.view_layer.objects.active = target
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(cutter)


# ---- body: lower shell, upper shell with the sunken storage tray
lower = box('lower', (LENGTH, WIDTH, SEAM - 0.002), (0, 0, FLOOR + (SEAM - 0.002) / 2),
            BLUE, 'body', bevel=0.010)
for side in (1, -1):   # wheel wells
    cut(lower, (0.180, 0.066, 0.200), (0, side * WHEEL_Y, FLOOR))

upper_h = HEIGHT - SEAM
upper = box('upper', (LENGTH, WIDTH, upper_h), (0, 0, FLOOR + SEAM + upper_h / 2),
            RED, 'body', explode=(0, 0, 0.28), bevel=0.010)
TRAY_X, TRAY_L, TRAY_W, TRAY_D = -0.080, 0.420, 0.370, 0.150
cut(upper, (TRAY_L - 0.036, TRAY_W - 0.036, TRAY_D * 2), (TRAY_X, 0, TOP))
box('tray_floor', (TRAY_L - 0.040, TRAY_W - 0.040, 0.004), (TRAY_X, 0, TOP - TRAY_D + 0.002),
    DARK, 'body', explode=(0, 0, 0.28))
for sx, sy, px, py in ((TRAY_L, 0.020, 0, TRAY_W / 2 - 0.010), (TRAY_L, 0.020, 0, -TRAY_W / 2 + 0.010),
                       (0.020, TRAY_W - 0.040, TRAY_L / 2 - 0.010, 0),
                       (0.020, TRAY_W - 0.040, -TRAY_L / 2 + 0.010, 0)):
    box('rim', (sx, sy, 0.012), (TRAY_X + px, py, TOP + 0.001), SILVER, 'body',
        explode=(0, 0, 0.28), bevel=0.005)

# silver line along the seam, and the small sensor ports on all four faces
for side in (1, -1):
    box('trim_side', (LENGTH - 0.020, 0.003, 0.006), (0, side * WIDTH / 2, FLOOR + SEAM),
        SILVER, 'body', explode=(0, 0, 0.28))
    box('trim_end', (0.003, WIDTH - 0.020, 0.006), (side * LENGTH / 2, 0, FLOOR + SEAM),
        SILVER, 'body', explode=(0, 0, 0.28))
    box('port_side', (0.027, 0.003, 0.014), (0, side * WIDTH / 2, FLOOR + 0.111),
        DARK, 'body', explode=(0, 0, 0.28))
    box('port_end', (0.003, 0.027, 0.014), (side * LENGTH / 2, 0, FLOOR + 0.111),
        DARK, 'body', explode=(0, 0, 0.28))

# ---- RPLIDAR: standoffs, plate, drive pulley and the turning head
for dx in (-0.028, 0.028):
    for dy in (-0.030, 0.030):
        cylinder('standoff', 0.005, 0.024, (LIDAR_X + dx, dy, TOP + 0.012), GREY, 'lidar',
                 segments=16, explode=(0, 0, 0.35))
cylinder('lidar_plate', 0.043, 0.008, (LIDAR_X, 0, TOP + 0.028), DARK, 'lidar',
         explode=(0, 0, 0.35), bevel=0.002)
box('lidar_arm', (0.050, 0.046, 0.007), (LIDAR_X - 0.030, 0, TOP + 0.028), DARK, 'lidar',
    explode=(0, 0, 0.35), bevel=0.003)
cylinder('pulley', 0.016, 0.018, (LIDAR_X - 0.050, 0, TOP + 0.033), GREY, 'lidar',
         explode=(0, 0, 0.35), bevel=0.002)
head = empty('lidar_head', (LIDAR_X, 0, TOP + 0.050))
cylinder('lidar_head_case', 0.036, 0.030, (0, 0, 0), DARK, 'lidar', parent=head,
         explode=(0, 0, 0.35), bevel=0.003)
box('lidar_window', (0.006, 0.022, 0.012), (0.035, 0, 0), GLOW, 'lidar', parent=head,
    explode=(0, 0, 0.35), bevel=0.002)

# ---- drive wheels (hub motors) with their mounts
for name, side in (('wheel_left', 1), ('wheel_right', -1)):
    axle = empty(name, (0, side * WHEEL_Y, WHEEL_R))
    out = (0, side * 0.24, 0)
    cylinder('tyre', WHEEL_R, WHEEL_W, (0, 0, 0), RUBBER, 'wheels', axis='Y', segments=56,
             parent=axle, explode=out, bevel=0.012)
    face = side * (WHEEL_W / 2)
    cylinder('ring', 0.064, 0.006, (0, face + side * 0.001, 0), GREY, 'wheels', axis='Y',
             parent=axle, explode=out, bevel=0.002)
    cylinder('hub', 0.050, 0.006, (0, face + side * 0.004, 0), SILVER, 'wheels', axis='Y',
             parent=axle, explode=out, bevel=0.002)
    box('hub_bar', (0.034, 0.003, 0.096), (0, face + side * 0.008, 0), NAVY, 'wheels',
        parent=axle, explode=out)
    for i in range(6):
        a = math.radians(30 + i * 60)
        cylinder('bolt', 0.0045, 0.004, (0.057 * math.cos(a), face + side * 0.006, 0.057 * math.sin(a)),
                 DARK, 'wheels', axis='Y', segments=12, parent=axle, explode=out)
    for i in range(18):   # tread grooves
        a = i * math.tau / 18
        groove = box('groove', (0.006, WHEEL_W * 0.7, 0.004),
                     (WHEEL_R * math.cos(a), 0, WHEEL_R * math.sin(a)), DARK, 'wheels',
                     parent=axle, explode=out)
        groove.rotation_euler.y = math.pi / 2 - a
    box('motor_mount', (0.074, 0.026, 0.034), (0, side * 0.096, FLOOR - 0.006), SILVER, 'wheels',
        explode=(0, side * 0.12, 0), bevel=0.003)
    cylinder('shaft', 0.008, 0.062, (0, side * 0.112, FLOOR - 0.009), GREY, 'wheels', axis='Y',
             explode=(0, side * 0.18, 0))

# ---- four corner casters
for fx in (1, -1):
    for fy in (1, -1):
        away = (fx * 0.10, fy * 0.10, 0)
        cx, cy = fx * 0.231, fy * 0.160
        cylinder('caster_tyre', 0.041, 0.034, (cx, cy, 0.043), RUBBER, 'body', axis='Y',
                 explode=away, bevel=0.007)
        cylinder('caster_hub', 0.027, 0.036, (cx, cy, 0.043), GREY, 'body', axis='Y',
                 explode=away, bevel=0.002)
        for side in (1, -1):
            fork = box('fork', (0.030, 0.004, 0.052), (cx + fx * 0.012, cy + side * 0.021, 0.062),
                       SILVER, 'body', explode=away, bevel=0.0015)
            fork.rotation_euler.y = fx * math.radians(28)
        box('fork_top', (0.052, 0.046, 0.008), (fx * 0.254, cy, FLOOR - 0.010), SILVER, 'body',
            explode=away, bevel=0.002)
        cylinder('swivel', 0.024, 0.008, (fx * 0.258, cy, FLOOR - 0.002), GREY, 'body', explode=away)

# ---- electronics inside the body (illustrative placement)
box('computer', (0.085, 0.056, 0.018), (0.165, 0.070, FLOOR + 0.040), BOARD, 'computer',
    explode=(0.08, 0.12, 0.17), bevel=0.002)
box('driver', (0.118, 0.076, 0.030), (0.160, -0.075, FLOOR + 0.045), DARK, 'driver',
    explode=(0.08, -0.12, 0.17), bevel=0.003)
box('imu', (0.028, 0.022, 0.008), (0.060, 0.000, FLOOR + 0.040), PURPLE, 'imu',
    explode=(0, 0, 0.20))
box('battery', (0.190, 0.170, 0.070), (-0.150, 0.000, FLOOR + 0.060), CELL, 'battery',
    explode=(-0.10, 0, 0.15), bevel=0.006)

OUT.mkdir(parents=True, exist_ok=True)
bpy.context.view_layer.update()
bpy.ops.wm.save_as_mainfile(filepath=str(HERE / 'robot.blend'), compress=True)
bpy.ops.export_scene.gltf(filepath=str(OUT / 'robot.glb'), export_format='GLB',
                          export_yup=False, export_apply=True, export_extras=True)
print('ROBOT DONE')
