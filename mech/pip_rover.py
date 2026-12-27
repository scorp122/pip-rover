"""
pip_rover.py -- parametric builder for the "Pip rover" (Blender 5.0, headless).

    blender --background --factory-startup --python pip_rover.py -- [build] [check] [render] [doc]

  build   generate all parts, save pip_rover.blend, export stl/*.stl
  check   interference / clearance / mass / CoG / camera-cone report -> check_report.json
  render  renders/*.png (assembled, exploded, section)
  doc     MECHANICS.md from check_report.json

Units: millimetres (1 Blender unit = 1 mm).
World frame:  +X robot right, +Y forward (camera side), +Z up, ground at Z = 0,
              wheel axle on the line Y = 0.
Head pod frame (local): x = u along the board's long side, y = w depth from the
              LCD glass towards the camera, z = v up along the board's short side.
Every dimension is in the PARAMETERS block; nothing below it is a magic number
that has to be edited to resize the robot.
"""
import bpy
import bmesh
import json
import math
import os
import struct
import sys
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))

# =============================================================================
# PARAMETERS
# =============================================================================
FIT = 0.25            # general sliding clearance between printed and bought parts
WALL = 2.0            # structural wall (screws bite into bosses, not into this)
WALL_T = 1.6          # thin wall
PLA_DENSITY = 1.24e-3  # g / mm^3
INFILL_FACTOR = 0.60  # printed mass = solid volume x density x this (3 walls, 20 % infill)

# ---- drive train -----------------------------------------------------------
WHEEL_D = 42.0        # rolling diameter over the O-ring tyre
WHEEL_W = 8.0
TYRE_CS = 3.0         # O-ring cross-section
N20_GB_L, N20_W, N20_H = 9.0, 12.0, 10.0   # gearbox length, body width (Y), body height (Z)
N20_CAN_L = 15.0
N20_SHAFT_D, N20_SHAFT_L, N20_FLAT = 3.0, 10.0, 2.5
N20_BOSS_D = 4.0      # raised ring around the shaft on the gearbox face
MOTOR_REAR_GAP = 4.0  # space between the two motor tails (terminals + wires)
WHEEL_GAP = 2.0       # hull side to wheel inner face
GROUND_CLEAR = 4.0
AXLE_Z = WHEEL_D / 2
GROOVE_HALF, GROOVE_DEPTH = 1.5, 1.5        # 45 degree flanks
TYRE_SEAT = (TYRE_CS / 2) * math.sqrt(2.0) - (GROOVE_DEPTH + 0.2)   # O-ring centre above the rim surface
RIM_R = WHEEL_D / 2 - TYRE_CS / 2 - TYRE_SEAT

# ---- battery (one 18650, lateral, loaded through a bottom door) ---------------
CELL_D, CELL_L = 18.5, 69.0     # 69 = protected cell; a 65.3 mm cell is taken up by the spring
CONTACT_SPRING, CONTACT_FLAT = 4.0, 1.0

# ---- body electronics --------------------------------------------------------
PCA_W, PCA_L, PCA_T = 25.4, 62.5, 1.6      # PCA9685 board, long side along Y
PCA_PARTS_H = 3.0
PCA_HOLE_W, PCA_HOLE_L = 19.0, 56.0
DRV_L, DRV_W, DRV_H = 18.5, 16.0, 3.0
GPS_L, GPS_W, GPS_H = 25.0, 25.0, 8.5
SW_L, SW_W, SW_H = 12.0, 6.0, 6.0
FUSE_L, FUSE_W, FUSE_H = 16.0, 8.0, 5.0

# ---- Waveshare ESP32-S3-LCD-2 (from the vendor's dimension drawing) ------------------
BRD_L = 49.0          # PCB long side  -- ESTIMATED from the drawing, verify with calipers
BRD_W = 35.0
BRD_R = 3.0
LCD_L, LCD_W = 47.8, 34.6
ACT_L, ACT_W = 40.8, 30.6
ACT_OFF_U = -1.6      # active-area centre vs PCB centre along the long side (estimated)
BRD_T = 5.7           # LCD glass to PCB back
BRD_STANDOFF = 8.2    # LCD glass to top of the corner standoffs / header plastic
HOLE_PITCH = 29.0
HOLE_EDGE = 3.0
HDR_PITCH = 30.48
HDR_LEN = 35.56
HDR_PIN = 6.0         # pin length beyond the header plastic -- verify
CAM_U, CAM_V = -6.1, 0.0   # lens centre on the PCB back (from the drawing) -- verify
CAM_BODY = 8.5
CAM_PROUD = 6.5       # lens front above the PCB back -- verify
CAM_LENS_D = 8.0
CAM_FOV_HALF = 35.0   # checked view cone half angle (deg)
USB_W, USB_H = 9.0, 3.2
BTN_PITCH = 18.9
BOOT_V = -BTN_PITCH / 2   # with the USB edge at +u, BOOT is the lower button

# ---- head pod ------------------------------------------------------------------
POD_TILT = 20.0       # LCD leans back / camera looks down by this angle (deg)
POD_WALL = 2.0
POD_LIP = 1.2         # bezel thickness in front of the glass
POD_END_GAP = 1.8     # cavity beyond each short board edge (USB plug nose, button plunger)
POD_SIDE_GAP = 0.3
POD_DEPTH_IN = 16.0   # glass plane to inner back wall (header pins end at 14.2)
POD_R = 6.0           # outer corner radius of the helmet outline
POD_BACK_CHAMFER = 2.5
POD_SPLIT = 6.2       # parting plane, measured from the glass plane
FOOT_V = 2.66         # extra neck height under the lowest pod corner
EAR_D, EAR_T = 19.0, 2.5
EYE_HOLE_D, EYE_SINK_D = 9.0, 13.4
ANT_STALK_D, ANT_STALK_L, ANT_BALL_D = 3.0, 6.0, 6.5

# ---- body layout ---------------------------------------------------------------
FLOOR_T = 2.0
DECK_T = 2.0
SHELF_T = 1.2

# =============================================================================
# derived dimensions
# =============================================================================
TILT = math.radians(POD_TILT)
SN, CS = math.sin(TILT), math.cos(TILT)

FLOOR_Z = GROUND_CLEAR                      # hull bottom
MOTOR_Z0 = AXLE_Z - N20_H / 2               # motor underside
MOTOR_Z1 = AXLE_Z + N20_H / 2
MOTOR_LEN = N20_GB_L + N20_CAN_L
FRONT_HW_IN = MOTOR_REAR_GAP / 2 + MOTOR_LEN  # inner half width of the motor bay
FRONT_HW = FRONT_HW_IN + WALL_T
WHEEL_X0 = FRONT_HW + WHEEL_GAP
WHEEL_X1 = WHEEL_X0 + WHEEL_W

CELL_BAY_L = CELL_L + CONTACT_SPRING + CONTACT_FLAT
REAR_HW_IN = CELL_BAY_L / 2
REAR_HW = REAR_HW_IN + WALL
CELL_BAY_W = CELL_D + 1.1
CELL_Z = FLOOR_Z + WALL_T + CELL_D / 2      # the door (WALL_T thick) carries the cell
SHELF_Z0 = CELL_Z + CELL_D / 2 + 0.3
SHELF_Z1 = SHELF_Z0 + SHELF_T

CLAMP_Z0 = MOTOR_Z1 + 0.15
CLAMP_T = 1.2
PCA_Z0 = CLAMP_Z0 + CLAMP_T + 0.85          # underside of the PCA9685
PCA_Z1 = PCA_Z0 + PCA_T + PCA_PARTS_H
WALL_TOP = PCA_Z1 + 0.7                     # top of the chassis walls = underside of the deck
DECK_Z = WALL_TOP + DECK_T

Y_FRONT = WHEEL_D / 2                       # hull nose flush with the wheel fronts
Y_FRONT_IN = Y_FRONT - WALL_T
Y_PART = -(WHEEL_D / 2 + 1.5)               # front face of the cell bay (behind the wheels)
Y_CELL0 = Y_PART - WALL                     # cell bay inner front
Y_CELL1 = Y_CELL0 - CELL_BAY_W              # cell bay inner rear
Y_REAR = Y_CELL1 - WALL
CELL_Y = (Y_CELL0 + Y_CELL1) / 2
PCA_Y = (Y_FRONT_IN + Y_CELL1) / 2          # the PCA9685 spans the whole inner length

POD_HX_IN = BRD_L / 2 + POD_END_GAP
POD_HZ_IN = BRD_W / 2 + POD_SIDE_GAP
POD_HX = POD_HX_IN + POD_WALL
POD_HZ = POD_HZ_IN + POD_WALL
POD_Y0 = -POD_LIP
POD_Y1 = POD_DEPTH_IN + POD_WALL


def foot_z(y):
    """Pod-local height of the neck underside (horizontal in the world) at depth y."""
    return -(POD_HZ + FOOT_V) - math.tan(TILT) * (POD_Y1 - y)


FOOT_HX = POD_HX - POD_R - 0.6
FOOT_Y0, FOOT_Y1 = POD_Y0, POD_Y1 - POD_BACK_CHAMFER
JOIN_U, JOIN_V = FOOT_HX - 3.0, -(POD_HZ + 2.5)
MOUNT_U, MOUNT_Y = 11.0, 4.0                # pod-to-deck screws (pod-local u, depth)
TOP_BOSS_R, TOP_BOSS_V = 3.0, POD_HZ + 0.6
ANT_Y = POD_SPLIT + 6.3                      # antenna socket, behind the top joining screw

# pod placement in the world: neck underside on the deck, front edge over the nose
POD_OZ = DECK_Z - (POD_Y1 * -SN + foot_z(POD_Y1) * CS)
POD_OY = Y_FRONT - (POD_Y1 * CS + (POD_HZ - POD_BACK_CHAMFER) * SN) - 0.15
POD_M = Matrix.Translation((0.0, POD_OY, POD_OZ)) @ Matrix.Rotation(-TILT, 4, 'X')
MOUNT_WORLD = POD_M @ Vector((0.0, MOUNT_Y, foot_z(MOUNT_Y)))   # midpoint of the two mount screws

GPS_Y = Y_REAR + GPS_W / 2 + 1.7
DOOR_SCREW_Y = Y_PART + 5.0
CLAMP_BOSS = (18.0, 10.5)
DECK_BOSS = (REAR_HW_IN - 2.1, Y_CELL1 + 2.1)   # rear deck screws, in the cavity corners
NOSE_SKID_Y = 11.0
PILOT_M2 = 0.85       # self-tapping pilot radius for M2 (1.7 mm hole)
PILOT_M3 = 1.25       # pilot radius for an M3 screw cutting its own thread in PLA (2.5 mm hole)
PCA_PEG_R = 1.1       # printed pegs through the PCA9685's rear holes (2.2 mm; the holes are 2.5-3.2 mm)

COL = {
    'cream': (1.0, 0.953, 0.85, 1), 'coral': (1.0, 0.25, 0.2, 1), 'orange': (1.0, 0.45, 0.08, 1),
    'navy': (0.02, 0.04, 0.13, 1), 'grey': (0.25, 0.27, 0.3, 1), 'pcb': (0.05, 0.2, 0.5, 1),
    'metal': (0.7, 0.7, 0.72, 1), 'black': (0.03, 0.03, 0.03, 1), 'gold': (0.9, 0.7, 0.2, 1),
    'cell': (0.15, 0.45, 0.7, 1), 'white': (1, 1, 1, 1), 'teal': (0.03, 0.55, 0.45, 1),
    'yellow': (1.0, 0.75, 0.1, 1),
}

# component masses in grams (for the centre of gravity)
MASS = {'cell': 47.0, 'motor': 10.0, 'board': 25.0, 'pca': 9.0, 'drv': 2.0, 'gps': 8.0,
        'switch': 1.5, 'fuse': 1.5, 'wiring+screws': 8.0}

# =============================================================================
# geometry helpers
# =============================================================================
WORK = PRINTED = COMPONENTS = None


def reset_scene():
    global WORK, PRINTED, COMPONENTS
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.unit_settings.system = 'METRIC'
    sc.unit_settings.scale_length = 0.001
    sc.unit_settings.length_unit = 'MILLIMETERS'
    for name in ('Printed', 'Components', 'Work'):
        c = bpy.data.collections.new(name)
        sc.collection.children.link(c)
    PRINTED, COMPONENTS, WORK = (bpy.data.collections[n] for n in ('Printed', 'Components', 'Work'))


def material(name):
    m = bpy.data.materials.get(name)
    if m is None:
        m = bpy.data.materials.new(name)
        m.diffuse_color = COL[name]
        m.use_nodes = True
        bsdf = m.node_tree.nodes.get('Principled BSDF')
        if bsdf:
            bsdf.inputs['Base Color'].default_value = COL[name]
            bsdf.inputs['Roughness'].default_value = 0.25 if name in ('navy', 'metal') else 0.55
            if name in ('metal', 'gold'):
                bsdf.inputs['Metallic'].default_value = 0.9
    return m


def rrect(hx, hy, r, cx=0.0, cy=0.0, seg=6):
    """Rounded rectangle outline, counter-clockwise."""
    r = max(min(r, hx - 1e-3, hy - 1e-3), 0.0)
    pts = []
    for (sx, sy, a0) in ((1, 1, 0.0), (-1, 1, 90.0), (-1, -1, 180.0), (1, -1, 270.0)):
        ox, oy = cx + sx * (hx - r), cy + sy * (hy - r)
        n = seg if r > 1e-6 else 0
        for i in range(n + 1):
            a = math.radians(a0 + 90.0 * i / max(n, 1))
            pts.append((ox + r * math.cos(a), oy + r * math.sin(a)))
    return pts


def circ(r, cx=0.0, cy=0.0, n=40):
    return [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n)) for i in range(n)]


def loft_bm(rings):
    """Solid through closed 3D rings (same point count), capped at both ends."""
    bm = bmesh.new()
    vr = [[bm.verts.new(p) for p in ring] for ring in rings]
    n = len(vr[0])
    bm.faces.new(vr[0])
    bm.faces.new(vr[-1])
    for a, b in zip(vr[:-1], vr[1:]):
        for i in range(n):
            j = (i + 1) % n
            bm.faces.new((a[i], a[j], b[j], b[i]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


AX = {'Z': lambda p, q, a: (p, q, a), 'X': lambda p, q, a: (a, p, q), 'Y': lambda p, q, a: (p, a, q)}


def ring(profile, a, axis):
    f = AX[axis]
    return [f(p, q, a) for p, q in profile]


def obj_from_bm(name, bm, coll=None, mat=None):
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(name, me)
    (coll or WORK).objects.link(ob)
    if mat:
        me.materials.append(material(mat))
    return ob


def prism(name, profile, a0, a1, axis='Z'):
    """Extrude a 2D outline. axis Z: (x,y); X: (y,z); Y: (x,z)."""
    return obj_from_bm(name, loft_bm([ring(profile, a0, axis), ring(profile, a1, axis)]))


def box(name, x0, x1, y0, y1, z0, z1):
    return prism(name, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], z0, z1, 'Z')


def cyl(name, r, a0, a1, axis='Z', c=(0.0, 0.0), n=40):
    """Cylinder along a main axis; c = centre in the same 2D convention as prism()."""
    return prism(name, circ(r, c[0], c[1], n), a0, a1, axis)


def cone(name, r0, r1, a0, a1, axis='Z', c=(0.0, 0.0), n=40):
    return obj_from_bm(name, loft_bm([ring(circ(r0, c[0], c[1], n), a0, axis), ring(circ(r1, c[0], c[1], n), a1, axis)]))


def free_cyl(name, r, p0, p1, n=32):
    """Cylinder between two arbitrary points."""
    p0, p1 = Vector(p0), Vector(p1)
    d = p1 - p0
    ob = cyl(name, r, 0.0, d.length, 'Z', n=n)
    rot = Vector((0, 0, 1)).rotation_difference(d.normalized()).to_matrix().to_4x4()
    ob.data.transform(Matrix.Translation(p0) @ rot)
    return ob


def _apply_bool(target, tool, op):
    m = target.modifiers.new('b', 'BOOLEAN')
    m.operation = op
    m.solver = 'EXACT'
    m.object = tool
    bpy.context.view_layer.objects.active = target
    with bpy.context.temp_override(object=target, active_object=target, selected_objects=[target]):
        bpy.ops.object.modifier_apply(modifier=m.name)


def _drop(ob):
    me = ob.data
    bpy.data.objects.remove(ob, do_unlink=True)
    if me.users == 0:
        bpy.data.meshes.remove(me)


def cut(target, *tools):
    for t in tools:
        _apply_bool(target, t, 'DIFFERENCE')
        _drop(t)
    return target


def add(target, *tools):
    for t in tools:
        _apply_bool(target, t, 'UNION')
        _drop(t)
    return target


def keep(target, tool):
    _apply_bool(target, tool, 'INTERSECT')
    _drop(tool)
    return target


def mirror_x(make):
    """Call make(sign) for both sides and return the two objects."""
    return [make(1.0), make(-1.0)]


def finish(ob, name, coll, mat, matrix=None):
    """Clean a finished part, name it and move it to its collection."""
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-4)
    bmesh.ops.dissolve_degenerate(bm, edges=bm.edges[:], dist=1e-5)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(ob.data)
    bm.free()
    ob.name = name
    ob.data.name = name
    ob.data.materials.clear()
    ob.data.materials.append(material(mat))
    for c in list(ob.users_collection):
        c.objects.unlink(ob)
    coll.objects.link(ob)
    if matrix is not None:
        ob.matrix_world = matrix
    return ob


def ghost(name, ob, mat, matrix=None):
    return finish(ob, name, COMPONENTS, mat, matrix)


# =============================================================================
# printed parts -- body
# =============================================================================
def hull_outline_solid(name, z0, z1, grow=0.0):
    """T-shaped plan: wide cell bay at the rear, narrow motor bay between the wheels."""
    rear = prism(name, rrect(REAR_HW + grow, (Y_PART - Y_REAR) / 2 + grow, 3.0 + grow,
                             0.0, (Y_PART + Y_REAR) / 2), z0, z1)
    front = prism(name + '_f', rrect(FRONT_HW + grow, (Y_FRONT - Y_PART) / 2 + 2.0 + grow, 3.0 + grow,
                                     0.0, (Y_FRONT + Y_PART) / 2 - 2.0), z0, z1)
    return add(rear, front)


def build_chassis():
    ch = hull_outline_solid('chassis', FLOOR_Z, WALL_TOP)
    # nose bevel (approach angle) -- removes the front bottom edge
    cut(ch, prism('nose', [(Y_FRONT + 0.1, FLOOR_Z - 0.1), (Y_FRONT + 0.1, FLOOR_Z + 8.0), (Y_FRONT - 8.0, FLOOR_Z - 0.1)],
                  -FRONT_HW - 1, FRONT_HW + 1, 'X'))
    # ---- cavities
    cut(ch, box('front_cav', -FRONT_HW_IN, FRONT_HW_IN, Y_PART, Y_FRONT_IN, FLOOR_Z + FLOOR_T, WALL_TOP + 0.1))
    cut(ch, box('cell_bay', -REAR_HW_IN, REAR_HW_IN, Y_CELL1, Y_CELL0, FLOOR_Z - 0.1, SHELF_Z0))
    cut(ch, box('rear_up', -REAR_HW_IN, REAR_HW_IN, Y_CELL1, Y_CELL0, SHELF_Z1, WALL_TOP + 0.1))
    cut(ch, box('passage', -(FRONT_HW_IN - 2.0), FRONT_HW_IN - 2.0, Y_CELL0 - 0.1, Y_PART + 0.1, SHELF_Z1, WALL_TOP + 0.1))
    # contact lead slots through the shelf, contact plate pockets in the end walls
    for s in (1, -1):
        cut(ch, box('lead', s * (REAR_HW_IN - 4.0), s * (REAR_HW_IN - 0.5), CELL_Y - 2.0, CELL_Y + 2.0, SHELF_Z0 - 0.1, SHELF_Z1 + 0.1))
        cut(ch, box('plate', s * (REAR_HW_IN - 0.05), s * (REAR_HW_IN + 0.8), CELL_Y - 5.2, CELL_Y + 5.2, FLOOR_Z + WALL_T, SHELF_Z0))

    # ---- motor saddle: solid block with a U channel, centre gap for the wires
    sad_y = N20_W / 2 + 0.15 + WALL_T
    add(ch, box('saddle', -FRONT_HW_IN - 0.1, FRONT_HW_IN + 0.1, -sad_y, sad_y, FLOOR_Z + FLOOR_T - 0.1, MOTOR_Z1 - 1.5))
    cut(ch, box('chan', -FRONT_HW_IN - 0.05, FRONT_HW_IN + 0.05, -(N20_W / 2 + 0.15), N20_W / 2 + 0.15, MOTOR_Z0, WALL_TOP))
    cut(ch, box('wiregap', -MOTOR_REAR_GAP / 2, MOTOR_REAR_GAP / 2, -sad_y - 0.1, sad_y + 0.1, FLOOR_Z + FLOOR_T + 2.0, WALL_TOP))
    # shaft slots (motors drop in from above with their shafts)
    for s in (1, -1):
        x0, x1 = sorted((s * (FRONT_HW_IN - 0.1), s * (FRONT_HW + 0.1)))
        r = N20_BOSS_D / 2 + 0.15
        cut(ch, box('slot', x0, x1, -r, r, AXLE_Z, WALL_TOP + 0.1), cyl('slotr', r, x0, x1, 'X', (0.0, AXLE_Z)))

    # ---- bosses and posts
    for sx in (1, -1):
        for sy in (1, -1):
            add(ch, cyl('cb', 2.5, FLOOR_Z + FLOOR_T - 0.1, CLAMP_Z0, 'Z', (sx * CLAMP_BOSS[0], sy * CLAMP_BOSS[1])))
            cut(ch, cyl('cbh', PILOT_M2, CLAMP_Z0 - 8.0, CLAMP_Z0 + 0.1, 'Z', (sx * CLAMP_BOSS[0], sy * CLAMP_BOSS[1]), 20))
    # PCA9685 front support block + rear posts on the shelf
    yb = PCA_Y + PCA_HOLE_L / 2
    add(ch, box('pcaf', -12.0, 12.0, yb - 2.5, Y_FRONT_IN + 0.1, FLOOR_Z + FLOOR_T - 0.1, PCA_Z0))
    yr = PCA_Y - PCA_HOLE_L / 2
    for sx in (1, -1):
        add(ch, cyl('pcar', 2.75, SHELF_Z1 - 0.1, PCA_Z0, 'Z', (sx * PCA_HOLE_W / 2, yr)))
        add(ch, cyl('pcapeg', PCA_PEG_R, PCA_Z0 - 0.1, PCA_Z0 + PCA_T + 1.0, 'Z', (sx * PCA_HOLE_W / 2, yr), 20))
        cut(ch, cyl('pcafh', PILOT_M2, PCA_Z0 - 8.0, PCA_Z0 + 0.1, 'Z', (sx * PCA_HOLE_W / 2, yb), 20))
        # deck screw bosses in the rear corners
        bx, by = sx * DECK_BOSS[0], DECK_BOSS[1]
        add(ch, cyl('db', 2.6, SHELF_Z1 - 0.1, WALL_TOP, 'Z', (bx, by)))
        cut(ch, cyl('dbh', PILOT_M2, WALL_TOP - 7.5, WALL_TOP + 0.1, 'Z', (bx, by), 20))
    # battery door: screw block behind the partition, pocket for the door tongue, tab slots
    add(ch, box('doorblk', -9.5, 9.5, Y_PART - 0.1, DOOR_SCREW_Y + 4.5, FLOOR_Z + FLOOR_T - 0.1, FLOOR_Z + 10.0))
    cut(ch, box('tongue', -7.3, 7.3, Y_CELL0 - 0.1, DOOR_SCREW_Y + 3.3, FLOOR_Z - 0.1, FLOOR_Z + WALL_T + 0.1))
    cut(ch, cyl('doorh', PILOT_M2, FLOOR_Z + WALL_T, FLOOR_Z + 9.5, 'Z', (0.0, DOOR_SCREW_Y), 20))
    for s in (1, -1):
        cut(ch, box('tab', s * 20.0 - 3.2, s * 20.0 + 3.2, Y_REAR - 0.1, Y_CELL1 + 0.1, FLOOR_Z + 0.3, FLOOR_Z + WALL_T + 0.1))
    # nose skid: the round head of an M3 x 8 screw (pan or button head) is the front anti-tip skid
    add(ch, cyl('nsb', 3.2, FLOOR_Z + FLOOR_T - 0.1, FLOOR_Z + 9.0, 'Z', (0.0, NOSE_SKID_Y)))
    cut(ch, cyl('nsh', PILOT_M3, FLOOR_Z - 0.1, FLOOR_Z + 8.5, 'Z', (0.0, NOSE_SKID_Y), 20))
    # deck tongue slots in the nose wall, switch lever slot, vents next to the motor driver
    for s in (1, -1):
        cut(ch, box('dslot', s * 17.0 - 3.2, s * 17.0 + 3.2, Y_FRONT_IN - 0.1, Y_FRONT + 0.1, WALL_TOP - 3.2, WALL_TOP - 1.2))
    cut(ch, box('swslot', -28.5, -22.5, Y_REAR - 0.1, Y_CELL1 + 0.1, SHELF_Z1 + 1.6, SHELF_Z1 + 4.6))
    for i in range(3):
        z = SHELF_Z1 + 1.6 + i * 2.5
        if z + 1.4 < WALL_TOP - 0.8:
            cut(ch, box('vent', REAR_HW_IN - 0.1, REAR_HW + 0.1, CELL_Y - 6.0, CELL_Y + 6.0, z, z + 1.4))
    return finish(ch, 'chassis', PRINTED, 'orange')


def build_door():
    d = box('door', -REAR_HW_IN + FIT, REAR_HW_IN - FIT, Y_CELL1 + FIT, Y_CELL0 - FIT, FLOOR_Z, FLOOR_Z + WALL_T)
    add(d, box('tongue', -7.0, 7.0, Y_CELL0 - FIT - 0.1, DOOR_SCREW_Y + 3.0, FLOOR_Z, FLOOR_Z + WALL_T))
    for s in (1, -1):
        add(d, box('tab', s * 20.0 - 2.9, s * 20.0 + 2.9, Y_REAR + 0.1, Y_CELL1 + FIT + 0.1, FLOOR_Z + 0.45, FLOOR_Z + WALL_T))
    cut(d, cyl('h', 1.15, FLOOR_Z - 0.1, FLOOR_Z + WALL_T + 0.1, 'Z', (0.0, DOOR_SCREW_Y), 20))
    cut(d, cone('hs', 2.05, 1.15, FLOOR_Z - 0.05, FLOOR_Z + 0.95, 'Z', (0.0, DOOR_SCREW_Y), 24))   # M2 countersunk head
    # rear skid: spherical cap that touches the ground
    r = 8.0
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=32, v_segments=16, radius=r)
    sk = obj_from_bm('skid', bm)
    sk.data.transform(Matrix.Translation((0.0, CELL_Y - 2.0, r)))
    keep(sk, box('cap', -20, 20, CELL_Y - 22, CELL_Y + 18, -1.0, FLOOR_Z + 0.2))
    add(d, sk)
    return finish(d, 'battery_door', PRINTED, 'orange')


def build_deck():
    dk = hull_outline_solid('deck', WALL_TOP, DECK_Z)
    # locating lips just inside the walls
    lip_z0 = WALL_TOP - 1.5
    rear = box('lipr', -REAR_HW_IN + FIT, REAR_HW_IN - FIT, Y_CELL1 + FIT, Y_CELL0 - FIT, lip_z0, WALL_TOP + 0.1)
    cut(rear, box('lipr_i', -REAR_HW_IN + FIT + 1.2, REAR_HW_IN - FIT - 1.2, Y_CELL1 + FIT + 1.2, Y_CELL0 + 1.0, lip_z0 - 0.1, WALL_TOP + 0.2))
    front = box('lipf', -FRONT_HW_IN + FIT, FRONT_HW_IN - FIT, Y_PART + FIT, Y_FRONT_IN - FIT, lip_z0, WALL_TOP + 0.1)
    cut(front, box('lipf_i', -FRONT_HW_IN + FIT + 1.2, FRONT_HW_IN - FIT - 1.2, Y_PART - 1.0, Y_FRONT_IN - FIT - 1.2, lip_z0 - 0.1, WALL_TOP + 0.2))
    # the motor shaft slots in the side walls stay open: relieve the lip there
    cut(front, box('lipf_s', -FRONT_HW_IN - 1, FRONT_HW_IN + 1, -3.5, 3.5, lip_z0 - 0.1, WALL_TOP + 0.05))
    cut(rear, box('lipr_sw', -33.0, -18.0, Y_CELL1, Y_CELL1 + 2.0, lip_z0 - 0.1, WALL_TOP + 0.05))   # room for the switch body
    add(dk, rear, front)
    for sx in (1, -1):
        bx, by = sx * DECK_BOSS[0], DECK_BOSS[1]
        cut(dk, cyl('bossrelief', 3.1, lip_z0 - 0.1, WALL_TOP, 'Z', (bx, by)))
        cut(dk, cyl('scr', 1.15, WALL_TOP - 0.1, DECK_Z + 0.1, 'Z', (bx, by), 20))
        # nose tongues
        add(dk, box('tblk', sx * 17.0 - 2.9, sx * 17.0 + 2.9, Y_FRONT_IN - FIT - 1.2, Y_FRONT_IN - FIT, WALL_TOP - 3.0, WALL_TOP + 0.1))
        yb, yt, zl = Y_FRONT_IN - FIT - 0.1, Y_FRONT - 0.2, WALL_TOP - 3.0
        add(dk, prism('tng', [(yb, zl), (yt, zl), (yb, zl + (yt - yb))], sx * 17.0 - 2.9, sx * 17.0 + 2.9, 'X'))
        # head screws from below (M2 x 8 countersunk)
        mx, my = sx * MOUNT_U, MOUNT_WORLD.y
        cut(dk, cyl('m', 1.15, WALL_TOP - 0.1, DECK_Z + 0.1, 'Z', (mx, my), 24))
        cut(dk, cone('ms', 2.05, 1.15, WALL_TOP - 0.05, WALL_TOP + 0.95, 'Z', (mx, my), 24))
        # GPS tray pegs
        cut(dk, cyl('gp', 0.95, WALL_TOP - 0.1, DECK_Z + 0.1, 'Z', (sx * 9.0, GPS_Y - GPS_W / 2 + 4.0), 16))
    # wire window under the head (symmetric about the mount line so the head can be turned round)
    cut(dk, prism('wire', rrect(6.5, 3.5, 3.0, 0.0, MOUNT_WORLD.y), WALL_TOP - 0.1, DECK_Z + 0.1))
    # GPS lead hole and vents over the motor driver
    cut(dk, prism('gpsw', rrect(4.0, 2.0, 1.5, -7.0, GPS_Y - GPS_W / 2 + 3.0 + 6.0), WALL_TOP - 0.1, DECK_Z + 0.1))
    for i in range(4):
        x = 18.5 + i * 3.4
        cut(dk, box('vent', x, x + 1.6, CELL_Y - 6.0, CELL_Y + 5.0, WALL_TOP - 0.1, DECK_Z + 0.1))
    return finish(dk, 'deck', PRINTED, 'orange')


def build_clamp():
    c = box('clamp', -23.0, 23.0, -13.0, 13.0, CLAMP_Z0, CLAMP_Z0 + CLAMP_T)
    cut(c, box('w', -4.0, 4.0, -6.0, 6.0, CLAMP_Z0 - 0.1, CLAMP_Z0 + CLAMP_T + 0.1))
    for sx in (1, -1):
        for sy in (1, -1):
            cut(c, cyl('h', 1.15, CLAMP_Z0 - 0.1, CLAMP_Z0 + CLAMP_T + 0.1, 'Z', (sx * CLAMP_BOSS[0], sy * CLAMP_BOSS[1]), 20))
    return finish(c, 'motor_clamp', PRINTED, 'orange')


def build_wheel(side):
    s = 1.0 if side == 'R' else -1.0
    x0, x1 = sorted((s * WHEEL_X0, s * WHEEL_X1))
    r_rim = RIM_R
    w = cyl('wheel', r_rim, x0, x1, 'X', (0.0, AXLE_Z), 72)
    # 90 degree V groove for the O-ring (printable flat, unlike a round groove): revolve a trapezium
    bm = bmesh.new()
    pts = [(r_rim + 0.2, GROOVE_HALF + 0.2), (r_rim - GROOVE_DEPTH, 0.2), (r_rim - GROOVE_DEPTH, -0.2), (r_rim + 0.2, -GROOVE_HALF - 0.2)]
    prof = [bm.verts.new((0.0, r, a)) for r, a in pts]
    edges = [bm.edges.new((prof[i], prof[(i + 1) % 4])) for i in range(4)]
    bmesh.ops.spin(bm, geom=prof + edges, cent=(0, 0, 0), axis=(0, 0, 1), angle=2 * math.pi, steps=72, use_duplicate=False)
    bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-4)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    tor = obj_from_bm('groove', bm)
    # torus was built around Z in the XY plane -> turn it around the X axle
    tor.data.transform(Matrix.Translation(((x0 + x1) / 2, 0.0, AXLE_Z)) @ Matrix.Rotation(math.radians(90), 4, 'Y'))
    cut(w, tor)
    # D bore (flat towards +Z)
    rb = N20_SHAFT_D / 2 + 0.08
    flat = N20_FLAT - N20_SHAFT_D / 2 + 0.08
    bore = cyl('bore', rb, x0 - 0.1, x1 + 0.1, 'X', (0.0, AXLE_Z), 32)
    keep(bore, box('boreflat', x0 - 0.2, x1 + 0.2, -rb - 1, rb + 1, AXLE_Z - rb - 1, AXLE_Z + flat))
    cut(w, bore)
    # five lightening holes
    for i in range(5):
        a = math.radians(90 + 72 * i)
        cut(w, cyl('lh', 3.4, x0 - 0.1, x1 + 0.1, 'X', (11.0 * math.cos(a), AXLE_Z + 11.0 * math.sin(a)), 24))
    return finish(w, 'wheel_' + side, PRINTED, 'coral')


def build_gps_tray():
    t = box('tray', -GPS_L / 2 - 1.5, GPS_L / 2 + 1.5, GPS_Y - GPS_W / 2 - 1.5, GPS_Y + GPS_W / 2 + 1.5, DECK_Z, DECK_Z + 3.8)
    cut(t, box('in', -GPS_L / 2 - FIT, GPS_L / 2 + FIT, GPS_Y - GPS_W / 2 - FIT, GPS_Y + GPS_W / 2 + FIT, DECK_Z + 0.8, DECK_Z + 4.0))
    cut(t, prism('w', rrect(4.0, 2.0, 1.5, -7.0, GPS_Y - GPS_W / 2 + 9.0), DECK_Z - 0.1, DECK_Z + 1.0))
    cut(t, box('notch', -11.0, -3.0, GPS_Y - GPS_W / 2 - 1.6, GPS_Y - GPS_W / 2 + 0.5, DECK_Z + 2.0, DECK_Z + 4.0))
    for sx in (1, -1):   # two 1.75 mm filament stubs pin the tray to the deck; glue or tape holds it
        cut(t, cyl('pin', 0.95, DECK_Z - 0.1, DECK_Z + 0.9, 'Z', (sx * 9.0, GPS_Y - GPS_W / 2 + 4.0), 16))
    return finish(t, 'gps_tray', PRINTED, 'coral')


# =============================================================================
# printed parts -- head pod (built in pod-local coordinates, placed with POD_M)
# =============================================================================
def pod_half(front):
    """Outer helmet half, including its share of the neck wedge and the top screw boss."""
    out = rrect(POD_HX, POD_HZ, POD_R)
    ins = lambda d: rrect(POD_HX - d, POD_HZ - d, POD_R - d * 0.6)
    if front:
        rings = [ring(ins(0.6), POD_Y0, 'Y'), ring(out, POD_Y0 + 0.6, 'Y'), ring(out, POD_SPLIT, 'Y')]
        y0, y1 = FOOT_Y0, POD_SPLIT
    else:
        rings = [ring(out, POD_SPLIT, 'Y'), ring(out, POD_Y1 - POD_BACK_CHAMFER, 'Y'),
                 ring(ins(POD_BACK_CHAMFER), POD_Y1, 'Y')]
        y0, y1 = POD_SPLIT, FOOT_Y1
    h = obj_from_bm('pod', loft_bm(rings))
    if front:
        poly = [(y0, -POD_HZ + 0.6), (y1, -POD_HZ + 0.6), (y1, foot_z(y1)), (y0, foot_z(y0))]
        boss = cyl('topboss', TOP_BOSS_R, y0, y1, 'Y', (0.0, TOP_BOSS_V), 32)
    else:
        # The camera-side half is printed on its back face, so the neck and the top
        # boss leave the shell along the same 45 degree plane as the back chamfer.
        t = math.tan(TILT)
        yd = (FOOT_Y1 + POD_HZ - (POD_HZ + FOOT_V) - t * POD_Y1) / (1.0 - t)   # chamfer plane meets the neck underside
        poly = [(y0, -POD_HZ + 0.6), (y1 - 0.5, -POD_HZ + 0.6), (y1, -POD_HZ), (yd, foot_z(yd)), (y0, foot_z(y0))]
        boss = cyl('topboss', TOP_BOSS_R, y0, y1, 'Y', (0.0, TOP_BOSS_V), 32)
        ramp = prism('ramp', [(y0 - 0.1, POD_HZ - 3.0), (y1 + 0.1, POD_HZ - 3.0), (y1 + 0.1, POD_HZ - 0.05),
                              (y1 - (TOP_BOSS_R + 0.7), POD_HZ + TOP_BOSS_R + 0.7), (y0 - 0.1, POD_HZ + TOP_BOSS_R + 0.7)],
                     -TOP_BOSS_R - 1, TOP_BOSS_R + 1, 'X')
        keep(boss, ramp)
    add(h, prism('wedge', poly, -FOOT_HX, FOOT_HX, 'X'))
    add(h, boss)
    return h


def build_head_front():
    h = pod_half(True)
    # board pocket and LCD window
    cut(h, prism('pocket', rrect(POD_HX_IN, POD_HZ_IN, BRD_R), 0.0, POD_SPLIT + 0.1, 'Y'))
    cut(h, prism('window', rrect(ACT_L / 2 + 0.3, ACT_W / 2 + 0.2, 1.5, ACT_OFF_U, 0.0), POD_Y0 - 0.1, 0.1, 'Y'))
    # ribs that centre the board lengthways (clear of the buttons and the USB socket)
    for sv in (1, -1):
        add(h, box('ribp', BRD_L / 2 + 0.05, POD_HX_IN + 0.1, 0.0, POD_SPLIT, sv * 13.1 - 1.2, sv * 13.1 + 1.2))
    add(h, box('ribm', -POD_HX_IN - 0.1, -BRD_L / 2 - 0.05, 0.0, POD_SPLIT, -11.0, 11.0))
    pod_side_openings(h)
    # joining screws: clearance + head recess (screws go in from the face side)
    for (u, v) in ((JOIN_U, JOIN_V), (-JOIN_U, JOIN_V), (0.0, TOP_BOSS_V)):
        y_face = FOOT_Y0
        cut(h, cyl('jc', 1.15, y_face - 0.1, POD_SPLIT + 0.1, 'Y', (u, v), 20))
        cut(h, cyl('jh', 2.1, y_face - 0.1, y_face + 1.4, 'Y', (u, v), 24))
    # pod-to-deck screws: world-vertical pilot holes into the neck wedge
    up = Vector((0.0, -SN, CS))
    for s in (1, -1):
        base = Vector((s * MOUNT_U, MOUNT_Y, foot_z(MOUNT_Y)))
        cut(h, free_cyl('mh', PILOT_M2, base - up * 0.5, base + up * 7.0, 20))
    cut(h, wire_channel())
    return finish(h, 'head_front', PRINTED, 'cream', POD_M)


def pod_side_openings(h):
    """USB slot, BOOT plunger bore and RESET pinhole in the +u end wall (both halves)."""
    usb_y = BRD_T + USB_H / 2
    cut(h, prism('usb', rrect(3.75, 6.5, 2.0, usb_y, 0.0), POD_HX_IN - 0.2, POD_HX + 0.2, 'X'))
    cut(h, cyl('boot', 1.65, POD_HX_IN - 0.2, POD_HX + 0.2, 'X', (usb_y - 0.4, BOOT_V), 24))
    cut(h, cyl('rst', 1.0, POD_HX_IN - 0.2, POD_HX + 0.2, 'X', (usb_y - 0.4, -BOOT_V), 16))


def wire_channel():
    """Slanted passage from the back cavity floor to the neck underside on the mount line."""
    return prism('wires', [(POD_SPLIT + 0.8, -POD_HZ_IN + 0.2), (POD_DEPTH_IN - 2.0, -POD_HZ_IN + 0.2),
                           (MOUNT_Y + 3.0, foot_z(MOUNT_Y + 3.0) - 0.5), (MOUNT_Y - 3.0, foot_z(MOUNT_Y - 3.0) - 0.5)],
                 -6.0, 6.0, 'X')


def build_head_back():
    h = pod_half(False)
    cut(h, prism('cavity', rrect(POD_HX_IN, POD_HZ_IN, BRD_R), POD_SPLIT - 0.1, POD_DEPTH_IN, 'Y'))
    # posts that press on the four corner standoffs of the board (through holes for optional M2 screws)
    for su in (1, -1):
        for sv in (1, -1):
            c = (su * (BRD_L / 2 - HOLE_EDGE), sv * HOLE_PITCH / 2)
            add(h, cyl('post', 2.2, BRD_STANDOFF + 0.15, POD_DEPTH_IN + 0.1, 'Y', c, 24))
            cut(h, cyl('posth', 1.1, BRD_STANDOFF, POD_Y1 + 0.1, 'Y', c, 16))
            cut(h, cyl('postcb', 2.1, POD_Y1 - 1.0, POD_Y1 + 0.1, 'Y', c, 24))
    # camera eye (through) and its decorative twin (blind)
    cut(h, cyl('eye', EYE_HOLE_D / 2, POD_DEPTH_IN - 0.1, POD_Y1 + 0.1, 'Y', (CAM_U, CAM_V), 40))
    cut(h, cone('eyes', EYE_HOLE_D / 2, EYE_SINK_D / 2, POD_Y1 - 1.4, POD_Y1 + 0.1, 'Y', (CAM_U, CAM_V), 40))
    cut(h, cone('eye2', EYE_HOLE_D / 2, EYE_SINK_D / 2, POD_Y1 - 1.2, POD_Y1 + 0.1, 'Y', (-CAM_U, CAM_V), 40))
    pod_side_openings(h)
    # joining screw pilots
    for (u, v) in ((JOIN_U, JOIN_V), (-JOIN_U, JOIN_V), (0.0, TOP_BOSS_V)):
        cut(h, cyl('jp', PILOT_M2, POD_SPLIT - 0.1, POD_SPLIT + 4.3, 'Y', (u, v), 16))
    # antenna socket in the top boss
    cut(h, cyl('ant', ANT_STALK_D / 2 + 0.05, TOP_BOSS_V - 1.8, TOP_BOSS_V + TOP_BOSS_R + 0.5, 'Z', (0.0, ANT_Y), 20))
    # ear peg holes
    for su in (1, -1):
        for sv in (1, -1):
            x0, x1 = sorted((su * (POD_HX - 1.5), su * (POD_HX + 0.1)))
            cut(h, cyl('peg', 1.25, x0, x1, 'X', (POD_Y1 - POD_BACK_CHAMFER - 1.6, sv * 4.5), 16))
    # drill guide for a top-push BOOT button variant (blind dimple on the camera side)
    cut(h, cone('guide', 0.2, 1.0, POD_Y1 - 0.5, POD_Y1 + 0.05, 'Y', (BRD_L / 2 - 3.2, BOOT_V), 12))
    cut(h, wire_channel())
    return finish(h, 'head_back', PRINTED, 'cream', POD_M)


def build_ear(side):
    s = 1.0 if side == 'R' else -1.0
    x0, x1 = sorted((s * POD_HX, s * (POD_HX + EAR_T)))
    cy = POD_Y0 + EAR_D / 2 + 0.15
    e = cyl('ear', EAR_D / 2, x0, x1, 'X', (cy, 0.0), 48)
    for sv in (1, -1):
        px0, px1 = sorted((s * (POD_HX - 1.3), s * (POD_HX + 0.1)))
        add(e, cyl('peg', 1.1, px0, px1, 'X', (POD_Y1 - POD_BACK_CHAMFER - 1.6, sv * 4.5), 16))
    if side == 'R':
        usb_y = BRD_T + USB_H / 2
        cut(e, prism('usb', rrect(3.75, 6.5, 2.0, usb_y, 0.0), x0 - 0.1, x1 + 0.1, 'X'))
        cut(e, cyl('boot', 1.75, x0 - 0.1, x1 + 0.1, 'X', (usb_y - 0.4, BOOT_V), 24))
        cut(e, cyl('rst', 1.1, x0 - 0.1, x1 + 0.1, 'X', (usb_y - 0.4, -BOOT_V), 16))
    else:
        ring_o = cyl('ro', EAR_D / 2 - 2.6, x0 - 0.1, x0 + 0.6, 'X', (cy, 0.0), 40)
        cut(ring_o, cyl('ri', EAR_D / 2 - 3.6, x0 - 0.2, x0 + 0.7, 'X', (cy, 0.0), 40))
        cut(e, ring_o)
    return finish(e, 'ear_' + side, PRINTED, 'coral', POD_M)


def build_plunger():
    usb_y = BRD_T + USB_H / 2 - 0.4
    p = cyl('pl', 1.5, BRD_L / 2 + 0.75, POD_HX + EAR_T + 0.6, 'X', (usb_y, BOOT_V), 24)
    add(p, cyl('fl', 2.3, BRD_L / 2 + 0.75, BRD_L / 2 + 1.55, 'X', (usb_y, BOOT_V), 24))
    return finish(p, 'boot_plunger', PRINTED, 'coral', POD_M)


def build_antenna():
    z0 = TOP_BOSS_V - 1.6
    top = TOP_BOSS_V + TOP_BOSS_R - 0.8 + ANT_STALK_L
    a = cyl('ant', ANT_STALK_D / 2, z0, top + 1.0, 'Z', (0.0, ANT_Y), 20)
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=24, v_segments=12, radius=ANT_BALL_D / 2)
    b = obj_from_bm('ball', bm)
    b.data.transform(Matrix.Translation((0.0, ANT_Y, top + ANT_BALL_D / 2 - 0.4)))
    add(a, b)
    return finish(a, 'antenna', PRINTED, 'yellow', POD_M)


# =============================================================================
# bought components (ghost bodies for clearance checks and renders)
# =============================================================================
def build_components():
    g = []
    # ---- board assembly, pod-local
    g.append(ghost('lcd_module', box('l', -LCD_L / 2, LCD_L / 2, 0.03, 3.7, -LCD_W / 2, LCD_W / 2), 'navy', POD_M))
    g.append(ghost('board_pcb', prism('p', rrect(BRD_L / 2, BRD_W / 2, BRD_R), 4.1, BRD_T, 'Y'), 'pcb', POD_M))
    parts = box('pe', -19.0, 17.5, BRD_T, BRD_T + 2.0, -12.0, 12.0)
    g.append(ghost('board_parts', parts, 'black', POD_M))
    so = None
    for su in (1, -1):
        for sv in (1, -1):
            c = cyl('so', 2.0, BRD_T, BRD_STANDOFF, 'Y', (su * (BRD_L / 2 - HOLE_EDGE), sv * HOLE_PITCH / 2), 16)
            so = c if so is None else add(so, c)
    g.append(ghost('board_standoffs', so, 'gold', POD_M))
    hd = None
    for sv in (1, -1):
        b = box('hp', -HDR_LEN / 2, HDR_LEN / 2, BRD_T, BRD_STANDOFF, sv * HDR_PITCH / 2 - 1.27, sv * HDR_PITCH / 2 + 1.27)
        add(b, box('pin', -HDR_LEN / 2, HDR_LEN / 2, BRD_STANDOFF - 0.1, BRD_STANDOFF + HDR_PIN, sv * HDR_PITCH / 2 - 0.4, sv * HDR_PITCH / 2 + 0.4))
        hd = b if hd is None else add(hd, b)
    g.append(ghost('board_headers', hd, 'yellow', POD_M))
    cam = box('cb', CAM_U - CAM_BODY / 2, CAM_U + CAM_BODY / 2, BRD_T, BRD_T + 3.5, CAM_V - CAM_BODY / 2, CAM_V + CAM_BODY / 2)
    add(cam, cyl('lens', CAM_LENS_D / 2, BRD_T + 3.4, BRD_T + CAM_PROUD, 'Y', (CAM_U, CAM_V), 32))
    g.append(ghost('camera', cam, 'black', POD_M))
    g.append(ghost('usb_c', box('u', BRD_L / 2 - 6.5, BRD_L / 2 + 0.9, BRD_T, BRD_T + USB_H, -USB_W / 2, USB_W / 2), 'metal', POD_M))
    bt = box('b1', BRD_L / 2 - 3.0, BRD_L / 2 + 0.5, BRD_T, BRD_T + 2.2, BOOT_V - 1.75, BOOT_V + 1.75)
    add(bt, box('b2', BRD_L / 2 - 3.0, BRD_L / 2 + 0.5, BRD_T, BRD_T + 2.2, -BOOT_V - 1.75, -BOOT_V + 1.75))
    g.append(ghost('buttons', bt, 'white', POD_M))
    g.append(ghost('bat_connector', box('bc', -1.1, 4.9, BRD_T, BRD_T + 4.3, -10.75, -6.25), 'white', POD_M))
    # Pip's face on the glass (render only)
    face = None
    for su in (1, -1):
        e = cyl('ew', 5.2, -0.5, 0.02, 'Y', (ACT_OFF_U + su * 8.5, 1.5), 32)
        face = e if face is None else add(face, e)
    g.append(ghost('face_eyes', face, 'white', POD_M))
    iris = None
    for su in (1, -1):
        e = cyl('ei', 2.9, -0.62, -0.45, 'Y', (ACT_OFF_U + su * 8.5 + 0.6, 1.2), 24)
        iris = e if iris is None else add(iris, e)
    g.append(ghost('face_iris', iris, 'teal', POD_M))

    # ---- body
    for side, s in (('R', 1.0), ('L', -1.0)):
        x_tail = s * MOTOR_REAR_GAP / 2
        x_gb0 = s * (MOTOR_REAR_GAP / 2 + N20_CAN_L)
        x_gb1 = s * FRONT_HW_IN
        m = box('can', *sorted((x_tail, x_gb0)), -N20_W / 2, N20_W / 2, MOTOR_Z0, MOTOR_Z1)
        add(m, box('gb', *sorted((x_gb0 - s * 0.1, x_gb1 - s * 0.02)), -N20_W / 2, N20_W / 2, MOTOR_Z0, MOTOR_Z1))
        g.append(ghost('motor_' + side, m, 'metal'))
        sh = cyl('sh', N20_SHAFT_D / 2, *sorted((x_gb1 - s * 0.1, x_gb1 + s * N20_SHAFT_L)), 'X', (0.0, AXLE_Z), 24)
        g.append(ghost('shaft_' + side, sh, 'metal'))
        # O-ring tyre
        bm = bmesh.new()
        rg = RIM_R + TYRE_SEAT
        prof = [bm.verts.new((0.0, rg + TYRE_CS / 2 * math.cos(a), TYRE_CS / 2 * math.sin(a)))
                for a in [2 * math.pi * i / 12 for i in range(12)]]
        edges = [bm.edges.new((prof[i], prof[(i + 1) % 12])) for i in range(12)]
        bmesh.ops.spin(bm, geom=prof + edges, cent=(0, 0, 0), axis=(0, 0, 1), angle=2 * math.pi, steps=48, use_duplicate=False)
        bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-4)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
        t = obj_from_bm('tyre', bm)
        t.data.transform(Matrix.Translation((s * (WHEEL_X0 + WHEEL_W / 2), 0.0, AXLE_Z)) @ Matrix.Rotation(math.radians(90), 4, 'Y'))
        g.append(ghost('tyre_' + side, t, 'black'))
    x_c0 = -REAR_HW_IN + CONTACT_SPRING
    g.append(ghost('cell_18650', cyl('cell', CELL_D / 2, x_c0, x_c0 + CELL_L, 'X', (CELL_Y, CELL_Z), 40), 'cell'))
    ct = box('c1', -REAR_HW_IN + 0.05, x_c0 - 0.05, CELL_Y - 5.0, CELL_Y + 5.0, CELL_Z - 5.0, CELL_Z + 5.0)
    add(ct, box('c2', REAR_HW_IN - CONTACT_FLAT + 0.05, REAR_HW_IN - 0.05, CELL_Y - 5.0, CELL_Y + 5.0, CELL_Z - 5.0, CELL_Z + 5.0))
    g.append(ghost('cell_contacts', ct, 'metal'))
    pca = box('pca', -PCA_W / 2, PCA_W / 2, PCA_Y - PCA_L / 2, PCA_Y + PCA_L / 2, PCA_Z0, PCA_Z0 + PCA_T)
    for sx in (1, -1):
        for sy in (1, -1):
            cut(pca, cyl('pcah', 1.3, PCA_Z0 - 0.1, PCA_Z0 + PCA_T + 0.1, 'Z', (sx * PCA_HOLE_W / 2, PCA_Y + sy * PCA_HOLE_L / 2), 20))
    g.append(ghost('pca9685_pcb', pca, 'pcb'))
    g.append(ghost('pca9685_parts', box('pp', -PCA_W / 2 + 2.5, PCA_W / 2 - 2.5, PCA_Y - PCA_L / 2 + 5.5, PCA_Y + PCA_L / 2 - 5.5,
                                         PCA_Z0 + PCA_T, PCA_Z1), 'black'))
    dx0 = PCA_W / 2 + 0.6
    g.append(ghost('drv8833', box('drv', dx0, dx0 + DRV_L, CELL_Y - DRV_W / 2, CELL_Y + DRV_W / 2, SHELF_Z1 + 0.4, SHELF_Z1 + 0.4 + DRV_H), 'pcb'))
    g.append(ghost('slide_switch', box('sw', -31.5, -31.5 + SW_L, Y_CELL1 + 0.05, Y_CELL1 + 0.05 + SW_W, SHELF_Z1 + 0.15, SHELF_Z1 + 0.15 + SW_H), 'grey'))
    g.append(ghost('fuse', box('fu', -PCA_W / 2 - 1.0 - FUSE_L, -PCA_W / 2 - 1.0, Y_CELL0 - 0.3 - FUSE_W, Y_CELL0 - 0.3, SHELF_Z1 + 0.4, SHELF_Z1 + 0.4 + FUSE_H), 'grey'))
    g.append(ghost('gps_m10q', box('gps', -GPS_L / 2, GPS_L / 2, GPS_Y - GPS_W / 2, GPS_Y + GPS_W / 2, DECK_Z + 0.85, DECK_Z + 0.85 + GPS_H), 'white'))
    g.append(ghost('nose_skid_screw', cyl('ns', 2.75, FLOOR_Z - 2.0, FLOOR_Z - 0.02, 'Z', (0.0, NOSE_SKID_Y), 24), 'metal'))
    return g


# =============================================================================
# build / export
# =============================================================================
RX = lambda a: Matrix.Rotation(math.radians(a), 4, 'X')
RY = lambda a: Matrix.Rotation(math.radians(a), 4, 'Y')
# name -> (mesh-local matrix that puts the part in print orientation, note)
PRINT = {
    'chassis': (Matrix.Identity(4), 'upright, flat bottom on the bed, no support (shelf is a 20 mm bridge)'),
    'battery_door': (RX(180), 'inside face on the bed, skid dome up'),
    'deck': (RX(180), 'top face on the bed, lips up'),
    'motor_clamp': (Matrix.Identity(4), 'flat'),
    'wheel_R': (RY(-90), 'flat on a face'),
    'wheel_L': (RY(90), 'flat on a face'),
    'gps_tray': (Matrix.Identity(4), 'base on the bed'),
    'head_front': (RX(90), 'face (bezel) on the bed'),
    'head_back': (RX(-90), 'camera side on the bed'),
    'ear_R': (RY(90), 'outer face on the bed, pegs up'),
    'ear_L': (RY(-90), 'outer face on the bed, pegs up'),
    'boot_plunger': (RY(-90), 'flange on the bed'),
    'antenna': (Matrix.Identity(4), 'upright, stalk on the bed (brim) - or replace by a 6 mm bead on a 3 mm rod'),
}


def mesh_stats(ob):
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    nm = sum(1 for e in bm.edges if len(e.link_faces) != 2)
    vol = abs(bm.calc_volume(signed=True))
    bm.free()
    return nm, vol


def write_stl(ob, path, matrix):
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    bmesh.ops.transform(bm, matrix=matrix, verts=bm.verts[:])
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    zmin = min(v.co.z for v in bm.verts)
    xs = [v.co.x for v in bm.verts]
    ys = [v.co.y for v in bm.verts]
    off = Vector((-(min(xs) + max(xs)) / 2, -(min(ys) + max(ys)) / 2, -zmin))
    bm.normal_update()
    with open(path, 'wb') as f:
        f.write(b'pip_rover ' + ob.name.encode()[:60].ljust(70, b' '))
        f.write(struct.pack('<I', len(bm.faces)))
        for face in bm.faces:
            n = face.normal
            f.write(struct.pack('<3f', n.x, n.y, n.z))
            for v in face.verts:
                c = v.co + off
                f.write(struct.pack('<3f', c.x, c.y, c.z))
            f.write(b'\0\0')
    size = (max(xs) - min(xs), max(ys) - min(ys), max(v.co.z for v in bm.verts) - zmin)
    bm.free()
    return size


def do_build():
    reset_scene()
    parts = [build_chassis(), build_door(), build_deck(), build_clamp(), build_wheel('R'), build_wheel('L'),
             build_gps_tray(), build_head_front(), build_head_back(), build_ear('R'), build_ear('L'),
             build_plunger(), build_antenna()]
    build_components()
    for o in list(WORK.objects):
        _drop(o)
    bpy.context.scene.collection.children.unlink(WORK)
    bpy.data.collections.remove(WORK)
    os.makedirs(os.path.join(HERE, 'stl'), exist_ok=True)
    info = {}
    for p in parts:
        nm, vol = mesh_stats(p)
        size = write_stl(p, os.path.join(HERE, 'stl', p.name + '.stl'), PRINT[p.name][0])
        info[p.name] = {'non_manifold_edges': nm, 'volume_mm3': round(vol, 1),
                        'mass_g': round(vol * PLA_DENSITY * INFILL_FACTOR, 2),
                        'print_size_mm': [round(s, 1) for s in size], 'print_orientation': PRINT[p.name][1]}
        print('PART %-14s nonmanifold=%d vol=%.0f mm3 mass=%.1f g size=%s' % (p.name, nm, vol, info[p.name]['mass_g'], info[p.name]['print_size_mm']))
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(HERE, 'pip_rover.blend'))
    with open(os.path.join(HERE, '_parts.json'), 'w') as f:
        json.dump(info, f, indent=1)
    return info


# =============================================================================
# checks
# =============================================================================
def world_bm(ob):
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    bmesh.ops.transform(bm, matrix=ob.matrix_world, verts=bm.verts[:])
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    return bm


def bbox_of(bm):
    xs, ys, zs = zip(*[v.co[:] for v in bm.verts])
    return (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))


def bb_gap(a, b):
    return max(max(a[0][i] - b[1][i], b[0][i] - a[1][i]) for i in range(3))


def intersection_volume(oa, ob):
    """Volume shared by two objects (exact boolean on temporary world-space copies)."""
    tmp = []
    for o in (oa, ob):
        me = o.data.copy()
        me.transform(o.matrix_world)
        t = bpy.data.objects.new('tmp', me)
        bpy.context.scene.collection.objects.link(t)
        tmp.append(t)
    _apply_bool(tmp[0], tmp[1], 'INTERSECT')
    bm = bmesh.new()
    bm.from_mesh(tmp[0].data)
    vol = abs(bm.calc_volume(signed=True)) if bm.faces else 0.0
    bm.free()
    for t in tmp:
        _drop(t)
    return vol


def min_gap(bma, bmb, tree_a, tree_b):
    d = 1e9
    for bm, tree in ((bma, tree_b), (bmb, tree_a)):
        pts = [v.co for v in bm.verts] + [f.calc_center_median() for f in bm.faces]
        for p in pts:
            hit = tree.find_nearest(p)
            if hit[0] is not None and hit[3] < d:
                d = hit[3]
    return d


def do_check():
    bpy.ops.wm.open_mainfile(filepath=os.path.join(HERE, 'pip_rover.blend'))
    printed = list(bpy.data.collections['Printed'].objects)
    comps = list(bpy.data.collections['Components'].objects)
    render_only = {'face_eyes', 'face_iris'}
    comps = [c for c in comps if c.name not in render_only]
    bms = {o.name: world_bm(o) for o in printed + comps}
    trees = {n: BVHTree.FromBMesh(b) for n, b in bms.items()}
    bbs = {n: bbox_of(b) for n, b in bms.items()}
    parts = json.load(open(os.path.join(HERE, '_parts.json')))
    rep = {'parameters': {k: v for k, v in globals().items() if k.isupper() and isinstance(v, (int, float))}}

    # ---- bounding boxes
    def total_bb(names):
        lo = [min(bbs[n][0][i] for n in names) for i in range(3)]
        hi = [max(bbs[n][1][i] for n in names) for i in range(3)]
        return lo, hi
    allnames = [o.name for o in printed + comps]
    lo, hi = total_bb(allnames)
    lo2, hi2 = total_bb([n for n in allnames if n != 'antenna'])
    rep['bounding_box_mm'] = {'with_antenna': {'L_y': round(hi[1] - lo[1], 1), 'W_x': round(hi[0] - lo[0], 1), 'H_z': round(hi[2] - lo[2], 1)},
                              'without_antenna': {'L_y': round(hi2[1] - lo2[1], 1), 'W_x': round(hi2[0] - lo2[0], 1), 'H_z': round(hi2[2] - lo2[2], 1)},
                              'min': [round(v, 2) for v in lo], 'max': [round(v, 2) for v in hi]}

    # ---- interference and clearances
    inter, gaps = [], []
    objs = {o.name: o for o in printed + comps}
    names = list(objs)
    touching_ok = {('wheel_R', 'shaft_R'), ('wheel_L', 'shaft_L'), ('wheel_R', 'tyre_R'), ('wheel_L', 'tyre_L')}
    group = {n: 'board' for n in BOARD_PARTS}
    group.update({'motor_R': 'mR', 'shaft_R': 'mR', 'motor_L': 'mL', 'shaft_L': 'mL', 'cell_18650': 'cell', 'cell_contacts': 'cell',
                  'pca9685_pcb': 'pca', 'pca9685_parts': 'pca'})
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            a, b = names[i], names[j]
            if a in group and group.get(a) == group.get(b):
                continue
            if bb_gap(bbs[a], bbs[b]) > 8.0:
                continue
            g = min_gap(bms[a], bms[b], trees[a], trees[b])
            vol = 0.0
            if bb_gap(bbs[a], bbs[b]) < 0.0:
                vol = intersection_volume(objs[a], objs[b])
            pa = 'P' if a in parts else 'C'
            pb = 'P' if b in parts else 'C'
            if vol > 0.3 and (a, b) not in touching_ok and (b, a) not in touching_ok:
                inter.append({'a': a, 'b': b, 'kind': pa + pb, 'overlap_mm3': round(vol, 2)})
            gaps.append({'a': a, 'b': b, 'kind': pa + pb, 'gap_mm': round(g, 2), 'overlap_mm3': round(vol, 2)})
    rep['interferences'] = inter
    gaps.sort(key=lambda r: r['gap_mm'])
    rep['closest_pairs'] = [g for g in gaps if g['overlap_mm3'] <= 0.3][:40]
    rep['min_gap_printed_vs_component'] = next((g for g in gaps if g['kind'] in ('PC', 'CP') and g['overlap_mm3'] <= 0.3 and g['gap_mm'] > 0.02), None)
    rep['min_gap_component_vs_component'] = next((g for g in gaps if g['kind'] == 'CC' and g['overlap_mm3'] <= 0.3 and g['gap_mm'] > 0.02), None)

    # ---- camera view cone
    lens = POD_M @ Vector((CAM_U, BRD_T + CAM_PROUD + 0.05, CAM_V))
    axis = (POD_M.to_3x3() @ Vector((0, 1, 0))).normalized()
    up = axis.cross(Vector((1, 0, 0))).normalized()   # second direction perpendicular to the optical axis
    hits = {}
    n_rays = 0
    for ia in range(0, int(CAM_FOV_HALF) + 1, 1):
        for ib in range(0, 360, 6):
            a, b = math.radians(ia), math.radians(ib)
            d = (axis * math.cos(a) + (Vector((1, 0, 0)) * math.cos(b) + up * math.sin(b)) * math.sin(a)).normalized()
            for off in (Vector((0, 0, 0)), Vector((1, 0, 0)) * 1.2 * math.cos(b) + up * 1.2 * math.sin(b)):
                n_rays += 1
                for n, tree in trees.items():
                    if n == 'camera':
                        continue
                    h = tree.ray_cast(lens + off, d, 400.0)
                    if h[0] is not None:
                        prev = hits.get(n)
                        if prev is None or ia < prev['min_angle_deg']:
                            hits[n] = {'min_angle_deg': ia, 'distance_mm': round(h[3], 1)}
    floor_near = lens.z / math.tan(math.radians(POD_TILT + CAM_FOV_HALF))
    rep['camera'] = {'lens_world': [round(v, 2) for v in lens], 'axis_world': [round(v, 3) for v in axis],
                     'rays': n_rays, 'half_angle_deg': CAM_FOV_HALF, 'obstructions': hits,
                     'nearest_floor_seen_ahead_of_lens_mm': round(floor_near, 1),
                     'nearest_floor_seen_ahead_of_nose_mm': round(lens.y + floor_near - Y_FRONT, 1),
                     'optical_axis_hits_floor_ahead_of_nose_mm': round(lens.y + lens.z / math.tan(math.radians(POD_TILT)) - Y_FRONT, 1)}

    # ---- mass and centre of gravity
    items = []

    def centroid(n):
        b = bbs[n]
        return [(b[0][i] + b[1][i]) / 2 for i in range(3)]
    for n, p in parts.items():
        bm = bms[n]
        c = Vector((0, 0, 0))
        vol = 0.0
        for f in bm.faces:           # volume-weighted centroid of a closed triangle mesh
            v0, v1, v2 = [l.vert.co for l in f.loops]
            dv = v0.dot(v1.cross(v2)) / 6.0
            vol += dv
            c += (v0 + v1 + v2) / 4.0 * dv
        c = c / vol if abs(vol) > 1e-6 else Vector(centroid(n))
        items.append((n, p['mass_g'], list(c)))
    comp_mass = {'cell_18650': MASS['cell'], 'motor_R': MASS['motor'], 'motor_L': MASS['motor'], 'pca9685_pcb': MASS['pca'],
                 'drv8833': MASS['drv'], 'gps_m10q': MASS['gps'], 'slide_switch': MASS['switch'], 'fuse': MASS['fuse'],
                 'board_pcb': MASS['board']}
    for n, m in comp_mass.items():
        items.append((n, m, centroid(n)))
    items.append(('wiring+screws', MASS['wiring+screws'], [0.0, -8.0, 28.0]))
    mtot = sum(m for _, m, _ in items)
    cog = [sum(m * c[i] for _, m, c in items) / mtot for i in range(3)]
    skid_y = CELL_Y - 2.0
    half_track = (WHEEL_X0 + WHEEL_X1) / 2
    rep['mass'] = {'total_g': round(mtot, 1), 'printed_g': round(sum(p['mass_g'] for p in parts.values()), 1),
                   'items': [{'name': n, 'mass_g': m, 'cog': [round(v, 1) for v in c]} for n, m, c in items]}
    rep['stability'] = {
        'cog_mm': [round(v, 2) for v in cog],
        'cog_behind_axle_mm': round(-cog[1], 2),
        'support': {'wheel_contacts_y': 0.0, 'half_track_x': round(half_track, 1), 'rear_skid_y': round(skid_y, 1),
                    'nose_skid_y': NOSE_SKID_Y, 'nose_skid_clearance_mm': round(FLOOR_Z - 2.0, 2)},
        'load_on_rear_skid_pct': round(100.0 * (-cog[1]) / (-skid_y), 1),
        'tip_back_over_skid_deg': round(math.degrees(math.atan2(cog[1] - skid_y, cog[2])), 1),
        'nose_down_until_front_skid_touches_deg': round(math.degrees(math.atan2(FLOOR_Z - 2.0, NOSE_SKID_Y)), 1),
        'tip_forward_over_nose_skid_deg': round(math.degrees(math.atan2(NOSE_SKID_Y - cog[1], cog[2])), 1),
        'tip_sideways_deg': round(math.degrees(math.atan2(half_track - abs(cog[0]), cog[2])), 1),
        'brake_decel_before_nose_dips_g': round(-cog[1] / cog[2], 2),
    }
    # ---- head turned 180 degrees about the vertical through the mount line
    turn = Matrix.Translation(MOUNT_WORLD) @ Matrix.Rotation(math.pi, 4, 'Z') @ Matrix.Translation(-MOUNT_WORLD)
    head_names = ['head_front', 'head_back', 'ear_R', 'ear_L', 'boot_plunger', 'antenna'] + [n for n in BOARD_PARTS if n in objs]
    rev = []
    for hn in head_names:
        o = objs[hn]
        keep_m = o.matrix_world.copy()
        o.matrix_world = turn @ keep_m
        bm_r = world_bm(o)
        bb_r = bbox_of(bm_r)
        for other in names:
            if other in head_names or other == 'deck':
                continue
            if bb_gap(bb_r, bbs[other]) < 0.0:
                v = intersection_volume(o, objs[other])
                if v > 0.3:
                    rev.append({'head_part': hn, 'hits': other, 'overlap_mm3': round(v, 1)})
        bm_r.free()
        o.matrix_world = keep_m
    rep['head_turned_180'] = {'screw_pattern_and_wire_window': 'symmetric, fits',
                              'collisions': rev,
                              'note': 'collisions listed here mean those parts must be moved before the head is fitted reversed'}

    # ---- can the whole picture be seen over the GPS from behind?
    lcd_bottom = POD_M @ Vector((0.0, POD_Y0, -ACT_W / 2))
    gps_edge = Vector((0.0, bbs['gps_m10q'][1][1], bbs['gps_m10q'][1][2]))      # front top edge of the GPS
    gps_rear = Vector((0.0, bbs['gps_m10q'][0][1], bbs['gps_m10q'][1][2]))
    def elev(a, b):
        return math.degrees(math.atan2(b.z - a.z, a.y - b.y))
    rep['face_visibility'] = {'lcd_normal_elevation_deg': POD_TILT,
                              'picture_bottom_edge_world': [round(v, 1) for v in lcd_bottom],
                              'min_eye_elevation_to_see_whole_picture_deg': round(max(elev(lcd_bottom, gps_edge), elev(lcd_bottom, gps_rear)), 1)}

    def pair(a, b):
        for g in gaps:
            if {g['a'], g['b']} == {a, b}:
                return g['gap_mm']
        return None
    rep['gaps_of_interest_mm'] = {'wheel_to_head': pair('wheel_R', 'head_back'), 'wheel_to_hull': pair('chassis', 'wheel_R'),
                                  'wheel_to_ear': pair('wheel_R', 'ear_R'), 'tyre_to_hull': pair('chassis', 'tyre_R'),
                                  'gps_to_head': pair('head_front', 'gps_m10q'), 'gps_tray_to_head': pair('gps_tray', 'head_front'),
                                  'camera_lens_to_shell': pair('head_back', 'camera'), 'header_pins_to_shell': pair('head_back', 'board_headers'),
                                  'cell_to_shelf': pair('chassis', 'cell_18650'), 'pca_parts_to_deck': pair('deck', 'pca9685_parts'),
                                  'motor_to_gps_centres': round((Vector((0, GPS_Y, DECK_Z + 5)) - Vector((0, 0, AXLE_Z))).length, 1)}

    low = min((bbs[n][0][2], n) for n in bbs if not n.startswith(('wheel', 'tyre', 'battery_door', 'nose_skid')))
    rep['ground_clearance'] = {'hull_mm': round(low[0], 2), 'lowest_part': low[1],
                               'door_skid_bottom_mm': round(bbs['battery_door'][0][2], 2),
                               'tyre_bottom_mm': round(bbs['tyre_R'][0][2], 2)}
    rep['parts'] = parts
    rep['pod'] = {'origin_world': [0.0, round(POD_OY, 2), round(POD_OZ, 2)], 'tilt_deg': POD_TILT,
                  'outer_size_u_v_w': [round(2 * POD_HX, 1), round(2 * POD_HZ, 1), round(POD_Y1 - POD_Y0, 1)],
                  'width_over_ears': round(2 * (POD_HX + EAR_T), 1),
                  'mount_screw_centres_world': [[round(s * MOUNT_U, 2), round(MOUNT_WORLD.y, 2), round(DECK_Z, 2)] for s in (1, -1)]}
    rep['key_levels_mm'] = {'axle_z': AXLE_Z, 'deck_top_z': round(DECK_Z, 2), 'shelf_top_z': round(SHELF_Z1, 2), 'cell_axis_z': round(CELL_Z, 2),
                            'pca_underside_z': round(PCA_Z0, 2), 'hull_length_y': [round(Y_REAR, 2), round(Y_FRONT, 2)],
                            'hull_half_width_rear': REAR_HW, 'hull_half_width_front': round(FRONT_HW, 2),
                            'wheel_x': [round(WHEEL_X0, 2), round(WHEEL_X1, 2)]}
    with open(os.path.join(HERE, 'check_report.json'), 'w') as f:
        json.dump(rep, f, indent=1)
    print('BBOX', rep['bounding_box_mm'])
    print('INTERFERENCES', len(inter))
    for r in inter:
        print('   ', r)
    print('MIN PC', rep['min_gap_printed_vs_component'])
    print('MIN CC', rep['min_gap_component_vs_component'])
    print('CAMERA', rep['camera']['obstructions'], rep['camera']['nearest_floor_seen_ahead_of_nose_mm'])
    print('MASS', rep['mass']['total_g'], 'COG', rep['stability'])
    print('CLEAR', rep['ground_clearance'])
    print('REVERSED', rep['head_turned_180']['collisions'])
    print('FACE', rep['face_visibility'])
    print('GAPS', rep['gaps_of_interest_mm'])
    for b in bms.values():
        b.free()
    return rep


# =============================================================================
# renders
# =============================================================================
EXPLODE = {
    'chassis': (0, 0, 0), 'battery_door': (0, 0, -22), 'cell_18650': (0, 0, -40), 'cell_contacts': (0, 0, -40),
    'deck': (0, 0, 34), 'motor_clamp': (0, 0, 14), 'pca9685_pcb': (0, 0, 22), 'pca9685_parts': (0, 0, 22),
    'drv8833': (0, 0, 22), 'slide_switch': (0, 0, 22), 'fuse': (0, 0, 22), 'gps_tray': (0, -34, 44), 'gps_m10q': (0, -34, 58),
    'wheel_R': (22, 0, 0), 'tyre_R': (22, 0, 0), 'wheel_L': (-22, 0, 0), 'tyre_L': (-22, 0, 0),
    'motor_R': (0, 0, 6), 'motor_L': (0, 0, 6), 'shaft_R': (0, 0, 6), 'shaft_L': (0, 0, 6),
    'nose_skid_screw': (0, 0, -14),
    'head_front': (0, -22, 62), 'head_back': (0, 22, 62), 'ear_R': (20, 0, 62), 'ear_L': (-20, 0, 62),
    'boot_plunger': (30, 0, 62), 'antenna': (0, 0, 82),
}
BOARD_PARTS = ('lcd_module', 'board_pcb', 'board_parts', 'board_standoffs', 'board_headers', 'camera', 'usb_c',
               'buttons', 'bat_connector', 'face_eyes', 'face_iris')


def look_at(cam, target, loc):
    cam.location = loc
    d = Vector(target) - Vector(loc)
    cam.rotation_euler = d.to_track_quat('-Z', 'Y').to_euler()


def setup_render(sc):
    sc.render.engine = 'BLENDER_EEVEE'
    sc.render.resolution_x, sc.render.resolution_y = 1280, 960
    sc.render.film_transparent = False
    try:
        sc.eevee.taa_render_samples = 32
    except Exception:
        pass
    try:
        sc.view_settings.view_transform = 'Standard'
    except Exception:
        pass
    w = bpy.data.worlds.new('w')
    w.use_nodes = True
    bg = w.node_tree.nodes.get('Background')
    if bg:
        bg.inputs[0].default_value = (0.75, 0.8, 0.86, 1)
        bg.inputs[1].default_value = 0.35
    sc.world = w
    for name, loc, energy, rot in (('key', (150, -180, 260), 1.6, (0.75, 0.0, 0.6)), ('fill', (-200, 120, 160), 0.6, (0.9, 0.0, -2.2)),
                                   ('back', (0, 220, 200), 0.8, (-0.9, 0.0, 0.0))):
        l = bpy.data.lights.new(name, 'SUN')
        l.energy = energy
        o = bpy.data.objects.new(name, l)
        o.location = loc
        o.rotation_euler = rot
        sc.collection.objects.link(o)
    # ground plane
    bm = bmesh.new()
    bmesh.ops.create_grid(bm, x_segments=1, y_segments=1, size=600)
    g = obj_from_bm('ground', bm, sc.collection)
    m = bpy.data.materials.new('ground')
    m.diffuse_color = (0.55, 0.6, 0.66, 1)
    m.use_nodes = True
    b = m.node_tree.nodes.get('Principled BSDF')
    if b:
        b.inputs['Base Color'].default_value = (0.55, 0.6, 0.66, 1)
        b.inputs['Roughness'].default_value = 0.9
    g.data.materials.append(m)
    cam = bpy.data.objects.new('cam', bpy.data.cameras.new('cam'))
    sc.collection.objects.link(cam)
    sc.camera = cam
    cam.data.lens = 70
    cam.data.clip_start, cam.data.clip_end = 5, 5000
    return cam, g


def do_render():
    global WORK
    bpy.ops.wm.open_mainfile(filepath=os.path.join(HERE, 'pip_rover.blend'))
    sc = bpy.context.scene
    cam, ground = setup_render(sc)
    out = os.path.join(HERE, 'renders')
    os.makedirs(out, exist_ok=True)
    c = (0.0, -10.0, 40.0)

    def shot(name, loc, target=None, lens=70, ortho=None):
        target = c if target is None else target
        cam.data.type = 'ORTHO' if ortho else 'PERSP'
        if ortho:
            cam.data.ortho_scale = ortho
        cam.data.lens = lens
        look_at(cam, target, loc)
        sc.render.filepath = os.path.join(out, name + '.png')
        bpy.ops.render.render(write_still=True)
        print('RENDER', name)

    c = (0.0, -10.0, 44.0)
    shot('01_front_three_quarter', (230, 330, 190), lens=100)
    shot('02_rear_three_quarter', (-200, -340, 200), lens=92)
    shot('03_side_elevation', (600, -12, 46), target=(0, -12, 46), ortho=125)
    shot('04_rear_face_view', (0, -420, 190), target=(0, -5, 46), lens=100)
    shot('05_top', (0, -12.5, 600), target=(0, -12.5, 0), ortho=110)
    ground.hide_render = True
    shot('06_underside', (150, -230, -260), target=(0, -12, 20), lens=110)
    ground.hide_render = False

    # ---- exploded
    saved = {}
    for o in list(bpy.data.collections['Printed'].objects) + list(bpy.data.collections['Components'].objects):
        saved[o.name] = o.matrix_world.copy()
        wax = POD_M.to_3x3() @ Vector((0, 1, 0))          # pod depth axis in the world
        lift = Vector((0, 0, 70))
        if o.name in BOARD_PARTS:
            d = lift
        elif o.name == 'head_front':
            d = lift - wax * 34
        elif o.name == 'head_back':
            d = lift + wax * 34
        elif o.name in ('ear_R', 'ear_L', 'boot_plunger'):
            d = lift + wax * 34 + Vector(((26 if o.name != 'ear_L' else -26) + (12 if o.name == 'boot_plunger' else 0), 0, 0))
        elif o.name == 'antenna':
            d = lift + wax * 34 + Vector((0, 0, 22))
        else:
            d = Vector(EXPLODE.get(o.name, (0, 0, 0)))
        o.matrix_world = Matrix.Translation(d) @ o.matrix_world
    ground.hide_render = True
    shot('07_exploded', (380, 470, 290), target=(0, -4, 60), lens=72)
    shot('08_exploded_rear', (-380, -480, 280), target=(0, -4, 60), lens=72)
    for o in list(bpy.data.collections['Printed'].objects) + list(bpy.data.collections['Components'].objects):
        o.matrix_world = saved[o.name]
    ground.hide_render = False

    # ---- section through the middle (x > 1 removed) and a transverse section through the cell
    def section(name, cutter_box, loc, target, ortho, lens=120):
        cutter = box('cutter', *cutter_box)
        bpy.context.scene.collection.objects.link(cutter) if cutter.name not in bpy.context.scene.collection.objects else None
        cutter.hide_render = True
        mods = []
        for o in list(bpy.data.collections['Printed'].objects) + list(bpy.data.collections['Components'].objects):
            m = o.modifiers.new('sec', 'BOOLEAN')
            m.operation = 'DIFFERENCE'
            m.solver = 'EXACT'
            m.object = cutter
            mods.append((o, m))
        shot(name, loc, target=target, ortho=ortho, lens=lens)
        for o, m in mods:
            o.modifiers.remove(m)
        _drop(cutter)

    WORK = bpy.context.scene.collection
    section('09_section_centre', (CAM_U + 0.01, 200, -200, 200, -50, 200), (600, -12, 46), (0, -12, 46), 125)
    section('10_section_side_motor', (12.0, 200, -200, 200, -50, 200), (600, -12, 46), (0, -12, 46), 125)
    section('11_section_from_front_axle', (-200, 200, 0.01, 200, -50, 200), (0, 600, 46), (0, 0, 46), 125)
    section('12_section_iso', (CAM_U + 0.01, 200, -200, 200, -50, 200), (330, 260, 200), (0, -10, 44), None)


# =============================================================================
# documentation (generated from check_report.json so the numbers cannot drift)
# =============================================================================
SCREWS = [
    ('Deck to chassis (rear corners, from above)', 2, 'M2 x 8 self-tapping, pan head'),
    ('Motor clamp', 4, 'M2 x 8 self-tapping, pan head'),
    ('PCA9685 board, front pair', 2, 'M2 x 8 self-tapping, pan head (the rear pair of holes sits on printed pegs)'),
    ('Battery door', 1, 'M2 x 8 self-tapping, countersunk'),
    ('Nose skid', 1, 'M3 x 8, pan or button head, any material: its round head is the small foot under the nose that stops the robot tipping forward'),
    ('Head halves (from the face side)', 3, 'M2 x 10 self-tapping, pan head (head dia <= 4 mm)'),
    ('Head to deck (from below the deck)', 2, 'M2 x 8 self-tapping, countersunk'),
]
ASSUMPTIONS = [
    'PCB long side: BRD_L = 49.0 mm was scaled from the vendor drawing (only the 35.01 mm width, the 29.0 mm hole pitch and the 47.8 mm LCD length are dimensioned).',
    'Corner mounting holes: assumed 3.0 mm from BOTH edges (the drawing dimensions 3.00 once per direction) and assumed to carry 2.5 mm tall standoff nuts (8.2 - 5.7 mm); whether they are M2-threaded is unknown.',
    'LCD glass position on the PCB and the active-area offset ACT_OFF_U = -1.6 mm (picture centre towards the edge opposite the USB socket) are estimates.',
    'Camera: lens centre 18.4 mm from the edge opposite the USB socket and centred across the width (scaled from the drawing), lens front CAM_PROUD = 6.5 mm above the PCB back, barrel 8 mm. The view cone was checked for +-35 degrees; the real OV5640 field of view is unverified.',
    'Header pins: HDR_PIN = 6.0 mm beyond 2.5 mm of plastic, pins pointing away from the LCD. Wires are soldered to the pins (Dupont housings do not fit: 1.3 mm remain behind the pin tips).',
    'USB edge orientation: the model puts the USB-C edge on the robot\'s RIGHT (+X) seen from behind. If the landscape picture is upside-down that way, set LCD_ROTATE_180 in the firmware rather than turning the board.',
    'BOOT and RESET are assumed to be SIDE-push buttons 18.9 mm apart on the USB edge, BOOT being the lower one in this orientation. If they are top-push, drill the dimple marked on the camera-side shell (3.2 mm) and press BOOT from there.',
    'BAT connector position/height on the PCB back (ghost only) and the height of the tallest parts on the PCB back (2 mm envelope) are estimates.',
    'PCA9685 board: 62.5 x 25.4 mm with 56 x 19 mm holes is the common 16-channel breakout; pin headers and the screw terminal must be removed or it does not fit under the deck (3 mm part height assumed). Its rear holes go over 2.2 mm printed pegs: holes smaller than 2.4 mm need the pegs sanded.',
    'N20 gear motor: 10 x 12 mm section, 24 mm body, 4 mm boss ring, D-shaft 3 mm with 2.5 mm across the flat. Encoder versions are longer and do NOT fit back-to-back in this hull.',
    '18650: bay takes 69 mm (protected cell) plus a 4 mm compressed spring and a 1 mm flat contact; contact parts are not specified (10 mm wide plates assumed).',
    'GPS Foxeer M10Q-250: 25 x 25 x 8.5 mm assumed; connector side unknown (lead hole is at the left rear of the tray).',
    'Slide switch 12 x 6 x 6 mm with the lever through the rear wall, resettable 3 A fuse (leaded) in a 16 x 8 x 5 mm space: generic envelopes.',
    'Masses of bought parts are typical values, not weighed; printed mass = volume x 1.24 g/cm3 x 0.60.',
    'Only two screw kinds are used: M2 self-tapping (8 and 10 mm, pan and countersunk) and one M3 x 8. Printed fits (0.25 mm) and the pilot holes (1.7 mm for M2, 2.5 mm for M3) depend on the printer: print one part and test before printing the set.',
]


def do_doc():
    r = json.load(open(os.path.join(HERE, 'check_report.json')))
    bb, st, cam, ms = r['bounding_box_mm'], r['stability'], r['camera'], r['mass']
    L = []
    w = L.append
    w('# Pip rover - mechanical design\n')
    w('Generated by `pip_rover.py` (Blender 5.0, headless). Do not edit the numbers here by hand: change the PARAMETERS block in the script and run\n')
    w('```\nblender --background --factory-startup --python pip_rover.py -- build check render doc\n```\n')
    w('Status: a checked CAD concept. Nothing has been printed or test-fitted. Read "Verify before printing" first.\n')
    w('## Size\n')
    w('| | Length (Y) | Width (X) | Height (Z) |\n|---|---|---|---|')
    w('| without antenna | %.1f | %.1f | %.1f |' % (bb['without_antenna']['L_y'], bb['without_antenna']['W_x'], bb['without_antenna']['H_z']))
    w('| with antenna | %.1f | %.1f | %.1f |\n' % (bb['with_antenna']['L_y'], bb['with_antenna']['W_x'], bb['with_antenna']['H_z']))
    w('What sets the size: width = one 18650 lying across the robot (69 mm cell + contacts + 2 mm walls); length = wheel radius in front of the axle + the cell bay behind the wheels; '
      'height = wheel axle + motor + PCA9685 stack under the deck, plus the 35 mm board edge tilted %.0f degrees. Total mass about %.0f g (%.0f g printed).\n' % (POD_TILT, ms['total_g'], ms['printed_g']))
    w('## Layout\n')
    w('* Frame: +X right, +Y forward (camera side), +Z up, wheel axle on Y = 0.\n'
      '* Front-wheel differential drive: two N20 gear motors back to back on the axle line, %.0f mm wheels with an O-ring tyre ("boots"), a printed dome skid under the battery door at the rear, the head of an M3 screw as anti-tip skid under the nose.\n'
      '* One 18650 across the rear, low (axis %.1f mm above ground), changed through a screwed bottom door - nothing else has to be opened.\n'
      '* Shelf above the cell carries the DRV8833, fuse and switch; the PCA9685 lies lengthways above motors and cell; the deck closes the hull.\n'
      '* Head pod: the board is sandwiched between two cream shells; LCD faces rear-up, camera looks forward and %.0f degrees down through the left "eye" (the right eye is a blind twin). Coral ear discs: the right one frames the USB-C socket, the BOOT plunger sits just below it. Antenna pushes into the top boss.\n'
      '* GPS sits in a tray on the rear deck, antenna up, %.0f mm from the motor axis.\n'
      % (WHEEL_D, r['key_levels_mm']['cell_axis_z'], POD_TILT, r['gaps_of_interest_mm']['motor_to_gps_centres']))
    w('Renders: `renders/01_front_three_quarter.png`, `02_rear_three_quarter.png`, `03_side_elevation.png`, `04_rear_face_view.png`, `05_top.png`, `06_underside.png`, '
      '`07_exploded.png`, `08_exploded_rear.png`, sections `09` (centre plane through the camera), `10` (through the right motor), `11` (across the axle), `12` (iso).\n')
    w('## Printed parts\n')
    w('PLA, 0.4 nozzle, 0.2 mm layers, 3 perimeters, 20 % infill. Every STL in `stl/` is already in print orientation, in mm. No part needs support: overhangs are 45 degree chamfers or bridges of 20 mm or less. Exception: the underside of the 6.5 mm antenna ball (print slowly, or use a bead).\n')
    w('| Part | Colour | Print size X x Y x Z | Mass (g) | Orientation | Non-manifold edges |\n|---|---|---|---|---|---|')
    colour = {'chassis': 'orange', 'battery_door': 'orange', 'deck': 'orange', 'motor_clamp': 'any', 'wheel_R': 'coral', 'wheel_L': 'coral',
              'gps_tray': 'coral', 'head_front': 'cream', 'head_back': 'cream', 'ear_R': 'coral', 'ear_L': 'coral', 'boot_plunger': 'coral', 'antenna': 'yellow'}
    for n, pinfo in r['parts'].items():
        w('| %s | %s | %s | %.1f | %s | %d |' % (n, colour.get(n, ''), ' x '.join('%.1f' % v for v in pinfo['print_size_mm']), pinfo['mass_g'], pinfo['print_orientation'], pinfo['non_manifold_edges']))
    w('')
    w('O-ring tyres: 3 mm cross-section, about 34-35 mm inner diameter (stretches onto the 90 degree V groove; rolling diameter %.0f mm).\n' % WHEEL_D)
    w('## Screws\n')
    w('| Where | Qty | Screw |\n|---|---|---|')
    for where, q, kind in SCREWS:
        w('| %s | %d | %s |' % (where, q, kind))
    w('\nEars are glued by their two pegs to the camera-side shell only (the face shell must stay removable). GPS tray: two 1.75 mm filament stubs as pins, then glue or tape.\n')
    w('## Checks run by the script\n')
    w('* Interference (exact boolean intersection of every close pair, %d objects): **%d overlaps**.' % (len(r['parts']) + 24, len(r['interferences'])))
    for i in r['interferences']:
        w('  * %s / %s: %.1f mm3' % (i['a'], i['b'], i['overlap_mm3']))
    g = r['gaps_of_interest_mm']
    w('* Clearances (mm): wheel to hull %.2f, tyre to hull %.2f, wheel to head %.2f, GPS to head %.2f, camera lens front to shell %.2f, header pin tips to shell %.2f, '
      'PCA9685 parts to deck %.2f, cell to shelf %.2f. Parts that touch by design (board in its pocket, motors in the saddle, PCA9685 on its posts) show 0 - 0.15.'
      % (g['wheel_to_hull'], g['tyre_to_hull'], g['wheel_to_head'], g['gps_to_head'], g['camera_lens_to_shell'], g['header_pins_to_shell'], g['pca_parts_to_deck'], g['cell_to_shelf']))
    w('* Camera view cone, half angle %.0f degrees, %d rays from a 2.4 mm aperture: %s. Lens %.1f mm above ground; nearest floor seen %.0f mm ahead of the nose, optical axis meets the floor %.0f mm ahead of the nose.'
      % (cam['half_angle_deg'], cam['rays'], 'nothing of the robot inside the cone' if not cam['obstructions'] else 'OBSTRUCTED by ' + ', '.join(cam['obstructions']),
         cam['lens_world'][2], cam['nearest_floor_seen_ahead_of_nose_mm'], cam['optical_axis_hits_floor_ahead_of_nose_mm']))
    w('* Face: the whole picture is visible over the GPS from any eye position more than %.0f degrees above the horizon (the glass normal points %.0f degrees up).'
      % (max(r['face_visibility']['min_eye_elevation_to_see_whole_picture_deg'], 0.0), POD_TILT))
    w('* Ground clearance: hull %.1f mm, nose skid %.1f mm, rear skid on the ground.' % (r['ground_clearance']['hull_mm'], st['support']['nose_skid_clearance_mm']))
    w('* Centre of gravity: X %.1f, Y %.1f (%.1f mm behind the axle), Z %.1f mm. Rear skid carries %.0f %% of the weight, the wheels %.0f %%.'
      % (st['cog_mm'][0], st['cog_mm'][1], st['cog_behind_axle_mm'], st['cog_mm'][2], st['load_on_rear_skid_pct'], 100 - st['load_on_rear_skid_pct']))
    w('* Static tip angles: backwards over the rear skid %.0f degrees, sideways %.0f degrees, forwards %.0f degrees over the nose skid (the nose dips %.0f degrees before that skid touches). '
      'Braking harder than %.2f g rocks the robot onto the nose skid.'
      % (st['tip_back_over_skid_deg'], st['tip_sideways_deg'], st['tip_forward_over_nose_skid_deg'], st['nose_down_until_front_skid_touches_deg'], st['brake_decel_before_nose_dips_g']))
    rev = r['head_turned_180']['collisions']
    w('* Head turned 180 degrees (face forward): the two deck screws and the wire window are symmetric, so it bolts on, but %s'
      % ('it then overlaps: ' + ', '.join('%s into %s' % (c['head_part'], c['hits']) for c in rev) + '. The GPS tray has to move (it is only pinned and glued) before the head is reversed.' if rev else 'nothing collides.'))
    w('\nFull data: `check_report.json` (all parameters, closest pairs, mass list).\n')
    w('## Assembly order\n')
    for i, t in enumerate([
        'Solder leads to the two cell contacts, push them into the pockets in the end walls of the cell bay, feed the leads up through the shelf slots.',
        'Solder motor leads. Drop both motors into the saddle from above, shafts through the wall slots, tails to the middle. Fit the clamp (4 screws).',
        'Fit the switch (lever through the rear wall), fuse and DRV8833 on the shelf; wire cell -> fuse -> switch -> DRV8833 VM and the board BAT lead.',
        'Lay the PCA9685 with its rear holes over the two pegs on the rear posts and screw its front to the front block (2 screws); wire PWM outputs to the DRV8833 inputs.',
        'Head: put the BOOT plunger into its half bore in the face shell, lay the board in face-down, solder the body wires to the header pins and lead them down the wire channel, close with the camera-side shell (3 screws from the face side). Glue the ears, push in the antenna.',
        'Pass the head wires through the deck window, screw the head to the deck from below (2 screws).',
        'Connect I2C/power wires to the PCA9685, hook the deck tongues into the nose slots, lower the deck, 2 screws at the rear.',
        'Pin and glue the GPS tray, plug the GPS, lead its wires through the deck hole.',
        'Press the wheels onto the D shafts, fit the O-rings, screw in the nose skid.',
        'Insert the cell from below, close the door (tabs in the rear slots first, then 1 screw).',
    ], 1):
        w('%d. %s' % (i, t))
    w('\n## Verify before printing\n')
    w('Everything below was taken from a drawing, a datasheet habit or a guess - measure it and correct the named parameter:\n')
    for a in ASSUMPTIONS:
        w('* ' + a)
    w('\n## Not done\n')
    w('* No print, no fit test, no load test. Wall and boss strength were not analysed beyond rules of thumb (2 mm walls, 5 mm bosses).\n'
      '* No encoder provision: encoder N20 motors are too long for this width.\n'
      '* The battery contacts, switch and fuse are envelopes, not chosen part numbers.\n'
      '* Bumper switch, distance sensor, speaker or LED in the antenna are not modelled (GPIO18 and the I2C bus are free for them).\n'
      '* Cable lengths are not modelled; the wire window is 13 x 7 mm, enough for about ten 26 AWG wires.')
    open(os.path.join(HERE, 'MECHANICS.md'), 'w', encoding='utf-8', newline='\n').write('\n'.join(L) + '\n')
    print('DOC written')


if __name__ == '__main__':
    args = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else ['build', 'check', 'render', 'doc']
    if 'build' in args:
        do_build()
    if 'check' in args:
        do_check()
    if 'render' in args:
        do_render()
    if 'doc' in args:
        do_doc()
