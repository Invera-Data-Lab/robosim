"""3D-printable chassis for the final_robot_8s build, for import into Tinkercad.

Robot frame as in Webots (protos/FinalRobot.proto): x forward, y left, z up,
millimetres, origin under the robot centre. Axle at x = 8 mm, 20 mm up
(40 mm wheels).

Version 2: wide and low. The body uses the room the rules and the arena allow
(see README): a 112 mm base with the wheels outside it (125 mm track), the
battery and power modules inside the base, and one flat 144 mm top deck for
the controller boards. No board stack.

Printed parts (each STL is laid flat, ready to slice):
  base_<L>.stl          floor plate, walls with the 8 VL53L0X mounts, line-bar
                        crossbar; inside: battery and power modules (layout L)
  electronics_deck_<L>.stl  top deck: holes for the chosen electronics layout,
                        camera tower, claw masts
  motor_cradle.stl      x2, clamps an N20 motor under the floor plate
  caster.stl            rear ball caster for a 1/2" (12.7 mm) ball
<L> is the electronics layout (layouts.py): A = low centre of gravity,
B = everything on the deck.

Run:  python make_chassis.py   (needs numpy, matplotlib, manifold3d)
"""
import math
import struct
from pathlib import Path

import numpy as np
from manifold3d import Manifold as M

OUT = Path(__file__).resolve().parent
SEG = 48

# ------------------------------------------------------------------ dimensions
# Exact Tronic.lk RB0003 (K346): D-hole Big Rubber Wheel for N20 Motor (43 x 19 mm, 3 mm D-hole)
WHEEL_R, WHEEL_W = 21.5, 19.0
AXLE_X, AXLE_Z = 8.0, 21.5
# Exact Tronic.lk RB0267: GA12-N20 6 V 300 RPM (50:1) gear motor with Hall quadrature encoder.
# Dimensions from the GA12-N20 encoder-motor outline drawing (JGA12-N20 family):
#   3 mm D-shaft x 10 mm (flat at 2.5 mm), Ø4 front bushing boss, 12 x 10 mm section,
#   gearbox 9 mm + motor can 15 mm (= 24 mm), 2 x M1.6 holes 9 mm apart on the gearbox face,
#   encoder PCB 10.5 mm wide, overhangs the 10 mm side by 2.5 mm, JST-SH 6P sticks out 3.6 mm,
#   Ø9.12 magnet disc, encoder section ~5.8 mm.
CRADLE_BOSS_R, CRADLE_BOSS_H, CRADLE_CB_D = 3.7, 2.5, 2.8   # floor boss under each cradle screw, counterbore depth
MOTOR_W, MOTOR_H = 12.0, 10.0      # N20 cross-section: Ø12 can with flats top and bottom (10 mm)
GEARBOX_L, CAN_L = 9.0, 15.0       # gearbox, motor can (24 mm together, per drawing)
ENDCAP_L, ENC_PCB_T, MAGNET_L = 0.8, 1.0, 4.0
ENC_PCB_W, ENC_OVERHANG, ENC_CONN_OUT = 10.5, 2.5, 3.6
MAGNET_D = 9.12
SHAFT_D, SHAFT_FLAT, SHAFT_L = 3.0, 2.5, 10.0
BOSS_D, BOSS_L = 4.0, 0.8
N20_HOLE_SPACING, N20_HOLE_D = 9.0, 1.6
MOTOR_LEN = GEARBOX_L + CAN_L + ENDCAP_L + ENC_PCB_T + MAGNET_L   # 29.8 mm gearbox face to back of magnet
# Motors are rolled 180 deg about their own axis: the encoder overhang and its JST-SH socket point UP through a slot
# in the floor plate, so the 6-wire lead goes straight up into the electronics bay (pointing down, the wires ended
# 6 mm above the arena floor). 180 deg keeps the 12 x 10 mm section, so the cradle is unchanged.
MOTOR_ROLL_DEG = 180
ENC_SLOT_X = (AXLE_X - 6.0, AXLE_X + 6.0)          # floor-plate slot over the encoder board + socket
ENC_SLOT_ABS_Y = (26.5, 32.0)

DECK_Z0, DECK_T = 26.5, 3.0        # floor plate: underside sits on the motors (AXLE_Z + MOTOR_H/2)
DECK_Z1 = DECK_Z0 + DECK_T
WALL_T = 2.0
BX_F, BX_R, BY = 42.0, -60.0, 56.0  # base front x, rear x, half width
CHAMFER = 80.0                     # front corners cut at x + |y| = CHAMFER (the 45 / 70 deg sensors sit there)
WALL_TOP = 58.0
TOP_T = 3.0                        # electronics deck thickness
TOF_Z = 45.0                       # VL53L0X sensor centre height
M3, M3_TAP, M2, M2_TAP = 3.4, 2.8, 2.3, 1.8   # clearance / self-tap

WHEEL_GAP = 4.0                    # gearbox face to the wheel's tyre / rim face (was 1.5: no room for the hub boss)
HUB_BOSS_D, HUB_BOSS_L = 10.0, 3.0 # plastic hub boss round the D-hole on the wheel's inner side; 1 mm left to the gearbox
GEARBOX_Y = BY                     # motors under the floor plate, gearbox at its edge
WHEEL_Y = GEARBOX_Y + WHEEL_GAP + WHEEL_W / 2   # wheel centre, = track / 2

# Top deck: straight front at x = 44 (claw masts), widened to 152 mm (matching 153 mm RB0003 tires!)
DECK2_X = (-66.0, 44.0)
DECK2_Y = 76.0
DECK2_REAR_R = 24.0

# VL53L0X positions on the real chassis (name, x, y, yaw deg, kind): module front face.
# 5 x CJVL53L0XV2 (purple, 25 x 11.7 mm, 2 x M3 holes at 19.7 mm spacing)
# 3 x GY-530      (blue, 13.3 x 10.5 mm, 1 x M3 hole, no washer (chip beside the hole) + anti-rotation rails)
# ds_fr70 uses mirrored 'gy530_r' (180 deg in-plane) so its rear M3 nut clears ds_fr45 comfortably.
TOF = [('ds_f', 44.1, 0.0, 0, 'vl53v2'), ('ds_fl45', 39.0, 44.0, 45, 'vl53v2'), ('ds_fr45', 39.0, -44.0, -45, 'vl53v2'),
       ('ds_fl70', 29.7, 53.0, 70, 'gy530'), ('ds_fr70', 29.7, -53.0, -70, 'gy530_r'),
       ('ds_l', -30.0, 58.1, 90, 'vl53v2'), ('ds_r', -30.0, -58.1, -90, 'vl53v2'), ('ds_b', -62.1, 0.0, 180, 'gy530')]
TOF_SPECS = {
    # rows: the header pin groups, (u, v) of each pin on the module face (u across, v up), 2.54 mm pitch.
    # CJVL53L0XV2 (seller photo, 25 x 12 mm): one row of 6 along the long edge opposite the chip:
    #   VCC GND SCL SDA GPIO1 XSHUT.
    # GY-530 (seller photo, 13.3 x 10.5 mm): 4 pins VIN GND SCL SDA along the short edge away from the hole,
    #   and 2 pins XSHUT GPIO1 on the hole's short edge, below the hole. gy530_r = the same board turned 180 deg.
    'vl53v2':  dict(pad=(14.0, 25.0, 3.0), pcb=(11.7, 25.0), holes=[(0.0, -9.85), (0.0, 9.85)], screw='M3', length=8, washer=0.0,
                    rows=[[(-4.58, (k - 2.5) * 2.54) for k in range(6)]]),
    # GY-530: no washer: the VL53L0X package sits 2.8 mm from the hole centre (photo), so a 7 mm M3 washer would
    # press on it; the bare M3 head (5.5 mm) clears. The XSHUT / GPIO1 pair is beside the hole, where a Dupont
    # plug meets the M3 nut behind the wall: solder those two wires (solder_rows).
    'gy530':   dict(pad=(14.0, 16.5, 3.0), pcb=(10.5, 13.3), holes=[(2.2, 3.6)], screw='M3', length=10, washer=0.0,
                    rows=[[(u, -5.35) for u in (3.81, 1.27, -1.27, -3.81)], [(u, 5.35) for u in (-1.27, -3.81)]],
                    solder_rows=[1]),
}
TOF_SPECS['gy530_r'] = dict(TOF_SPECS['gy530'], holes=[(-2.2, -3.6)],
                            rows=[[(-u, -v) for u, v in row] for row in TOF_SPECS['gy530']['rows']])
TOF_PINS, TOF_PIN_PITCH = 6, 2.54
TOF_HDR_BACK = 2.5                 # header plastic behind the PCB
TOF_PLUG_L = 14.0                  # Dupont 1x6 housing pushed onto the pins, wires leave from its back
TOF_SLOT_DEPTH = 20.0              # pad + wall slot depth behind the module (into the hollow bay)
# How each module's 6 wires attach: 'dupont' = straight header + 1x6 Dupont plug (17 mm behind the board);
# 'solder' = wires soldered to the header pins cut to 2 mm (4.5 mm behind the board, inside the wall slot).
# Solder where a plug would not fit: ds_f / ds_b (battery holder right behind), ds_fr70 (crosses ds_fr45's plug).
TOF_CONN = {'ds_f': 'solder', 'ds_b': 'solder', 'ds_fr70': 'solder'}
TOF_PAD = (14.0, 25.0, 3.0)        # default pad thickness reference
TOF_MOD_T = 2.0                    # module board + chip in front of the pad

# 8-bit red line hunting sensor (Tronic.lk MD0167, 66.0 x 16.0 x 1.6 mm):
# 2 x M3 mounting holes spaced 37.0 mm apart (±18.5 mm), on 15 mm tronic.lk M3 standoffs.
LINE_X0, LINE_X1 = 28.0, 44.0      # 16.0 mm wide PCB (IR emitters at x = 41.3, header at x = 29.3)
LINE_HALF_Y = 33.0                 # 66.0 mm long PCB
LINE_STANDOFF = 15.0               # exact tronic.lk M3 hex standoff length
LINE_T = 1.6
LINE_Z0 = DECK_Z0 - LINE_STANDOFF - LINE_T  # 8.4 mm (IR emitters at z = 5.9 mm, optimal 3..9.5 mm)
LINE_HOLE_X, LINE_HOLE_Y = 31.4, 18.5

# Exact Tronic.lk RB0265 (12D) Stainless Steel Ball Transfer Caster (Ø12 ball, Ø16.5 body, 17 mm height, M5 stud)
CASTER_X, BALL_D = -54.0, 12.0
RB0265_BODY_H = 17.0               # ball bottom (z=0) to housing shoulder (z=17.0 mm)
RB0265_BODY_D = 16.5

# Tilting camera (make_camera.py): the whole ESP32-CAM turns about a y axis
# on an SG90 held by a tower at the front right and a coaxial pivot support at the front left.
CAM_AXIS_X, CAM_AXIS_Z = 34.0, 79.0
CAM_Y = 5.0                        # ESP32-CAM centre, lying sideways; the lens ends up at y = -4.75
CAM_TOWER_HOLES = [(20.0, -25.2), (34.0, -25.2)]
CAM_PIVOT_HOLES = [(20.0, 34.0), (34.0, 36.4)]

LUG_X = (-48.0, 14.0)
LUG_Y = BY + 3.0
CRADLE_Y = (GEARBOX_Y - 22.0, GEARBOX_Y - 4.0)
CRADLE_HOLES = [(AXLE_X + sx, s * sum(CRADLE_Y) / 2) for sx in (-11.2, 11.2) for s in (1, -1)]
CASTER_HOLES = [(CASTER_X, s * 13.5) for s in (1, -1)]
MAST_HOLES = [(25.0, s * 42.5) for s in (1, -1)] + [(41.0, s * 46.0) for s in (1, -1)]


# ------------------------------------------------------------------ helpers
def box(x0, x1, y0, y1, z0, z1):
    return M.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl(x, y, z0, z1, r, n=SEG):
    return M.cylinder(z1 - z0, r, r, n).translate([x, y, z0])


def cone(x, y, z0, z1, r0, r1, n=SEG):
    return M.cylinder(z1 - z0, r0, r1, n).translate([x, y, z0])


def cyl_axis(p, axis, r, length, n=SEG):
    """Cylinder starting at p along a unit axis in the xy plane or along y."""
    c = M.cylinder(length, r, r, n)
    ax = np.array(axis, float)
    if abs(ax[1]) > 0.99:
        c = c.rotate([-90 if ax[1] > 0 else 90, 0, 0])
    else:
        yaw = math.degrees(math.atan2(ax[1], ax[0]))
        c = c.rotate([0, 90, 0]).rotate([0, 0, yaw])
    return c.translate(p)


def hull(pts):
    return M.hull_points([list(map(float, p)) for p in pts])


def rplate(x0, x1, y0, y1, z0, z1, r):
    return M.batch_hull([cyl(x, y, z0, z1, r) for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r)])


def slot(x0, y0, x1, y1, z0, z1, r):
    return M.batch_hull([cyl(x0, y0, z0, z1, r), cyl(x1, y1, z0, z1, r)])


def union(parts):
    return M.batch_boolean(parts, 0) if len(parts) > 1 else parts[0]


def csk(x, y, ztop):
    """M3 countersunk hole, head flush with the top face at ztop."""
    return union([cyl(x, y, ztop - 20, ztop + 1, M3 / 2), cone(x, y, ztop - 1.8, ztop + 0.01, M3 / 2, 3.2)])


def nut_trap(x, y, z0, depth):
    return M.cylinder(depth, 3.38, 3.38, 6).translate([x, y, z0])  # M3 nut (5.5 AF) + 0.35 mm FDM clearance (5.85 AF)


def frame(yaw):
    a = math.radians(yaw)
    return np.array([math.cos(a), math.sin(a), 0.0]), np.array([-math.sin(a), math.cos(a), 0.0])


# ------------------------------------------------------------------ base
def outline(inset=0.0):
    """Base footprint: rectangle with the two front corners chamfered."""
    bx, rx, by, k = BX_F - inset, BX_R + inset, BY - inset, CHAMFER - inset * math.sqrt(2)
    return [(rx, -by), (rx, by), (k - by, by), (bx, k - bx), (bx, bx - k), (k - by, -by)]


def prism(pts, z0, z1):
    return hull([(x, y, z) for x, y in pts for z in (z0, z1)])


def tof_pad(sx, sy, yaw, kind='vl53v2'):
    d, t = frame(yaw)
    spec = TOF_SPECS[kind]
    w, h, th = spec['pad']
    c = np.array([sx, sy, TOF_Z]) - d * TOF_MOD_T            # outer face centre
    z0, z1 = TOF_Z - h / 2, TOF_Z + h / 2
    face = [c + t * u + np.array([0, 0, z - TOF_Z]) for u in (-w / 2, w / 2) for z in (z0, z1)]
    pts = face + [p - d * th for p in face]
    # brace back to the wall: project each point onto the nearest wall face,
    # dropping 45 deg below so nothing overhangs when printed upright
    brace = []
    for p in pts:
        q = p.copy()
        xw = BX_F if p[0] > 0 else -BX_R
        dx, dy = xw - abs(p[0]), BY - abs(p[1])
        if dx < dy:
            q[0] = math.copysign(xw - WALL_T, p[0]); off = abs(p[0]) - (xw - WALL_T)
        else:
            q[1] = math.copysign(BY - WALL_T, p[1]); off = abs(p[1]) - (BY - WALL_T)
        if off > 0:
            q[2] = max(DECK_Z1, p[2] - off)
        brace.append(q)
    pad = hull(pts + brace)
    # trim: nothing in front of the module face, nothing inside the base
    front = hull([c + d * a + t * u + np.array([0, 0, v]) for a in (0, 60) for u in (-60, 60) for v in (-60, 60)])
    bay = prism(outline(WALL_T), DECK_Z0, WALL_TOP + 1)
    pad = pad - front - bay
    # For single-screw GY-530 modules, add shallow side rails to prevent rotation
    is_gy = kind.startswith('gy530')
    if is_gy:
        pw, ph = spec['pcb']
        rails = []
        for s in (1, -1):
            u0, u1 = sorted((s * (pw / 2 + 0.3), s * (w / 2)))
            rails.append(hull([c + d * a + t * u + np.array([0, 0, dz])
                               for a in (-0.5, 1.2) for u in (u0, u1) for dz in (-ph / 2, ph / 2)]))
        pad = union([pad] + rails)
    # header slot through pad and wall over the 6-pin row (header plastic + Dupont plug pass through it to the
    # inside of the base), notched open to the pad edge on that side; M3 holes + Ø9.2 mm rear wrench/nut seat
    wins = []
    for row in spec['rows']:
        us, vs = [p[0] for p in row], [p[1] for p in row]
        u0, u1, v0, v1 = min(us) - 1.9, max(us) + 1.9, min(vs) - 1.9, max(vs) + 1.9
        if max(us) - min(us) < 0.1:                      # column of pins: open towards the nearer side edge
            u0, u1 = (-w / 2 - 1.0, u1) if us[0] < 0 else (u0, w / 2 + 1.0)
        else:                                            # row of pins: open towards the nearer top / bottom edge
            v0, v1 = (-h / 2 - 1.0, v1) if vs[0] < 0 else (v0, h / 2 + 1.0)
        wins.append(hull([c + d * a + t * u + np.array([0, 0, dz])
                          for a in (1, -TOF_SLOT_DEPTH) for u in (u0, u1) for dz in (v0, v1)]))
    win = union(wins)
    hole_r = M3 / 2
    seat_r = 4.6                                             # clears a 9 mm hex socket/spanner behind the pad
    holes = [cyl_axis(c + d * 1 + t * u + np.array([0, 0, dz]), -d, hole_r, 10, 16)
             for u, dz in spec['holes']]
    seats = [cyl_axis(c - d * th + t * u + np.array([0, 0, dz]), -d, seat_r, 7, 24)
             for u, dz in spec['holes']]
    return pad, union([win] + holes + seats)


def make_base(layout='C'):
    from layouts import base_cuts
    solid = [
        prism(outline(), DECK_Z0, DECK_Z1),
        rplate(28, 44, -40, 40, DECK_Z0, DECK_Z1, 3),        # line sensor crossbar
    ]
    walls = prism(outline(), DECK_Z1 - 0.01, WALL_TOP) - prism(outline(WALL_T), DECK_Z0, WALL_TOP + 1)
    solid.append(walls)
    cuts = []
    for _, sx, sy, yaw, kind in TOF:
        pad, cut = tof_pad(sx, sy, yaw, kind)
        solid.append(pad)
        cuts.append(cut)
    for _, sx, sy, yaw, kind in TOF:                 # keep every module and its beam clear of the other pads
        d, t = frame(yaw)
        pw, ph = TOF_SPECS[kind]['pcb']
        c = np.array([sx, sy, TOF_Z]) - d * TOF_MOD_T
        cuts.append(hull([c + d * a + t * u + np.array([0, 0, v])
                          for a in (0, 40) for u in (-pw / 2 - 0.25, pw / 2 + 0.25) for v in (-ph / 2 - 0.25, ph / 2 + 0.25)]))
    # lugs for the electronics deck: outside the side walls, 45 deg underside
    for lx in LUG_X:
        for s in (1, -1):
            y0 = s * BY
            solid.append(hull([[lx + u, y0, WALL_TOP] for u in (-4, 4)] + [[lx + u, s * (BY + 6), WALL_TOP] for u in (-4, 4)]
                              + [[lx + u, s * (BY + 6), WALL_TOP - 3] for u in (-4, 4)]
                              + [[lx + u, y0, WALL_TOP - 9] for u in (-4, 4)]))
            cuts.append(cyl(lx, s * LUG_Y, WALL_TOP - 12, WALL_TOP + 1, M3_TAP / 2))
    # motor cradles: pan-head screws from inside, sunk flush in a counterbore (a 2.5 mm boss under the floor
    # keeps 2.7 mm of plastic below the head; the cradle has a pocket for it) because the BMS and TB6612 sit
    # over them. Caster: pan heads on the floor (nothing above). Nuts underneath + M5 stud hole for the RB0265.
    for x, y in CRADLE_HOLES:
        solid.append(cyl(x, y, DECK_Z0 - CRADLE_BOSS_H, DECK_Z0 + 0.1, CRADLE_BOSS_R, 24))
        cuts.append(cyl(x, y, DECK_Z1 - CRADLE_CB_D, DECK_Z1 + 1, 3.1, 24))
    for x, y in CRADLE_HOLES + CASTER_HOLES:
        cuts.append(cyl(x, y, DECK_Z1 - 20, DECK_Z1 + 1, M3 / 2))
    cuts.append(cyl(CASTER_X, 0.0, DECK_Z0 - 1.0, DECK_Z1 + 1.0, 2.7, 24))
    # line sensor board: M3 slots at x = 31.4 (spacing 30..45 mm, nominal 37 mm) + 11-pin wire pass-through
    for s in (1, -1):
        cuts.append(slot(LINE_HOLE_X, s * 15.0, LINE_HOLE_X, s * 22.5, DECK_Z0 - 1, DECK_Z1 + 1, M3 / 2))
    cuts.append(box(27.5, 30.8, -13.5, 13.5, DECK_Z0 - 1, DECK_Z1 + 1))
    # motor cables, beside the battery
    for s in (1, -1):
        y0, y1 = sorted((s * 22, s * 30))
        cuts.append(box(-8, 0, y0, y1, DECK_Z0 - 1, DECK_Z1 + 1))
    # rear wall: power switch (6.5 mm toggle) and DC charge jack (8 mm)
    cuts.append(cyl_axis([BX_R - 1, -14, 52], [1, 0, 0], 3.25, 4))
    cuts.append(cyl_axis([BX_R - 1, 14, 52], [1, 0, 0], 4.0, 4))
    from layouts import base_adds
    solid += base_adds(layout)
    cuts += base_cuts(layout)
    return union(solid) - union(cuts)


# ------------------------------------------------------------------ motor cradle
def make_cradle():
    """In robot coordinates for the left motor (y > 0), with generous walls around M3 nut traps."""
    y0, y1 = CRADLE_Y
    yh = (y0 + y1) / 2
    zb = AXLE_Z - MOTOR_H / 2 - 2.8
    body = box(AXLE_X - 16, AXLE_X + 16, y0, y1, zb, DECK_Z0)
    nuts = [nut_trap(AXLE_X + sx, yh, zb - 0.01, 2.7) for sx in (-11.2, 11.2)]
    channel = box(AXLE_X - MOTOR_W / 2 - 0.15, AXLE_X + MOTOR_W / 2 + 0.15, y0 - 1, y1 + 1,
                  AXLE_Z - MOTOR_H / 2 - 0.1, DECK_Z0 + 1)
    holes = [cyl(AXLE_X + sx, yh, zb - 1, DECK_Z0 + 1, M3 / 2) for sx in (-11.2, 11.2)]
    pockets = [cyl(AXLE_X + sx, yh, DECK_Z0 - CRADLE_BOSS_H - 0.3, DECK_Z0 + 1, CRADLE_BOSS_R + 0.3, 24) for sx in (-11.2, 11.2)]
    return body - union([channel] + holes + nuts + pockets)


# ------------------------------------------------------------------ caster (RB0265 12D M5 spacer mount)
def make_caster():
    """Printed 9.5 mm spacer mount for Tronic.lk RB0265 (12D) stainless steel ball caster (M5 stud).
    RB0265 sits from z = 0..17.0 mm; this mount bridges z = 17.0..DECK_Z0 (26.5 mm) with an M5 bore
    and captive M5 nut recess so the M5 stud bolts in cleanly with 0 mm protrusion into the battery bay.
    """
    z_sh = RB0265_BODY_H              # 17.0 mm shoulder of RB0265 housing
    fl_z0 = DECK_Z0 - 4.0
    body = union([
        cyl(CASTER_X, 0, z_sh, DECK_Z0, 10.5, 36),
        rplate(CASTER_X - 7.0, CASTER_X + 7.0, -18.5, 18.5, fl_z0, DECK_Z0, 3.0),
    ])
    # M5 through-bore (Ø5.4 mm) + captive M5 hex nut trap (8.1 mm AF, 4.2 mm tall) inside the spacer
    m5_bore = cyl(CASTER_X, 0, z_sh - 1.0, DECK_Z0 + 1.0, 2.7, 24)
    m5_nut  = cyl(CASTER_X, 0, z_sh + 3.0, z_sh + 7.4, 8.2 / 2.0 / math.cos(math.pi / 6.0), 6)
    cuts = [m5_bore, m5_nut]
    for x, y in CASTER_HOLES:
        cuts.append(cyl(x, y, fl_z0 - 1.0, DECK_Z0 + 1.0, M3 / 2.0))
        cuts.append(nut_trap(x, y, fl_z0 - 0.01, 2.7))
    return body - union(cuts)


def rb0265_caster_meshes():
    """Exact visual model of Tronic.lk RB0265 (12D) Stainless Steel Ball Caster (Ø12 ball, 17 mm body, M5 stud)."""
    ball = M.sphere(BALL_D / 2.0, 36).translate([CASTER_X, 0.0, BALL_D / 2.0])
    # Galvanized steel housing: Ø16.5 mm upper cup (z=2.5..14.0) + Ø13.0 mm lower base (z=14.0..17.0)
    housing = union([
        cyl(CASTER_X, 0.0, 2.5, 13.5, RB0265_BODY_D / 2.0, 36),
        cyl(CASTER_X, 0.0, 13.5, RB0265_BODY_H, 13.0 / 2.0, 32),
    ]) - M.sphere(BALL_D / 2.0 + 0.3, 32).translate([CASTER_X, 0.0, BALL_D / 2.0])
    # M5 threaded stud rising into spacer mount (trimmed/seated inside M5 captive nut at z=26.5)
    stud = cyl(CASTER_X, 0.0, RB0265_BODY_H, DECK_Z0 + 2.5, 2.5, 20)
    return ball, union([housing, stud])


# ------------------------------------------------------------------ electronics deck
def deck_outline(z0, z1):
    r = DECK2_REAR_R
    return M.batch_hull([cyl(DECK2_X[0] + r, s * (DECK2_Y - r), z0, z1, r, 64) for s in (1, -1)]
                        + [cyl(DECK2_X[1] - 6, s * (DECK2_Y - 6), z0, z1, 6) for s in (1, -1)])


def make_deck2(layout='C'):
    from layouts import deck_cuts
    z0, z1 = WALL_TOP, WALL_TOP + TOP_T
    solid = deck_outline(z0, z1)
    cuts = [cyl(x, y, z0 - 1, z1 + 1, M3 / 2) for x, y in CAM_TOWER_HOLES + CAM_PIVOT_HOLES + MAST_HOLES]
    for lx in LUG_X:
        for s in (1, -1):
            cuts.append(cyl(lx, s * LUG_Y, z0 - 1, z1 + 1, M3 / 2))
    # wire openings: centre (base -> deck), sides (ToF, motors), camera cable
    cuts.append(slot(-18, 0, 0, 0, z0 - 1, z1 + 1, 7))
    for s in (1, -1):
        cuts.append(slot(-40, s * 48, -26, s * 48, z0 - 1, z1 + 1, 3))
        cuts.append(slot(0, s * 48, 8, s * 48, z0 - 1, z1 + 1, 3))
    cuts += deck_cuts(layout)
    from layouts import deck_adds
    return union([solid] + deck_adds(layout)) - union(cuts)


def tof_module(sx, sy, yaw, kind='vl53v2'):
    """Exact PCB + VL53L0X chip solid for a CJVL53L0XV2 (purple) or GY-530 (blue) module."""
    d, t = frame(yaw)
    c = np.array([sx, sy, TOF_Z]) - d * TOF_MOD_T
    spec = TOF_SPECS[kind]
    if kind == 'vl53v2':
        # Center rectangular PCB (11.7 x 15.7) + 2 rounded mounting ears (5.0 mm wide, span 25.0 mm)
        body = hull([c + t * u + np.array([0, 0, v]) + d * th
                     for u in (-11.7 / 2, 11.7 / 2) for v in (-15.7 / 2, 15.7 / 2) for th in (0, 1.6)])
        ears = []
        for s in (1, -1):
            ears.append(M.batch_hull([
                cyl_axis(c + np.array([0, 0, s * 9.85]), d, 2.5, 1.6, 20),
                hull([c + t * u + np.array([0, 0, v]) + d * th
                      for u in (-2.5, 2.5) for v in (s * 7.5, s * 9.85) for th in (0, 1.6)]),
            ]))
        pcb = union([body] + ears)
        # VL53L0X laser sensor chip on front face (offset 1.5 mm toward +u from center)
        chip = hull([c + t * u + np.array([0, 0, v]) + d * th
                     for u in (1.5 - 1.2, 1.5 + 1.2) for v in (-2.2, 2.2) for th in (1.6, 2.6)])
    else:
        # Compact GY-530 blue PCB (10.5 x 13.3 x 1.6 mm), single 3.0 mm hole
        pcb = hull([c + t * u + np.array([0, 0, v]) + d * th
                    for u in (-10.5 / 2, 10.5 / 2) for v in (-13.3 / 2, 13.3 / 2) for th in (0, 1.6)])
        # VL53L0X optical package is shifted slightly away from the corner mounting hole
        cu, cv = ((-4.6, -0.1), (0.85, 1.95)) if kind == 'gy530' else ((0.1, 4.6), (-1.95, -0.85))   # measured from photo
        chip = hull([c + t * u + np.array([0, 0, v]) + d * th
                     for u in cu for v in cv for th in (1.6, 2.6)])
    holes = [cyl_axis(c - d * 0.5 + t * u + np.array([0, 0, dz]), d, 1.6, 2.6, 16)
             for u, dz in spec['holes']]
    return (pcb - union(holes)), chip


def tof_header(sx, sy, yaw, kind='vl53v2', conn='dupont'):
    """Header pins on the back of a ToF module + what attaches to them: (plastic, pins, plugs or solder joints).
    One header strip (and one Dupont plug) per pin row of that module type."""
    d, t = frame(yaw)
    c = np.array([sx, sy, TOF_Z]) - d * TOF_MOD_T                # module back face
    pt = lambda a, u, v: c + d * a + t * u + np.array([0, 0, v])
    back = 6.0 if conn == 'dupont' else 2.0                           # solder: pins cut to 2 mm
    plastics, pins, ends = [], [], []
    for ri, row in enumerate(TOF_SPECS[kind]['rows']):
        rconn = 'solder' if ri in TOF_SPECS[kind].get('solder_rows', []) else conn
        back = 6.0 if rconn == 'dupont' else 2.0
        us, vs = [p[0] for p in row], [p[1] for p in row]
        box_ = lambda a0, a1, m: hull([pt(a, u, v) for a in (a0, a1)
                                       for u in (min(us) - m, max(us) + m) for v in (min(vs) - m, max(vs) + m)])
        plastics.append(box_(-TOF_HDR_BACK, -0.05, 1.27))
        for u, v in row:
            pins.append(hull([pt(a, u + du, v + dv) for a in (-TOF_HDR_BACK - back, 2.2) for du in (-0.32, 0.32) for dv in (-0.32, 0.32)]))
            if rconn != 'dupont':                                     # solder joint + wire stub on each pin
                ends.append(hull([pt(a, u + du, v + dv) for a in (-TOF_HDR_BACK - 2.0, -TOF_HDR_BACK - 0.3)
                                  for du in (-0.75, 0.75) for dv in (-0.75, 0.75)]))
        if rconn == 'dupont':
            ends.append(box_(-TOF_HDR_BACK - 0.6 - TOF_PLUG_L, -TOF_HDR_BACK - 0.6, 1.3))
    return union(plastics), union(pins), union(ends)


def line_sensor_module():
    """Exact 8-bit red line hunting sensor (Tronic.lk MD0167, 66 x 16 mm, 2 x M3 holes at 37 mm)."""
    pcb = box(LINE_X0, LINE_X1, -LINE_HALF_Y, LINE_HALF_Y, LINE_Z0, LINE_Z0 + LINE_T)
    holes = [cyl(LINE_HOLE_X, s * LINE_HOLE_Y, LINE_Z0 - 1, LINE_Z0 + LINE_T + 1, 1.6, 16) for s in (1, -1)]
    pcb = pcb - union(holes)
    # 8 IR emitter/phototransistor pairs along front underside (x = 41.3, 8.0 mm pitch, z = 6.5..9.0)
    sensors = [box(39.5, 43.0, y - 2.2, y + 2.2, LINE_Z0 - 2.5, LINE_Z0)
               for y in np.linspace(-28.0, 28.0, 8)]
    # 11-pin header along rear top edge (x = 29.3, 2.54 mm pitch)
    hdr = box(28.0, 30.6, -13.97, 13.97, LINE_Z0 + LINE_T, LINE_Z0 + LINE_T + 2.5)
    pins = [box(29.0, 29.64, y - 0.32, y + 0.32, LINE_Z0 + LINE_T, LINE_Z0 + LINE_T + 8.5)
            for y in np.linspace(-12.7, 12.7, 11)]
    return pcb, union(sensors + [hdr]), union(pins)


def rb0267_motor_meshes(side=1):
    """Exact visual model of Tronic.lk RB0267 (GA12-N20 6V 300RPM + Hall Encoder):
      - Brass metal gearbox: 12.0 x 10.0 x 9.0 mm (at outer edge GEARBOX_Y)
      - Steel DC motor can:  12.0 x 10.0 x 15.0 mm (with rounded 12 mm side arcs)
      - Rear Hall encoder PCB + magnetic disk + 6-pin connector: 7.0 mm (total 31.0 mm)
      - Steel D-shaft: Ø3.0 mm x 9.0 mm extending from GEARBOX_Y into RB0003 wheel hub
    """
    def yspan(d0, d1):
        return sorted((side * (GEARBOX_Y - d1), side * (GEARBOX_Y - d0)))

    # 1) Gold/brass gearbox (0..9.0 mm inward from GEARBOX_Y)
    g0, g1 = yspan(0.0, 9.0)
    gearbox = box(AXLE_X - MOTOR_W / 2, AXLE_X + MOTOR_W / 2, g0, g1,
                  AXLE_Z - MOTOR_H / 2, AXLE_Z + MOTOR_H / 2)
    # 2) Silver motor body (9.0..24.0 mm inward, 12x10 mm flattened cylinder profile)
    m0, m1 = yspan(9.0, 24.0)
    can = cyl_axis([AXLE_X, m0, AXLE_Z], [0, 1, 0], MOTOR_W / 2, m1 - m0, 28) ^ box(
        AXLE_X - MOTOR_W / 2, AXLE_X + MOTOR_W / 2, m0, m1,
        AXLE_Z - MOTOR_H / 2, AXLE_Z + MOTOR_H / 2)
    # 3) Rear Hall encoder PCB + magnetic wheel + 6-pin header (24.0..31.0 mm inward)
    e0, e1 = yspan(24.0, 27.0)
    p0, p1 = yspan(27.0, 29.0)
    m_ring = cyl_axis([AXLE_X, e0, AXLE_Z], [0, 1, 0], 4.2, e1 - e0, 24)
    enc_pcb = box(AXLE_X - 6.0, AXLE_X + 6.0, p0, p1, AXLE_Z - 5.5, AXLE_Z + 5.5)
    c0, c1 = yspan(29.0, MOTOR_LEN)
    conn = box(AXLE_X - 5.0, AXLE_X + 5.0, c0, c1, AXLE_Z - 4.0, AXLE_Z + 2.0)
    encoder = union([m_ring, enc_pcb, conn])
    # 4) Ø3.0 mm x 9.0 mm steel D-shaft extending outward from GEARBOX_Y
    sh_y0 = side * GEARBOX_Y if side > 0 else -(GEARBOX_Y + 9.0)
    shaft = cyl_axis([AXLE_X, sh_y0, AXLE_Z], [0, 1, 0], 1.5, 9.0, 18)
    return gearbox, can, encoder, shaft


def rb0003_wheel_meshes(side=1):
    """Exact visual model of Tronic.lk RB0003 (K346) 43x19mm D-hole Big Rubber Wheel for N20."""
    wy = side * WHEEL_Y
    y0 = wy - WHEEL_W / 2
    # Black treaded rubber tire (Ø43 x 19 mm, 18 tread grooves around circumference, Ø27 mm inner rim)
    tire_outer = cyl_axis([AXLE_X, y0, AXLE_Z], [0, 1, 0], WHEEL_R, WHEEL_W, 54)
    grooves = []
    for k in range(18):
        ang = math.radians(k * 20.0)
        gx = AXLE_X + (WHEEL_R - 0.6) * math.cos(ang)
        gz = AXLE_Z + (WHEEL_R - 0.6) * math.sin(ang)
        grooves.append(cyl_axis([gx, y0 - 0.5, gz], [0, 1, 0], 1.15, WHEEL_W + 1.0, 10))
    tire_bore = cyl_axis([AXLE_X, y0 - 0.5, AXLE_Z], [0, 1, 0], 13.5, WHEEL_W + 1.0, 36)
    tire = tire_outer - union(grooves + [tire_bore])
    # White plastic hub (Ø27 mm, recessed slightly inside rubber width, 3 mm D-shaft hole)
    hub_w = WHEEL_W - 2.4
    hub = cyl_axis([AXLE_X, wy - hub_w / 2, AXLE_Z], [0, 1, 0], 13.5, hub_w, 36)
    d_bore = (cyl_axis([AXLE_X, wy - hub_w / 2 - 0.5, AXLE_Z], [0, 1, 0], 1.55, hub_w + 1.0, 20)
              - box(AXLE_X - 2, AXLE_X + 2, wy - hub_w, wy + hub_w, AXLE_Z + SHAFT_FLAT - SHAFT_D / 2 + 0.05, AXLE_Z + 2))
    y_in = wy - side * WHEEL_W / 2                       # inner (body-side) face of the wheel
    boss = cyl_axis([AXLE_X, min(y_in, y_in - side * HUB_BOSS_L), AXLE_Z], [0, 1, 0], HUB_BOSS_D / 2, HUB_BOSS_L, 28)
    boss = boss - cyl_axis([AXLE_X, min(y_in, y_in - side * HUB_BOSS_L) - 0.5, AXLE_Z], [0, 1, 0], 1.55, HUB_BOSS_L + 1, 20)
    hub = union([hub, boss]) - d_bore
    return tire, hub, n20_shaft(side)


# ------------------------------------------------------------------ GA12-N20 encoder motor (Tronic.lk RB0267)
def _n20_y(side, a, b):
    """y range for distances a..b from the gearbox face (positive = outward, towards the wheel)."""
    return sorted((side * (GEARBOX_Y + a), side * (GEARBOX_Y + b)))


def _n20_box(side, a, b, x0, x1, z0, z1):
    y0, y1 = _n20_y(side, a, b)
    return box(AXLE_X + x0, AXLE_X + x1, y0, y1, AXLE_Z + z0, AXLE_Z + z1)


def _n20_cyl(side, a, b, r, n=32):
    y0, y1 = _n20_y(side, a, b)
    return cyl_axis([AXLE_X, y0, AXLE_Z], [0, 1, 0], r, y1 - y0, n)


def n20_shaft(side=1):
    """3 mm steel D-shaft, 10 mm out of the gearbox face, flat 2.5 mm across (flat faces up)."""
    d = _n20_cyl(side, 0.0, SHAFT_L, SHAFT_D / 2, 20)
    return d - _n20_box(side, -1, SHAFT_L + 1, -2, 2, SHAFT_FLAT - SHAFT_D / 2, 2)


def n20_motor_meshes(side=1):
    """Exact visual model of the GA12-N20 encoder motor, [(name, solid, colour)], gearbox face at y = side*GEARBOX_Y.
    Built with the encoder overhang and connector pointing down, then rolled MOTOR_ROLL_DEG about the motor axis
    (180: connector UP through the floor-plate slot, wires straight into the electronics bay)."""
    hw, hh = MOTOR_W / 2, MOTOR_H / 2
    g0, g1 = -GEARBOX_L, 0.0                         # gearbox (inward = negative)
    c0 = g0 - CAN_L                                  # motor can
    e0 = c0 - ENDCAP_L                               # plastic end cap
    p0 = e0 - ENC_PCB_T                              # encoder PCB
    m0 = p0 - MAGNET_L                               # magnet disc back
    plate = 0.8
    holes = union([_n20_cyl(side, -plate - 0.5, 0.5, N20_HOLE_D / 2, 12).translate([sx, 0, 0])
                   for sx in (-N20_HOLE_SPACING / 2, N20_HOLE_SPACING / 2)])
    front = _n20_box(side, -plate, 0, -hw, hw, -hh, hh) - holes
    rear = _n20_box(side, g0, g0 + plate, -hw, hw, -hh, hh)
    gears = union([_n20_cyl(side, g0 + plate, g1 - plate, 5.4, 40) - _n20_box(side, g0, g1, -7, 7, hh - 0.6, 7)
                   - _n20_box(side, g0, g1, -7, 7, -7, -hh + 0.6)]
                  + [_n20_box(side, g0 + plate, g1 - plate, sx - 0.6, sx + 0.6, -0.6, 0.6) for sx in (-4.8, 4.8)])
    boss = _n20_cyl(side, 0.0, BOSS_L, BOSS_D / 2, 24)
    flats = _n20_box(side, c0 - 1, g0 + 0.01, -7, 7, -hh, hh)
    can = _n20_cyl(side, c0, g0, hw, 48) ^ flats
    can = can - union([_n20_box(side, c0 + 4.0, c0 + 11.0, sx - 0.5, sx + 0.5, hh - 0.25, hh + 1) for sx in (-2.5, 2.5)])
    cap = _n20_cyl(side, e0, c0, hw - 0.3, 40) ^ _n20_box(side, e0 - 1, c0 + 1, -7, 7, -hh + 0.3, hh - 0.3)
    pw = ENC_PCB_W / 2
    pcb = _n20_box(side, p0, e0, -pw, pw, -hh - ENC_OVERHANG, hh - 0.1)
    pcb = pcb - _n20_cyl(side, p0 - 0.5, e0 + 0.5, 1.6, 16)        # shaft clearance hole for the magnet hub
    magnet = _n20_cyl(side, m0, m0 + 2.6, MAGNET_D / 2, 40) + _n20_cyl(side, m0 + 2.6, p0, 1.6, 16)
    zc1 = -hh - ENC_OVERHANG + 4.25 - ENC_CONN_OUT                  # JST-SH 6P side entry, 8.0 x 4.25 x 2.9 mm
    conn = _n20_box(side, p0 - 2.9, p0, -4.0, 4.0, -hh - ENC_OVERHANG - ENC_CONN_OUT, zc1 + ENC_CONN_OUT - 0.0)
    conn = conn - _n20_box(side, p0 - 2.5, p0 - 0.4, -3.5, 3.5, -hh - ENC_OVERHANG - ENC_CONN_OUT - 1,
                           -hh - ENC_OVERHANG - ENC_CONN_OUT + 3.0)
    pads = union([_n20_box(side, e0 + 0.0, e0 + 0.05, -2.75 + k * 1.1 - 0.35, -2.75 + k * 1.1 + 0.35,
                           -hh - ENC_OVERHANG + 0.4, -hh - ENC_OVERHANG + 1.6) for k in range(6)])
    wcols = ['#f2f2f2', '#d62828', '#111111', '#1f5fd6', '#2a9d3a', '#f2c200']   # M1 M2 VCC GND C1 C2 (RB0267 colours)
    wires = []
    zw = -hh - ENC_OVERHANG - ENC_CONN_OUT
    for k, c in enumerate(wcols):
        y0, y1 = _n20_y(side, p0 - 1.9, p0 - 1.0)
        xk = AXLE_X - 2.75 + k * 1.1
        wires.append((c, box(xk - 0.45, xk + 0.45, y0, y1, AXLE_Z + zw - 4.0, AXLE_Z + zw)))
    out = [('gearbox plates (brass)', union([front, rear]), '#c9a54a'),
           ('gear train', gears, '#a8adb5'),
           ('bushing boss', boss, '#d9b44a'),
           ('motor can', can, '#c8ccd2'),
           ('end cap', cap, '#1c1c1c'),
           ('encoder PCB', union([pcb, pads]), '#1f6b3a'),
           ('encoder magnet', magnet, '#2a2a2a'),
           ('encoder JST-SH 6P', conn, '#efe7d4')]
    out += [(f'wire {k + 1}', m, c) for k, (c, m) in enumerate(wires)]
    if MOTOR_ROLL_DEG:
        roll = lambda m: m.translate([-AXLE_X, 0, -AXLE_Z]).rotate([0, MOTOR_ROLL_DEG, 0]).translate([AXLE_X, 0, AXLE_Z])
        out = [(n, roll(m), c) for n, m, c in out]
    return out


def n20_motor_solid(side=1):
    """One solid of the whole motor for fit and collision checks: the shaft only up to the wheel
    (the 8.5 mm that sits in the wheel hub's D-hole is meant to be there)."""
    return union([m for _, m, _ in n20_motor_meshes(side)] + [_n20_cyl(side, 0.0, WHEEL_GAP - HUB_BOSS_L - 0.05, SHAFT_D / 2, 20)])


# ------------------------------------------------------------------ bought parts (preview / fit checks)
def bought_parts():
    """[(name, solid)] of the drive, battery-free chassis parts."""
    parts = []
    for s, side in ((1, 'L'), (-1, 'R')):
        wy = s * WHEEL_Y
        y_in = wy - s * WHEEL_W / 2
        parts.append((f'wheel {side} (RB0003 43x19mm)', union([
            cyl_axis([AXLE_X, wy - WHEEL_W / 2, AXLE_Z], [0, 1, 0], WHEEL_R, WHEEL_W),
            cyl_axis([AXLE_X, min(y_in, y_in - s * HUB_BOSS_L), AXLE_Z], [0, 1, 0], HUB_BOSS_D / 2, HUB_BOSS_L)])))
        parts.append((f'motor {side}', n20_motor_solid(s)))
    ball, housing = rb0265_caster_meshes()
    parts.append(('caster ball (RB0265 12D steel)', union([ball, housing])))
    for name, sx, sy, yaw, kind in TOF:
        pcb, chip = tof_module(sx, sy, yaw, kind)
        hp, hpins, plug = tof_header(sx, sy, yaw, kind, TOF_CONN.get(name, 'dupont'))
        parts.append((f'ToF {name}', union([pcb, chip])))
        parts.append((f'ToF {name} header + Dupont plug', union([hp, plug])))
    l_pcb, l_sens, l_pins = line_sensor_module()
    parts.append(('line sensor board', union([l_pcb, l_sens, l_pins])))
    return parts


# ------------------------------------------------------------------ export
def stl(man, path):
    mesh = man.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    n = np.cross(b - a, c - a)
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    with open(path, 'wb') as fh:
        fh.write(b'final_robot_8s chassis'.ljust(80, b' '))
        fh.write(struct.pack('<I', len(f)))
        for i in range(len(f)):
            fh.write(struct.pack('<12fH', *n[i], *a[i], *b[i], *c[i], 0))


def to_bed(man, flip=False):
    """Lay a part flat for printing: optionally upside down, min corner at 0."""
    if flip:
        man = man.rotate([180, 0, 0])
    lo = np.array(man.bounding_box()[:3])
    return man.translate(list(-lo))


def printed_parts(layout='C'):
    cradle = make_cradle()
    return {'base': make_base(layout), 'electronics deck': make_deck2(layout), 'motor cradle L': cradle,
            'motor cradle R': cradle.mirror([0, 1, 0]), 'caster': make_caster()}


def main():
    from layouts import LAYOUTS, layout_parts
    for L in LAYOUTS:
        printed = printed_parts(L)
        for k, m in printed.items():
            assert m.status().name == 'NoError' and not m.is_empty(), k
        problems = []
        others = bought_parts() + [(n, m) for n, m, _ in layout_parts(L)]
        for pn, pm in printed.items():
            for bn, bm in others:
                if (bn == 'caster ball' and pn == 'caster') or (bn.startswith('motor') and pn.startswith('motor cradle')):
                    continue
                v = (pm ^ bm).volume()
                if v > 0.5:
                    problems.append(f'{pn} overlaps {bn}: {v:.1f} mm3')
        # electronics against each other
        lp = layout_parts(L)
        for i, (an, am, _) in enumerate(lp):
            for bn, bm, _ in lp[i + 1:]:
                if an.split(' (')[0] == bn.split(' (')[0]:
                    continue
                v = (am ^ bm).volume()
                if v > 0.5:
                    problems.append(f'{an} overlaps {bn}: {v:.1f} mm3')
        print(f'layout {L} fit check:', 'OK' if not problems else '\n  ' + '\n  '.join(problems))
    # Printable STLs come from ONE place: chassis_optimized/make_optimized.py (optimized chassis + Optimus gripper)
    printed = printed_parts('C')

    bp = [m for _, m in bought_parts()]
    allp = union(list(printed.values()) + bp)
    lo, hi = np.array(allp.bounding_box()[:3]), np.array(allp.bounding_box()[3:])
    print(f'track {2 * WHEEL_Y:.1f} mm (AXLE_TRACK = {2 * WHEEL_Y / 1000:.4f})')
    print('overall size (no claw) x/y/z mm:', np.round(hi - lo, 1), 'x from', round(lo[0], 1), 'to', round(hi[0], 1))
    for k, m in printed.items():
        b = np.array(m.bounding_box())
        print(f'  {k:18s} {np.round(b[3:] - b[:3], 1)} mm  {m.volume() / 1000 * 1.24:.0f} g PLA (solid)')
    render(printed, bp)


def shade(m, col, light):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    tri = v[np.asarray(mesh.tri_verts)]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    return tri, np.outer(0.35 + 0.65 * np.clip(n @ light, 0, 1), col)


def render(printed, bp):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    groups = [(m, (0.25, 0.45, 0.80)) for m in printed.values()] + [(m, (0.62, 0.62, 0.62)) for m in bp]
    light = np.array([0.3, -0.5, 0.8]); light /= np.linalg.norm(light)
    fig = plt.figure(figsize=(14, 7))
    for i, (elev, azim, title) in enumerate(((22, -55, 'front left'), (28, 140, 'rear right'))):
        ax = fig.add_subplot(1, 2, i + 1, projection='3d')
        polys, cols = zip(*[shade(m, col, light) for m, col in groups])
        ax.add_collection3d(Poly3DCollection(np.concatenate(polys), facecolors=np.concatenate(cols), edgecolor='none'))
        ax.set_xlim(-80, 80); ax.set_ylim(-80, 80); ax.set_zlim(0, 160)
        ax.set_box_aspect((1, 1, 1)); ax.view_init(elev, azim); ax.set_axis_off()
        ax.set_title(title)
    fig.subplots_adjust(0, 0, 1, 0.95, 0, 0)
    plt.savefig(OUT / 'chassis_preview.png', dpi=100)


if __name__ == '__main__':
    main()
