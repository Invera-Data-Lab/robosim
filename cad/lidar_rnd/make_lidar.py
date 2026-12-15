#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["manifold3d", "numpy"]
# ///
"""KATI R&D LiDAR (14 Dec 2026): plug-and-play laser-triangulation scanner, spinning head, TCD1201D linear CCD.

Frame: z up, spin axis = z through the origin, z = 0 = underside of the base. Optics look along +x of the head.

 * Head (spins): 650 nm dot laser (6 mm module, < 1 mW) at y = -34 and an M12 f = 8 mm lens at y = +2 (baseline 36 mm).
   The lens images the dot onto a Toshiba TCD1201D (2048 px, 14 x 200 um, CDIP-22, bought locally: tronic.lk MD0450).
   Near dots image further from the laser side (+y). A small STM32G431 board (4 MS/s ADC) clocks the CCD (5 V clocks through a 74HCT04),
   an op-amp front end scales its output for the STM32G431 ADC; the STM32G431 finds the dot and sends (angle, distance, quality).
   Slit mask + red acrylic filter in front of the lens; a light-tight hood over the 42 mm CCD package.
 * Base (fixed): N20 motor + O-ring belt to a 36 mm pulley under the head, 6702 bearing (15 x 21 x 4) on a boss, a 6-wire
   12.5 mm capsule slip ring (lk-tronics LKMOD00059, 6 circuits, flange 24 mm) inside the boss, A3144 hall + magnet = once-per-turn index, a tiny MOSFET board for the motor
   and one JST-GH 4-pin plug (5 V, GND, TX, RX) = the whole robot interface.
 * Slip ring wires: 5 V, GND, TX, RX, MOTOR_PWM (head drives the motor speed), INDEX (hall in the base).
Run: uv run --with manifold3d --with numpy python make_lidar.py   (audit + STLs)
"""
import math, sys
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'chassis'))
from make_chassis import M, box, cyl, cyl_axis, union, stl, to_bed

# ------------------------------------------------------------------ main dimensions
BASE_R, WALL = 50.0, 2.0              # non-spinning base 100 mm across (head stays 88 mm)
TAB_R = BASE_R + 4.0                   # mounting tabs sit just outside the base wall
DECK_Z0, DECK_Z1 = 26.5, 28.5          # base lid (deck) z
BRG_Z0, BRG_Z1 = 31.0, 35.0            # 6702 bearing
PLAT_Z0, PLAT_Z1 = 36.5, 39.5          # head platter
HEAD_R = 44.0
SHROUD_TOP = 66.0
OPT_Z = 50.0                           # optical plane (module frame)
BASELINE, F_LENS = 36.0, 8.0
LASER_Y = -34.0
LASER_X0, LASER_X1 = -3.5, 10.0        # 6 x 13.5 mm 650 nm 5 V dot laser (duino.lk), exit face at x = 10, beam along +x
LASER_MOUNT_X0 = -2.0
LENS_C = (10.0, LASER_Y + BASELINE)    # lens principal point (x, y); baseline 36 mm across the beam
AIM_MM = 100.0                         # lens axis aimed at the dot 100 mm out (camera toe-in): far and near dots fit the lens field
CAM_PHI = math.degrees(math.atan2(LASER_Y - LENS_C[1], LASER_X1 + AIM_MM - LENS_C[0]))   # about -19.5 deg
FOCUS_MM = 200.0                       # focus distance along the lens axis
V_IMG = 1.0 / (1.0 / F_LENS - 1.0 / FOCUS_MM)          # lens to sensor
# TCD1201D: 2048 px, 14 um pitch, 200 um tall; the lens axis hits pixel PIX_I0. Only the middle ~460 px see the 48 mm .. inf range.
PIX_N, PIX_PITCH, PIX_H, PIX_I0 = 2048, 0.014, 0.200, 1024
PKG_L, PKG_W = 41.6, 10.16             # CDIP-22 (check the part you get)
GEAR_M, HEAD_T, MOTOR_T = 1.0, 40, 20    # printed spur gears, module 1, 1:2 (head 40T pitch r 20, motor 20T pitch r 10)
MOTOR_XY = (0.0, -GEAR_M * (HEAD_T + MOTOR_T) / 2 - 0.1)   # GA12-N20 50:1 + Hall encoder (as KATI's drive motors, RB0267); 0.1 mm backlash gap
PUL_Z0, PUL_Z1 = 30.0, 36.0              # gear face 6 mm
IDX_XY = (-24.0, 0.0)                  # hall (base) under the magnet (platter) at angle 180 deg
LENS_D = 4.0                           # M12 f/2 lens aperture
IMG_R = 4.0                            # 1/2" M12 lens: sharp image circle radius on the sensor
SLIT_W, SLIT_H = 12.0, 2.0

def ring(x, y, z0, z1, r_out, r_in, n=64):
    return cyl(x, y, z0, z1, r_out, n) - cyl(x, y, z0 - 1, z1 + 1, r_in, n)

# ------------------------------------------------------------------ base (fixed)
def base_shell():
    floor = cyl(0, 0, 0, 2.0, BASE_R, 96)
    wall = ring(0, 0, 2.0, DECK_Z0, BASE_R, BASE_R - WALL, 96)
    tabs = union([cyl(TAB_R * math.cos(math.radians(a)), TAB_R * math.sin(math.radians(a)), 0, 3.0, 5.0, 32) for a in (90, 210, 330)])
    holes = union([cyl(TAB_R * math.cos(math.radians(a)), TAB_R * math.sin(math.radians(a)), -1, 4, 1.7, 20) for a in (90, 210, 330)])
    jst = box(BASE_R - WALL - 1, BASE_R + 1, -4.5, 4.5, 3.0, 10.0)              # opening for the JST-GH plug
    return union([floor, wall, tabs]) - holes - jst

def base_lid():
    """deck + boss (holds the slip ring) + bearing shoulder + hall post, one part."""
    deck = cyl(0, 0, DECK_Z0, DECK_Z1, BASE_R, 96)
    boss = ring(0, 0, 10.0, BRG_Z1, 7.5, 6.5)                                   # OD 15 (bearing bore), ID 13 (ring 12.5)
    shoulder = ring(0, 0, DECK_Z1, BRG_Z0, 9.0, 6.5)
    post = cyl(IDX_XY[0], IDX_XY[1], DECK_Z1, 31.5, 3.0, 24)
    shaft_hole = cyl(MOTOR_XY[0], MOTOR_XY[1], DECK_Z0 - 1, DECK_Z1 + 1, 2.5, 24)
    bore = cyl(0, 0, 9.0, BRG_Z1 + 1, 6.5, 48)
    motor_screws = union([cyl(MOTOR_XY[0] + s * 4.5, MOTOR_XY[1], DECK_Z0 - 1, DECK_Z1 + 1, 0.9, 12) for s in (1, -1)])
    return union([deck, boss, shoulder, post]) - shaft_hole - bore - motor_screws

def n20_motor():
    x, y = MOTOR_XY
    return union([box(x - 6, x + 6, y - 5, y + 5, 2.0, 7.0), box(x - 6, x + 6, y - 5, y + 5, 7.0, 17.0), box(x - 6, x + 6, y - 5, y + 5, 17.0, DECK_Z0),
                  cyl(x, y, DECK_Z0, 36.0, 1.5, 16)])   # encoder (bottom), motor, gearbox, 3 mm D shaft

def spur_gear(teeth, z0, z1, bore_r, m=GEAR_M):
    """printable spur gear, module m: involute-like teeth (tapered trapezoids), 20 deg pressure angle approximation."""
    rp = teeth * m / 2.0; ra, rf = rp + m, rp - 1.25 * m
    body = cyl(0, 0, z0, z1, rf + 0.05, 96)
    pitch_ang = 2 * math.pi / teeth
    tooth = M.extrude(
        # trapezoid: base width ~ 0.6 pitch at the root, 0.25 pitch at the tip (2D, in the x-y plane, along +x)
        __import__('manifold3d').CrossSection([[(rf - 0.1, -0.30 * math.pi * m), (ra, -0.13 * math.pi * m),
                                                (ra, 0.13 * math.pi * m), (rf - 0.1, 0.30 * math.pi * m)]]), z1 - z0).translate([0, 0, z0])
    g = union([body] + [tooth.rotate([0, 0, math.degrees(k * pitch_ang)]) for k in range(teeth)])
    return g - cyl(0, 0, z0 - 1, z1 + 1, bore_r, 32) if bore_r else g

def motor_pulley():
    x, y = MOTOR_XY
    g = spur_gear(MOTOR_T, PUL_Z0, PUL_Z1, 1.5) + cyl(0, 0, DECK_Z1 + 0.5, PUL_Z0, 4.0, 32) - cyl(0, 0, DECK_Z1, PUL_Z1 + 1, 1.5, 24)
    return g.rotate([0, 0, 180.0 / MOTOR_T]).translate([x, y, 0])            # half a tooth turned so it meshes

def slip_ring():
    """lk-tronics LKMOD00059 capsule slip ring, 6 circuits, 300 rpm (spec: body 12.5 mm, flange 24 mm, length 15 mm).
    Body sits in the boss, flange screwed under the boss bottom (fixed side); a printed coupler (6 mm) carries the rotating
    end up to the head platter. Flange thickness / holes ASSUMED (2 mm): measure the part."""
    body = cyl(0, 0, 10.0, 25.0, 6.25, 48)
    flange = cyl(0, 0, 8.0, 10.0, 12.0, 48)
    coupler = cyl(0, 0, 25.0, 39.5, 3.0, 24)
    return union([body, flange, coupler])

def bearing():
    return ring(0, 0, BRG_Z0, BRG_Z1, 10.5, 7.5)

def hall_and_board():
    hall = box(IDX_XY[0] - 2, IDX_XY[0] + 2, -1.5, 1.5, 31.5, 33.0)
    drv = box(14.0, 29.0, -10.0, 0.0, 2.0, 6.5)                                 # MOSFET + diode + caps, 15 x 10
    jst = box(BASE_R - WALL - 6.0, BASE_R - WALL, -4.0, 4.0, 3.5, 9.5)
    return hall, drv, jst

# ------------------------------------------------------------------ head (spins)
def head_platter():
    plat = cyl(0, 0, PLAT_Z0, PLAT_Z1, HEAD_R, 128)
    hub = ring(0, 0, BRG_Z0, PLAT_Z0, 13.0, 10.5) + ring(0, 0, BRG_Z1, PLAT_Z0, 13.0, 4.0)
    gear = spur_gear(HEAD_T, PUL_Z0, PLAT_Z0 + 0.01, 0) - cyl(0, 0, PUL_Z0 - 1, PLAT_Z0, 14.0, 64)
    web = union([box(12.5, 15.5, -1.5, 1.5, BRG_Z0, PLAT_Z0).rotate([0, 0, a]) for a in (0, 120, 240)])
    stub = cyl(0, 0, PLAT_Z0 - 1, PLAT_Z1 + 1, 3.15, 24)                        # slip-ring rotor passes up, keyed by glue
    magnet = cyl(IDX_XY[0], IDX_XY[1], PLAT_Z0 - 0.01, PLAT_Z0 + 2.0, 2.55, 24)
    laser_mount = box(LASER_MOUNT_X0, LASER_X1, LASER_Y - 5.0, LASER_Y + 5.0, PLAT_Z1, OPT_Z + 5.5) \
        - cyl_axis([LASER_X0 - 1, LASER_Y, OPT_Z], [1, 0, 0], 3.05, LASER_X1 - LASER_X0 + 2, 32)
    ccd_posts = cam(union([box(-V_IMG - 7.6, -V_IMG - 5.6, y0, y0 + 2.0, PLAT_Z1 - OPT_Z, 9.0) for y0 in (-25.0, 23.0)]))   # posts under the 2 M2 screws (y +-24)
    return union([plat, hub, gear, web, laser_mount, ccd_posts]) - stub - magnet

def laser():
    return cyl_axis([LASER_X0, LASER_Y, OPT_Z], [1, 0, 0], 3.0, LASER_X1 - LASER_X0, 32)

def cam(m):
    """camera frame (x = lens axis, origin = lens principal point, y = along the CCD, z up) -> module frame."""
    return m.rotate([0, 0, CAM_PHI]).translate([LENS_C[0], LENS_C[1], OPT_Z])

def ccd_board_and_chip():
    sx = -V_IMG
    board = box(sx - 5.6, sx - 4.0, -26.0, 26.0, -9.0, 9.0) - union([cyl_axis([sx - 6.0, y, 0.0], [1, 0, 0], 1.1, 3.0, 16) for y in (-24.0, 24.0)])   # 2 x M2 holes
    pkg = box(sx - 4.0, sx + 1.0, -PKG_L / 2, PKG_L / 2, -PKG_W / 2, PKG_W / 2)     # die at sx, glass 1 mm over it
    return cam(board), cam(pkg)

def ccd_hood():
    """light-tight hood over the whole CCD package, M12 boss at the lens."""
    sx = -V_IMG
    outer = box(sx - 4.0, sx + 3.0, -22.5, 22.5, -8.0, 8.0)
    cav = box(sx - 4.1, sx + 2.0, -PKG_L / 2 - 0.3, PKG_L / 2 + 0.3, -PKG_W / 2 - 0.3, PKG_W / 2 + 0.3)
    boss = cyl_axis([sx + 3.0, 0, 0], [1, 0, 0], 8.0, 4.0, 48)
    bore = cyl_axis([sx + 1.0, 0, 0], [1, 0, 0], 6.0, 8.0, 48)
    return cam(union([outer, boss]) - cav - bore)

def lens():
    return cam(cyl_axis([-V_IMG + 3.0, 0, 0], [1, 0, 0], 6.0, V_IMG + 1.2, 48))    # M12 board lens f = 8 mm, f/2

def slit_mask():
    """2 mm tall x 12 mm wide slit (long along the sensor line) on two arms from the hood; 1 mm red filter behind it."""
    x0 = 5.2
    plate = box(x0, x0 + 1.5, -9.0, 9.0, -7.5, 7.5)
    arms = union([box(-V_IMG + 7.0, x0, y0, y0 + 1.0, -7.5, 7.5) for y0 in (-9.0, 8.0)])
    slit = box(x0 - 1, x0 + 3, -SLIT_W / 2, SLIT_W / 2, -SLIT_H / 2, SLIT_H / 2)
    return cam(union([plate, arms]) - slit)

def red_filter():
    return cam(box(4.2, 5.2, -8.0, 8.0, -7.0, 7.0))

def mcu_board():
    """custom 30 x 22 mm board: STM32G431 (4 MS/s ADC) + 3.3 V LDO + SWD/UART header (off-the-shelf G431 boards are too long)."""
    return union([box(-38.0, -16.0, -15.0, 15.0, 40.0, 41.6), box(-33.0, -24.0, -4.5, 4.5, 41.6, 43.2),     # board, QFN48 MCU
                  box(-37.5, -35.0, -8.0, 8.0, 41.6, 44.0)])                                                 # 2.54 mm SWD/UART header

def afe_board():
    """op-amp front end (CCD output -> 0..3.3 V) + 74HCT04 clock buffer, 22 x 10 mm."""
    return union([box(-26.0, -16.0, 16.5, 31.0, 40.0, 41.6), box(-24.0, -18.0, 18.0, 29.0, 41.6, 43.5)])

def shroud():
    s = ring(0, 0, PLAT_Z1, SHROUD_TOP, HEAD_R, HEAD_R - 2.0, 128) + cyl(0, 0, SHROUD_TOP - 2.0, SHROUD_TOP, HEAD_R, 128)
    win_laser = box(5.0, 50.0, LASER_Y - 5.0, LASER_Y + 5.0, OPT_Z - 5.0, OPT_Z + 5.0)
    win_lens = cam(box(4.0, 60.0, -17.0, 17.0, -8.0, 8.0))
    usb = box(-50.0, -34.0, -9.0, 9.0, PLAT_Z1 - 1, 45.5)                         # opening for the SWD/UART header
    baffle = cyl_axis([LASER_X1, LASER_Y, OPT_Z], [1, 0, 0], 5.0, 6.0, 32) - cyl_axis([LASER_X1 - 1, LASER_Y, OPT_Z], [1, 0, 0], 3.5, 8.0, 32)
    divider = baffle                                                              # tube on the laser exit: stops glare reaching the lens
    weight = cyl(-30.0, 24.0, SHROUD_TOP - 8.0, SHROUD_TOP - 2.0, 4.0, 24) - cyl(-30.0, 24.0, SHROUD_TOP - 9, SHROUD_TOP - 3.0, 3.1, 6)
    return union([s, divider, weight]) - win_laser - win_lens - usb

def parts(angle=0.0):
    """stationary + head parts, the head turned by `angle` degrees."""
    hall, drv, jst = hall_and_board()
    board, chip = ccd_board_and_chip()
    fixed = {'base shell': base_shell(), 'base lid': base_lid(), 'N20 motor': n20_motor(), 'motor gear 20T': motor_pulley(),
             'slip ring': slip_ring(), 'bearing 6702': bearing(), 'hall A3144': hall, 'motor driver board': drv, 'JST-GH 4p': jst}
    head = {'head platter': head_platter(), 'laser 650 nm': laser(), 'CCD board': board, 'TCD1201D CCD': chip,
            'CCD hood + M12 boss': ccd_hood(), 'lens f8': lens(), 'slit mask': slit_mask(), 'red filter': red_filter(),
            'STM32G431 board': mcu_board(), 'analog front end': afe_board(), 'shroud': shroud()}
    return fixed, {k: v.rotate([0, 0, angle]) for k, v in head.items()}

OK_PAIRS = {('slip ring', 'head platter'),          # rotor stub glued into the platter
            ('bearing 6702', 'base lid'), ('bearing 6702', 'head platter'),   # press fits
            ('N20 motor', 'motor gear 20T'), ('N20 motor', 'base lid'), ('slip ring', 'base lid'),
            ('lens f8', 'CCD hood + M12 boss'),      # lens threads into the boss
            ('motor gear 20T', 'head platter')}         # gear teeth mesh (checked separately for clearance)

def optics():
    """numbers the physics engine needs (module frame, mm)."""
    ph = math.radians(CAM_PHI)
    return dict(laserO=[LASER_X1, LASER_Y, OPT_Z], laserDir=[1, 0, 0], lensC=[LENS_C[0], LENS_C[1], OPT_Z],
                camAxis=[math.cos(ph), math.sin(ph), 0], camY=[-math.sin(ph), math.cos(ph), 0], f=F_LENS, v=V_IMG,
                pitch=PIX_PITCH, pixH=PIX_H, nPix=PIX_N, pixI0=PIX_I0, lensD=LENS_D, imgR=IMG_R,
                slitW=SLIT_W, slitH=SLIT_H, slitX=5.2, focus=FOCUS_MM, baseline=BASELINE, optZ=OPT_Z, headR=HEAD_R)

def audit():
    worst = []
    for ang in range(0, 360, 15):
        fx, hd = parts(ang)
        P = {**fx, **hd}; names = list(P)
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                a, b = names[i], names[j]
                if (a, b) in OK_PAIRS or (b, a) in OK_PAIRS: continue
                if a in fx and b in fx and ang: continue
                if a in hd and b in hd and ang: continue
                v = (P[a] ^ P[b]).volume()
                if v > 0.5: worst.append((ang, a, b, round(v, 1)))
    print('collisions over a full turn (15 deg steps):', worst if worst else 'none')
    fx, hd = parts(0)
    bb = union(list(fx.values()) + list(hd.values())).bounding_box()
    print(f'envelope: {bb[3] - bb[0]:.1f} x {bb[4] - bb[1]:.1f} x {bb[5] - bb[2]:.1f} mm (incl. mounting tabs)')
    o = optics()
    def img(d):   # image offset (mm, along camY) of the dot d mm beyond the laser exit, ideal thin lens
        import numpy as np
        P = np.array(o['laserO']) + d * np.array(o['laserDir']); C = np.array(o['lensC']); r = P - C
        ax, cy = np.array(o['camAxis']), np.array(o['camY'])
        return -V_IMG * (r @ cy) / (r @ ax)
    print(f'camera toe-in {CAM_PHI:.1f} deg, lens-sensor {V_IMG:.2f} mm, image offset: ' +
          ', '.join(f'{d} mm -> {img(d):+.2f}' for d in (40, 48, 60, 100, 250, 1000, 100000)) + f'  (sharp within +-{IMG_R})')
    return worst

def export():
    fx, hd = parts(0)
    for old in HERE.glob('lidar_*.stl'): old.unlink()
    for nm, m, flip in (('lidar_base_shell', fx['base shell'], False), ('lidar_base_lid', fx['base lid'], True),
                        ('lidar_head_platter', hd['head platter'], False), ('lidar_shroud', hd['shroud'], True),
                        ('lidar_ccd_hood', hd['CCD hood + M12 boss'], False), ('lidar_slit_mask', hd['slit mask'], False),
                        ('lidar_motor_gear_20T', fx['motor gear 20T'], False)):
        stl(to_bed(m, flip), HERE / f'{nm}.stl')

if __name__ == '__main__':
    audit(); export()
