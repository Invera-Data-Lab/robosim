#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["manifold3d", "numpy"]
# ///
"""Design 5L (clean, 15 Dec 2026): robot-vacuum layout around the R&D LiDAR.

Robot frame: x forward, y left, z up, ground z = 0. Upright: the LiDAR's non-spinning base (100 mm) is the robot body,
its spinning head on top carries TWO fixed laser + lens + CCD sets (24 mm apart). Drive and support parts are the EXACT
models from Design 4: GA12-N20 encoder motors (RB0267) and RB0003 43 x 19 mm wheels on each side of the base, and the
RB0265 ball caster inside the base at the back. The motors pass through holes in the base wall.
"""
import math, sys
from pathlib import Path
HERE = Path(__file__).resolve().parent
for p in (str(HERE), str(HERE.parent / 'chassis'), str(HERE.parent / 'lidar_rnd')):
    if p not in sys.path: sys.path.insert(0, p)
from make_chassis import M, box, cyl, cyl_axis, union, stl, to_bed
import make_chassis as ch
import make_lidar as LID

def bx(x0, x1, y0, y1, z0, z1):
    return box(min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1), min(z0, z1), max(z0, z1))

# ------------------------------------------------------------------ layout
BASE_Z = 12.0                      # body underside above the ground (ground clearance)
# LOW BUILD (15 Dec): 2 x 18650 deck (z 14..34) under a shelf (z 34..36); main board on 5 mm standoffs over the shelf (z 41);
# the head's platter right above the board (z 51); the spin motor stands in front of the battery bay, its 16T gear under the platter.
# Body wall rises to z 56 so the gears + platter are inside; a FIXED clear red acrylic window ring + fixed top cap enclose the spinning head.
SHELF_Z = 34.0                     # shelf underside (battery deck ceiling), shelf 2 mm
MB_Z0 = 41.0                       # main board underside (5 mm standoffs on the shelf)
MOD_Z = 14.5                       # head module frame -> robot z offset: platter underside at z 51
BODY_TOP, LEDGE = 58.0, (52.0, 54.0)       # body wall top (= collar top); ledge the window ring stands on
WIN_R = (42.0, 45.0)               # window: AliExpress acrylic tube ID 84 / OD 90 (100 mm long, cut 36 mm); head spins inside (r 41)
HEAD_R = 41.0                      # head platter trimmed from r 44 to fit the tube with 1 mm clearance
SPIN_XY = (27.45, 6.0)             # LiDAR spin motor (N20 + encoder, vertical) under its 16T gear, meshing the head's 40T (2.5 : 1)
AXLE_X = 20.0                      # drive axle (ahead of the LiDAR's own spin motor at y -31)
WHEEL_Y = 54.5                     # wheel centre: inner face 45, the wheel sits 6 mm inside a pocket carved into the body side
CASTER_X = -38.0                   # RB0265 ball caster, inside the base at the back
SHROUD_EXTRA = 10.0                # head cover 10 mm taller to give the laser room to rise
LASER_DZ = (-5.5, 17.0)            # laser travel relative to the lens plane (module): beam z 47.5 .. 70 mm
BEAMS = (MOD_Z + LID.OPT_Z + LASER_DZ[0], MOD_Z + LID.OPT_Z + LASER_DZ[1])
LENS_Z = MOD_Z + LID.OPT_Z         # fixed lens + CCD plane, 64.5 mm
DX, DY = AXLE_X - ch.AXLE_X, WHEEL_Y - ch.WHEEL_Y      # move Design 4's motor + wheel models here (same axle height 21.5)
# under-base sensors, pressed into printed snap-frames on the base underside (no screws / nuts)
LINE_DX = 5.0                      # MD0167 line sensor PCB x 33..49 (Design 4 model is at x 28..44)
COL_X, COL_Y, COL_W = 20.0, 0.0, 20.4  # TCS34725 colour sensor module, 20.4 x 20.4 mm, centred here
PCB_T = 1.6
SET1 = ('laser 650 nm', 'CCD board', 'TCD1201D CCD', 'CCD hood + M12 boss', 'lens f8', 'slit mask', 'red filter')

# ------------------------------------------------------------------ head: ONE fixed lens + CCD, a cylindrical rod lens, a laser that moves up/down
def tall_shroud(T=SHROUD_EXTRA):
    top = LID.SHROUD_TOP + T
    sh = LID.ring(0, 0, LID.PLAT_Z1, top, LID.HEAD_R, LID.HEAD_R - 2.0, 128) + cyl(0, 0, top - 2.0, top, LID.HEAD_R, 128)
    win_laser = box(5.0, 50.0, LID.LASER_Y - 5.0, LID.LASER_Y + 5.0, LID.OPT_Z + LASER_DZ[0] - 5.0, LID.OPT_Z + LASER_DZ[1] + 5.0)
    win_lens = LID.cam(box(4.0, 60.0, -17.0, 17.0, -8.0, 20.0))           # taller: the lens also sees the dot when the laser is up
    usb = box(-50.0, -34.0, -9.0, 9.0, LID.PLAT_Z1 - 1, 45.5)
    return sh - win_laser - win_lens - usb

def laser_block():
    """laser mount block, taller, with a vertical slot: the 6 mm laser slides up/down in it (beam 46.5 .. 70 mm)."""
    z0, z1 = LID.OPT_Z + LASER_DZ[0], LID.OPT_Z + LASER_DZ[1]
    blk = box(LID.LASER_MOUNT_X0, LID.LASER_X1, LID.LASER_Y - 5.0, LID.LASER_Y + 5.0, LID.PLAT_Z1, z1 + 5.5)
    slot = box(LID.LASER_MOUNT_X0 - 1, LID.LASER_X1 + 1, LID.LASER_Y - 3.05, LID.LASER_Y + 3.05, z0 - 3.05, z1 + 3.05)
    return blk - slot

# plano-convex CYLINDRICAL lens between the CCD and the M12 lens: flat side to the CCD, curved side (R 3 mm) to the lens,
# curve axis along the CCD row. 10 x 4 mm, centre 1.76 mm / edge 1.0 mm thick, f ~ 6 mm (n ~ 1.5, glass or acrylic).
CYL_L, CYL_H, CYL_R, CYL_EDGE = 10.0, 4.0, 3.0, 1.0
CYL_CT = CYL_EDGE + CYL_R - math.sqrt(CYL_R ** 2 - (CYL_H / 2) ** 2)          # 1.76 mm centre thickness

def rod_lens():
    """the plano-convex cylindrical lens (name kept for the callers)"""
    xf = -LID.V_IMG + 1.13                                                       # flat face 0.2 mm in front of the CCD glass
    blank = box(xf, xf + CYL_CT, -CYL_L / 2, CYL_L / 2, -CYL_H / 2, CYL_H / 2)
    curve = cyl_axis([xf + CYL_CT - CYL_R, -CYL_L / 2 - 1, 0.0], [0, 1, 0], CYL_R, CYL_L + 2, 96)
    return LID.cam(blank ^ curve)

# laser lift: a 3.7 g class micro servo (20 x 8.5 x 16 mm) lying behind the laser block on a pedestal, shaft toward -y; a 13 mm horn
# whose pin runs in a horizontal slot on a yoke at the laser's back end (scotch yoke): laser z = shaft z + 13 sin(angle), +-60 deg
SV_X, SV_Y, SV_Z = -22.0, -28.0, LID.OPT_Z + (LASER_DZ[0] + LASER_DZ[1]) / 2       # shaft centre (module frame); shaft face at y -28
HORN_R = 13.0
MS_L, MS_W, MS_H, MS_SH = 20.0, 8.5, 16.0, 4.5                                    # micro servo body length, width, height, shaft from end
def horn_angle(dz):
    return math.asin(max(-1.0, min(1.0, (LID.OPT_Z + dz - SV_Z) / HORN_R)))

def micro_servo():
    """shaft at the origin pointing +z, shaft face z = 0"""
    body = box(-MS_SH, MS_L - MS_SH, -MS_W / 2, MS_W / 2, -MS_H, 0)
    ears = box(-MS_SH - 2.5, MS_L - MS_SH + 2.5, -MS_W / 2, MS_W / 2, -4.0, -2.8)
    return union([body, ears, cyl(0, 0, 0, 2.5, 2.0, 20)])

def lift_servo():
    sv = micro_servo().rotate([90, 0, 0]).rotate([0, -90, 0]).translate([SV_X, SV_Y, SV_Z])   # shaft -> -y, body standing up (long side vertical)
    pedestal = box(SV_X - MS_W / 2, SV_X + MS_W / 2, -27.5, -15.5, LID.PLAT_Z1, SV_Z - MS_SH)
    return sv.translate([0, 0, MOD_Z]), pedestal.translate([0, 0, MOD_Z])

def horn(dz=0.0):
    a = horn_angle(dz); tx, tz = SV_X + HORN_R * math.cos(a), SV_Z + HORN_R * math.sin(a)
    y0 = SV_Y - 1.3                       # horn sits on the spline, arm in front of the yoke plate; only the pin reaches into the slot
    hub = cyl_axis([SV_X, y0, SV_Z], [0, -1, 0], 3.0, 1.5, 24)
    arm = M.hull(union([cyl_axis([SV_X, y0, SV_Z], [0, -1, 0], 2.4, 1.5, 20), cyl_axis([tx, y0, tz], [0, -1, 0], 1.8, 1.5, 16)]))
    pin = cyl_axis([tx, y0, tz], [0, -1, 0], 0.8, 3.4, 12)
    return union([hub, arm, pin]).translate([0, 0, MOD_Z])

def yoke(dz=0.0):
    """plate on the laser's back end, in the horn's plane, with the horizontal slot the horn pin runs in"""
    zl = LID.OPT_Z + dz
    plate = box(SV_X + HORN_R * 0.5 - 3.0, LID.LASER_X0 + 0.5, -32.6, -31.0, zl - 3.5, zl + 3.5)
    slot = box(SV_X + HORN_R * 0.5 - 1.2, SV_X + HORN_R + 1.2, -34, -30, zl - 0.9, zl + 0.9)
    return (plate - slot).translate([0, 0, MOD_Z])

def laser_carriage(dz=0.0):
    """the moving part: laser module + exit baffle, dz mm above the lens plane (module frame)."""
    las = cyl_axis([LID.LASER_X0, LID.LASER_Y, LID.OPT_Z + dz], [1, 0, 0], 3.0, LID.LASER_X1 - LID.LASER_X0, 32)
    baf = cyl_axis([LID.LASER_X1, LID.LASER_Y, LID.OPT_Z + dz], [1, 0, 0], 4.4, 4.0, 32) - cyl_axis([LID.LASER_X1 - 1, LID.LASER_Y, LID.OPT_Z + dz], [1, 0, 0], 3.4, 6.0, 32)
    zl = LID.OPT_Z + dz
    collar = cyl_axis([LID.LASER_X0 + 0.1, LID.LASER_Y, zl], [1, 0, 0], 4.5, 1.3, 32) - cyl_axis([LID.LASER_X0 - 1, LID.LASER_Y, zl], [1, 0, 0], 3.0, 4.0, 32)
    grub = cyl(LID.LASER_X0 + 0.75, LID.LASER_Y, zl + 3.0, zl + 4.5, 1.0, 12)                 # M2 x 3 grub screw onto the laser
    return union([(las + baf + collar - cyl(LID.LASER_X0 + 0.75, LID.LASER_Y, zl + 2.9, zl + 6, 1.0, 12) + grub).translate([0, 0, MOD_Z]), yoke(dz)])

HEAD_COL = {'head platter': '#ff9a1f', 'CCD board': '#1f7a3a', 'TCD1201D CCD': '#c9b28a', 'CCD hood + M12 boss': '#222222',
            'lens f8': '#4a6fa5', 'slit mask': '#333333', 'red filter': '#ff3030', 'STM32G431 board': '#1a3a6a', 'analog front end': '#1f5a9a'}

def tcd1201d():
    """Toshiba TCD1201D in its CDIP-22 ceramic package (400 mil), in the camera frame (x = optical axis, die at x = -V_IMG,
    y along the pixel row, z across it). Body 41.6 x 9.8 x 4.4 mm, glass window 33 x 3 mm over the die, 2048 x 14 um pixel
    row (28.7 mm), 22 gold leads (11 per side, 2.54 mm pitch, rows 10.16 mm apart) going back into the CCD board.
    Package sizes from the standard CDIP-22 outline: confirm the window and body height against the part."""
    sx, L, W = -LID.V_IMG, LID.PKG_L, 9.8
    body = box(sx - 4.0, sx + 0.4, -L / 2, L / 2, -W / 2, W / 2) - box(sx - 0.2, sx + 0.5, -16.5, 16.5, -1.5, 1.5)   # recess under the window
    glass = box(sx + 0.4, sx + 1.0, -16.5, 16.5, -1.5, 1.5)
    die = box(sx - 0.2, sx, -LID.PIX_N * LID.PIX_PITCH / 2, LID.PIX_N * LID.PIX_PITCH / 2, -LID.PIX_H / 2 - 0.4, LID.PIX_H / 2 + 0.4)
    pins = []
    for k in range(11):
        y = -12.7 + 2.54 * k
        for sz in (1, -1):
            pins += [bx(sx - 3.2, sx - 2.6, y - 0.25, y + 0.25, sz * (W / 2 - 0.2), sz * 5.08),          # lead out of the body side
                     bx(sx - 6.2, sx - 2.6, y - 0.25, y + 0.25, sz * 4.83, sz * 5.33)]                    # bent back through the board
    cam = LID.cam
    return [('head: TCD1201D ceramic body (CDIP-22)', cam(body), '#d8c9a3'), ('head: TCD1201D glass window', cam(glass), '#bfe3ff'),
            ('head: TCD1201D pixel row (2048 x 14 um)', cam(die), '#26263a'), ('head: TCD1201D 22 gold pins', cam(union(pins)), '#d9b44a')]

def ribbon_cable(n_seg=14):
    """thin FFC flat flex cable (12-way, 0.5 mm pitch, 6.5 x 0.3 mm, like a Raspberry Pi camera cable) from an SMD FPC connector on the
    back of the CCD board to an SMD FPC connector on the head PCB (both 9.5 x 4.5 x 2 mm, hot-air soldered)."""
    import numpy as np
    ph = math.radians(LID.CAM_PHI); ax = np.array([math.cos(ph), math.sin(ph), 0.0]); cy = np.array([-math.sin(ph), math.cos(ph), 0.0])
    Cl = np.array([LID.LENS_C[0], LID.LENS_C[1], LID.OPT_Z]); sx = -LID.V_IMG
    W, T, FL, FW, FH = 6.5, 0.3, 4.5, 9.5, 2.0
    con_ccd = LID.cam(box(sx - 5.6 - FH, sx - 5.6, -FW / 2, FW / 2, -FL / 2, FL / 2))              # flat on the CCD board's back face
    stm = (-19.5, 0.0, 41.6)
    con_stm = box(stm[0] - FL / 2, stm[0] + FL / 2, -FW / 2, FW / 2, stm[2], stm[2] + FH)         # flat on the head PCB, mouth facing +x
    A = Cl + ax * (sx - 5.6 - FH); tA = -ax
    B = np.array([stm[0] + FL / 2, 0.0, stm[2] + FH / 2]); tB = np.array([-1.0, 0, 0])
    P0, P1, P2, P3 = A, A + tA * 8, B - tB * 8, B
    def bez(t): return (1 - t) ** 3 * P0 + 3 * (1 - t) ** 2 * t * P1 + 3 * (1 - t) * t ** 2 * P2 + t ** 3 * P3
    def dbez(t): return 3 * (1 - t) ** 2 * (P1 - P0) + 6 * (1 - t) * t * (P2 - P1) + 3 * t ** 2 * (P3 - P2)
    def rect(t):
        p, d = bez(t), dbez(t); d = d / np.linalg.norm(d)
        w = (1 - t) * cy + t * np.array([0, 1.0, 0]); w = w - d * (w @ d); w = w / np.linalg.norm(w)
        n = np.cross(d, w)
        return [M.cube([0.02, 0.02, 0.02], True).translate(list(p + w * a + n * b)) for a in (-W / 2, W / 2) for b in (-T / 2, T / 2)]
    segs = [M.hull(union(rect(i / n_seg) + rect((i + 1) / n_seg))) for i in range(n_seg)]
    return union(segs), union([con_ccd, con_stm])

CW_XY = (34.0 * math.cos(math.radians(25.5)), 34.0 * math.sin(math.radians(25.5)))   # counterweight: opposite the measured 263 g*mm imbalance
HEAD_HOLES = ((-35.0, -12.0), (-17.5, 27.0), (-35.0, 6.5))     # head PCB M3 holes: M3 x 8 down through the platter, nut underneath
def custom_pcb():
    """one custom head PCB with the STM32H743VIT6 (replaces the dev board + analog board): 1.6 mm FR-4, shaped to the free space behind the CCD
    and trimmed to the head's inside (r 41). Real package sizes; layout is a first placement, not routed."""
    z0, t = 40.0, 1.6
    zt = z0 + t
    outline = box(-38.0, -14.0, -15.0, 31.0, z0, zt) ^ cyl(0, 0, z0 - 1, zt + 1, 40.5, 128)
    holes = union([cyl(x, y, z0 - 1, zt + 1, 1.6, 16) for x, y in HEAD_HOLES])     # 3 x M3 mounting holes
    pcb = outline - holes
    c = lambda x, y, lx, ly, h: box(x - lx / 2, x + lx / 2, y - ly / 2, y + ly / 2, zt, zt + h)
    mcu = union([c(-24.5, 16.0, 14.0, 14.0, 1.4), c(-24.5, 16.0, 16.0, 16.0, 0.15)])     # U1 STM32H743VIT6, LQFP100 (14 x 14 body, 16 x 16 leads)
    ics = union([mcu,
                 c(-31.0, 0.0, 3.9, 8.65, 1.5),            # U3 74HCT04, SOIC-14 (5 V CCD clocks)
                 c(-25.0, -11.0, 1.6, 2.9, 1.1),           # U2 ME6211 3.3 V LDO, SOT-23-5
                 c(-15.2, 10.5, 1.6, 2.9, 1.1),            # U4 op-amp, SOT-23-5 (CCD output)
                 c(-15.2, 16.0, 1.3, 2.9, 1.0),            # Q2 PNP emitter follower, SOT-23
                 c(-15.2, 23.0, 1.3, 2.9, 1.0)])           # Q1 laser driver MOSFET, SOT-23
    xtal = c(-35.5, 12.0, 3.2, 2.5, 0.8)                   # Y1 25 MHz HSE, 3225
    caps = union([c(x, y, 1.6, 0.8, 0.8) for x, y in ((-29.0, 5.0), (-15.0, 7.0), (-35.0, 18.0), (-24.5, 6.0), (-34.0, 19.8),
                                                       (-28.0, -11.0), (-22.0, -11.0), (-34.0, -4.0), (-27.0, 0.0), (-15.2, 19.5))])   # VCAP x2, VDD decoupling
    led = c(-36.0, -8.0, 1.6, 0.8, 0.6)
    swd = c(-36.0, 0.0, 4.25, 6.0, 2.9)                    # J2 SWD: SMD JST-SH 1.0 mm 4-pin
    servo_hdr = c(-23.5, 28.0, 5.0, 4.25, 2.9)             # J3 lift servo: SMD JST-SH 1.0 mm 3-pin
    pads = union([c(-16.0, -13.5 + 1.6 * k, 1.4, 1.2, 0.05) for k in range(6)])                     # 6 slip-ring wire pads
    return [('head: custom PCB (STM32H743 head board)', pcb, '#1f6b3a'), ('head: custom PCB ICs (STM32H743VIT6, 74HCT04, LDO, op-amp, FETs)', ics, '#141414'),
            ('head: custom PCB 25 MHz crystal', xtal, '#c8ccd2'), ('head: custom PCB 0603 capacitors', caps, '#b08a5a'), ('head: custom PCB status LED', led, '#30e060'),
            ('head: custom PCB SMD JST-SH connectors (SWD, servo)', union([swd, servo_hdr]), '#f2f2f2'), ('head: custom PCB slip-ring pads', pads, '#d9b44a'),
            ('head: PCB M3 x 8 screws + nuts (through the platter)', union([_screw([x, y, zt], [0, 0, -1], 'M3', 8.0) for x, y in HEAD_HOLES]
                                                                        + [_nut([x, y, LID.PLAT_Z0 - 2.4], [0, 0, 1], 'M3') for x, y in HEAD_HOLES]), '#b8bec6')]

# ------------------------------------------------------------------ optics held with screws only (camera frame, then LID.cam)
from fasteners import screw as _screw, nut as _nut
def optics_mounts():
    """M12 split clamp (M2 + nut), D-lens seat with a front lip (the CCD glass holds it from behind), hood flanges + front plate
    (slit + red-filter slot) clamped with the CCD board onto the platter posts by 2 x M2 x 10. Returns (printed parts, screws, nuts)."""
    sx = -LID.V_IMG
    cam = LID.cam
    # M12 clamp: lugs on top of the hood boss, split by a 1 mm slot, M2 screw across (along y), nut in a hex pocket
    lugs = box(sx + 3.5, sx + 7.5, -4.0, 4.0, 6.5, 10.5)
    slot = box(sx + 2.6, sx + 9.0, -0.5, 0.5, 5.0, 11.0)
    sh = cyl_axis([sx + 5.5, -5.0, 8.8], [0, 1, 0], 1.1, 10.0, 16)
    nut_pocket = cyl_axis([sx + 5.5, 2.4, 8.8], [0, 1, 0], 2.35, 1.8, 6)
    # D-lens seat in the hood mouth: pocket 10.2 x 4.2, front lip window 9 x 3
    seat = box(sx + 1.0, sx + 3.0, -6.5, 6.5, -3.5, 3.5) - box(sx + 0.9, sx + 2.95, -5.1, 5.1, -2.1, 2.1) - box(sx + 2.8, sx + 3.1, -4.5, 4.5, -1.5, 1.5)
    # hood flanges for the 2 M2 screws (y +-24) + front plate with the slit + red filter slot, its arms coming back to the flanges
    flanges = union([box(sx - 4.0, sx - 1.0, y0, y0 + 3.1, -3.0, 3.0) for y0 in (22.5, -25.6)])
    plate = box(5.2, 6.7, -25.4, 25.4, -7.5, 7.5) - box(5.0, 7.0, -LID.SLIT_W / 2, LID.SLIT_W / 2, -LID.SLIT_H / 2, LID.SLIT_H / 2)
    rails = union([box(3.2, 5.2, y0, y0 + 1.0, -7.5, 7.5) for y0 in (-9.0, 8.0)])          # red filter slides in between them
    arms = union([box(sx - 1.0, 5.2, y0, y0 + 2.8, -3.0, 3.0) for y0 in (22.6, -25.4)])
    holes = union([cyl_axis([sx - 6.0, y, 0.0], [1, 0, 0], 1.1, 12.0, 16) for y in (-24.0, 24.0)])
    printed_hood_extra = cam(union([lugs, seat, flanges]) - slot - sh - nut_pocket - holes)
    front_plate = cam(union([plate, rails, arms]) - holes)
    screws = union([cam(_screw([sx + 1.0, y, 0.0], [-1, 0, 0], 'M2', 10.0)) for y in (-24.0, 24.0)] + [cam(_screw([sx + 5.5, -4.0, 8.8], [0, 1, 0], 'M2', 8.0))])
    nuts = cam(_nut([sx + 5.5, 2.4, 8.8], [0, 1, 0], 'M2'))
    slit_cut = cam(slot)
    return printed_hood_extra, front_plate, screws, nuts, slit_cut

def head_parts():
    """the spinning head as separate coloured parts (each named 'head: ...')"""
    fx, hd = LID.parts(0)
    plat = hd['head platter'] - box(LID.LASER_MOUNT_X0 - 1, LID.LASER_X1 + 1, LID.LASER_Y - 5.1, LID.LASER_Y + 5.1, LID.PLAT_Z1 + 0.01, 120)
    plat = (plat ^ cyl(0, 0, -50, 200, HEAD_R, 128)) - cyl(CW_XY[0], CW_XY[1], LID.PLAT_Z0 - 1, LID.PLAT_Z1 + 1, 1.7, 16) \
           - M.cylinder(1.8, 3.2, 1.6, 24).translate([CW_XY[0], CW_XY[1], LID.PLAT_Z0 - 0.01]) - union([cyl(x, y, LID.PLAT_Z0 - 1, LID.PLAT_Z1 + 1, 1.6, 16) for x, y in HEAD_HOLES]) - cyl(0, 0, LID.BRG_Z1 - 1, LID.PLAT_Z0 + 0.01, 6.6, 48)   # slip-ring body top
    out = [('head: platter + gear', plat, HEAD_COL['head platter'])]
    hood_extra, front_plate, scr, nut_, slit_cut = optics_mounts()
    skip = ('shroud', 'laser 650 nm', 'head platter', 'TCD1201D CCD', 'STM32G431 board', 'analog front end', 'slit mask', 'CCD hood + M12 boss')
    out += [(f'head: {k}', hd[k], HEAD_COL[k]) for k in hd if k not in skip]
    out += [('head: CCD hood + M12 split clamp + D-lens seat', union([hd['CCD hood + M12 boss'], hood_extra]) - slit_cut, '#222222'),
            ('head: front plate (slit + red filter slot)', front_plate, '#333333'),
            ('head: M2 screws (CCD clamp x 2, M12 clamp)', scr, '#b8bec6'), ('head: M2 nut (M12 clamp)', nut_, '#9aa3ad')]
    out += custom_pcb()
    out += tcd1201d()
    rib, cons = ribbon_cable()
    out += [('head: FFC flat cable 12-way 0.5 mm (CCD -> STM32)', rib, '#c9a54a'), ('head: SMD FPC connectors 12-pin', cons, '#e8e4d8')]
    out += [('head: laser block (vertical slot)', laser_block(), '#d98a2b')]
    cx, cy = CW_XY
    slug = cyl(cx, cy, LID.PLAT_Z1, LID.PLAT_Z1 + 7.0, 6.0, 32) - cyl(cx, cy, LID.PLAT_Z1 - 1, LID.PLAT_Z1 + 8, 1.7, 16)
    cw_scr = union([_screw([cx, cy, LID.PLAT_Z0], [0, 0, 1], 'M3', 12.0, csk=True), _nut([cx, cy, LID.PLAT_Z1 + 7.0], [0, 0, 1], 'M3')])
    out += [('head: counterweight steel slug 12 x 7 (~6 g, tune with washers)', slug, '#7d8590'), ('head: counterweight M3 x 12 countersunk + nut', cw_scr, '#b8bec6')]
    return [(n, m.translate([0, 0, MOD_Z]), c) for n, m, c in out]

def head():
    fx, hd = LID.parts(0)
    plat = hd['head platter'] - box(LID.LASER_MOUNT_X0 - 1, LID.LASER_X1 + 1, LID.LASER_Y - 5.1, LID.LASER_Y + 5.1, LID.PLAT_Z1 + 0.01, 120)  # old fixed block off
    rest = [m for k, m in hd.items() if k not in ('shroud', 'laser 650 nm', 'head platter')]
    return union(rest + [plat, laser_block(), tall_shroud()]).translate([0, 0, MOD_Z])

# ------------------------------------------------------------------ battery deck: 2 x 18650 behind ONE bottom cover, one screw (toy-car style)
# Cells lie side by side along y under the shelf (the LiDAR module's floor), between the caster (x < -31.5) and the drive motors (x > 14).
# Spring + flat nickel contacts in the printed bay, cells in series (2S, BMS on the main board). Cover: 2 mm plate flush with the
# underside, a tongue at the back end hooks into the floor, one M3 countersunk screw at the front end into a captive nut.
CELL_D, CELL_L = 18.4, 65.2                       # 18650 (flat or button top), slot 18.6 each
BAT_X0, BAT_X1, BAT_Y = -29.6, 8.0, 35.25         # bay inside: x, +-y (65.2 cell + 4.3 spring + 2 x 0.5 plates)
BAT_C = (BAT_X0 + 9.3, BAT_X1 - 9.3)              # cell centres x (cell 1 + to +y, cell 2 + to -y)
BAT_ZC = BASE_Z + 2.0 + 9.3                       # cells rest on the cover (top z 14)
BAT_XM = (BAT_X0 + BAT_X1) / 2
EAR = (BAT_XM - 5.0, BAT_XM + 5.0, BAT_Y, 42.0)   # cover ear with the screw
SCR_XY = (BAT_XM, 39.5)

def battery_bay():
    """printed bay (walls up to the shelf) + screw boss; and the cuts: cover opening + ear, tongue pocket, screw hole, nut slot, wire holes"""
    t, zf, zs = 1.2, BASE_Z + 2.0, SHELF_Z
    walls = box(BAT_X0 - t, BAT_X1 + t, -BAT_Y - t, BAT_Y + t, zf - 0.01, zs + 0.01) - box(BAT_X0, BAT_X1, -BAT_Y, BAT_Y, zf - 1, zs - 0.01)
    boss = box(EAR[0], EAR[1], BAT_Y + t - 0.01, EAR[3], zf - 0.01, zf + 8.0)
    sx, sy = SCR_XY
    cut = union([box(BAT_X0, BAT_X1, -BAT_Y, BAT_Y, BASE_Z - 1, zf + 0.01),                     # cover opening
                 box(EAR[0], EAR[1], BAT_Y - 0.1, EAR[3], BASE_Z - 1, zf + 0.01),                  # ear opening
                 box(BAT_XM - 6.3, BAT_XM + 6.3, -BAT_Y - 3.3, -BAT_Y + 0.1, BASE_Z + 1.0, zf + 0.01),   # tongue pocket (1 mm floor stays under it)
                 cyl(sx, sy, zf - 1, zf + 8.5, 1.7, 16),                                            # M3 clearance
                 cyl(sx, sy, zf + 3.0, zf + 5.6, 5.5 / 2 / math.cos(math.pi / 6) + 0.2, 6),        # captive M3 nut ...
                 box(EAR[0] - 1, sx, sy - 3.0, sy + 3.0, zf + 3.0, zf + 5.6),                      # ... slid in from the side
                 box(BAT_XM - 2.0, BAT_XM + 2.0, BAT_Y - 2.5, BAT_Y - 0.5, zs - 1, zs + 3.0),      # B+ / B- wires up through the shelf
                 box(BAT_XM - 2.0, BAT_XM + 2.0, -BAT_Y + 0.5, -BAT_Y + 2.5, zs - 1, zs + 3.0)])   # BM mid-tap wire
    return union([walls, boss]), cut

def battery():
    zf = BASE_Z + 2.0
    cells, buttons = [], []
    for k, (cx, plus) in enumerate(zip(BAT_C, (1, -1))):
        y_minus_end = -BAT_Y + 0.5 + (4.3 if plus > 0 else 0.0)                     # cell 1: spring at -y; cell 2: flat at -y
        y0 = y_minus_end; y1 = y0 + CELL_L
        cells.append(cyl_axis([cx, y0, BAT_ZC], [0, 1, 0], CELL_D / 2, CELL_L - 0.8, 48).translate([0, 0.8 if plus < 0 else 0.0, 0]))
        yb = y1 - 0.8 if plus > 0 else y0
        buttons.append(cyl_axis([cx, yb, BAT_ZC], [0, 1, 0], 3.0, 0.8, 24))
    plates = union([box(BAT_X0 + 0.2, BAT_X1 - 0.2, -BAT_Y, -BAT_Y + 0.5, zf + 1.0, zf + 17.5)]                 # -y: series bridge (+ mid tap)
                   + [box(cx - 7.0, cx + 7.0, BAT_Y - 0.5, BAT_Y, zf + 1.0, zf + 17.5) for cx in BAT_C])        # +y: B+ and B-
    springs = union([M.hull(union([cyl_axis([BAT_C[0], -BAT_Y + 0.5, BAT_ZC], [0, 1, 0], 3.5, 0.3, 24), cyl_axis([BAT_C[0], -BAT_Y + 4.5, BAT_ZC], [0, 1, 0], 1.5, 0.3, 16)])),
                     M.hull(union([cyl_axis([BAT_C[1], BAT_Y - 0.8, BAT_ZC], [0, 1, 0], 3.5, 0.3, 24), cyl_axis([BAT_C[1], BAT_Y - 4.8, BAT_ZC], [0, 1, 0], 1.5, 0.3, 16)]))])
    # cover: plate flush in the opening (0.2 mm gap), ear with a countersink, tongue at the back end
    g = 0.2
    plate = union([box(BAT_X0 + g, BAT_X1 - g, -BAT_Y + g, BAT_Y - g, BASE_Z, zf), box(EAR[0] + g, EAR[1] - g, BAT_Y - 0.5, EAR[3] - g, BASE_Z, zf - 0.02),
                   box(BAT_XM - 6.0, BAT_XM + 6.0, -BAT_Y - 3.0, -BAT_Y + 0.5, BASE_Z + 1.1, zf - 0.1)])
    sx, sy = SCR_XY
    csk = M.cylinder(1.8, 3.2, 1.6, 24).translate([sx, sy, BASE_Z - 0.01]) + cyl(sx, sy, BASE_Z - 1, zf + 1, 1.7, 16)
    grip = box(BAT_XM - 8.0, BAT_XM + 8.0, BAT_Y - 9.0, BAT_Y - 5.0, BASE_Z - 0.01, BASE_Z + 0.8)           # finger groove to pull it off
    cover = plate - csk - grip
    scr = _screw([sx, sy, BASE_Z], [0, 0, 1], 'M3', 8.0, csk=True)
    nut_ = _nut([sx, sy, zf + 3.1], [0, 0, 1], 'M3')
    return [('battery 18650 cells x 2 (2S)', union(cells), '#2f6fd0'), ('battery + terminals', union(buttons), '#c8ccd2'),
            ('battery contacts (nickel plates + springs)', union([plates, springs]), '#d0d6dc'),
            ('battery cover (1 screw, bottom)', cover, '#5a606a'), ('battery cover M3 x 8 countersunk screw + nut', union([scr, nut_]), '#b8bec6')]

def base():
    """printed body: floor, walls up to z 56, battery deck + shelf, motor cradles, wheel pockets + mudguards, the LiDAR boss (bearing +
    slip ring) and the spin-motor clamp on the shelf, main-board standoffs, the ledge the window ring stands on."""
    R, W, RF = LID.BASE_R, LID.WALL, 12.0                           # 50 mm half-size, 2 mm walls, rounded front corners
    def front_rect(r_out, rf, z0, z1, x0=0.0):
        return union([box(x0, r_out - rf, -r_out, r_out, z0, z1), box(x0, r_out, -(r_out - rf), r_out - rf, z0, z1)]
                     + [cyl(r_out - rf, sy * (r_out - rf), z0, z1, rf, 48) for sy in (1, -1)])
    outer = lambda z0, z1: union([front_rect(R, RF, z0, z1), cyl(0, 0, z0, z1, R, 128)])
    inner = lambda z0, z1: union([front_rect(R - W, RF - W, z0, z1, -1.0), cyl(0, 0, z0, z1, R - W, 128)])
    walls_all = outer(BASE_Z, BODY_TOP) - inner(BASE_Z - 1, BODY_TOP + 1)
    floor = outer(BASE_Z, BASE_Z + W)
    shelf = inner(SHELF_Z, SHELF_Z + 2.0) ^ box(-60, 37.0, -60, 60, SHELF_Z - 1, SHELF_Z + 3)    # front part open (camera, its servo + post)
    ledge = union([inner(LEDGE[0], LEDGE[1]) - cyl(0, 0, LEDGE[0] - 1, LEDGE[1] + 1, WIN_R[0], 128),          # tube stands on it; platter r 41 spins 1 mm inside
                   inner(LEDGE[1] - 0.01, BODY_TOP) - cyl(0, 0, LEDGE[1] - 1, BODY_TOP + 1, WIN_R[1] + 0.1, 128)]   # 4 mm collar round the tube foot
                  + [bx(WIN_R[1] - 0.15, WIN_R[1] + 0.2, -0.6, 0.6, LEDGE[1] + 0.5, BODY_TOP).rotate([0, 0, a]) for a in (60.0, 180.0, 300.0)])  # 3 crush ribs: slide-fit
    # motor cradles (as before)
    hw, hh, cl = ch.MOTOR_W / 2, ch.MOTOR_H / 2, 0.25
    cradles = []
    for sgn in (1, -1):
        y0, y1 = sorted([sgn * 33.0, sgn * (WHEEL_Y - ch.WHEEL_W / 2 - 2.4)])
        blk = box(AXLE_X - hw - 3.0, AXLE_X + hw + 3.0, y0, y1, BASE_Z + W - 0.01, ch.AXLE_Z + hh + 2.5)
        chan = box(AXLE_X - hw - cl, AXLE_X + hw + cl, y0 - 1, y1 + 1, ch.AXLE_Z - hh - cl, ch.AXLE_Z + hh + cl)
        cradles.append(blk - chan)
    # wheel pockets: open up to z 50 (under the platter), a roof plate there; the wall + ledge above bridge over the wheel
    wr, ww, gap, wt = ch.WHEEL_R, ch.WHEEL_W, 4.0, 1.2
    px0, px1 = AXLE_X - wr - gap, AXLE_X + wr + gap
    PT = 50.0
    pockets, walls, guards = [], [], []
    for sgn in (1, -1):
        yi = WHEEL_Y - ww / 2 - gap
        pockets.append(bx(px0, px1, sgn * yi, sgn * (R + 5), BASE_Z - 1, PT))
        walls += [bx(px0 - wt, px1 + wt, sgn * (yi - wt), sgn * yi, BASE_Z, PT),
                  bx(px0 - wt, px0, sgn * yi, sgn * (R - 0.5), BASE_Z, PT), bx(px1, px1 + wt, sgn * yi, sgn * (R - 0.5), BASE_Z, PT),
                  bx(px0 - wt, px1 + wt, sgn * (yi - wt), sgn * (R - 0.5), PT - 1.5, PT)]                     # roof
        y0g, y1g = sorted([sgn * (yi - wt), sgn * (WHEEL_Y + ww / 2 + gap + wt)])
        arch = cyl_axis([AXLE_X, y0g, ch.AXLE_Z], [0, 1, 0], wr + gap + wt, y1g - y0g, 96) - cyl_axis([AXLE_X, y0g - 1, ch.AXLE_Z], [0, 1, 0], wr + gap, y1g - y0g + 2, 96)
        guards.append(arch ^ box(px0 - wt - 1, px1 + wt + 1, y0g - 1, y1g + 1, ch.AXLE_Z + 6.0, 200))
    # LiDAR boss on the shelf: disc + boss (bearing 6702 inner race) + shoulder; slip-ring flange sits in the shelf hole under it
    zs1 = SHELF_Z + 2.0
    boss = union([LID.ring(0, 0, zs1 - 0.01, zs1 + 1.5, 14.0, 6.5, 96), LID.ring(0, 0, zs1, MOD_Z + LID.BRG_Z1, 7.5, 6.5, 64),
                  LID.ring(0, 0, zs1, MOD_Z + LID.BRG_Z0, 9.0, 6.5, 64)])
    # spin motor clamp: block round the gearbox on the shelf, split, one M2 screw + nut across the split
    mx, my = SPIN_XY
    clamp = box(mx - 8.5, mx + 8.5, my - 7.0, my + 7.0, zs1 - 0.01, zs1 + 4.0) - box(mx - 6.15, mx + 6.15, my - 5.15, my + 5.15, SHELF_Z - 1, zs1 + 5) \
        - box(mx + 6.0, mx + 9.0, my - 0.5, my + 0.5, zs1, zs1 + 5)
    clamp = clamp - cyl_axis([mx + 7.5, my - 8.0, zs1 + 2.0], [0, 1, 0], 1.1, 16.0, 16) - cyl_axis([mx + 7.5, my + 5.6, zs1 + 2.0], [0, 1, 0], 2.35, 2.0, 6)
    # main-board standoffs: 5 mm columns with a captive M3 nut (slid in from the side)
    stand, st_cut = [], []
    for x, y in MB_HOLES:
        stand.append(cyl(x, y, zs1 - 0.01, MB_Z0, 3.5, 32))
        sxn = 1 if x > 0 else -1
        st_cut += [cyl(x, y, zs1 - 1, MB_Z0 + 1, 1.6, 16), cyl(x, y, zs1 + 1.0, zs1 + 3.6, 5.5 / 2 / math.cos(math.pi / 6) + 0.15, 6),
                   bx(x, x + sxn * 5.0, y - 2.9, y + 2.9, zs1 + 1.0, zs1 + 3.6)]
    bay, bay_cut = battery_bay()
    body = union([walls_all - union(pockets), floor - union(pockets), shelf - union(pockets), ledge, boss, clamp] + walls + guards + cradles + snap_frames() + stand + [bay])
    holes = union([bx(AXLE_X - ch.MOTOR_W / 2 - 0.4, AXLE_X + ch.MOTOR_W / 2 + 0.4, s * 36.0, s * 52.0, ch.AXLE_Z - ch.MOTOR_H / 2 - 0.4, ch.AXLE_Z + ch.MOTOR_H / 2 + 0.4) for s in (1, -1)]
                  + [cyl(CASTER_X, 0, -1, BASE_Z + 3.0, ch.RB0265_BODY_D / 2 + 0.5, 32)]
                  + [bx(AXLE_X - 5.0, AXLE_X + 5.0, s * (WHEEL_Y - 43.0), s * (WHEEL_Y - 38.0), 28.0, zs1 + 1.0) for s in (1, -1)]   # encoder wires up through the shelf
                  + [box(FFC_SB[0] - 0.55, FFC_SB[1] + 0.55, FFC_SB[2] - 0.5, FFC_SB[3] + 0.5, BASE_Z - 1, BASE_Z + 3.0),   # sensor-board FFC up through the floor
                     cyl(0, 0, SHELF_Z - 1, zs1 + 0.01, 12.2, 64),                                              # slip-ring flange seat
                     box(FFC_SB[0] - 0.55, FFC_SB[1] + 0.55, FFC_SB[2] - 0.5, FFC_SB[3] + 0.5, SHELF_Z - 1, zs1 + 1),   # sensor-board FFC
                     box(mx - 6.2, mx + 6.2, my - 5.2, my + 5.2, SHELF_Z - 1, zs1 + 1)])                       # spin motor through the shelf
    pipe_hole = cyl(LED_XY[0], LED_XY[1], LEDGE[0] - 1, BODY_TOP + 1, 2.6, 32)
    return body - holes - camera_module()[2] - pipe_hole - bay_cut - union(st_cut)

WIN_SCREW_A = (0.0, 120.0, 240.0)
def enclosure():
    """FIXED but REMOVABLE: acrylic tube ring (OD 90 / ID 84, cut 36 mm) + printed top cap, joined by 3 radial M2 x 4 through the cap rim
    into 2 mm holes in the tube = one unit. It slides down into a 4 mm collar on the body (3 crush ribs hold it, no screws) and pulls
    straight up and off over the head to clean or replace it."""
    ri, ro = WIN_R
    z0, ztop = LEDGE[1], head_top() + 1.5
    ring_ = LID.ring(0, 0, z0, ztop, ro, ri, 128)
    cap_ro = ro + 1.6
    cap = union([cyl(0, 0, ztop, ztop + 2.5, cap_ro, 128), LID.ring(0, 0, ztop - 4.0, ztop, cap_ro, ro + 0.1, 128)])
    scr, rh, ch_ = [], [], []
    for a in WIN_SCREW_A:
        c, s_ = math.cos(math.radians(a)), math.sin(math.radians(a))
        u = [-c, -s_, 0]
        scr.append(_screw([c * cap_ro, s_ * cap_ro, ztop - 2.0], u, 'M2', 4.0))
        rh.append(cyl_axis([c * (ro + 0.5), s_ * (ro + 0.5), ztop - 2.0], u, 1.0, ro - ri + 1.0, 16))
        ch_.append(cyl_axis([c * (cap_ro + 0.5), s_ * (cap_ro + 0.5), ztop - 2.0], u, 1.1, 2.2, 16))
    return [('window ring (acrylic tube 90/84, lifts off with the cap)', ring_ - union(rh), '#bfe3ff'), ('top cap (fixed)', cap - union(ch_), '#3a3f47'),
            ('window + cap M2 screws (cap to ring)', union(scr), '#b8bec6')]

_HT = []
def head_top():
    if not _HT:
        hp = [m for n, m, c in head_parts()] + [laser_carriage(LASER_DZ[1]), lift_servo()[0], lift_servo()[1], horn(LASER_DZ[1])]
        _HT.append(union(hp).bounding_box()[5])
    return _HT[0]

def spin_drive():
    """LiDAR spin: GA12-N20 + encoder standing in the clamp, 16T printed spur gear (m 1) under the platter's 40T; slip ring + bearing"""
    mx, my = SPIN_XY
    mot = LID.n20_motor().translate([mx - LID.MOTOR_XY[0], my - LID.MOTOR_XY[1], MOD_Z])
    g = LID.spur_gear(16, LID.PUL_Z0, LID.PUL_Z1, 1.5) + cyl(0, 0, LID.DECK_Z1 + 0.5, LID.PUL_Z0, 4.0, 32) - cyl(0, 0, LID.DECK_Z1, LID.PUL_Z1 + 1, 1.5, 24)
    gear = g.rotate([0, 0, 180.0 / 16]).translate([mx, my, MOD_Z])
    sr = union([cyl(0, 0, SHELF_Z, SHELF_Z + 2.0, 12.0, 48), cyl(0, 0, SHELF_Z + 2.0, MOD_Z + LID.PLAT_Z0, 6.25, 48),
                cyl(0, 0, MOD_Z + LID.PLAT_Z0, MOD_Z + LID.PLAT_Z1 + 0.5, 3.0, 24)])
    clamp_scr = union([_screw([mx + 7.5, my - 7.0, SHELF_Z + 4.0], [0, 1, 0], 'M2', 12.0), _nut([mx + 7.5, my + 5.7, SHELF_Z + 4.0], [0, 1, 0], 'M2')])
    return [('LiDAR spin motor N20 + encoder', mot, '#b8bec6'), ('LiDAR spin gear 16T', gear, '#e8e4d8'),
            ('LiDAR slip ring LKMOD00059 (fixed body + rotor coupler)', sr, '#d9b44a'), ('LiDAR bearing 6702', LID.bearing().translate([0, 0, MOD_Z]), '#9aa3ad'),
            ('LiDAR spin motor clamp M2 screw + nut', clamp_scr, '#b8bec6')]

# ------------------------------------------------------------------ under-base sensors (snap-in, no screws)
def _frame(x0, x1, y0, y1, depth):
    """rim around a PCB outline (0.3 mm clearance, 1.2 mm wall) hanging under the base floor, with a 0.5 mm snap lip on each side"""
    c, w, z1, z0 = 0.3, 1.2, BASE_Z, BASE_Z - depth
    rim = box(x0 - c - w, x1 + c + w, y0 - c - w, y1 + c + w, z0, z1) - box(x0 - c, x1 + c, y0 - c, y1 + c, z0 - 1, z1 + 1)
    mx, my = (x1 - x0) * 0.3, (y1 - y0) * 0.3
    lips = union([bx(x0 + mx, x1 - mx, y0 - c, y0 - c + 0.5, z0, z0 + 0.4), bx(x0 + mx, x1 - mx, y1 + c, y1 + c - 0.5, z0, z0 + 0.4),
                  bx(x0 - c, x0 - c + 0.5, y0 + my, y1 - my, z0, z0 + 0.4), bx(x1 + c, x1 + c - 0.5, y0 + my, y1 - my, z0, z0 + 0.4)])
    return union([rim, lips])

# ONE bottom sensor PCB: 16 x QRE1113GR reflective sensors (4 mm pitch, row at x 41) + TCS34725 colour sensor + 0603 white LED on its
# UNDERSIDE (the only parts that show), everything else on the top side: load + LED resistors, 2 MOSFETs that pulse the IR LEDs
# (laser-style on/off ambient subtraction), decoupling, a 24-pin 0.5 mm FPC. 16 analog lines go straight to H743 ADC pins.
# It hangs in a printed frame under the floor (snap lips below, 4 posts above): sensor faces ~3 mm above the ground.
SB = (14.0, 47.0, -33.0, 33.0)            # board outline x0, x1, y0, y1
SB_Z = 4.7                                # board underside (sensor faces at 3.0)
QRE_X, QRE_Y = 41.0, [-30.0 + 4.0 * k for k in range(16)]
COL_XY = [(x, y) for x in (18.0, 34.0) for y in (-8.0, 8.0)]   # 4 colour sensors, 2 x 2 grid 16 mm apart, behind the line row
FFC_SB = (34.15, 34.45, -15.5, -3.0)      # 24-way FFC, vertical strip from the board up to the main board
def snap_frames():
    x0, x1, y0, y1 = SB
    frame = _frame(x0, x1, y0, y1, BASE_Z - (SB_Z - 0.4))
    posts = [cyl(x, y, SB_Z + PCB_T, BASE_Z + 0.01, 1.2, 16) for x in (x0 + 1.6, x1 - 1.6) for y in (y0 + 1.6, y1 - 1.6)]
    return [frame] + posts

def sensor_board():
    x0, x1, y0, y1 = SB
    zb, zt = SB_Z, SB_Z + PCB_T
    pcb = box(x0, x1, y0, y1, zb, zt)
    under = lambda x, y, lx, ly, h: box(x - lx / 2, x + lx / 2, y - ly / 2, y + ly / 2, zb - h, zb)
    top = lambda x, y, lx, ly, h: box(x - lx / 2, x + lx / 2, y - ly / 2, y + ly / 2, zt, zt + h)
    qre = union([under(QRE_X, y, 3.6, 2.9, 1.7) for y in QRE_Y])                          # QRE1113GR: IR LED + phototransistor, 3.6 x 2.9 x 1.7
    tcs = union([under(x, y, 2.0, 2.4, 0.65) for x, y in COL_XY])                         # 4 x TCS34725 DFN-6 (2 x 2 grid, 16 mm)
    led = union([under(x, y + (3.5 if y > 0 else -3.5), 1.6, 0.8, 0.6) for x, y in COL_XY])  # its own white 0603 LED, outboard of each
    mux = top(20.0, -14.0, 4.4, 7.8, 1.2)                                                 # TCA9548A I2C mux (TSSOP-24): all 4 share address 0x29
    res = union([top(x, y, 1.6, 0.8, 0.5) for x in (37.5, 44.5) for y in QRE_Y] + [top(x - 3.0, y, 0.8, 1.6, 0.5) for x, y in COL_XY])   # load + LED resistors, 0603
    fets = union([top(29.0, y, 1.3, 2.9, 1.0) for y in (12.0, 17.0)] + [top(22.0, 4.0, 1.6, 2.9, 1.1)])   # 2 x IR-LED pulse MOSFETs, LED MOSFET
    caps = union([top(x, y, 1.6, 0.8, 0.8) for x, y in ((22.0, -3.0), (25.0, 3.0), (29.0, 22.0), (29.0, -22.0))])
    fpc = box(32.5, 36.0, -16.5, -1.0, zt, zt + 2.0)
    a, b, c_, d = FFC_SB
    ffc = union([box(a, b, c_, d, zt + 2.0, MB_Z0 - 1.4), box(a, 35.2, c_, d, MB_Z0 - 1.7, MB_Z0 - 1.4)])
    return [('sensor board PCB (16-ch line + colour)', pcb, '#1f6b3a'), ('sensor board QRE1113 x 16 (underside)', qre, '#141414'),
            ('sensor board 4 x TCS34725 + white LEDs (underside)', union([tcs, led]), '#f5f5e8'),
            ('sensor board top-side parts (TCA9548A mux, resistors, FETs, caps)', union([res, fets, caps, mux]), '#b08a5a'),
            ('sensor board FPC 24-pin', fpc, '#e8e4d8'), ('sensor board FFC 24-way 0.5 mm -> main board', ffc, '#c9a54a')]

# ------------------------------------------------------------------ main board (in the non-spinning base) + front camera
MB_T = 1.6
MB_HOLES = ((32.0, 30.0), (32.0, -30.0), (-32.0, 30.0), (-32.0, -30.0))   # M3 x 12 from below, 5.9 mm printed standoffs, nut on the deck
CAM_Y = 0.0                             # camera on the centre line
def main_board():
    """second custom PCB, inside the base: STM32H743VIT6, 9-axis IMU (gyro + magnetometer), 2S BMS, 5 V buck + 3.3 V LDO,
    TB6612FNG drive-motor driver, P-MOSFET power switches (drive motors, LiDAR spin motor, servos, laser) to save battery,
    LEDs, JST-SH IO connectors, a 24-pin FPC for the camera and the 6 slip-ring wire pads. Real package sizes; first placement."""
    z0, zt = MB_Z0, MB_Z0 + MB_T                                 # z 41 .. 42.6
    # the whole circular region of the base (93 mm: inside JLCPCB's 100 x 100 mm price band), notched 1 mm clear of the wheel pockets
    yl = WHEEL_Y - ch.WHEEL_W / 2 - 4.0 - 1.2 - 1.0
    px0, px1 = AXLE_X - ch.WHEEL_R - 4.0 - 1.2 - 1.0, AXLE_X + ch.WHEEL_R + 4.0 + 1.2 + 1.0
    outline = union([cyl(0, 0, z0, zt, 46.5, 128), box(36.0, 46.0, -38.0, -28.0, z0, zt)]) - union([bx(px0, px1, s * yl, s * 60, z0 - 1, zt + 1) for s in (1, -1)])
    screw_holes = union([cyl(x, y, z0 - 1, zt + 1, 1.6, 16) for x, y in MB_HOLES])   # 4 x M3
    cuts = union([cyl(0, 0, z0 - 1, zt + 1, 9.5, 64),                                       # LiDAR boss + slip ring
                  cyl(SPIN_XY[0], SPIN_XY[1], z0 - 1, zt + 1, 10.0, 48),                   # LiDAR spin motor gear
                  box(13.0, 27.0, 9.0, 19.0, z0 - 1, zt + 1), box(13.0, 27.0, -19.0, -9.0, z0 - 1, zt + 1)])  # drive-motor encoder wires
    pcb = outline - cuts - screw_holes
    c = lambda x, y, lx, ly, h: box(x - lx / 2, x + lx / 2, y - ly / 2, y + ly / 2, zt, zt + h)
    ics = union([c(-25.0, 14.0, 14.0, 14.0, 1.4), c(-25.0, 14.0, 16.0, 16.0, 0.15),        # U1 STM32H743VIT6 LQFP100
                 c(0.0, 28.0, 3.0, 3.0, 1.0),                                              # U2 ICM-20948 9-axis IMU (gyro + accel + magnetometer)
                 c(34.0, 23.5, 7.8, 6.4, 1.5),                                             # U3 TB6612FNG, SSOP-24 (2 drive motors)
                 c(-34.0, -12.0, 1.6, 2.9, 1.1), c(-29.0, -12.0, 3.0, 4.4, 1.1),          # U4 HY2120 2S BMS IC + U5 dual N-FET (TSSOP-8)
                 c(-18.0, -22.0, 1.6, 2.9, 1.1),                                           # U6 5 V buck converter, SOT-23-6
                 c(-14.0, -13.0, 1.6, 2.9, 1.1), c(-24.0, 0.0, 4.0, 3.0, 1.5)]          # + U8 A3144 hall (index magnet in the platter)                                           # U7 3.3 V LDO, SOT-23-5
                + [c(24.0 + 4.0 * k, -26.0, 1.3, 2.9, 1.0) for k in range(4)])              # Q1..Q4 P-MOSFET power switches
    inductor = c(-23.0, -24.0, 5.0, 5.0, 3.0)                                              # L1 buck inductor 5 x 5
    xtal = c(-36.0, 14.0, 3.2, 2.5, 0.8)                                                   # Y1 25 MHz
    caps = union([c(x, y, 1.6, 0.8, 0.8) for x, y in ((-25.0, 4.0), (-14.5, 14.0), (-35.5, 7.0), (-25.0, 24.0), (0.0, 31.5),
                                                       (34.0, 19.0), (-18.0, -18.5), (-14.0, -9.5), (-29.0, -16.0))])
    jst = union([c(38.0, -12.0, 4.25, 7.0, 3.0), c(-36.0, -2.0, 4.25, 7.0, 3.0), c(10.0, 30.0, 7.0, 4.25, 3.0)])  # JST-SH IO connectors
    jst_line = box(35.0, 38.5, -18.1, -2.6, z0 - 2.0, z0)                                 # J5 24-pin 0.5 mm FPC (bottom sensor board), underside
    fpc = box(41.5, 45.0, CAM_Y - 7.75, CAM_Y + 7.75, z0 - 2.0, z0)                        # J1 24-pin 0.5 mm FPC (camera), on the UNDERSIDE, mouth to the front
    pads = union([c(-12.5, -4.0 + 1.6 * k, 1.2, 1.2, 0.05) for k in range(6)])             # slip-ring stator wires
    return [('main board (STM32H743, in the base)', pcb, '#1f6b3a'),
            ('main board ICs (STM32H743VIT6, ICM-20948 IMU, TB6612FNG, BMS, buck, LDO, MOSFET switches)', ics, '#141414'),
            ('main board buck inductor', inductor, '#4a4a4a'), ('main board 25 MHz crystal', xtal, '#c8ccd2'), ('main board 0603 capacitors', caps, '#b08a5a'),
 ('main board JST-SH IO connectors', jst, '#f2f2f2'), ('main board FPC connectors (camera, sensor board)', union([fpc, jst_line]), '#e8e4d8'),
            ('main board slip-ring pads', pads, '#d9b44a'),
            ('main board M3 x 6 screws + nuts (captive in the standoffs)', union([_screw([x, y, zt], [0, 0, -1], 'M3', 6.0) for x, y in MB_HOLES]
                                                                + [_nut([x, y, SHELF_Z + 3.05], [0, 0, 1], 'M3') for x, y in MB_HOLES]), '#b8bec6')]

CAM_Z = MB_Z0 - 9.0                     # camera centre / tilt axis height (32 mm), under the main board
PIV_X = 43.5                            # tilt axis x (horizontal, along y), 2.3 mm behind the camera PCB
CAM_TILT = 25.0                         # +-25 deg up / down

def camera_module(tilt=0.0):
    """OV2640 camera (8.5 x 8.5 mm PCB, 8 x 8 lens holder + M6 lens, 24-pin FFC) in a printed tilt cradle behind the front face:
    horizontal axis along y, driven directly by a 3.7 g micro servo on the left, the other side on a pin in a printed post.
    Returns (moving parts, fixed parts, opening to cut in the front wall)."""
    import numpy as np
    cz, cy = CAM_Z, CAM_Y
    pcb = box(45.8, 47.4, cy - 4.25, cy + 4.25, cz - 4.25, cz + 4.25)
    holder = box(47.4, 50.6, cy - 4.0, cy + 4.0, cz - 4.0, cz + 4.0)
    lens = cyl_axis([50.6, cy, cz], [1, 0, 0], 3.2, 3.0, 32)
    back = box(44.4, 45.8, cy - 5.5, cy + 5.5, cz - 5.0, cz + 5.0)
    sides = union([box(PIV_X - 2.0, 45.8, y0, y0 + 1.2, cz - 4.5, cz + 4.5) for y0 in (cy - 5.6, cy + 4.4)])
    hubs = union([cyl_axis([PIV_X, cy - 5.6, cz], [0, 1, 0], 2.5, 1.2, 24), cyl_axis([PIV_X, cy + 4.4, cz], [0, 1, 0], 2.5, 1.6, 24)])
    pin = cyl_axis([PIV_X, cy - 7.4, cz], [0, 1, 0], 1.0, 1.9, 16)
    ledge = box(44.4, 47.4, cy - 4.4, cy + 4.4, cz - 5.5, cz - 4.25)                    # the camera PCB stands on this
    strap = union([box(44.4, 47.6, cy - 5.6, cy + 5.6, cz + 5.0, cz + 6.2), box(45.8, 47.4, cy - 4.0, cy + 4.0, cz + 4.25, cz + 5.0)])   # presses its top edge
    scr = union([_screw([45.1, y, cz + 6.2], [0, 0, -1], 'M2', 6.0) for y in (cy - 5.0, cy + 5.0)])
    back = back + ledge - union([cyl(45.1, y, cz - 1.5, cz + 6, 0.8, 12) for y in (cy - 5.0, cy + 5.0)])   # M2 pilot holes (self-tapping)
    strap = strap - union([cyl(45.1, y, cz, cz + 7, 1.1, 12) for y in (cy - 5.0, cy + 5.0)])
    rot = lambda m: m.translate([-PIV_X, 0, -cz]).rotate([0, -tilt, 0]).translate([PIV_X, 0, cz])      # + tilt = lens up
    moving = [('camera OV2640 module PCB', rot(pcb), '#1f3a6b'), ('camera lens holder', rot(holder), '#111111'), ('camera lens', rot(lens), '#4a6fa5'),
              ('camera tilt cradle', rot(union([back, sides, hubs, pin])), '#d98a2b'), ('camera retainer strap', rot(strap), '#d98a2b'),
              ('camera M2 screws (strap)', rot(scr), '#b8bec6')]
    # tilt servo: shaft along -y onto the cradle hub, body hanging down under the main board
    sv = micro_servo().rotate([90, 0, 0]).rotate([0, 90, 0]).translate([PIV_X, cy + 6.6, cz])     # body hangs DOWN (under the main board)
    post = box(PIV_X - 2.0, PIV_X + 2.0, cy - 8.6, cy - 7.4, BASE_Z + 2.0, cz + 3.0) - cyl_axis([PIV_X, cy - 9, cz], [0, 1, 0], 1.1, 3.0, 16)   # stands on the floor
    # 24-pin FFC: from the top of the camera up through the board slot into the FPC connector (flexes as the camera tilts)
    W, T = 12.5, 0.3
    A = np.array([46.6, cy, cz + 4.25]); tA = np.array([0, 0, 1.0])
    B = np.array([45.0, cy, MB_Z0 - 1.0]); tB = np.array([-1.0, 0, 0])
    P0, P1, P2, P3 = A, A + tA * 2.5, B - tB * 1.5, B
    bez = lambda t: (1 - t) ** 3 * P0 + 3 * (1 - t) ** 2 * t * P1 + 3 * (1 - t) * t ** 2 * P2 + t ** 3 * P3
    dbz = lambda t: 3 * (1 - t) ** 2 * (P1 - P0) + 6 * (1 - t) * t * (P2 - P1) + 3 * t ** 2 * (P3 - P2)
    def rect(t):
        p, d = bez(t), dbz(t); d = d / np.linalg.norm(d); w = np.array([0, 1.0, 0]); n = np.cross(d, w)
        return [M.cube([0.02] * 3, True).translate(list(p + w * a + n * b)) for a in (-W / 2, W / 2) for b in (-T / 2, T / 2)]
    rib = union([M.hull(union(rect(i / 10) + rect((i + 1) / 10))) for i in range(10)])
    fixed = [('camera tilt servo (3.7 g micro)', sv, '#141414'), ('camera pivot post', post, '#d98a2b'), ('camera 24-pin FFC ribbon', rib, '#c9a54a')]
    hole = box(46.5, 52.0, cy - 4.8, cy + 4.8, cz - 8.5, cz + 9.5)      # tall slot in the front wall: room to tilt +-25 deg
    return moving, fixed, hole

LED_XY = (42.0, -33.0)                  # on a tab of the main board in the front-right corner, light pipe up through the ledge
def top_leds():
    """ONE 5050 RGB SMD LED (5 x 5 x 1.6 mm, like KATI's status light, bare LED, no module board) on the main board, with a clear
    printed light pipe (5 mm) up through the base top so it shows just in front of the spinning head."""
    x, y = LED_XY
    zb = MB_Z0 + MB_T
    led = box(x - 2.5, x + 2.5, y - 2.5, y + 2.5, zb, zb + 1.6)
    pipe = cyl(x, y, zb + 1.7, BODY_TOP + 0.3, 2.5, 32)
    return [('status LED 5050 RGB (SMD, on the main board)', led, '#f5f5e8'), ('status LED light pipe (clear PETG)', pipe, '#cfe9ff')]

# ------------------------------------------------------------------ exact Design 4 drive parts, moved
def motors():
    out = []
    for s in (1, -1):
        for name, m, c in ch.n20_motor_meshes(s):
            out.append((f'N20 {"L" if s > 0 else "R"} {name}', m.translate([DX, s * DY, 0]), c))
    return out

def wheels():
    out = []
    for s in (1, -1):
        tire, hub, shaft = ch.rb0003_wheel_meshes(s)
        t = [DX, s * DY, 0]
        out += [(f'wheel {"L" if s > 0 else "R"} tire (RB0003)', tire.translate(t), '#1e1e1e'), (f'wheel {"L" if s > 0 else "R"} hub', hub.translate(t), '#f1f5f9'),
                (f'wheel {"L" if s > 0 else "R"} 3 mm D-shaft', shaft.translate(t), '#b8bec6')]
    return out

def caster():
    ball, house = ch.rb0265_caster_meshes()
    t = [CASTER_X - ch.CASTER_X, 0, 0]
    stud_cut = box(CASTER_X - 5, CASTER_X + 5, -5, 5, BASE_Z + 2.0, 60)            # stud ends at the base floor
    return [('caster RB0265 ball', ball.translate(t), '#e2e8f0'), ('caster RB0265 housing', house.translate(t) - stud_cut, '#94a3b8')]

def build(dz=0.0, tilt=0.0):
    sv, ped = lift_servo()
    P = [('LiDAR base', base(), '#3a3f47')] + head_parts() + [('head: laser lift servo (3.7 g micro)', sv, '#141414'), ('head: servo pedestal', ped, '#d98a2b'),
         ('head: servo horn + pin (moves)', horn(dz), '#f1f5f9'), ('head: plano-convex cylindrical lens', rod_lens().translate([0, 0, MOD_Z]), '#9fd3ff'),
         ('head: laser 650 nm (moves up/down)', laser_carriage(dz), '#b87333')]
    mv, fx, _ = camera_module(tilt)
    return P + spin_drive() + enclosure() + motors() + wheels() + caster() + sensor_board() + main_board() + mv + fx + top_leds() + battery()

# collision-audit groups (a part's group = the first rule that matches its name) and the group pairs allowed to touch;
# shared with the RoboSim GUI collision check through the robot package (export_robot_package.py)
AUDIT_GROUPS = [
    ('base', lambda n: n == 'LiDAR base'),
    ('rod lens', lambda n: 'cylindrical lens' in n), ('laser', lambda n: 'moves up' in n),
    ('servo', lambda n: 'lift servo' in n or 'pedestal' in n), ('horn', lambda n: 'horn' in n),
    ('head', lambda n: n.startswith('head:')),
    ('motor L', lambda n: n.startswith('N20 L')), ('motor R', lambda n: n.startswith('N20 R')),
    ('wheel L', lambda n: n.startswith('wheel L')), ('wheel R', lambda n: n.startswith('wheel R')), ('caster', lambda n: n.startswith('caster')),
    ('main board', lambda n: n.startswith('main board')),
    ('camera servo + post', lambda n: n.startswith('camera') and ('servo' in n or 'post' in n)),
    ('camera FFC', lambda n: 'FFC ribbon' in n),
    ('camera (tilts)', lambda n: n.startswith('camera')),
    ('LEDs', lambda n: n.startswith('status LED')),
    ('spin motor', lambda n: n.startswith('LiDAR spin')), ('slip ring + bearing', lambda n: 'slip ring LK' in n or 'bearing 6702' in n),
    ('enclosure screws', lambda n: n.startswith('window + cap')), ('enclosure', lambda n: n.startswith('window ring') or n.startswith('top cap')),
    ('battery cells', lambda n: n.startswith('battery 18650') or n.startswith('battery +')), ('battery contacts', lambda n: n.startswith('battery contacts')),
    ('battery screw', lambda n: n.startswith('battery cover M3')), ('battery cover', lambda n: n.startswith('battery cover (')),
    ('sensor board', lambda n: n.startswith('sensor board')), ('counterweight', lambda n: 'counterweight' in n),
]
def part_group(name):
    for g, f in AUDIT_GROUPS:
        if f(name): return g
    return name
AUDIT_OK = {('motor L', 'wheel L'), ('motor R', 'wheel R'), ('servo', 'horn'), ('servo', 'head'), ('LEDs', 'main board'),
            ('camera (tilts)', 'camera servo + post'),        # cradle hub on the servo spline, cradle pin in the post
            ('camera FFC', 'camera (tilts)'), ('camera FFC', 'main board'),   # FFC leaves the camera, plugs into the FPC connector
            ('base', 'camera servo + post'), ('base', 'LEDs'),               # post + LEDs stand on the base
            ('base', 'spin motor'), ('spin motor', 'head'), ('base', 'slip ring + bearing'), ('slip ring + bearing', 'head'),   # clamp, gear mesh, flange seat, bearing + coupler
            ('base', 'enclosure'), ('enclosure', 'enclosure screws'), ('base', 'enclosure screws'),
            ('sensor board', 'main board'),       # its FFC plugs into J5
            ('counterweight', 'head'),            # sits on the platter (checked against the other head parts separately)
            ('battery cells', 'battery contacts'), ('base', 'battery contacts'), ('battery cover', 'battery screw')}   # cells press the contacts, contacts in the bay, csk head

def audit():
    bad = []
    for dz, tilt in ((LASER_DZ[0], -CAM_TILT), (0.0, 0.0), (LASER_DZ[1], CAM_TILT)):
        P = build(dz, tilt)
        groups = {}
        for n, m, c in P: groups.setdefault(part_group(n), []).append(m)
        G = {k: union(v) for k, v in groups.items()}
        names = list(G)
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                a, b = names[i], names[j]
                if (a, b) in AUDIT_OK or (b, a) in AUDIT_OK: continue
                v = (G[a] ^ G[b]).volume()
                if v > 0.5: bad.append((dz, a, b, round(v, 1)))
    print('collisions:', bad if bad else 'none')
    bb = union([m for n, m, c in build(LASER_DZ[1])]).bounding_box()
    print(f'size: {bb[3] - bb[0]:.1f} x {bb[4] - bb[1]:.1f} x {bb[5] - bb[2]:.1f} mm | lens + CCD fixed at z {LENS_Z:.0f} | laser beam {BEAMS[0]:.1f} .. {BEAMS[1]:.1f} mm')
    return bad

if __name__ == '__main__':
    audit()
