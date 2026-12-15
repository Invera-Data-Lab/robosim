"""Electronics layout of the robot: where each bought module sits, and the holes it needs.

One layout: the 7 x 9 cm dot-board controller on the deck (built hole for hole from
firmware/tools/circuit/board_dot.json); TB6612, one XL4015 CC/CV, the BMS and the battery
in the base; MPU-6050 (GY-521; GY-9250 fits as a spare), OLED, joystick on the deck; KY-016 status LED plugged into the dot board.

Module sizes are the usual ones for the parts in docs/BILL_OF_MATERIALS.md
(low-cost version). The STM32H743 board is the DevEBox STM32H7XX-M:
stm32-base.org gives its outline (68 x 40 mm), 4 x M3 holes and header types;
the hole and part positions here are scaled from its photo (+-1 mm), so measure
your board and correct STM32_HOLES if they differ.

Modules without mounting holes (buck, motor driver, BMS, IMU, expander) are
held with double-sided foam tape. The battery holder needs no ties: it retains its cells itself.
Robot frame as in make_chassis.py: x forward, y left, z up, mm.
"""
import math

import numpy as np

from make_chassis import M, box, cyl, union, slot, WALL_TOP, TOP_T, DECK_Z1, M3, M3_TAP, M2_TAP
from fasteners import screw, standoff, zip_tie

DECK = WALL_TOP + TOP_T            # top of the electronics deck
FLOOR = DECK_Z1                    # top of the base floor plate
PIN, PITCH = 0.64, 2.54
STM32_STANDOFF = 10.0              # exact tronic.lk M3 hex standoff (gives clean thread room for both M3x6 screws)

COL = {'pcb_black': '#151515', 'pcb_blue': '#1f4fa8', 'pcb_red': '#a82424', 'pcb_green': '#1f7a3a',
       'headers': '#2b2b2b', 'pins': '#d9b44a', 'metal': '#c8ccd2', 'chips': '#333333',
       'holder': '#1b1b1b', 'cells': '#3a66c4', 'cap': '#e0e0e0', 'led_blue': '#2f6bff', 'led_green': '#22c35a',
       'carrier_pcb': '#1d6b3a', 'copper': '#c98a3b', 'terminal': '#1f6fd1', 'jst': '#efe7d4', 'pcb_red_mod': '#a82424',
       'pcb_blue_mod': '#1f4fa8', 'elcap': '#27408b'}


# ------------------------------------------------------------------ module models (local frame, min corner at 0)
def header_pins(x0, y0, n, along='x', up=8.5, tail=0.0, z=0.0):
    """One straight male header row standing on z: plastic + pins."""
    pts = [(x0 + k * PITCH, y0) if along == 'x' else (x0, y0 + k * PITCH) for k in range(n)]
    pins = [box(x - PIN / 2, x + PIN / 2, y - PIN / 2, y + PIN / 2, z - tail, z + up) for x, y in pts]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    body = box(min(xs) - PITCH / 2, max(xs) + PITCH / 2, min(ys) - PITCH / 2, max(ys) + PITCH / 2, z, z + 2.5)
    return body, union(pins)


def stm32_model():
    L, W, t = 68.0, 40.0, 1.6
    pcb = box(0, L, 0, W, 0, t) - union([cyl(x, y, -1, t + 1, 1.6) for x, y in STM32_HOLES])
    black, gold = [], []
    for y0 in (1.4, W - 1.4 - PITCH):                                  # 2 x 22 headers on the long edges
        for r in range(2):
            b, p = header_pins(6.06 + PITCH / 2, y0 + r * PITCH, 22, z=t, tail=3.0)
            black.append(b); gold.append(p)
    # Laid out from photos of OUR board (9 Dec, chip side + back). Model x = 0 is the PIN-1 end (the 5V / 3V3 / GND pins),
    # y = 0 the J2 (5V) header side. Pin-1 end, chip side: micro-USB on the edge (by J2), the 8-pin LCD / OLED female
    # header (fitted), the SWD J1 5-pin right-angle header pointing out past the edge, the AMS1117. Far end: microSD slot
    # (by J2) and the RST / K1 / K2 buttons. Back face: camera FPC (J6) at the far end.
    extras = [box(5.0, 7.6, 9.0, 29.3, t, t + 8.5),                    # LCD / OLED 8-pin female header (fitted)
              box(0.3, 2.8, 19.8, 32.5, t, t + 2.5),                   # SWD J1 5-pin right-angle header (plastic)
              box(55.5, 61.5, 13.5, 26.5, -2.4, 0)]                    # camera FPC connector (J6), back face, far end, between the label columns
    swd = [box(-7.3, 1.5, y - PIN / 2, y + PIN / 2, t + 0.95, t + 1.6) for y in (21.0 + k * PITCH for k in range(5))]
    black += extras; gold += swd
    metal = [box(53.2, 68.5, 6.0, 21.0, t, t + 1.9),                   # microSD (chip side, far end)
             box(-1.2, 4.6, 10.0, 18.0, t, t + 2.8),                   # micro-USB (chip side, pin-1 edge)
             box(41.0, 47.6, 24.5, 28.0, t, t + 1.5)]                  # 25 MHz crystal
    chips = [box(29.7, 43.7, 13.8, 27.8, t, t + 1.4), box(28.7, 44.7, 12.8, 28.8, t, t + 0.5),   # LQFP100
             box(46.5, 51.5, 8.5, 14.5, t, t + 1.75), box(10.5, 17.0, 19.5, 26.5, t, t + 1.8)]  # flash, AMS1117 LDO
    chips += [box(61.4, 67.4, yc - 1.75, yc + 1.75, t, t + 2.5) for yc in (25.5, 29.5, 33.5)]   # RST, K1, K2 (far end)
    return {'pcb_black': pcb, 'headers': union(black), 'pins': union(gold), 'metal': union(metal), 'chips': union(chips),
            'extras': union(extras), 'swd_pins': union(swd)}      # extras / swd_pins: also drawn on the carrier


STM32_HOLES = [(3.3, 3.2), (64.7, 3.2), (3.3, 36.8), (64.7, 36.8)]
STM32_SIZE = (68.0, 40.0)


def battery_model():
    """Alphatronic BK-18650-PC4 (= MPD BK-18650-PC4, drawing 13 May 2024): open 2 x 18650 tray, 77.70 x 40.21 x 21.54 mm, no cover,
    4 PC pins on the BOTTOM face (3.2 mm long as delivered; modelled cut to 1.8 mm, as the cassette assumes): 1+ / 1- (row 1) and 2+ / 2- (row 2); both cells run the same way (+ at the left end,
    - at the right end), rows 19.30 mm apart, pins 72.90 mm apart along the length. Local frame: x along the length, y across
    the two rows, z up (open top at z = H, pins stick out below z = 0)."""
    L, W, H = 77.7, 40.21, 21.54
    shell = box(0, L, 0, W, 0, H) - box(1.5, L - 1.5, 1.5, W - 1.5, 1.5, H + 1) + box(1.5, L - 1.5, W / 2 - 0.75, W / 2 + 0.75, 0, H - 4.0)
    rows = (W / 2 - 9.65, W / 2 + 9.65)
    cells = union([M.cylinder(65, 9.3, 9.3, 32).rotate([0, 90, 0]).translate([6.35, y, 10.8]) for y in rows])
    pins = union([box(x - 0.6, x + 0.6, y - 0.4, y + 0.4, -1.8, 0.0) for x in (L / 2 - 36.45, L / 2 + 36.45) for y in rows])
    return {'holder': shell, 'cells': cells, 'pins': pins}, (L, W)


def module(L, W, pcb_col, parts=(), headers=()):
    """Generic module: PCB plus component boxes and header rows (pins up)."""
    t = 1.6
    out = {pcb_col: box(0, L, 0, W, 0, t), 'chips': [], 'metal': [], 'headers': [], 'pins': []}
    for kind, (x0, x1, y0, y1, h) in parts:
        out[kind].append(box(x0, x1, y0, y1, t, t + h))
    for x0, y0, n, along in headers:
        b, p = header_pins(x0, y0, n, along, z=t)
        out['headers'].append(b); out['pins'].append(p)
    return {k: union(v) if isinstance(v, list) else v for k, v in out.items() if not (isinstance(v, list) and not v)}, (L, W)


def buck_model():          # MP1584EN, 22 x 17 mm
    return module(22, 17, 'pcb_blue', [('chips', (8, 13, 6, 11, 4.0)), ('metal', (15, 21, 2, 6, 2.5)), ('chips', (2, 6, 6, 10, 1.2))])


def tb6612_model():        # TB6612FNG breakout, 20.3 x 20.3 mm, pins up
    return module(20.3, 20.3, 'pcb_red', [('chips', (7.2, 13.2, 7, 13.4, 1.2))],
                  [(1.27, 1.27, 8, 'x'), (1.27, 19.03, 8, 'x')])


def xl4015_model():        # Tronic.lk MD0788: XL4015 5A CC/CV buck (red), 52 x 26.5 x 14 mm, 4 x M3 corner holes
    """XL4015 CC/CV step-down, modelled from the seller photo (red board).
    IN: 2-pin blue screw terminal (5.08 mm) at one corner + 470 uF / 35 V cap; OUT: terminal at the diagonally
    opposite corner + 470 uF / 35 V cap. Copper toroid inductor in the middle, CV + CC trimmers (3296) beside the
    input cap, XL4015 (TO-263) and Schottky diode under the toroid. 4 corner holes (measure yours)."""
    L, W, t = 52.0, 26.5, 1.6
    out = {'pcb_red': box(0, L, 0, W, 0, t) - union([cyl(x, y, -1, t + 1, 1.6, 16) for x, y in XL_HOLES])}
    def terminal(x0, y0, opening):                          # 10.2 x 7.5 x 10 mm, 2 screws on top, wire entry
        body = box(x0, x0 + 10.2, y0, y0 + 7.5, t, t + 10.0)
        mouths = union([box(x0 + 1.0 + k * 5.08, x0 + 4.0 + k * 5.08, y0 - 1 if opening < 0 else y0 + 5.5,
                            y0 + 2.0 if opening < 0 else y0 + 8.5, t + 1.5, t + 5.0) for k in range(2)])
        screws = union([cyl(x0 + 2.55 + k * 5.08, y0 + 3.75, t + 9.0, t + 10.1, 1.5, 16) for k in range(2)])
        return body - mouths - screws, union([cyl(x0 + 2.55 + k * 5.08, y0 + 3.75, t + 9.0, t + 9.6, 1.4, 16) for k in range(2)])
    tin, sin = terminal(5.6, 18.5, +1)                      # input: wires enter from the long edge
    tout, sout = terminal(36.0, 0.5, -1)                    # output: diagonally opposite corner
    out['terminal'] = union([tin, tout])
    out['metal'] = union([sin, sout])
    out['cap_grey'] = union([cyl(9.5, 9.0, t, t + 10.5, 4.0, 28), cyl(44.0, 18.0, t, t + 10.5, 4.0, 28)])   # 470 uF 35 V
    out['metal'] = union([out['metal'], cyl(9.5, 9.0, t + 10.5, t + 10.6, 3.4, 28), cyl(44.0, 18.0, t + 10.5, t + 10.6, 3.4, 28)])
    out['copper'] = cyl(29.0, 18.6, t, t + 7.0, 7.0, 40) - cyl(29.0, 18.6, t - 1, t + 8, 3.0, 24)          # toroid
    out['pot_blue'] = union([box(x, x + 4.8, 1.5, 11.0, t, t + 10.0) for x in (15.0, 20.2)])               # CV / CC
    out['chips'] = union([box(26.0, 35.5, 1.5, 9.0, t, t + 4.5),            # XL4015 (TO-263)
                          box(37.5, 42.5, 10.0, 13.5, t, t + 2.3),          # Schottky diode
                          box(12.5, 14.5, 14.0, 15.2, t, t + 0.8)])        # LEDs / small parts
    return out, (L, W)


XL_HOLES = [(2.5, 2.5), (49.5, 2.5), (2.5, 24.0), (49.5, 24.0)]   # measure yours: corner holes, M3
XL_BOSS_H = 8.0                    # printed bosses lift it over the right encoder board + its wires (up to FLOOR + 7.1)


def pcf_model():           # PCF8574 I/O expander, 41 x 20 mm
    return module(41, 20, 'pcb_blue', [('chips', (11, 31, 6.7, 13.3, 4.5))],
                  [(1.27, 3.8, 5, 'y'), (39.7, 3.8, 5, 'y')])


def mpu_model():           # MPU-6050 GY-521, 21 x 16 mm: THE robot's IMU (lower gyro noise, 1 KB FIFO; see plans/parts_and_parameters.md)
    return module(21, 16, 'pcb_blue', [('chips', (8.5, 12.5, 7, 11, 1.0))], [(1.6, 1.27, 8, 'x')])


def gy9250_model():        # spare IMU: MPU-9250 / MPU-6500 on a GY-9250 board, 25.5 x 15.4 mm, 10-pin header on one long edge
    # pins: VCC GND SCL SDA EDA ECL AD0 INT NCS FSYNC (2.54 mm); the MPU-9250 is a 3 x 3 x 1 mm QFN
    return module(25.5, 15.4, 'pcb_blue', [('chips', (11.25, 14.25, 7.2, 10.2, 1.0))], [(1.32, 1.27, 10, 'x')])


def bms_model():           # Tronic.lk MD0909: Li-ion 2S 20A BMS with balanced charging (green, ~48 x 20 mm)
    """MD0909 2S 20A balanced BMS, laid out from the seller photo. No header pins: wires solder to its pads.
    Pads: 8.4V = B+ (top left), 0V = B- (bottom left), 4.2V = BM (right edge), P- / P+ (charge / discharge, right).
    Leads: B+ red and B- black leave the left end towards the cells; BM yellow, P- blue and P+ red leave the
    bottom edge (towards the power switch / bucks), away from the TB6612."""
    L, W, t = BMS_SIZE
    out = {'bms_pcb': box(0, L, 0, W, 0, t)}
    chips = [box(x, x + 9.0, y, y + 7.0, t, t + 2.3) for x in (9.5, 19.5) for y in (2.0, 10.5)]   # 4 x DPAK MOSFET
    chips += [box(31.0, 35.0, 6.0, 12.0, t, t + 1.0)]                                          # protection IC + parts
    chips += [box(x, x + 6.3, 15.8, 18.6, t, t + 0.6) for x in (6.0, 37.0)]                   # 2 x "430" balance R (2512)
    out['chips'] = union(chips)
    out['pad'] = union([box(x0, x1, y0, y1, t, t + 0.08) for x0, x1, y0, y1 in BMS_PADS.values()])
    leads = {}
    for name, (x0, x1, y0, y1) in BMS_PADS.items():
        yc, xc = (y0 + y1) / 2, (x0 + x1) / 2
        key = {'B+': 'lead_red', 'B-': 'lead_black', 'BM': 'lead_yellow', 'P-': 'lead_blue', 'P+': 'lead_red'}[name]
        if name in ('B+', 'B-'):
            m = box(-6.0, xc, yc - 0.9, yc + 0.9, t + 0.08, t + 1.9)
        else:
            dx = {'BM': 0.0, 'P-': 1.0, 'P+': -1.0}[name]           # P- / P+ leads side by side, P- over the P+ pad
            m = box(xc + dx - 0.8, xc + dx + 0.8, -6.0, yc, t + 0.08 + (0.0 if name == 'BM' else 1.9),
                    t + 1.9 + (0.0 if name == 'BM' else 1.9))
        leads.setdefault(key, []).append(m)
    out.update({k: union(v) for k, v in leads.items()})
    return out, (L, W)


BMS_SIZE = (48.0, 20.0, 1.6)
BMS_PADS = {'B+': (0.6, 4.4, 14.6, 18.4), 'B-': (0.6, 4.4, 1.6, 5.4),          # 8.4V / 0V
            'BM': (44.0, 47.4, 8.3, 11.7),                                       # 4.2V
            'P-': (38.6, 42.0, 11.6, 15.0), 'P+': (38.6, 42.0, 5.0, 8.4)}         # charge / discharge (- / +)


def button_model():
    return {'chips': box(0, 12, 0, 12, 0, 3.5), 'cap': cyl(6, 6, 3.5, 7.5, 3.5, 24)}, (12, 12)


def oled_model(pins_down: bool = True):  # 0.96" SSD1306 128x64 I2C module (DM0025), 27 x 27 mm, 4 x M2 holes
    L, W, t = 27.0, 27.0, 1.2
    holes = union([cyl(x, y, -1, t + 1, 1.1) for x, y in OLED_HOLES])
    out = {'pcb_blue': box(0, L, 0, W, 0, t) - holes}
    out['glass'] = box(0.15, 26.85, 4.0, 22.9, t, t + 1.4)                       # panel, header edge = +y (top)
    out['oled_blue'] = box(2.6, 24.4, 8.0, 16.2, t + 1.4, t + 1.45)              # rows 16-63 (blue)
    out['oled_yellow'] = box(2.6, 24.4, 16.2, 18.9, t + 1.4, t + 1.45)           # rows 0-15 (yellow band, top)
    if pins_down:
        # Real bought OLED: 4-pin I2C header soldered on underside (180 deg, pointing DOWN into canopy!)
        b, p = header_pins(13.5 - 1.5 * PITCH, 25.4, 4, 'x', z=0.0)
        b, p = b.mirror([0, 0, 1]), p.mirror([0, 0, 1])
    else:
        b, p = header_pins(13.5 - 1.5 * PITCH, 25.4, 4, 'x', z=t)                # VCC GND SCL SDA pointing up
    out['headers'], out['pins'] = b, p
    return out, (L, W)


OLED_HOLES = [(2.0, 2.0), (25.0, 2.0), (2.0, 25.0), (25.0, 25.0)]


def joystick_model():     # MD1073 5-way joystick + SET / RST, 45 x 26 mm, 4 x M3 holes, 8-pin right-angle header
    L, W, t = 45.0, 26.0, 1.6
    holes = union([cyl(x, y, -1, t + 1, 1.6) for x, y in JOY_HOLES])
    out = {'pcb_blue': box(0, L, 0, W, 0, t) - holes}
    ys = [W / 2 + (k - 3.5) * PITCH for k in range(8)]                          # COM UP DWN LFT RHT MID SET RST
    out['headers'] = box(0.2, 2.7, ys[0] - 1.27, ys[-1] + 1.27, t, t + 2.5)
    out['pins'] = union([box(-6.0, 2.7, y - PIN / 2, y + PIN / 2, t + 0.95, t + 1.59) for y in ys])   # bent out sideways
    out['chips'] = union([box(16.0, 26.0, 8.0, 18.0, t, t + 5.0),               # 5-way switch body
                          box(33.0, 39.0, 3.0, 9.0, t, t + 3.5), box(33.0, 39.0, 17.0, 23.0, t, t + 3.5)])   # SET, RST
    out['holder'] = cyl(21.0, 13.0, t + 5.0, t + 12.0, 3.0, 24)                  # knob
    out['cap'] = cyl(36.0, 6.0, t + 3.5, t + 5.0, 1.8, 16)
    out['led_green'] = cyl(36.0, 20.0, t + 3.5, t + 5.0, 1.8, 16)
    return out, (L, W)


JOY_HOLES = [(6.5, 3.0), (42.0, 3.0), (6.5, 23.0), (42.0, 23.0)]   # measure yours: the header sits at the left edge
UI_STANDOFF = 6.0                  # OLED / joystick sit on 6 mm printed posts on the deck
UI_POST_R = {'M2': 2.6, 'M3': 3.25}  # post radius: OLED (M2 holes) / joystick (M3 holes)


def ky016_model():         # Alphatronic RGB SMD LED 5050 module (SKU E18 / KY-009), 19 x 15 mm, 4 pins (- R G B)
    """RGB SMD LED 5050 module (common cathode, NO on-board resistors): 19 x 15 x 1.6 mm black PCB,
    2 x Ø3.0 mm mounting holes on the far corners, white 5.0 x 5.0 x 1.6 mm 5050 SMD LED with glowing lens cup,
    and 4-pin right-angle header (- R G B) sticking out of the short edge."""
    L, W, t = 19.0, 15.0, 1.6
    holes = union([cyl(16.0, 2.6, -1.0, t + 1.0, 1.55, 20), cyl(16.0, 12.4, -1.0, t + 1.0, 1.55, 20)])
    out = {'pcb_black': box(0, L, 0, W, 0, t) - holes}
    # White 5050 SMD body (5.0 x 5.0 x 1.6 mm) + 6 silver side leads + recessed glowing Ø3.8 mm RGB lens cup
    out['cap'] = box(7.0, 12.0, 5.0, 10.0, t, t + 1.6) - cyl(9.5, 7.5, t + 0.5, t + 1.8, 1.9, 28)
    out['led_rgb'] = cyl(9.5, 7.5, t + 0.5, t + 1.55, 1.85, 28)
    out['metal'] = union([box(6.4, 7.0, y - 0.4, y + 0.4, t, t + 0.7) for y in (5.9, 7.5, 9.1)]
                         + [box(12.0, 12.6, y - 0.4, y + 0.4, t, t + 0.7) for y in (5.9, 7.5, 9.1)])
    ys = [7.5 + (k - 1.5) * PITCH for k in range(4)]
    out['headers'] = box(0.0, 2.5, ys[0] - 1.27, ys[-1] + 1.27, t, t + 2.5)
    out['pins'] = union([box(-6.0, 2.5, y - PIN / 2, y + PIN / 2, t + 1.25 - PIN / 2, t + 1.25 + PIN / 2) for y in ys])
    return out, (L, W)


def led_model(col):
    return {col: cyl(2.5, 2.5, 0, 8.6, 2.5, 24)}, (5, 5)


# ------------------------------------------------------------------ carrier: 7 x 9 cm dot board
# The controller board is hand-built on a 7 x 9 cm double-sided prototype board (24 x 30 holes, 2.54 mm).
# Its exact design (every socket, header pin, tinned rail, solder bridge and jumper, by hole) comes from
# firmware/tools/circuit/board_dot.json, exported from the layout page tools/circuit/perfboard.html
# (node firmware/tools/circuit/export_board.js), so the robot model and the build sheet are the same board.
#
# Local frame: u along the 70 mm side (robot x, u = 0 at the rear), v along the 90 mm side (robot y),
# z up, z = 0 at the underside. Seen from above the board looks exactly like the page's top view,
# rotated: page column A is the rear edge, page row 1 is the robot's left edge.
import json as _json
from pathlib import Path as _Path

_HERE = _Path(__file__).resolve().parent
# Works from every copy of this folder: repo root chassis/ (../firmware/tools/circuit), the project's
# cad/chassis/ and the repo's firmware/cad/chassis/ (both ../../tools/circuit).
_BOARD_JSON = next(p for p in (_HERE.parent / 'firmware' / 'tools' / 'circuit' / 'board_dot.json',
                               _HERE.parent.parent / 'tools' / 'circuit' / 'board_dot.json')
                   if p.is_file())
DOT = _json.loads(_BOARD_JSON.read_text())
_B = DOT['board']
CARRIER_SIZE = (float(_B['w_mm']), float(_B['h_mm']))       # 70 x 90
CARRIER_T = 1.6
CARRIER_HOLES = [(3.0, 3.0), (_B['w_mm'] - 3.0, 3.0), (3.0, _B['h_mm'] - 3.0), (_B['w_mm'] - 3.0, _B['h_mm'] - 3.0)]
CARRIER_STANDOFF = 10.0            # M3 x 10 mm: only solder joints and jumper wires underneath
FEMALE_H = 8.5                     # 2.54 mm female header height
_LET = 'ABCDEFGHIJKLMNOPQRSTUVWXYZ'

COL.update({'perf_green': '#1f7a46', 'pad': '#c6cbd1', 'hole': '#121416', 'solder': '#d9dde2',
            'w_gnd': '#1b1b1b', 'w_5v': '#e0262b', 'w_3v3': '#f08a00', 'w_mot': '#ff5a4a', 'w_enc': '#f07fb0',
            'w_uart': '#9b7bff', 'w_i2c4': '#38c172', 'w_i2c1': '#2fb6c9', 'w_servo': '#e3c22e', 'w_joy': '#4f8dff',
            'w_xshut': '#19a7a0', 'w_qtr': '#f0a33d', 'bms_pcb': '#1f8f3e', 'lead_black': '#1b1b1b',
            'led_rgb': '#00e5ff', 'lead_yellow': '#f2c200', 'lead_blue': '#1f5fd6', 'lead_red': '#d62828', 'pot_blue': '#2f6fd6', 'cap_grey': '#3b3f46', 'glass': '#0c0d10', 'oled_blue': '#4fb3ff', 'oled_yellow': '#ffd23f'})


def hole_uv(h):
    """Board coordinates (u, v) of a hole name such as 'C8' (no mirroring: seen from above = page top view).
    Our dot board prints its rows from the BOTTOM (board_dot.json rows_from_bottom): then 'A30' is the top-left hole."""
    c = _LET.index(h[0])
    r = (_B['rows'] - int(h[1:])) if _B.get('rows_from_bottom') else int(h[1:]) - 1     # r = 0 at the top row
    return _B['x0_mm'] + c * _B['pitch'], _B['h_mm'] - (_B['y0_mm'] + r * _B['pitch'])


def hole_top(col, top_row):
    """Name of the hole in column col, top_row rows down from the top (1 = top row), in the board's own numbering."""
    return f"{col}{_B['rows'] + 1 - top_row}" if _B.get('rows_from_bottom') else f"{col}{top_row}"


def _wire_key(net):
    if net == 'GND': return 'w_gnd'
    if net == '+5V': return 'w_5v'
    if net in ('+3V3', '+3V3T', 'MCU3V3'): return 'w_3v3'
    for pre, k in (('MOT', 'w_mot'), ('ENC', 'w_enc'), ('UART', 'w_uart'), ('I2C4', 'w_i2c4'), ('I2C1', 'w_i2c1'),
                   ('SERVO', 'w_servo'), ('JOY', 'w_joy'), ('XSHUT', 'w_xshut'), ('QTR', 'w_qtr')):
        if net.startswith(pre): return k
    return 'w_gnd'


def _group(net):
    if net == 'GND': return 'gnd'
    if net in ('+5V', '+3V3', '+3V3T', 'MCU3V3'): return 'power'
    for pre, g in (('MOT', 'motor'), ('ENC', 'encoder'), ('UART', 'uart'), ('I2C4', 'i2c'), ('I2C1', 'tof'), ('XSHUT', 'tof'),
                   ('QTR', 'qtr'), ('JOY', 'ui'), ('SERVO', 'servo')):
        if net.startswith(pre): return g
    return 'other'


def carrier_pins():
    """{(ref, pin): (u, v, side)}: DevEBox socket pins ('J2', '7') and connector pins ('JM', 'AIN1')."""
    P = {}
    for s_ in DOT['sockets']:
        u, v = hole_uv(s_['hole'])
        P[(s_['ref'], str(s_['pin']))] = (u, v, 1)
    for h in DOT['headers']:
        for p in h['pins']:
            u, v = hole_uv(p['hole'])
            P[(h['ref'], p['label'])] = (u, v, 1)
    return P


def carrier_nets():
    """[(net, group, [(ref, pin), ...])]: the board's netlist, from the same data as the build sheet."""
    nets = {}
    for s_ in DOT['sockets']:
        if s_['net']:
            nets.setdefault(s_['net'], []).append((s_['ref'], str(s_['pin'])))
    for h in DOT['headers']:
        for p in h['pins']:
            if p['net']:
                nets.setdefault(p['net'], []).append((h['ref'], p['label']))
    return [(n, _group(n), refs) for n, refs in nets.items()]


# (ref, title, value, side, tier, info)
CARRIER_PARTS = [
    ('PCB', 'Prototype board', '7 x 9 cm double-sided, 24 x 30 holes, 2.54 mm', 0, 0,
     '4 corner holes (drill to 3.2 mm) on M3 x 10 mm standoffs. Build sheet: tools/circuit/perfboard.html.'),
    ('U1', 'DevEBox STM32H743VIT6 board', '68 x 40 mm', 1, 2, 'Plugs into J2 / J3.'),
    ('J2', '2 x 22 female header (J2)', 'holes S30-T9 (mirrored, STM32 chip side down; rows as printed, 30 at the top)', 1, 1, 'STM32 header J2.'),
    ('J3', '2 x 22 female header (J3)', 'holes E30-F9 (mirrored; rows as printed)', 1, 1, 'STM32 header J3 (13 holes inside from F to S).'),
] + [(h['ref'], f"{h['name']} ({h['ref']})", f"{len(h['pins'])} pins, {h['pins'][0]['hole']}-{h['pins'][-1]['hole']}", 1, 1, h['note'])
     for h in DOT['headers']] + [
    ('W', 'Bottom wiring', f"{sum(1 for l in DOT['links'] if l['kind'] == 'bus')} tinned rails, "
                           f"{sum(1 for l in DOT['links'] if l['kind'] == 'bridge')} solder bridges, "
                           f"{sum(1 for l in DOT['links'] if l['kind'] == 'jumper')} insulated jumpers", -1, 1,
     'All on the underside; the build sheet lists every one by hole.'),
]

# DevEBox header pin-outs (pins 1..44), from the same data
J2_PINS = [s_['mcu'] for s_ in sorted((x for x in DOT['sockets'] if x['ref'] == 'J2'), key=lambda x: x['pin'])]
J3_PINS = [s_['mcu'] for s_ in sorted((x for x in DOT['sockets'] if x['ref'] == 'J3'), key=lambda x: x['pin'])]

# connector pin names, in pin order (circuit page)
CONN = {h['ref']: [p['label'] for p in h['pins']] for h in DOT['headers']}
CONN.update({'J2': [str(n) for n in range(1, 45)], 'J3': [str(n) for n in range(1, 45)]})

CARRIER_CONTENTS = ['dot board 7 x 9 cm (24 x 30 holes)', 'DevEBox STM32H743 board (on J2 / J3)', '2x22 female header x 2',
                    '2x AMS1117-3.3 module (UA aux sensors, UT ToF) in 1x3 female sockets',
                    'RGB SMD LED 5050 module (Alphatronic E18 / KY-009) standing in JLED (1x4 female, +3x external R/G/B resistors)',
                    'male pin headers: ' + ', '.join(h['ref'] for h in DOT['headers'] if not h.get('female')),
                    'tinned wire rails + insulated jumpers (underside)']


def cyl_y(x, y, z, length, r, n=28):
    """Cylinder along y from (x, y, z), length may be negative."""
    y0 = min(y, y + length)
    return M.cylinder(abs(length), r, r, n).rotate([-90, 0, 0]).translate([x, y0, z])


def carrier_components():
    """[(ref, colour key, solid)] in the board frame, built hole by hole from board_dot.json."""
    t = CARRIER_T
    W, H = CARRIER_SIZE
    out = []
    add = lambda ref, key, m: out.append((ref, key, m))
    mount = union([cyl(x, y, -1, t + 1, 1.6) for x, y in CARRIER_HOLES])
    add('PCB', 'perf_green', box(0, W, 0, H, 0, t) - mount)
    # every hole: tinned pad on both sides + the dark hole
    pads, darks = [], []
    for c in range(_B['cols']):
        for r in range(_B['rows']):
            u, v = hole_uv(_LET[c] + str(r + 1))
            pads += [cyl(u, v, t, t + 0.05, 0.9, 10), cyl(u, v, -0.05, 0, 0.9, 10)]
            darks += [cyl(u, v, t + 0.05, t + 0.07, 0.5, 8), cyl(u, v, -0.07, -0.05, 0.5, 8)]
    add('PCB', 'pad', union(pads))
    add('PCB', 'hole', union(darks))
    # DevEBox sockets J2 and J3, rows 1-22 (columns from the board data: E/F + S/T, J2 on the right when mirrored)
    j_cols = {J: sorted({s_['hole'][0] for s_ in DOT['sockets'] if s_['ref'] == J}) for J in ('J2', 'J3')}
    for J, (c0, c1) in ((J, (j_cols[J][0], j_cols[J][-1])) for J in ('J2', 'J3')):
        u0, v0 = hole_uv(hole_top(c0, 1))
        u1, v1 = hole_uv(hole_top(c1, 22))
        add(J, 'headers', box(u0 - 1.27, u1 + 1.27, v1 - 1.27, v0 + 1.27, t + 0.07, t + FEMALE_H))
    # DevEBox on the sockets: its pin rows (x = 7.33..60.67 along the board) over rows 1..22, centred between J2 and J3
    st = stm32_model()
    z_st = t + FEMALE_H + 2.5
    ue, v_row1 = hole_uv(hole_top('E', 1))
    ut, _ = hole_uv(hole_top('T', 1))
    cu = (ue + ut) / 2 - 20.0
    place0 = lambda m: m.rotate([0, 0, -90]).translate([cu, v_row1 + 7.33, z_st])     # (x, y) -> (y + cu, v1 + 7.33 - x)
    # Our DevEBox has its male pins soldered on the CHIP side, so it plugs in chip side DOWN and the dot board is the
    # mirror image (tools/circuit/perfboard.html MIRROR_DOT): then J2 pin 1 is in column T. Turned over about its long
    # axis, its components hang into the 11 mm gap over the dot board (tallest: the 8.5 mm LCD header -> 2.5 mm clear).
    chip_down = next(s_['hole'] for s_ in DOT['sockets'] if s_['ref'] == 'J2' and s_['pin'] == 1)[0] == 'T'   # column only
    flip = (lambda m: m.rotate([180, 0, 0]).translate([0, STM32_SIZE[1], 1.6])) if chip_down else (lambda m: m)
    place = lambda m: place0(flip(m))
    _, v22 = hole_uv(hole_top('E', 22))
    add('U1', 'headers', union([box(uu - 1.27, uu + 1.27 + PITCH, v22 - 1.27, v_row1 + 1.27, t + FEMALE_H, z_st)
                                for uu in (hole_uv(hole_top('E', 1))[0], hole_uv(hole_top('S', 1))[0])]))
    for k in ('pcb_black', 'chips', 'metal'):
        add('U1', k, place(st[k]))
    add('U1', 'headers', place(st['extras']))          # LCD / OLED socket, SWD header, camera FPC
    add('U1', 'pins', place(st['swd_pins']))
    # the DevEBox's own male pins in every socket hole: long end down in the socket, short end through its PCB with a
    # solder joint on the far side (the chip side when it plugs in chip-up, its back when chip-down)
    dev_pins, dev_joints = [], []
    for s_ in DOT['sockets']:
        uu, vv = hole_uv(s_['hole'])
        dev_pins.append(box(uu - PIN / 2, uu + PIN / 2, vv - PIN / 2, vv + PIN / 2, t + FEMALE_H - 6.0, z_st + 1.6 + 1.2))
        dev_joints.append(cyl(uu, vv, z_st + 1.6, z_st + 1.6 + 0.7, 0.9, 10))
    add('U1', 'pins', union(dev_pins))
    add('U1', 'solder', union(dev_joints))
    # female 1x3 sockets with an AMS1117-3.3 module (MD0493) standing in each: blue PCB ~10.5 x 11.5 mm in the
    # plane of its pin row, SOT-223 regulator on the face away from the board centre
    for h in DOT['headers']:
        if not h.get('female'):
            continue
        uvs = [hole_uv(p['hole']) for p in h['pins']]
        us, vv = [u for u, _ in uvs], uvs[0][1]
        u0, u1 = min(us) - 1.27, max(us) + 1.27
        add(h['ref'], 'headers', box(u0, u1, vv - 1.27, vv + 1.27, t + 0.07, t + FEMALE_H))
        zc = t + FEMALE_H + 2.5
        uc = (min(us) + max(us)) / 2
        face = 1.0 if vv > CARRIER_SIZE[1] / 2 else -1.0                        # parts face the nearer board edge
        if h.get('module') == 'ky016':                       # Alphatronic RGB SMD LED 5050 (KY-009 / E18) standing in JLED, LED facing away from DevEBox!
            z0 = t + FEMALE_H + 0.1                          # PCB bottom edge (pins 6 mm into the socket)
            add(h['ref'], 'pins', union([box(u - PIN / 2, u + PIN / 2, vv - PIN / 2, vv + PIN / 2, t + FEMALE_H - 6.0, z0 + 2.5) for u in us]))
            ul = lambda y: uc + (y - 7.5)                    # 15 mm wide PCB centered on 4-pin header (- R G B)
            ky_holes = union([cyl_y(ul(2.6), vv + 3.0, z0 + 16.0, -4.0, 1.55, 20),
                              cyl_y(ul(12.4), vv + 3.0, z0 + 16.0, -4.0, 1.55, 20)])
            add(h['ref'], 'pcb_black', box(ul(0.0), ul(15.0), vv + 0.45, vv + 2.05, z0, z0 + 19.0) - ky_holes)
            add(h['ref'], 'headers', box(min(us) - 1.27, max(us) + 1.27, vv - 2.05, vv + 0.45, z0, z0 + 2.5))
            # White 5.0 x 5.0 x 1.6 mm 5050 SMD LED package facing -v (out the rear mesh!) + glowing Ø3.8 mm lens cup
            led_c = (ul(7.5), z0 + 9.5)
            smd_body = (box(led_c[0] - 2.5, led_c[0] + 2.5, vv - 1.15, vv + 0.45, led_c[1] - 2.5, led_c[1] + 2.5)
                        - cyl_y(led_c[0], vv - 0.05, led_c[1], -1.3, 1.9, 28))
            add(h['ref'], 'cap', smd_body)
            add(h['ref'], 'led_rgb', cyl_y(led_c[0], vv - 0.05, led_c[1], -1.05, 1.85, 28))
            add(h['ref'], 'metal', union([box(led_c[0] + sx, led_c[0] + sx + 0.6, vv - 0.25, vv + 0.45, led_c[1] + sz - 0.4, led_c[1] + sz + 0.4)
                                          for sx in (-3.1, 2.5) for sz in (-1.6, 0.0, 1.6)]))
            continue
        add(h['ref'], 'pins', union([box(u - PIN / 2, u + PIN / 2, vv - PIN / 2, vv + PIN / 2, t + FEMALE_H - 6.0, zc) for u in us]))
        add(h['ref'], 'pcb_blue_mod', box(uc - 5.25, uc + 5.25, vv - 0.6, vv + 0.6, zc, zc + 11.5))
        add(h['ref'], 'chips', box(uc - 3.25, uc + 3.25, vv + face * 0.6, vv + face * 2.2, zc + 3.0, zc + 9.5) if face > 0
            else box(uc - 3.25, uc + 3.25, vv - 2.2, vv - 0.6, zc + 3.0, zc + 9.5))
    # male pin headers, one per pin, exactly at their holes
    for h in DOT['headers']:
        if h.get('female'):
            continue
        bs, ps = [], []
        for p in h['pins']:
            u, v = hole_uv(p['hole'])
            b, pin = header_pins(u, v, 1, 'x', z=t + 0.07, tail=0.0)
            bs.append(b); ps.append(pin)
        add(h['ref'], 'headers', union(bs)); add(h['ref'], 'pins', union(ps))
    # underside: solder joints, tinned rails, solder bridges, insulated jumpers
    used = {s_['hole'] for s_ in DOT['sockets']} | {p['hole'] for h in DOT['headers'] for p in h['pins']}
    joints = [cyl(*hole_uv(hh), -0.9, -0.07, 0.95, 10) for hh in used]
    rails, wires = [], {}
    for L_ in DOT['links']:
        pts = [hole_uv(hh) for hh in L_['holes']]
        if L_['kind'] == 'board':
            continue
        for (ua, va), (ub, vb) in zip(pts, pts[1:]):
            lo_u, hi_u, lo_v, hi_v = min(ua, ub), max(ua, ub), min(va, vb), max(va, vb)
            if L_['kind'] in ('bus', 'bridge'):
                w = 0.3 if L_['kind'] == 'bus' else 0.75
                rails.append(box(lo_u - w, hi_u + w, lo_v - w, hi_v + w, -0.6 if L_['kind'] == 'bus' else -0.8, -0.07))
            else:
                wires.setdefault(_wire_key(L_['net']), []).append(box(lo_u - 0.45, hi_u + 0.45, lo_v - 0.45, hi_v + 0.45, -1.9, -1.0))
        if L_['kind'] == 'jumper':
            for (u, v) in (pts[0], pts[-1]):
                wires.setdefault(_wire_key(L_['net']), []).append(box(u - 0.3, u + 0.3, v - 0.3, v + 0.3, -1.0, -0.9))
    add('W', 'solder', union(joints + rails))
    for k, ms in wires.items():
        add('W', k, union(ms))
    return out


def carrier_model(include_rgb: bool = True):
    """Carrier assembly grouped by colour (robot viewer, fit checks), z = 0 at the carrier underside.
    Pass include_rgb=False when the 5050 RGB LED module is roof-mounted on a 4-wire Dupont lead (Design 4)."""
    by = {}
    for ref, key, m in carrier_components():
        if not include_rgb and ref == 'JLED' and key != 'headers':
            continue
        by.setdefault(key, []).append(m)
    return {k: union(v) for k, v in by.items()}


# ------------------------------------------------------------------ layouts
LAYOUTS = {
    'C': dict(label='Dot-board controller',
              note='The 7 x 9 cm dot board on the deck (tools/circuit/perfboard.html, hole for hole): DevEBox STM32H743 '
                   'in two 2 x 22 sockets, every sensor / motor / UI cable on male headers round the edge. '
                   'TB6612FNG, one XL4015 CC/CV (all 5 V: logic + servos) and the BMS sit in the base, the '
                   'MPU-6050 on the deck; all plug in by cable (JM, JPWR, JI2C). The ESP32-CAM stays in the tilting pocket (JCAM + JCP).'),
}

CARRIER_X0, CARRIER_Y0 = -58.0, -45.0     # dot board min corner on the deck (70 x 90: x -58..12, y -45..45;
                                          # rear holes at x = -55 clear the base's back wall)

# (name, model, x0, y0, z0 or level, rotation deg): x0, y0 = PCB min corner after rotating
COMMON = [
    # start / calibrate are menu items on the OLED (joystick), no separate buttons
    # the RGB status LED (KY-016) plugs straight into JLED on the dot board (carrier_components), no deck mount
]
ITEMS = {
    'C': [
        ('2x18650 battery holder', battery_model, -50, -20.5, 'floor', 0),
        ('2S BMS', bms_model, -50, 27.25, 'floor', 0),    # MD0909 2S 20A balanced; clamp feet clear holder + wall
        ('TB6612FNG motor driver', tb6612_model, 3.0, 31.5, 'floor', 0),  # clamp feet clear the BMS and the ToF braces
        ('buck 5 V (XL4015 CC/CV, MD0788)', xl4015_model, -32, -47.8, FLOOR + XL_BOSS_H, 0),   # MD0788 on 4 bosses
        ('MPU-6050 IMU', mpu_model, -40, -66, 'deck', 0),                # on the deck: rotation is the same anywhere
        ('carrier PCB', carrier_model, CARRIER_X0, CARRIER_Y0, 'carrier', 0),
        # UI: joystick on the left strip next to the buttons / LEDs, OLED on the right strip; both cable to the board
        ('5-way joystick (MD1073)', joystick_model, -28.5, 48.0, DECK + UI_STANDOFF, 0),
        ('OLED 0.96" SSD1306', oled_model, -12.5, -73.0, DECK + UI_STANDOFF, -90),
    ] + COMMON,
}


def _level(z):
    return {'deck': DECK, 'floor': FLOOR, 'stm32': DECK + STM32_STANDOFF, 'carrier': DECK + CARRIER_STANDOFF}.get(z, z)


def _transform(rot, size, x0, y0, z0):
    """Function mapping local (x, y, z) to robot coordinates, and the Manifold version."""
    L, W = size
    a = math.radians(rot)
    c, s = round(math.cos(a)), round(math.sin(a))
    corners = [(c * x - s * y, s * x + c * y) for x in (0, L) for y in (0, W)]
    mx, my = min(p[0] for p in corners), min(p[1] for p in corners)

    def pt(x, y, z=0.0):
        return (c * x - s * y - mx + x0, s * x + c * y - my + y0, z + z0)

    def man(m):
        return m.rotate([0, 0, rot]).translate([x0 - mx, y0 - my, z0])
    return pt, man


def _placed(L):
    for name, maker, x0, y0, z, rot in ITEMS[L]:
        res = maker()
        parts, size = (res, BOARD_SIZE[maker]) if maker in BOARD_SIZE else res
        pt, man = _transform(rot, size, x0, y0, _level(z))
        yield name, parts, pt, man


def layout_parts(L):
    """[(name, solid, colour)] of every module in layout L, robot coordinates."""
    out = [(n, m, '#e8e2d0') for n, m, _ in clamps(L)]          # printed module clamps (natural PLA)
    for name, parts, pt, man in _placed(L):
        for k, m in parts.items():
            out.append((f'{name} ({k})', man(m), COL[k]))
    return out


BOARD_SIZE = {stm32_model: STM32_SIZE, carrier_model: CARRIER_SIZE}
BOARD_HOLES = {stm32_model: STM32_HOLES, carrier_model: CARRIER_HOLES}


def board_mount(L):
    """(holes in robot xy, standoff length, board thickness) of the standoff-mounted board in layout L."""
    for name, maker, x0, y0, z, rot in ITEMS[L]:
        if maker in BOARD_HOLES:
            pt, _ = _transform(rot, BOARD_SIZE[maker], x0, y0, _level(z))
            st = CARRIER_STANDOFF if maker is carrier_model else STM32_STANDOFF
            t = CARRIER_T if maker is carrier_model else 1.6
            return [pt(x, y)[:2] for x, y in BOARD_HOLES[maker]], st, t
    return [], 0.0, 0.0


UI_HOLES = {}   # filled after the makers exist


def ui_mounts(L):
    """[(x, y, screw size)] robot xy of the OLED / joystick mounting holes in layout L."""
    out = []
    for name, maker, x0, y0, z, rot in ITEMS[L]:
        if maker in UI_HOLES:
            holes, size = UI_HOLES[maker]
            _, (Lm, Wm) = maker()
            pt, _ = _transform(rot, (Lm, Wm), x0, y0, _level(z))
            out += [(*pt(x, y)[:2], size) for x, y in holes]
    return out


def stm32_holes(L):
    return board_mount(L)[0]


def deck_cuts(L):
    z0, z1 = WALL_TOP - 1, DECK + 1
    cuts = [cyl(x, y, z0, z1, M3 / 2) for x, y in stm32_holes(L)]
    cuts += [cyl(x, y, DECK - 2.6, DECK + UI_STANDOFF + 1, (M2_TAP if sz == 'M2' else M3_TAP) / 2, 16)
             for x, y, sz in ui_mounts(L)]                  # pilot holes down the printed posts
    for _, _, sc in clamps(L):                               # pilot holes for clamps screwed into the deck
        cuts += [cyl(x, y, DECK - 2.5, DECK + 1, PILOT_R[sz], 16) for x, y, _, sz, lvl in sc if lvl == 'deck']
    if L in ('A', 'C'):
        cuts.append(slot(-18, 0, 0, 0, z0, z1, 7))                       # wires up from the base
    import make_top_cover as tc
    return cuts + tc.deck_cuts()


def deck_adds(L):
    """Solids added to the printed deck: the OLED / joystick posts (no bought standoffs)."""
    import make_top_cover as tc                                   # + the top cover's screw fins and cable fence
    return [cyl(x, y, DECK - 0.5, DECK + UI_STANDOFF, UI_POST_R[sz], 24) for x, y, sz in ui_mounts(L)] + tc.deck_adds()


def base_cuts(L):
    from make_chassis import ENC_SLOT_X, ENC_SLOT_ABS_Y
    # encoder slots: the motors' encoder boards stick up through the floor plate (all layouts)
    cuts = [box(ENC_SLOT_X[0], ENC_SLOT_X[1], s * ENC_SLOT_ABS_Y[0], s * ENC_SLOT_ABS_Y[1], FLOOR - 4, FLOOR + 1) if s > 0
            else box(ENC_SLOT_X[0], ENC_SLOT_X[1], -ENC_SLOT_ABS_Y[1], -ENC_SLOT_ABS_Y[0], FLOOR - 4, FLOOR + 1)
            for s in (1, -1)]
    # no battery cable-tie slots: the 2x18650 holder retains its cells (inward corner lips)
    for _, _, sc in clamps(L):                               # 2.6 mm pilot holes for the clamp screws
        cuts += [cyl(x, y, FLOOR - 2.5, FLOOR + 1, PILOT_R[sz], 16) for x, y, _, sz, lvl in sc if lvl == 'floor']
    cuts += [cyl(x, y, FLOOR - 2.0, FLOOR + XL_BOSS_H + 1, 1.3, 16) for x, y in xl_holes(L)]   # boss pilot holes
    return cuts


def xl_holes(L):
    """Robot xy of the XL4015 corner holes that get a boss in layout L. A hole within 6.5 mm of a motor-cradle
    screw (pan head on the floor) is skipped: a boss there would bury that screw. 3 screws hold the board."""
    from make_chassis import AXLE_X, CRADLE_Y
    yh = sum(CRADLE_Y) / 2
    cradle = [(AXLE_X + dx, s_ * yh) for dx in (-11.2, 11.2) for s_ in (1, -1)]
    out = []
    for name, maker, x0, y0, z, rot in ITEMS[L]:
        if maker is xl4015_model:
            _, size = maker()
            pt, _ = _transform(rot, size, x0, y0, 0)
            for x, y in XL_HOLES:
                px, py = pt(x, y)[:2]
                if all(math.hypot(px - cx, py - cy) >= 6.5 for cx, cy in cradle):
                    out.append((px, py))
    return out


def base_adds(L):
    """Solids added to the printed base for layout L: the XL4015's 4 bosses (Ø6.5, XL_BOSS_H tall)."""
    return [cyl(x, y, FLOOR - 0.5, FLOOR + XL_BOSS_H, 3.25, 24) for x, y in xl_holes(L)]


def layout_fasteners(L, kit):
    """Add layout L's screws and standoffs to a fasteners.Kit."""
    for name, _, sc in clamps(L):
        for x, y, zt, sz, lvl in sc:
            ln = round(zt - _level(lvl) + 2.5)
            kit.add('module clamps', f'{sz} x {ln} mm screw (self-tapping into the {"floor" if lvl == "floor" else "deck"})',
                    screw((x, y, zt), (0, 0, -1), sz, ln))
    for x, y in xl_holes(L):
        kit.add('XL4015 mounting', 'M3 x 6 mm screw (self-tapping into the boss)', screw((x, y, FLOOR + XL_BOSS_H + 1.6), (0, 0, -1), 'M3', 6))
    holes, st, t = board_mount(L)
    zs = DECK + st
    g = 'carrier mounting' if L == 'C' else 'STM32 mounting'
    for x, y in holes:
        kit.add(g, f'M3 x {st:.0f} mm standoff (female-female)', standoff(x, y, DECK, zs))
        kit.add(g, 'M3 x 6 mm screw', screw((x, y, zs + t), (0, 0, -1), 'M3', 6))
        kit.add(g, 'M3 x 6 mm screw', screw((x, y, WALL_TOP), (0, 0, 1), 'M3', 6))
    for x, y, sz in ui_mounts(L):                         # straight into the printed posts
        t_mod = 1.2 if sz == 'M2' else 1.6
        lbl = ('M2 x 8 mm screw (self-tapping into the printed post)' if sz == 'M2'
               else 'M3 x 10 mm screw (self-tapping into the printed post)')
        kit.add('OLED / joystick mounting', lbl, screw((x, y, DECK + UI_STANDOFF + t_mod), (0, 0, -1), sz, 8 if sz == 'M2' else 10))


UI_HOLES.update({oled_model: (OLED_HOLES, 'M2'), joystick_model: (JOY_HOLES, 'M3')})


# ------------------------------------------------------------------ printed clamps for modules without mounting holes
# A bar across the module (6 mm wide, 2 mm thick) with a foot on each side screwed into the floor (M3 self-tapping
# into a 2.6 mm pilot hole, 2.5 mm deep) and a lip on each side that presses only on the bare PCB edge (1.5 mm).
#   along: 'x' = the bar spans the module's length (lips on its short edges), 'y' = spans its width.
#   at:    where the bar crosses (mm along the other axis, module frame).  h: tallest part under the bar (mm).
CLAMP_SPEC = {
    tb6612_model: dict(along='x', at=10.15, h=1.2, screw='M2'),   # headers on both long edges: clamp the short edges
    buck_model:   dict(along='y', at=6.5, h=4.0, screw='M3'),     # over the chip end, lips clear of the 4 corner pads
    bms_model:    dict(along='y', at=31.5, h=2.3, screw='M2'),    # between the MOSFETs and the P pads, clear of the resistors
    mpu_model:    dict(along='x', at=10.0, h=1.0, screw='M2'),    # away from the 8-pin header edge
    gy9250_model: dict(along='x', at=10.0, h=1.0, screw='M2'),    # away from the 10-pin header edge
    ky016_model:  dict(along='x', at=13.0, h=0.6, screw='M2', w=3.5),   # narrow bar along the edge past the LED + header
}
CLAMP_W, CLAMP_T, CLAMP_LIP = 6.0, 2.0, 1.5
CLAMP_SCREW_L = {'M2': 8, 'M3': 10}                # the bulk-kit lengths
CLAMP_FOOT = {'M3': 6.5, 'M2': 4.5}                  # foot length along the bar: room for the screw head
PILOT_R = {'M3': 1.3, 'M2': 0.8}                     # self-tapping pilot hole radius in the PLA floor
PCB_T = 1.6


def clamp_local(maker):
    """(clamp solid, [(x, y, top z)] screw positions) in the module's own frame, z = 0 at the floor."""
    spec = CLAMP_SPEC[maker]
    _, (Lm, Wm) = maker()
    zb = PCB_T + spec['h'] + 0.6                            # bar underside: 0.6 mm over the tallest part
    zt = zb + CLAMP_T
    foot = CLAMP_FOOT[spec['screw']]
    span = Lm if spec['along'] == 'x' else Wm
    cw = spec.get('w', CLAMP_W)
    a0, a1 = spec['at'] - cw / 2, spec['at'] + cw / 2
    def blk(s0, s1, z0, z1):                                # s along the bar, a across it
        return box(s0, s1, a0, a1, z0, z1) if spec['along'] == 'x' else box(a0, a1, s0, s1, z0, z1)
    parts = [blk(-foot, span + foot, zb, zt),                              # bar
             blk(-foot, -0.3, 0.0, zt), blk(span + 0.3, span + foot, 0.0, zt),     # feet
             blk(-0.3, CLAMP_LIP, PCB_T + 0.05, zt), blk(span - CLAMP_LIP, span + 0.3, PCB_T + 0.05, zt)]  # lips
    sc = [(-foot / 2 - 0.15, spec['at']), (span + foot / 2 + 0.15, spec['at'])]
    if spec['along'] == 'y':
        sc = [(b, a) for a, b in sc]
    holes = union([cyl(x, y, -1, zt + 1, (M3 / 2 if spec['screw'] == 'M3' else 1.1) + 0.1, 16) for x, y in sc])
    # one screw length per size (M2 x 8, M3 x 10, 2.5 mm into the floor): a taller clamp gets its feet stepped down
    seat = min(zt, CLAMP_SCREW_L[spec['screw']] - 2.5)
    if seat < zt:
        holes = union([holes, blk(-foot - 1, -0.3, seat, zt + 1), blk(span + 0.3, span + foot + 1, seat, zt + 1)])
    return union(parts) - holes, [(x, y, seat) for x, y in sc]


def clamps(L):
    """[(name, solid in robot coords, [(x, y, z top) screw points])] for layout L's floor modules."""
    out = []
    for name, maker, x0, y0, z, rot in ITEMS[L]:
        if maker in CLAMP_SPEC and (z == 'floor' or (z == 'deck' and L == 'C')):   # deck clamps: layout C only
            _, size = maker()
            pt, man = _transform(rot, size, x0, y0, _level(z))
            m, sc = clamp_local(maker)
            out.append((f'{name} clamp', man(m), [(*pt(x, y, zt), CLAMP_SPEC[maker]['screw'], z) for x, y, zt in sc]))
    return out
