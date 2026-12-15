"""Top cover: a printed hood over the electronics deck, so nobody can poke the boards (bus trips, pit area).

It covers everything behind the camera / mast line (x < 12.6 mm): the dot board with the DevEBox, the
MPU-6050, the OLED and the joystick. The moving parts (camera tilt, lift links, Optimus Hand) all stay
in front of x = 12.8, so the cover never touches them. 1.8 mm walls, stepped roofs:

  centre   over the dot board      roof z = 115  (DevEBox 100 + Dupont plugs and wire bends)
  left     joystick                roof z =  84  stick hole, SET / RST pin holes (press with a pen)
  right    MPU-6050                roof z =  90
  right    OLED                    roof z =  74  window over the screen
  right    OLED header strip       roof z =  96  (Dupont plug on the vertical pins)

Light pipe over the KY-016 LED, 2 mm vent slots over the DevEBox. The front of the centre section is open
below z = 74 for the camera / servo / gripper cables; a low fence printed on the deck in front of the dot
board closes the bottom of that gap, leaving a 3.5 mm cable slot. 4 x M3x10 screws go in sideways through
the walls into fins printed on the deck (self-tapping), so the cover only comes off with a screwdriver.

Print it upside down (centre roof on the bed): the wing roofs bridge 20-30 mm. Robot frame: x forward,
y left, z up, mm.
"""
import functools

from make_chassis import M, box, cyl, cyl_axis, union, hull, M3, M3_TAP, DECK2_X, DECK2_Y, DECK2_REAR_R
from layouts import DECK

WALL = 1.4                       # 3 perimeters at 0.45 mm (was 1.8: FEA showed FoS 5.9 at 1.8)
GROW = 0.4                       # the cover outline sits 0.4 mm outside the deck edge
FRONT_C = 12.6                   # centre section front (camera sweep comes to x = 13.0 at z ~80)
FRONT_W = 16.5                   # wing fronts (masts start at x = 17)
CTR_Y = 47.5                     # centre section half width (dot board is +-45)
FRONT_OPEN_Z = 76.0              # centre front wall starts here (dot board top 72.6, its screw heads 75.1)
WING_OPEN_Z = 72.0               # left wing front open below this (joystick PCB, its screw heads, cables)
OLED_OPEN_Z = 67.5               # right front corner open below this: deck-lug screw heads, OLED posts
FENCE = (12.8, 14.6, 70.5)       # deck fence in front of the dot board: x0, x1, top z (|y| <= 40)
PILASTER = (12.6, 14.6, 40.3)    # posts carrying the front wall's ends to the deck: x0, x1, inner |y|
X0 = DECK2_X[0] - GROW           # rear face
XI = X0 + WALL                   # rear inner face
YO = DECK2_Y + GROW              # side faces
YI = YO - WALL

# Outer blocks (x0, x1, y0, y1, roof z), each cut to the deck outline. The wings reach past the centre
# section (y 45.9 / -44.0) only in front of it (x > 12.6), where the dot board (y +-45) does not go:
# the OLED (y > -46) and the joystick (y > 48) sit 1..3 mm from the dot board edge.
BLOCKS = [
    (X0, FRONT_C, -CTR_Y, CTR_Y, 115.0),           # centre: dot board + DevEBox
    (X0, FRONT_W, 45.9, YO, 84.0),                 # left: joystick
    (X0, -11.0, -YO, -CTR_Y, 90.0),                # right rear: MPU-6050
    (-11.0, 10.5, -YO, -CTR_Y, 74.0),              # right: OLED window
    (10.5, FRONT_W, -YO, -44.0, 96.0),             # right front: OLED header + plug
]
# Cavity boxes (x0, x1, y0, y1, ceiling z): one connected space; where a roof is higher than its neighbour
# the high part is inset by a wall above the neighbour's roof
R = lambda top: top - WALL
CAVITY = [
    (XI, FRONT_C - WALL, -CTR_Y + WALL, CTR_Y - WALL, R(115.0)),       # C1 centre
    (XI, FRONT_C - WALL, CTR_Y - WALL, YI, R(84.0)),                  # C2 left wing
    (FRONT_C - WALL, FRONT_W - WALL, 45.9 + WALL, YI, R(84.0)),        # C2b left wing front
    (XI, -11.0, -YI, -CTR_Y + WALL, R(74.0)),                         # C3 low part (open to the OLED bay)
    (XI, -11.0 - WALL, -YI, -CTR_Y + WALL, R(90.0)),                  # C3 MPU bay
    (-11.0, 10.5, -YI, -CTR_Y + WALL, R(74.0)),                       # C4 OLED bay
    (10.5, FRONT_W - WALL, -YI, -45.6, R(74.0)),                      # C5 low part (meets C1: no sliver wall)
    (10.5 + WALL, FRONT_W - WALL, -YI, -44.0 - WALL, R(96.0)),        # C5 OLED header strip
]

STICK = (-7.5, 61.0, 6.5)        # joystick knob centre x, y and hole radius (knob is 6 mm, top z 80.6)
BUTTONS = [(7.5, 54.0), (7.5, 68.0)]   # SET, RST caps (pin holes, r 1.6)
OLED_WIN = (-7.5, 9.4, -71.8, -47.2)   # screen window (glass -8.5..10.4, -72.8..-46.2)
KY_LED = (-30.1, -30.65)         # KY-016 LED, top z 95.1
VENTS = [(x, -20.0, 38.0) for x in (-38.0, -32.0, -26.0, -20.0, -14.0, -8.0)]   # x, y0, y1 over the DevEBox

# mounting: (fin box x0, x1, y0, y1, z1), screw point on the outer wall face, screw axis (into the fin)
# FINS defined after the faces
FINS = [
    ((XI + 0.2, XI + 8.2, 27.0, 33.0, 69.0), (X0, 30.0, 65.0), (1, 0, 0)),      # rear left
    ((XI + 0.2, XI + 8.2, -33.0, -27.0, 69.0), (X0, -30.0, 65.0), (1, 0, 0)),   # rear right
    ((-14.0, -8.0, 67.0, YI - 0.2, 66.4), (-11.0, YO, 63.7), (0, -1, 0)),         # left, under the joystick
    ((-2.0, 4.0, -YI + 0.2, -67.0, 66.4), (1.0, -YO, 63.7), (0, 1, 0)),          # right, under the OLED
]


def outline(g, z0, z1):
    """Deck outline grown by g (negative = inset), as a prism."""
    r = DECK2_REAR_R
    return M.batch_hull([cyl(DECK2_X[0] + r, s * (DECK2_Y - r), z0, z1, r + g, 64) for s in (1, -1)]
                        + [cyl(DECK2_X[1] - 6, s * (DECK2_Y - 6), z0, z1, 6 + g) for s in (1, -1)])


@functools.lru_cache(maxsize=None)
def make_top_cover():
    outer = union([box(x0, x1, y0, y1, DECK, top) for x0, x1, y0, y1, top in BLOCKS]) ^ outline(GROW, DECK - 1, 200)
    inner = union([box(x0, x1, y0, y1, DECK - 1, top) for x0, x1, y0, y1, top in CAVITY])
    inner = inner ^ outline(GROW - WALL, DECK - 2, 200)
    shell = outer - inner
    adds = [cyl(*KY_LED, 100.5, 115.0, 4.5, 32)]                                 # light pipe round the LED
    adds += [box(PILASTER[0], PILASTER[1], y0, y1, DECK, 115.0)                   # front-wall end posts (FEA)
             for y0, y1 in ((PILASTER[2], CTR_Y), (-45.8, -PILASTER[2]))]          # right one stops at the OLED
    cuts = [box(FRONT_C - WALL - 1, FRONT_C + 1, -CTR_Y + WALL, CTR_Y - WALL, DECK - 1, FRONT_OPEN_Z),   # cable gap
            box(FRONT_W - WALL - 1, FRONT_W + 1, 45.9 + WALL, YI, DECK - 1, WING_OPEN_Z),
            box(FRONT_C, FRONT_W + 1, -YI + 0.9, -43.0, DECK - 1, OLED_OPEN_Z),   # corner stays down to the deck
            cyl(STICK[0], STICK[1], 80.0, 90.0, STICK[2], 32),
            cyl(*KY_LED, 90.0, 120.0, 3.0, 32)]
    cuts += [cyl(x, y, 80.0, 90.0, 1.6, 16) for x, y in BUTTONS]
    x0, x1, y0, y1 = OLED_WIN
    cuts.append(box(x0, x1, y0, y1, 70.0, 80.0))
    cuts += [hull([(x + dx, y, z) for dx in (-1.0, 1.0) for y in (ya, yb) for z in (110.0, 120.0)]) for x, ya, yb in VENTS]
    for _, p, ax in FINS:                                                        # screw clearance through the wall
        cuts.append(cyl_axis([p[0] - 1 * ax[0], p[1] - 1 * ax[1], p[2]], list(ax), M3 / 2, WALL + 2, 16))
    return union([shell] + adds) - union(cuts)


def deck_adds():
    """Printed on the deck: the 4 screw fins and the cable fence."""
    fins = [box(x0, x1, y0, y1, DECK - 0.5, z1) for (x0, x1, y0, y1, z1), _, _ in FINS]
    fence = box(FENCE[0], FENCE[1], -40.0, 40.0, DECK - 0.5, FENCE[2])
    return fins + [fence]


def deck_cuts():
    """Self-tapping pilot holes in the fins for the cover screws."""
    return [cyl_axis([p[0] + (WALL - 0.2) * ax[0], p[1] + (WALL - 0.2) * ax[1], p[2]], list(ax), M3_TAP / 2, 9.5, 16)
            for _, p, ax in FINS]


def cover_fasteners(kit):
    from fasteners import screw
    for _, p, ax in FINS:
        kit.add('top cover', 'M3 x 10 mm screw (self-tapping into the deck fin)', screw(p, ax, 'M3', 10))


if __name__ == '__main__':
    m = make_top_cover()
    print(m.status().name, f'{m.volume():.0f} mm3 ({m.volume() / 1000 * 1.24:.1f} g solid PLA)', m.bounding_box(),
          'pieces', len(m.decompose()))
