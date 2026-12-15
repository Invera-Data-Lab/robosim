"""Screws, nuts and standoffs as simple solids, for the hardware view and the
fastener list. Each helper returns a Manifold in robot coordinates.

screw(p, axis, size, length): p = under the head, the shank runs along axis.
"""
import math

import numpy as np

from make_chassis import M, union

HEAD = {'M2': (3.8, 1.6), 'M3': (5.5, 2.5)}     # pan / socket head diameter, height
NUT = {'M2': (4.0, 1.6), 'M3': (5.5, 2.4)}      # across flats, thickness (DIN 934)
NYLOC_T = {'M2': 2.8, 'M3': 4.0}                # DIN 985 self-locking nut thickness (tronic.lk TA0949)
DIA = {'M2': 2.0, 'M3': 3.0}


def orient(m, p, axis):
    """m is built along +z from the origin; turn +z to axis (one of the 6
    unit directions) and move it to p."""
    ax = np.array(axis, float)
    ax /= np.linalg.norm(ax)
    if abs(ax[2]) > 0.99:                                   # vertical
        m = m.rotate([0, 0, 0] if ax[2] > 0 else [180, 0, 0])
    else:                                                   # horizontal, any heading
        m = m.rotate([0, 90, 0]).rotate([0, 0, math.degrees(math.atan2(ax[1], ax[0]))])
    return m.translate([float(v) for v in p])


def screw(p, axis, size='M3', length=10.0, csk=False):
    hd, hh = HEAD[size]
    d = DIA[size]
    shank = M.cylinder(length, d / 2, d / 2, 16)
    if csk:
        head = M.cylinder(1.7, hd / 2, d / 2, 24)      # countersunk: head sinks in, flush with p
    else:
        head = M.cylinder(hh, hd / 2, hd / 2, 24).translate([0, 0, -hh])
    return orient(union([shank, head]), p, axis)


def nut(p, axis, size='M3', nyloc=False):
    af, t = NUT[size]
    h = NYLOC_T[size] if nyloc else t
    r = af / 2 / math.cos(math.pi / 6)
    m = M.cylinder(h, r, r, 6)
    m = m - M.cylinder(h + 2, DIA[size] / 2, DIA[size] / 2, 16).translate([0, 0, -1])
    return orient(m, p, axis)


def washer(p, axis, size='M3', thickness=1.0, od=None):
    """Flat washer (e.g. M3 nylon insulating spacer washer)."""
    od = od if od is not None else (5.0 if size == 'M3' else 4.0)
    m = M.cylinder(thickness, od / 2, od / 2, 24) - M.cylinder(thickness + 2, (DIA[size] + 0.2) / 2, (DIA[size] + 0.2) / 2, 16).translate([0, 0, -1])
    return orient(m, p, axis)


def standoff(x, y, z0, z1, size='M3'):
    r = 5.0 / 2 / math.cos(math.pi / 6) if size == 'M3' else 4.0 / 2 / math.cos(math.pi / 6)
    m = M.cylinder(z1 - z0, r, r, 6) - M.cylinder(z1 - z0 + 2, DIA[size] / 2, DIA[size] / 2, 16).translate([0, 0, -1])
    return m.translate([x, y, z0])


def zip_tie(x, y0, y1, z0, z1, width=3.6, t=1.2):
    """A cable tie looped round a part across y, at x."""
    outer = M.cube([width, y1 - y0 + 2 * t, z1 - z0 + 2 * t]).translate([x - width / 2, y0 - t, z0 - t])
    inner = M.cube([width + 2, y1 - y0, z1 - z0]).translate([x - width / 2 - 1, y0, z0])
    return outer - inner


class Kit:
    """Collects fasteners by group, with a parts list."""

    def __init__(self):
        self.items = []          # (group, label, solid)

    def add(self, group, label, solid):
        self.items.append((group, label, solid))

    def bom(self):
        counts = {}
        for _, label, _ in self.items:
            counts[label] = counts.get(label, 0) + 1
        return sorted(counts.items())

    def by_group(self):
        out = {}
        for g, _, m in self.items:
            out.setdefault(g, []).append(m)
        return {g: union(ms) for g, ms in out.items()}
