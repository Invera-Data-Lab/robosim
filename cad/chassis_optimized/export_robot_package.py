#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["manifold3d", "numpy"]
# ///
"""Exports KATI Design 5L as a robot package for PeraBots RoboSim (robosim/) and, later, MuJoCo:

  robosim/robots/design5l/robot.json   parts (name, colour, group flags, explode vector, mesh ranges), LiDAR optics,
                                   sensor layout, collision outline, moving-part pivots
  robosim/robots/design5l/parts.bin    float32 vertex positions + uint32 triangle indices, little endian, mm, z up

uv run --python 3.12 --with numpy --with manifold3d --with matplotlib python export_robot_package.py"""
import json, math, sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import make_design5_lidar as D
sys.path.insert(0, str(HERE.parent / 'lidar_rnd'))
import mass_props as MP

_ROOT = HERE.parent.parent                                   # perabots/ (robosim/ inside) or the robosim repo itself
OUT = (_ROOT / 'robosim' if (_ROOT / 'robosim' / 'robots').is_dir() else _ROOT) / 'robots' / 'design5l'
ALONG = [('CCD board', -42), ('TCD1201D', -28), ('plano-convex', -14), ('CCD hood', 0), ('lens f8', 14), ('red filter', 26), ('slit mask', 38)]
SHELLS = ('LiDAR base', 'top cap (fixed)')


def explode_vec(name, centre, cam_axis):
    """where each part moves in the exploded view (mm at 100 %), same rules as the web viewer"""
    cx, cy = centre[0], centre[1]
    side = 1 if cy >= 0 else -1
    if name.startswith('head:'):
        if 'platter' in name: return [0, 0, 30]
        for k, a in ALONG:
            if k in name: return [cam_axis[0] * a, cam_axis[1] * a, 75]
        if any(k in name for k in ('laser', 'servo', 'pedestal', 'horn')): return [0, -35, 75]
        if 'STM32' in name or 'PCB' in name: return [cx * 0.6, cy * 0.6, 105]
        return [cx * 0.8, cy * 0.8, 75]
    rules = [('top cap', [0, 0, 150]), ('window + cap', [0, 0, 130]), ('window ring', [0, 0, 110]), ('LiDAR spin', [0, 0, 12]),
             ('N20', [0, side * 45, 0]), ('wheel', [0, side * 90, 0]), ('caster', [0, 0, -45]), ('battery cover', [0, 0, -70]),
             ('battery 18650', [0, 0, -40]), ('battery +', [0, 0, -40]), ('sensor board', [0, 0, -35]), ('main board', [0, 0, 60]),
             ('status LED', [0, 0, 20]), ('camera', [45, 0, 0])]
    for k, v in rules:
        if name.startswith(k): return v
    return [0, 0, 0]


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    geo = D.LID.optics(); geo.update(J=float(MP.head_props()['J_kgm2']))
    cam_moving = {n for n, m, c in D.camera_module(0.0)[0]}
    blob = bytearray(); parts = []

    def add_mesh(m):
        me = m.to_mesh()
        v = np.asarray(me.vert_properties, np.float32)[:, :3]; f = np.asarray(me.tri_verts, np.uint32)
        vo = len(blob); blob.extend(v.tobytes()); io = len(blob); blob.extend(f.tobytes())
        return dict(vOff=vo, vCount=int(len(v)), iOff=io, iCount=int(f.size)), v

    for name, m, col in D.build(D.LASER_DZ[0]):
        if m.is_empty() or 'horn' in name: continue
        rng, v = add_mesh(m)
        centre = ((v.min(0) + v.max(0)) / 2).tolist()
        parts.append(dict(name=name, color=col, **rng,
                          head=name.startswith('head:'), laser='moves up' in name, camTilt=name in cam_moving,
                          shell=name in SHELLS or name.startswith('battery cover (') or name.startswith('head: CCD hood'),
                          window=name.startswith('window') or name == 'top cap (fixed)', hood=name.startswith('head: CCD hood'),
                          explode=explode_vec(name, centre, geo['camAxis']), group=D.part_group(name)))
    horns = []                                     # the lift-servo horn at 31 laser heights (it turns as the laser moves)
    for i in range(31):
        dz = D.LASER_DZ[0] + (D.LASER_DZ[1] - D.LASER_DZ[0]) * i / 30
        horns.append(add_mesh(D.horn(dz))[0])

    wr, gap, wt = D.ch.WHEEL_R, 4.0, 1.2
    gx0, gx1 = D.AXLE_X - wr - gap - wt, D.AXLE_X + wr + gap + wt
    gy0, gy1 = D.WHEEL_Y - D.ch.WHEEL_W / 2 - gap - wt, D.WHEEL_Y + D.ch.WHEEL_W / 2 + gap + wt
    gz = D.ch.AXLE_Z + wr + gap + wt
    foot = [dict(cx=25, cy=0, hx=25, hy=50, z0=0, z1=D.BODY_TOP, name='body front (D)'), dict(cyl=True, cx=0, cy=0, r=50, z0=0, z1=D.BODY_TOP, name='body rear (round)'),
            dict(cx=(gx0 + gx1) / 2, cy=(gy0 + gy1) / 2, hx=(gx1 - gx0) / 2, hy=(gy1 - gy0) / 2, z0=0, z1=gz, name='wheel L + mudguard'),
            dict(cx=(gx0 + gx1) / 2, cy=-(gy0 + gy1) / 2, hx=(gx1 - gx0) / 2, hy=(gy1 - gy0) / 2, z0=0, z1=gz, name='wheel R + mudguard'),
            dict(cx=52, cy=D.CAM_Y, hx=2.0, hy=5.0, z0=D.CAM_Z - 9, z1=D.CAM_Z + 9, name='camera nose')]
    robot = dict(
        name='KATI Design 5L', units='mm', up='z', source='cad/chassis_optimized/make_design5_lidar.py',
        parts=parts, horns=horns,
        lidar=dict(beamLo=D.BEAMS[0], beamHi=D.BEAMS[1], moduleZ=D.MOD_Z, optZ=D.LID.OPT_Z, gearRatio=2.5, maxRevPerS=3.17,
                   window=dict(ri=D.WIN_R[0], ro=D.WIN_R[1], z0=D.LEDGE[1], z1=D.head_top() + 1.5)),
        camera=dict(pivot=[D.PIV_X, 0.0, D.CAM_Z], lens=[53.6, D.CAM_Y, D.CAM_Z], tiltMaxDeg=D.CAM_TILT, hfovDeg=60.0, res=[160, 120]),
        sensors=dict(qre=[dict(x=D.QRE_X, y=y, h=D.SB_Z - 1.7) for y in D.QRE_Y], tcs=[dict(x=x, y=y, h=D.SB_Z - 0.65) for x, y in D.COL_XY], shade=0.04),
        drive=dict(axleX=D.AXLE_X, wheelY=D.WHEEL_Y, wheelR=D.ch.WHEEL_R, wheelW=D.ch.WHEEL_W, casterX=D.CASTER_X),
        footprint=foot, optics=geo,
        contactsAllowed=sorted([list(p) for p in D.AUDIT_OK]))   # group pairs that may touch (the GUI collision check skips them)
    (OUT / 'parts.bin').write_bytes(bytes(blob))
    (OUT / 'robot.json').write_text(json.dumps(robot, indent=1, default=float), encoding='utf-8')
    print(f'{len(parts)} parts + {len(horns)} horn frames -> {OUT} (parts.bin {len(blob) / 1e6:.2f} MB)')


if __name__ == '__main__':
    main()
