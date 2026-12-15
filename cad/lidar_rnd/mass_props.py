#!/usr/bin/env python3
"""Head mass, centre of mass (imbalance) and spin inertia from the CAD meshes (divergence-theorem volume integrals)."""
import json, numpy as np
import make_lidar as L

PRINTED_DENSITY = 0.85e-3     # g/mm^3: PETG/PLA at ~60 % effective fill (walls + infill)
# bought parts: (mass g) -- typical catalogue / weighed-alike values, ASSUMED until weighed
BOUGHT_G = {'laser 650 nm': 3.0, 'CCD board': 2.5, 'TCD1201D CCD': 6.0, 'lens f8': 3.0, 'red filter': 0.3,
            'STM32G431 board': 2.5, 'analog front end': 2.0}
EXTRA_G = [('slip ring rotor + wires', 4.0, (0.0, 0.0)), ('bearing outer ring (half)', 2.5, (0.0, 0.0)), ('magnet 5x2', 0.3, L.IDX_XY)]

def props(m):
    me = m.to_mesh(); v = np.asarray(me.vert_properties)[:, :3]; f = np.asarray(me.tri_verts)
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    vol6 = np.einsum('ij,ij->i', a, np.cross(b, c)); V = vol6.sum() / 6.0
    cen = ((a + b + c) * vol6[:, None]).sum(0) / 24.0 / V
    def sec(k):   # integral of x_k^2 over the solid
        x1, x2, x3 = a[:, k], b[:, k], c[:, k]
        return (vol6 / 60.0 * (x1 * x1 + x2 * x2 + x3 * x3 + x1 * x2 + x1 * x3 + x2 * x3)).sum()
    return V, cen, sec(0) + sec(1)          # volume, centroid, integral (x^2 + y^2) dV

def head_props():
    _, hd = L.parts(0)
    M = 0.0; S = np.zeros(3); J = 0.0; rows = []
    for k, m in hd.items():
        V, cen, Ixy = props(m)
        if k in BOUGHT_G: g = BOUGHT_G[k]; Jk = g * Ixy / V
        else: g = V * PRINTED_DENSITY; Jk = PRINTED_DENSITY * Ixy
        M += g; S += g * cen; J += Jk; rows.append((k, g))
    for k, g, (x, y) in EXTRA_G:
        M += g; S += g * np.array([x, y, 40.0]); J += g * (x * x + y * y); rows.append((k, g))
    com = S / M
    return dict(mass_g=M, com_mm=com.tolist(), imbalance_gmm=float(M * np.hypot(com[0], com[1])),
                J_kgm2=J * 1e-3 * 1e-6, parts=rows)

if __name__ == '__main__':
    p = head_props()
    for k, g in p['parts']: print(f'  {k:28s} {g:6.1f} g')
    print(f"head mass {p['mass_g']:.1f} g, COM ({p['com_mm'][0]:.2f}, {p['com_mm'][1]:.2f}) mm -> imbalance {p['imbalance_gmm']:.0f} g.mm, "
          f"J = {p['J_kgm2']:.3e} kg.m^2")
