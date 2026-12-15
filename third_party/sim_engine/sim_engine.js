// KATI R&D LiDAR - physics engine (14 Dec 2026). Runs in the browser (lidar_viewer.html) and in Node (test_physics.js).
//
// What is simulated, from first principles where possible:
//  * Mechanics: N20 DC motor (back-EMF, winding resistance, friction), O-ring belt as a stretchy spring that can slip,
//    head inertia from the CAD, bearing + slip-ring drag (with a per-turn ripple), hall index with switch point + jitter.
//  * Firmware: PI speed control from the index period, angle = index time interpolation, CCD timing, laser on/off frames,
//    dot finding (on - off, smoothing, threshold, sub-pixel centroid, saturation + double-peak flags), distance from
//    the NOMINAL geometry (or a perfect jig calibration).
//  * Optics / radiometry: Gaussian laser beam (power, waist, divergence, pointing), surface reflection (Lambertian + glossy
//    lobe) at 650 nm, room light with 100 Hz mains flicker and a source spectrum through the filter, light the laser spot
//    throws onto other surfaces (one bounce, with shadowing), thin lens (f, aperture, focus, slit, cos^4, aberration blur
//    growing off-axis, vignetting outside the image circle), the spot's footprint, defocus, z-alignment on the 200 um row,
//    speckle, motion smear while the head turns during the exposure.
//  * CCD: responsivity, saturation + blooming into neighbours, shot noise, read noise, dark signal (time + temperature),
//    PRNU / DSNU fixed patterns; analog front end gain; 12-bit ADC (STM32G431 by default; RP2040 with its DNL steps as an option).
// Values marked ASSUMED are typical-part guesses until a datasheet or a bench measurement replaces them.
// sim_engine.js - KATI robot simulation engine (robot-agnostic): LiDAR physics + floor sensors (QRE1113 line array, TCS34725 colour)
// + calibration scenes and maths. The robot (geometry, optics, sensor layout) comes from a separate robot file, e.g. robot_design5l.js.
(function (root) {
'use strict';
const TAU = 2 * Math.PI, D2R = Math.PI / 180;
const v3 = (x, y, z) => [x, y, z];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const len = a => Math.hypot(a[0], a[1], a[2]);
const norm = a => { const l = len(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

// ------------------------------------------------------------------ random numbers (seeded, reproducible)
function rng(seed) {
  let s = seed >>> 0 || 1;
  const u = () => { s ^= s << 13; s >>>= 0; s ^= s >>> 17; s ^= s << 5; s >>>= 0; return (s + 0.5) / 4294967296; };
  let spare = null;
  const n = () => { if (spare !== null) { const t = spare; spare = null; return t; }
    const a = u(), b = u(), r = Math.sqrt(-2 * Math.log(a)); spare = r * Math.sin(TAU * b); return r * Math.cos(TAU * b); };
  return { u, n };
}
const erf = x => { const t = 1 / (1 + 0.3275911 * Math.abs(x)); const y = 1 - (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - 0.284496736) * t + 0.254829592) * t * Math.exp(-x * x); return x >= 0 ? y : -y; };
const Phi = x => 0.5 * (1 + erf(x / Math.SQRT2));
// ---- fixed window ring (clear acrylic tube around the spinning head): exact refraction at both curved faces, Fresnel loss
function fresnelR(cosi, cost, n1, n2) {           // unpolarised reflectance
  const rs = (n1 * cosi - n2 * cost) / (n1 * cosi + n2 * cost), rp = (n1 * cost - n2 * cosi) / (n1 * cost + n2 * cosi);
  return 0.5 * (rs * rs + rp * rp);
}
function refractRay(d, nrm, n1, n2) {             // nrm faces the incoming ray (dot(d, nrm) < 0); returns {d, R} or null (TIR)
  const eta = n1 / n2, cosi = -dot(d, nrm), k = 1 - eta * eta * (1 - cosi * cosi);
  if (k < 0) return null;
  const cost = Math.sqrt(k);
  return { d: norm(add(mul(d, eta), mul(nrm, eta * cosi - cost))), R: fresnelR(cosi, cost, n1, n2) };
}
function cylHit(o, d, c, r, far) {                // ray vs infinite vertical cylinder (axis through c); far = exit root
  const ox = o[0] - c[0], oy = o[1] - c[1], a = d[0] * d[0] + d[1] * d[1];
  if (a < 1e-12) return null;
  const b = 2 * (ox * d[0] + oy * d[1]), cc = ox * ox + oy * oy - r * r, disc = b * b - 4 * a * cc;
  if (disc < 0) return null;
  const sq = Math.sqrt(disc), t1 = (-b - sq) / (2 * a), t2 = (-b + sq) / (2 * a);
  const t = far ? t2 : (t1 > 1e-6 ? t1 : t2);
  return t > 1e-6 ? t : null;
}
// trace a ray through the shell: out = from inside going out, else from outside going in. Returns {p, d, T, pIn} or null (misses the ring)
function traceShell(o, d, W, c, out) {
  const r1 = out ? W.ri : W.ro, r2 = out ? W.ro : W.ri;
  const t1 = cylHit(o, d, c, r1, out); if (t1 === null) return null;
  const p1 = add(o, mul(d, t1)); if (p1[2] < W.z0 || p1[2] > W.z1) return null;
  const rad1 = norm([p1[0] - c[0], p1[1] - c[1], 0]), n1v = out ? mul(rad1, -1) : rad1;
  const a = refractRay(d, n1v, 1, W.n); if (!a) return { p: p1, d, T: 0, pIn: p1 };
  const t2 = cylHit(p1, a.d, c, r2, out); if (t2 === null) return { p: p1, d, T: 0, pIn: p1 };
  const p2 = add(p1, mul(a.d, t2)), rad2 = norm([p2[0] - c[0], p2[1] - c[1], 0]), n2v = out ? mul(rad2, -1) : rad2;
  const b = refractRay(a.d, n2v, W.n, 1); if (!b) return { p: p2, d, T: 0, pIn: p1 };
  return { p: p2, d: b.d, T: (1 - a.R) * (1 - b.R) * Math.exp(-W.alpha * t2), pIn: p1 };
}

// ------------------------------------------------------------------ parts
const SENSORS = {
  TCD1201D: { label: 'Toshiba TCD1201D (2048 px CCD, tronic.lk)', nPix: 2048, pitch: 0.014, pixH: 0.200, i0: 1024,
    clockHz: 2.0e6,          // ASSUMED: 2 MHz data rate (check the datasheet; 1 MHz is the safe floor, 4 MHz if allowed)
    dummy: 64,               // ASSUMED dummy/shielded elements per transfer
    Re: 60,                  // V per uJ/cm^2 at 650 nm, ASSUMED (QE ~0.5, ~3 uV/e-): fill in from the datasheet
    vsat: 1.0, fullWell: 3.0e5, readNoise: 0.8e-3, darkV: 2e-3, darkRefS: 0.01, dsnu: 0.5e-3, prnu: 0.05,
    shutter: false,          // integration = time between SH pulses = frame period
    afeGain: 3.0, assumed: true, bloom: true },
  TSL1401CL: { label: 'ams TSL1401CL (128 px, import only)', nPix: 128, pitch: 0.0635, pixH: 0.0555, i0: 64,
    clockHz: 8.0e6, dummy: 18, Re: 35, vsat: 2.8, fullWell: 1.2e6, readNoise: 1.0e-3, darkV: 1e-3, darkRefS: 0.01,
    dsnu: 1e-3, prnu: 0.04, shutter: true, afeGain: 1.1, assumed: false, bloom: false },   // datasheet typ (VDD 3 V)
};
const MOTORS = {   // output-shaft figures at 6 V (catalogue-like, ASSUMED until measured); encoder = 7 PPR magnetic disc, x4 quadrature
  n20_50: { label: 'GA12-N20 50:1 + Hall encoder (KATI drive motor, RB0267)', rpm6: 600, stallKgcm: 0.55, gear: 50, enc: 7 },
  n20_30: { label: 'GA12-N20 30:1 + Hall encoder', rpm6: 1000, stallKgcm: 0.35, gear: 30, enc: 7 },
  n20_20: { label: 'GA12-N20 20:1 + Hall encoder', rpm6: 1500, stallKgcm: 0.25, gear: 20, enc: 7 },
};
const BELTS = {    // torsional behaviour of the head drive
  oring: { label: '1.5 mm O-ring belt (friction)', k: 118, c: 0.25, Fmax: 8.0, teeth: false },
  gt2: { label: 'GT2 6 mm timing belt (printed 60T head pulley)', k: 2.4e4, c: 6.0, Fmax: 60, teeth: true },
  gear: { label: 'printed spur gears m1, 40T head / 20T motor (PETG)', k: 1.0e6, c: 15, Fmax: 1e9, teeth: true,
          backlash: 0.15e-3, te: 0.02e-3, runout: 0.05e-3, nTeeth: 40 },   // m at the pitch circle: play, tooth-to-tooth error, eccentricity
};
const ANGLE_SOURCES = {
  index: 'index pulse only (time interpolation)',
  motorEnc: 'motor encoder + index re-zero each turn',
  ring: 'slotted ring on the head (90 slots + index gap) + slot opto',
};
const LASERS = {   // duino.lk "5V 650nm 5mW red dot laser diode, 6 mm": sold as 5 mW; we drive it to <= 1 mW (Class 2)
  dot650: { label: '650 nm 6 mm 5 V dot laser (duino.lk)', lambda: 650e-9, waist: 0.6, divergence: 0.5e-3, maxP: 5.0 },
};
const FILTERS = {   // transmission at 650 nm, and the share of each light source that reaches the sensor through it
  acrylic: { label: 'red acrylic 1 mm', tLaser: 0.85, led: 0.22, sun: 0.42, bulb: 0.55 },
  bandpass: { label: '650/10 nm bandpass', tLaser: 0.60, led: 0.012, sun: 0.010, bulb: 0.012 },
  none: { label: 'no filter', tLaser: 1.0, led: 0.6, sun: 0.75, bulb: 0.85 },
};
const LIGHTS = {   // W/m^2 per lux (1 / luminous efficacy of the radiation), and mains flicker depth
  dark: { label: 'dark room', lux: 0, wPerLux: 0, flicker: 0, key: 'led' },
  led: { label: 'LED room light', lux: 500, wPerLux: 1 / 300, flicker: 0.25, key: 'led' },
  bright: { label: 'bright hall (LED)', lux: 1500, wPerLux: 1 / 300, flicker: 0.15, key: 'led' },
  bulb: { label: 'incandescent', lux: 400, wPerLux: 1 / 15, flicker: 0.12, key: 'bulb' },
  sun: { label: 'sunlight through a window', lux: 20000, wPerLux: 1 / 93, flicker: 0, key: 'sun' },
};
const MATERIALS = {   // diffuse albedo at 650 nm, specular share and lobe sharpness; colour only for drawing
  white: { label: 'white matte paint', rho: 0.85, ks: 0.0, n: 1, col: '#e8e8e0', spec: [0.85, 0.85, 0.82, 0.88] },
  green: { label: 'green piece', rho: 0.09, ks: 0.02, n: 60, col: '#20a040', spec: [0.09, 0.48, 0.15, 0.55] },
  greenFloor: { label: 'green floor region', rho: 0.08, ks: 0.01, n: 10, col: '#1f8a3c', spec: [0.08, 0.42, 0.14, 0.50] },
  redFloor: { label: 'red floor region', rho: 0.62, ks: 0.01, n: 10, col: '#c42a22', spec: [0.62, 0.08, 0.07, 0.74] },
  whiteFloor: { label: 'white floor', rho: 0.85, ks: 0.01, n: 10, col: '#e6e6de', spec: [0.85, 0.85, 0.82, 0.88] },
  blackTape: { label: 'black line (vinyl tape)', rho: 0.05, ks: 0.04, n: 40, col: '#111214', spec: [0.04, 0.04, 0.045, 0.08] },
  mdf: { label: 'raw MDF / wood', rho: 0.45, ks: 0.01, n: 20, col: '#b08a5a', spec: [0.48, 0.36, 0.22, 0.62] },
  glossy: { label: 'glossy white', rho: 0.75, ks: 0.06, n: 400, col: '#f4f4f4', spec: [0.78, 0.78, 0.76, 0.80] },
  black: { label: 'black matte', rho: 0.05, ks: 0.02, n: 30, col: '#202020', spec: [0.05, 0.05, 0.05, 0.06] },
  red: { label: 'red piece', rho: 0.70, ks: 0.02, n: 60, col: '#d02020', spec: [0.68, 0.09, 0.08, 0.78] },
  blue: { label: 'blue piece', rho: 0.06, ks: 0.03, n: 60, col: '#2050d0', spec: [0.06, 0.14, 0.55, 0.45] },
  floorBlack: { label: 'black arena floor', rho: 0.06, ks: 0.01, n: 10, col: '#222428', spec: [0.06, 0.06, 0.07, 0.07] },
  table: { label: 'grey table', rho: 0.30, ks: 0.01, n: 10, col: '#8a8f96', spec: [0.30, 0.30, 0.31, 0.35] },
};

// ------------------------------------------------------------------ calibration floor: stations (world mm, robot frame x forward)
// patches: coloured floor regions {c, h (half sizes), mat}; objs: pieces / jig boards; pose: where the robot parks (spin axis, yaw deg)
const CALIB_STATIONS = [
  { id: 'green', label: 'Floor colour: green region', pose: [-26, 0, 0], patches: [{ c: [0, 0], h: [125, 125], mat: 'greenFloor' }] },
  { id: 'red', label: 'Floor colour: red region', pose: [274, 0, 0], patches: [{ c: [300, 0], h: [125, 125], mat: 'redFloor' }] },
  { id: 'white', label: 'Floor colour: white reference', pose: [574, 0, 0], patches: [{ c: [600, 0], h: [125, 125], mat: 'whiteFloor' }] },
  { id: 'black', label: 'Floor colour: black arena floor', pose: [874, 0, 0], patches: [] },
  { id: 'line', label: 'Black line on white (sweep across it)', pose: [-41, 400, 0], sweep: { axis: 'y', from: -45, to: 45, t: 4 },
    patches: [{ c: [0, 400], h: [150, 125], mat: 'whiteFloor' }, { c: [0, 400], h: [150, 10], mat: 'blackTape' }] },   // line 20 mm wide (ASSUMED: set from the rulebook)
  { id: 'front', label: 'Pieces in front (camera + LiDAR)', pose: [300, 400, 0], patches: [{ c: [450, 400], h: [120, 120], mat: 'whiteFloor' }],
    objs: [{ kind: 'box', c: [470, 440], h: [25, 25], z1: 50, mat: 'green', name: 'green cube 50' }, { kind: 'cyl', c: [470, 360], r: 25, z1: 50, mat: 'blue', name: 'blue cylinder 50' }] },
  { id: 'onregion', label: 'Pieces standing on the colour regions', pose: [650, 400, 0],
    patches: [{ c: [870, 460], h: [60, 60], mat: 'greenFloor' }, { c: [870, 340], h: [60, 60], mat: 'redFloor' }],
    objs: [{ kind: 'box', c: [870, 340], h: [25, 25], z1: 50, mat: 'green', name: 'green cube on red' }, { kind: 'cyl', c: [870, 460], r: 25, z1: 50, mat: 'blue', name: 'blue cylinder on green' }] },
  { id: 'jig', label: 'LiDAR range jig (boards at 100 / 200 / 400 mm)', pose: [300, -450, 0], objs: [
    { kind: 'box', c: [406, -450], h: [6, 60], z1: 100, mat: 'white', name: 'jig board 100 mm' },
    { kind: 'box', c: [300, -244], h: [60, 6], z1: 100, mat: 'white', name: 'jig board 200 mm' },
    { kind: 'box', c: [-106, -450], h: [6, 60], z1: 100, mat: 'white', name: 'jig board 400 mm' }],
    targets: [{ name: 'jig board 100 mm', d: 100, n: [-1, 0] }, { name: 'jig board 200 mm', d: 200, n: [0, -1] }, { name: 'jig board 400 mm', d: 400, n: [1, 0] }] },
];
function floorAt(scene, x, y) {                    // material key of the floor at (x, y): last patch containing it, else the floor
  const ps = scene.patches || [];
  for (let i = ps.length - 1; i >= 0; i--) { const p = ps[i]; if (Math.abs(x - p.c[0]) <= p.h[0] && Math.abs(y - p.c[1]) <= p.h[1]) return p.mat; }
  return scene.floorMat;
}
const specOf = m => (MATERIALS[m].spec || [MATERIALS[m].rho, MATERIALS[m].rho, MATERIALS[m].rho, MATERIALS[m].rho]);
// floor reflectance seen by a downward sensor: Gaussian spot (sigma mm) sampled on 13 points
function floorSpot(scene, x, y, sigma) {
  const acc = [0, 0, 0, 0]; let wsum = 0;
  const pts = [[0, 0, 1]]; for (const [r, w] of [[sigma, 0.6], [2 * sigma, 0.14]]) for (let k = 0; k < 6; k++) { const a = k * Math.PI / 3 + (r > sigma ? Math.PI / 6 : 0); pts.push([r * Math.cos(a), r * Math.sin(a), w]); }
  for (const [dx, dy, w] of pts) { const sp = specOf(floorAt(scene, x + dx, y + dy)); for (let c = 0; c < 4; c++) acc[c] += w * sp[c]; wsum += w; }
  return acc.map(v => v / wsum);
}
// ---- calibration maths (robot-agnostic)
const CAL = {
  // colour: samples[label] = [[R,G,B,C], ...] for ONE sensor -> white gains + chromaticity centroids
  colour(samples) {
    const mean = a => a[0].map((_, i) => a.reduce((s, v) => s + v[i], 0) / a.length);
    const w = mean(samples.white), gain = [w[3] / Math.max(1, w[0]), w[3] / Math.max(1, w[1]), w[3] / Math.max(1, w[2])];
    const feat = v => { const r = v[0] * gain[0], g = v[1] * gain[1], b = v[2] * gain[2], s = r + g + b + 1e-9; return [r / s, g / s, b / s, Math.log10(Math.max(1, v[3]) / Math.max(1, w[3]))]; };
    const cents = {}; for (const k in samples) { const f = samples[k].map(feat); cents[k] = mean(f); cents[k].sd = Math.sqrt(f.reduce((s, x) => s + x.reduce((q, xi, i) => q + (xi - cents[k][i]) ** 2, 0), 0) / f.length); }
    return { gain, white: w, cents, feat };
  },
  classify(cal, v) {
    const f = cal.feat(v); let best = null, bd = 1e9, second = 1e9;
    for (const k in cal.cents) { const c = cal.cents[k], d = Math.hypot(f[0] - c[0], f[1] - c[1], f[2] - c[2], 0.5 * (f[3] - c[3])); if (d < bd) { second = bd; bd = d; best = k; } else if (d < second) second = d; }
    return { label: best, dist: bd, margin: second - bd };
  },
  // line: sweep = [{truth (mm, line position in the sensor-row frame), codes: [..]}], ys = sensor positions along the row
  line(sweep, ys) {
    const n = ys.length, lo = new Array(n).fill(1e9), hi = new Array(n).fill(-1e9);
    for (const s of sweep) s.codes.forEach((v, i) => { lo[i] = Math.min(lo[i], v); hi[i] = Math.max(hi[i], v); });
    const est = codes => { let sw = 0, sx = 0; codes.forEach((v, i) => { const dk = Math.max(0, Math.min(1, (hi[i] - v) / Math.max(1, hi[i] - lo[i]))); const w = dk > 0.15 ? dk : 0; sw += w; sx += w * ys[i]; }); return sw > 0.3 ? sx / sw : null; };
    const errs = sweep.map(s => { const e = est(s.codes); return e === null ? null : e - s.truth; }).filter(e => e !== null && Math.abs(sweep[0].truth) < 1e9);
    const inRow = sweep.filter(s => Math.abs(s.truth) < Math.max(...ys.map(Math.abs)) - 2).map(s => { const e = est(s.codes); return e === null ? null : e - s.truth; }).filter(e => e !== null);
    const rms = inRow.length ? Math.sqrt(inRow.reduce((a, e) => a + e * e, 0) / inRow.length) : NaN;
    return { lo, hi, contrast: hi.map((h, i) => h / Math.max(1, lo[i])), rms, max: inRow.length ? Math.max(...inRow.map(Math.abs)) : NaN, est, found: errs.length };
  },
};
// ------------------------------------------------------------------ scenes: oriented boxes (yaw only) + vertical cylinders + floor
function obb(cx, cy, z0, z1, hx, hy, yawDeg, mat, name) { return { kind: 'box', c: [cx, cy], z0, z1, h: [hx, hy], yaw: yawDeg * D2R, mat, name }; }
function cylinder(cx, cy, r, z0, z1, mat, name) { return { kind: 'cyl', c: [cx, cy], r, z0, z1, mat, name }; }
function makeScene(kind, o = {}) {
  const wallMat = o.wallMat || 'white', T = 12, H = 100, objs = [];
  let floorMat = o.floorMat || 'table';
  if (kind === 'bench') {
    const d = o.dist ?? 200, a = o.angle ?? 0;   // wall face d mm from the spin axis, turned by a degrees
    const ar = a * D2R;
    objs.push(obb(d + T / 2 * Math.cos(ar), T / 2 * Math.sin(ar), 0, 200, T / 2, 400, a, wallMat, 'test wall'));
  } else if (kind === 'box') {        // closed rectangular box of walls (inner faces at x0, x1, y0, y1)
    const { x0 = -150, x1 = 290, y0 = -110, y1 = 210, h = 100 } = o;
    objs.push(obb(x0 - T / 2, (y0 + y1) / 2, 0, h, T / 2, (y1 - y0) / 2 + T, 0, wallMat, 'box wall back'),
              obb(x1 + T / 2, (y0 + y1) / 2, 0, h, T / 2, (y1 - y0) / 2 + T, 0, wallMat, 'box wall front'),
              obb((x0 + x1) / 2, y0 - T / 2, 0, h, (x1 - x0) / 2 + T, T / 2, 0, wallMat, 'box wall right'),
              obb((x0 + x1) / 2, y1 + T / 2, 0, h, (x1 - x0) / 2 + T, T / 2, 0, wallMat, 'box wall left'));
    floorMat = o.floorMat || 'floorBlack';
  } else if (kind === 'calib') {        // calibration floor: stations laid out on the black arena floor (see CALIB_STATIONS)
    floorMat = o.floorMat || 'floorBlack';
    for (const st of CALIB_STATIONS) for (const o2 of (st.objs || [])) objs.push(o2.kind === 'cyl' ? cylinder(o2.c[0], o2.c[1], o2.r, 0, o2.z1, o2.mat, o2.name) : obb(o2.c[0], o2.c[1], 0, o2.z1, o2.h[0], o2.h[1], o2.yaw || 0, o2.mat, o2.name));
  } else if (kind === 'corner') {
    const d = o.dist ?? 150;
    objs.push(obb(d + T / 2, 0, 0, H, T / 2, 300, 0, wallMat, 'wall A'), obb(0, d + T / 2, 0, H, 300, T / 2, 0, wallMat, 'wall B'));
  } else {          // maze: 250 mm cells, wall centre lines at +-125 around each cell centre; lidar in cell (0,0)
    floorMat = o.floorMat || 'floorBlack';
    const P = 250, W = (x0, y0, x1, y1) => { const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, hx = Math.abs(x1 - x0) / 2 + T / 2, hy = Math.abs(y1 - y0) / 2 + T / 2;
      objs.push(obb(cx, cy, 0, H, hx, hy, 0, wallMat, 'maze wall')); };
    const e = 125;
    W(-e, -e, 3 * P + e, -e); W(-e, 3 * P - e + P, 3 * P + e, 3 * P - e + P);  // outer S, N
    W(-e, -e, -e, 4 * P - e); W(3 * P + e, -e, 3 * P + e, 4 * P - e);          // outer W, E
    W(e, e, e, P + e); W(-e, P + e, e, P + e); W(P + e, P + e, 2 * P + e, P + e); W(P + e, P + e, P + e, 3 * P + e);   // doorway at x 125..375: the top-left rooms are reachable
    W(2 * P + e, -e + P, 2 * P + e, 2 * P + e); W(e, 2 * P + e, P + e, 2 * P + e); W(2 * P + e, 3 * P + e, 3 * P + e, 3 * P + e);
    objs.push(obb(180, 175, 0, 50, 25, 25, 20, 'green', 'green cube 50'), cylinder(60, 160, 25, 0, 50, 'blue', 'blue cylinder 50'));
  }
  const patches = kind === 'calib' ? CALIB_STATIONS.flatMap(st => st.patches || []) : [];
  return { kind, objs, floorMat, patches, maze: kind === 'maze' ? { n: 4, pitch: 250, x0: -125, y0: -125 } : null };
}
// tour through the open maze (cell centres), used when 'drive' is on
const MAZE_TOUR = [[0, 0], [1, 0], [2, 0], [2, 1], [1, 1], [2, 1], [2, 0], [3, 0], [3, 1], [3, 2], [3, 3], [2, 3], [2, 2], [2, 3], [3, 3], [3, 2], [3, 1], [3, 0], [2, 0], [1, 0], [0, 0]];
function insideScene(scene, x, y, z) {
  for (const ob of scene.objs) {
    if (ob.self || z < ob.z0 || z > ob.z1) continue;
    if (ob.kind === 'box') { const c = Math.cos(-ob.yaw), s = Math.sin(-ob.yaw), dx = x - ob.c[0], dy = y - ob.c[1];
      if (Math.abs(c * dx - s * dy) <= ob.h[0] && Math.abs(s * dx + c * dy) <= ob.h[1]) return true; }
    else if (Math.hypot(x - ob.c[0], y - ob.c[1]) <= ob.r) return true;
  }
  return false;
}
// 2D distance from (x, y) to the nearest real surface (face) at height z
function surfaceDist(scene, x, y, z = 60) {
  let best = 1e9;
  for (const ob of scene.objs) {
    if (ob.self || z < ob.z0 - 3 || z > ob.z1 + 3) continue;          // 3 mm: a beam grazing an object's top edge still counts
    if (ob.kind === 'box') {
      const c = Math.cos(-ob.yaw), s = Math.sin(-ob.yaw), dx = x - ob.c[0], dy = y - ob.c[1];
      const lx = Math.abs(c * dx - s * dy) - ob.h[0], ly = Math.abs(s * dx + c * dy) - ob.h[1];
      const inside = lx <= 0 && ly <= 0;
      best = Math.min(best, inside ? -Math.max(lx, ly) : Math.hypot(Math.max(lx, 0), Math.max(ly, 0)));   // to the nearest face
    } else best = Math.min(best, Math.abs(Math.hypot(x - ob.c[0], y - ob.c[1]) - ob.r));
  }
  return best;
}
// occupancy-grid mapper (log-odds) + maze wall extraction: what the robot itself would build from the points
function createMapper(x0 = -200, y0 = -200, x1 = 950, y1 = 950, res = 10) {
  const W = Math.ceil((x1 - x0) / res), H = Math.ceil((y1 - y0) / res), lo = new Float32Array(W * H);
  const LFREE = -0.35, LOCC = 0.9, LMIN = -4, LMAX = 4;
  const idx = (x, y) => { const i = Math.floor((x - x0) / res), j = Math.floor((y - y0) / res); return (i < 0 || j < 0 || i >= W || j >= H) ? -1 : j * W + i; };
  function add(ox, oy, px, py) {
    const L = Math.hypot(px - ox, py - oy), n = Math.max(1, Math.floor(L / (res * 0.7)));
    for (let k = 0; k < n - 1; k++) {               // free along the ray, stopping one cell short of the hit
      const f = k / n, id = idx(ox + (px - ox) * f, oy + (py - oy) * f);
      if (id >= 0 && L * (1 - f) > res * 1.5) lo[id] = Math.max(LMIN, lo[id] + (lo[id] > 1.0 ? 0.15 * LFREE : LFREE));   // seen-solid cells resist grazing rays
    }
    const id = idx(px, py); if (id >= 0) lo[id] = Math.min(LMAX, lo[id] + LOCC);
  }
  function at(x, y) { const id = idx(x, y); return id < 0 ? 0 : lo[id]; }
  // classify every cell edge of the maze: 'wall' | 'open' | 'unknown', compared with the truth
  function walls(scene) {
    const m = scene.maze; if (!m) return [];
    const out = [];
    for (let k = 0; k <= m.n; k++) for (let c = 0; c < m.n; c++) for (const vert of [true, false]) {
      const a = m.x0 + k * m.pitch, b0 = m.y0 + c * m.pitch;                    // vertical edge at x = a, y from b0
      const [ex0, ey0, ex1, ey1] = vert ? [a, b0, a, b0 + m.pitch] : [b0 - m.y0 + m.x0, m.y0 + k * m.pitch, b0 - m.y0 + m.x0 + m.pitch, m.y0 + k * m.pitch];
      let occ = 0, free = 0, N = 16;
      for (let q = 1; q <= N; q++) {
        const f = 0.12 + 0.76 * (q - 0.5) / N, x = ex0 + (ex1 - ex0) * f, y = ey0 + (ey1 - ey0) * f;
        let best = -9, worst = 9;
        for (let d = -12; d <= 12; d += 6) { const v = vert ? at(x + d, y) : at(x, y + d); best = Math.max(best, v); worst = Math.min(worst, v); }
        if (best > 1.0) occ++; else if (worst < -1.0 && best < 0.2) free++;
      }
      const state = occ / N > 0.35 ? 'wall' : free / N > 0.5 ? 'open' : 'unknown';
      const truth = insideScene(scene, (ex0 + ex1) / 2, (ey0 + ey1) / 2, 50);
      out.push({ x0: ex0, y0: ey0, x1: ex1, y1: ey1, state, truth, occ: occ / N, free: free / N });
    }
    return out;
  }
  return { x0, y0, res, W, H, lo, add, at, walls, clear() { lo.fill(0); } };
}

// ray vs scene: returns {t, p, n, mat, obj} or null. o, d in world mm; d unit.
function intersect(scene, o, d, tMax = 5000, skip = null) {
  let best = null, bt = tMax;
  for (const ob of scene.objs) {
    if (ob === skip) continue;
    if (ob.kind === 'box') {
      const c = Math.cos(-ob.yaw), s = Math.sin(-ob.yaw);
      const ox = o[0] - ob.c[0], oy = o[1] - ob.c[1];
      const lo = [c * ox - s * oy, s * ox + c * oy, o[2]], ld = [c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]];
      const mn = [-ob.h[0], -ob.h[1], ob.z0], mx = [ob.h[0], ob.h[1], ob.z1];
      let t0 = -Infinity, t1 = Infinity, ax = -1, sg = 0;
      for (let k = 0; k < 3; k++) {
        if (Math.abs(ld[k]) < 1e-12) { if (lo[k] < mn[k] || lo[k] > mx[k]) { t0 = Infinity; break; } continue; }
        let ta = (mn[k] - lo[k]) / ld[k], tb = (mx[k] - lo[k]) / ld[k], sgn = -1;
        if (ta > tb) { const q = ta; ta = tb; tb = q; sgn = 1; }
        if (ta > t0) { t0 = ta; ax = k; sg = sgn; }
        if (tb < t1) t1 = tb;
      }
      if (t0 < t1 && t0 > 1e-6 && t0 < bt) {
        let nl = [0, 0, 0]; nl[ax] = sg;
        const cw = Math.cos(ob.yaw), sw = Math.sin(ob.yaw);
        bt = t0; best = { t: t0, n: [cw * nl[0] - sw * nl[1], sw * nl[0] + cw * nl[1], nl[2]], mat: ob.mat, obj: ob };
      }
    } else {
      const ox = o[0] - ob.c[0], oy = o[1] - ob.c[1];
      const A = d[0] * d[0] + d[1] * d[1], B = 2 * (ox * d[0] + oy * d[1]), C = ox * ox + oy * oy - ob.r * ob.r;
      const disc = B * B - 4 * A * C;
      if (A > 1e-12 && disc > 0) {
        const t = (-B - Math.sqrt(disc)) / (2 * A), z = o[2] + t * d[2];
        if (t > 1e-6 && t < bt && z >= ob.z0 && z <= ob.z1) {
          bt = t; best = { t, n: norm([ox + t * d[0], oy + t * d[1], 0]), mat: ob.mat, obj: ob };
        }
      }
    }
  }
  if (d[2] < -1e-9) { const t = -o[2] / d[2]; if (t > 1e-6 && t < bt) { bt = t; best = { t, n: [0, 0, 1], mat: scene.floorMat, obj: 'floor' }; } }
  if (best) best.p = add(o, mul(d, best.t));
  return best;
}

// BRDF at 650 nm: Lambertian + normalised Phong lobe around the mirror direction. wi, wo point AWAY from the surface.
function brdf(m, n, wi, wo) {
  let f = m.rho / Math.PI;
  if (m.ks > 0) {
    const r = sub(mul(n, 2 * dot(n, wi)), wi);
    const c = Math.max(0, dot(r, wo));
    f += m.ks * (m.n + 2) / TAU * Math.pow(c, m.n);
  }
  return f;
}

// ------------------------------------------------------------------ the engine
function create(geo, opts = {}) {
  const P = Object.assign({
    sensor: 'TCD1201D', laser: 'dot650', filter: 'acrylic', light: 'led', lux: null,
    laserP: 1.0e-3,          // W (Class 2 limit 1 mW)
    scene: 'maze', sceneOpts: {}, mount: [0, 0, 10], mountYaw: 0, tiltDeg: 0.0, inverted: false,   // inverted: hanging head-down under the robot
    spin: true, revPerS: 3.0, manualAngle: 0, pattern: 'onoff', tempC: 30,
    motor: 'n20_50', belt: 'gear', ratio: 2.0, angleSource: 'motorEnc', autoExposure: true, aeTarget: 0.55,
    calibrated: false, tol: { baseline: 0, laserYawDeg: 0, lensF: 0, sensorShift: 0, laserZ: 0 },
    drive: false, explore: false, driveSpeed: 120, turnRate: 120, driveDelay: 2.0,   // the robot waits for the LiDAR to spin up
    odoDrift: false, robotBody: true, midSlot: false, slot: [60, 98], rejectFlagged: true, minPeak: 150,
    casters: 2,
    window: null,            // fixed clear ring round the head {ri, ro, z0, z1 (robot z), n, alpha (1/mm), haze (fraction scattered at the inner face), gate (mm from the axis)}
    cylLens: false, cylEff: 0.5, cylAmb: 2.0,           // plano-convex cylindrical lens in front of the CCD (ASSUMED efficiency / extra room light)                                            // 1 = rear caster only, 2 = + front caster
    layers: null, layerTurns: 1, liftSpeed: 100, liftSettle: 0.08, scanWhileLifting: true,   // layered scan: beam heights (mm) visited in turn by the lift   // firmware drops saturated / double-peak / too-faint (codes) dots
    ambOnce: false, ambStep: 0, roiReadout: false, dtMech: 20e-6,   // roiReadout: noise + ADC only on the pixels the firmware reads   // speed: room light once per frame (it changes slowly) and every ambStep-th pixel (smooth)
    subSamples: 3, seed: 7, roiMM: 3.7, adcBits: 12, adcVref: 3.3, adcNoiseLSB: 1.2, adcDNL: false,
    adcRate: 4.0e6,          // STM32G431 ADC (12-bit, 4 MS/s) on the head; RP2040 = 0.5e6 (+ its DNL steps), STM32H743 = 3.6e6
  }, opts);
  const R = rng(P.seed);
  const S = Object.assign({}, SENSORS[P.sensor], P.clockHz ? { clockHz: P.clockHz } : {}), LZ = LASERS[P.laser];
  // fixed patterns
  const prnu = new Float32Array(S.nPix), dsnu = new Float32Array(S.nPix);
  for (let i = 0; i < S.nPix; i++) { prnu[i] = 1 + S.prnu * R.n(); dsnu[i] = S.dsnu * R.n(); }
  // geometry: nominal (what the firmware believes) and actual (with build tolerances)
  function buildGeo(tol) {
    const g = JSON.parse(JSON.stringify(geo));
    const ly = (tol.laserYawDeg || 0) * D2R;
    g.laserDir = [Math.cos(ly), Math.sin(ly), 0];
    g.laserO = [g.laserO[0], g.laserO[1] - (tol.baseline || 0), g.laserO[2] + (tol.laserZ || 0)];
    g.f = g.f + (tol.lensF || 0);
    g.sensorShift = tol.sensorShift || 0;
    return g;
  }
  const G0 = buildGeo({});
  let G = buildGeo(P.tol);
  let scene = makeScene(P.scene, P.sceneOpts);
  const WIN = P.window ? Object.assign({ n: 1.49, alpha: 1e-4, haze: 0.005, gate: 52 }, P.window) : null;
  const winAxis = () => [P.mount[0], P.mount[1], 0];
  // where the return ray from a point outside appears to come from, seen from inside (lateral shift by the slab) + its transmission
  function winApparent(pt, C, c, Wz) {
    const toC = sub(C, pt), dc = len(toC), wo = mul(toC, 1 / dc);
    const tr = traceShell(pt, wo, Wz, c, false);
    if (!tr) return { p: pt, T: 1 };
    const t0 = cylHit(pt, wo, c, Wz.ri, false);                       // straight-line crossing of the inner face
    const back = t0 === null ? len(sub(tr.p, pt)) : t0;
    return { p: sub(tr.p, mul(tr.d, back)), T: tr.T };
  }
  // KATI's body (Design 4, 104 x 108 incl. wheels): hanging mount = LiDAR on a bracket in front of it; standing = LiDAR on top
  // robot body parts in the robot frame (x forward): boxes {cx, cy, hx, hy, z0, z1} and posts {cyl: true, cx, cy, r, z0, z1}
  function bodyParts() {
    if (P.customBody) return P.customBody;        // another robot's own footprint (e.g. Design 5L), same format
    if (P.midSlot && P.inverted) {                // lift body: LiDAR hangs head-down from a carriage riding on the 4 posts;
      const s1 = P.slot[1];                       // floor plate has a 92 mm hole under the head; wheels + caster are solid
      return [{ cx: 0, cy: 0, hx: 62, hy: 56, z0: 26.5, z1: 29.5, hole: 46, name: 'floor plate (92 mm hole)' },
              { cx: 0, cy: 0, hx: 62, hy: 56, z0: s1, z1: 175, name: 'top section' },
              { cx: 0, cy: 44.5, hx: 21.5, hy: 9.5, z0: 0, z1: 43, name: 'wheel L' }, { cx: 0, cy: -44.5, hx: 21.5, hy: 9.5, z0: 0, z1: 43, name: 'wheel R' },
              { cyl: true, cx: -52, cy: 0, r: 8, z0: 0, z1: 26.5, name: 'caster (rear)' },
              ...(P.casters >= 2 ? [{ cyl: true, cx: 52, cy: 0, r: 8, z0: 0, z1: 26.5, name: 'caster (front)' }] : []),
              ...[[1, 1], [1, -1], [-1, 1], [-1, -1]].map(([a, b]) => ({ cyl: true, cx: a * 58, cy: b * 49, r: 4, z0: 29.5, z1: s1, name: 'post / lift rail' }))];
    }
    if (P.inverted) return [{ cx: -101, cy: 0, hx: 52, hy: 54, z0: 0, z1: 140 }];
    if (P.midSlot) {                              // LiDAR in a slot between the bottom and top sections, 4 M3 posts at the corners
      const [s0, s1] = P.slot, R = 52;
      return [{ cx: 0, cy: 0, hx: 62, hy: 56, z0: 0, z1: s0, name: 'bottom section' }, { cx: 0, cy: 0, hx: 62, hy: 56, z0: s1, z1: 150, name: 'top section' },
              ...[[1, 1], [1, -1], [-1, 1], [-1, -1]].map(([a, b]) => ({ cyl: true, cx: a * R * 0.97, cy: b * R * 0.92, r: 4, z0: s0, z1: s1, name: 'post' }))];
    }
    return [{ cx: 0, cy: 0, hx: 52, hy: 54, z0: 0, z1: Math.max(5, P.mount[2]) }];
  }
  const bodyObjs = [];
  function placeBody() {
    if (!P.robotBody) return;
    const raw = bodyParts(), y = P.mountYaw * D2R, c = Math.cos(y), sn = Math.sin(y);   // parts are given in the LiDAR's frame
    const parts = [];
    for (const b of raw) {                         // a plate with a round hole -> 4 strips around a square of the hole's size
      if (!b.hole) { parts.push(b); continue; }
      const h = b.hole;
      parts.push({ ...b, hole: 0, cx: (b.cx + b.hx + h) / 2, hx: (b.hx - h) / 2 }, { ...b, hole: 0, cx: (b.cx - b.hx - h) / 2, hx: (b.hx - h) / 2 },
                 { ...b, hole: 0, cy: (b.hy + h) / 2, hy: (b.hy - h) / 2, hx: h }, { ...b, hole: 0, cy: -(b.hy + h) / 2, hy: (b.hy - h) / 2, hx: h });
    }
    parts.forEach((b, i) => {
      if (!bodyObjs[i]) { const o = b.cyl ? cylinder(0, 0, b.r, b.z0, b.z1, 'mdf', 'robot ' + (b.name || 'body')) : obb(0, 0, b.z0, b.z1, b.hx, b.hy, 0, 'mdf', 'robot ' + (b.name || 'body'));
        o.self = true; o.part = b; bodyObjs[i] = o; scene.objs.push(o); }
      const o = bodyObjs[i];
      o.c = [P.mount[0] + c * b.cx - sn * b.cy, P.mount[1] + sn * b.cx + c * b.cy]; o.z0 = b.z0; o.z1 = b.z1; if (!b.cyl) o.yaw = y;
    });
  }

  // body pitch (rocking): one rear caster = the robot rocks on its axle (bumps + a nose-dip at each stop);
  // a second, front caster (set ~0.5 mm high) holds it level. OU noise + dip events, ASSUMED magnitudes.
  const body6 = { pitch: 0, rock: 0, dip: 0, lastV: 0, lastPos: null };
  function updatePitch(dt) {
    const one = P.casters < 2, sig = one ? 0.8 : 0.1, tau = 0.25;
    body6.rock += -body6.rock * dt / tau + sig * Math.sqrt(2 * dt / tau) * R.n();
    const pos = [P.mount[0], P.mount[1]], v = body6.lastPos ? Math.hypot(pos[0] - body6.lastPos[0], pos[1] - body6.lastPos[1]) / Math.max(dt, 1e-6) : 0;
    if (body6.lastV - v > 40) body6.dip = Math.max(body6.dip, one ? 3.0 : 0.2);          // braking: nose dips
    body6.dip *= Math.exp(-dt / 0.15); body6.lastV = v; body6.lastPos = pos;
    body6.pitch = P.robotBody ? body6.rock + body6.dip : 0;
  }
  // the LiDAR sits ahead of the robot centre when hanging in front of the body
  const lidarAhead = () => (P.inverted && P.robotBody && !P.midSlot ? 54 : 0);
  if (P.scene === 'maze') { P.mount[0] += lidarAhead() * Math.cos(P.mountYaw * D2R); P.mount[1] += lidarAhead() * Math.sin(P.mountYaw * D2R); }
  placeBody();
  // ---------------- lift (MG90S + rack/pinion on two rods): moves the scan plane between layer heights
  const beamToMountZ = h => P.inverted ? h + geo.optZ : h - geo.optZ;
  const lift = { on: Array.isArray(P.layers) && P.layers.length > 0, idx: 0, dir: 1, h: 0, arrived: null, settledT: 0, settled: false };
  if (lift.on) { lift.h = P.layers[0]; P.mount[2] = beamToMountZ(lift.h); }
  // while the lift moves the firmware still knows the beam height (servo command); points near a layer count for it
  function nearLayer(h) { let best = -2, bd = 4.0; P.layers.forEach((L, i) => { if (Math.abs(L - h) <= bd) { bd = Math.abs(L - h); best = i; } }); return best; }
  function updateLift(dt) {
    if (!lift.on) return;
    const target = P.layers[lift.idx], d = target - lift.h, step = P.liftSpeed * dt;
    if (Math.abs(d) > 0.05) { lift.h += Math.sign(d) * Math.min(step, Math.abs(d)); lift.arrived = null; lift.settled = false; }
    else if (lift.arrived === null) { lift.arrived = t; }
    else if (!lift.settled && t - lift.arrived >= P.liftSettle) { lift.settled = true; lift.settledT = t; }
    else if (lift.settled && t - lift.settledT >= P.layerTurns * (mech.period || 1 / P.revPerS)) {   // full turn(s) done: next layer
      const n = P.layers.length;                    // ping-pong 0,1,2,1,0,... so the lift never makes the long jump back
      if (n > 1) { if (lift.idx + lift.dir < 0 || lift.idx + lift.dir >= n) lift.dir = -lift.dir; lift.idx += lift.dir; }
      lift.settled = false;
    }
    P.mount[2] = beamToMountZ(lift.h); placeBody();
  }

  // ---------------- mechanics state
  const MO = MOTORS[P.motor], BE = BELTS[P.belt];
  const w6 = MO.rpm6 * TAU / 60, tauStall = MO.stallKgcm * 0.0980665;
  const mech = {
    ke: 6.0 / w6, R: 6.0 * (6.0 / w6) / tauStall, Vs: 5.0,
    Jm: 1.0e-9 * MO.gear * MO.gear, fm: 0.04 * tauStall, bm: 2.0e-6,   // rotor inertia through the gearbox; gearbox drag
    rh: 20.0e-3, rm: 20.0e-3 / P.ratio,          // head gear / pulley pitch radius and the motor one for the ratio
    kb: BE.k, cb: BE.c, Fmax: BE.Fmax,           // belt stiffness (N/m, both strands), damping, slip limit
    Jh: geo.J || 5.6e-5, fh: 1.2e-3, bh: 1.0e-6, ripple: 0.25,   // bearing + slip ring drag (ASSUMED 1.2 mN.m) +-25 % per turn
    thm: 0, wm: 0, thh: 0, wh: 0, duty: 0, I: 0, slip: false,
    idxAngle: -3 * D2R, idxJitter: 0.05 * D2R, lastIdx: null, period: null, revs: 0, nextIdxRev: 0,
    ctl: { kp: 0.04, ki: 0.25, integ: 0.5 }, encCount: 0, encPerRev: MO.enc * 4 * MO.gear,
  };
  const fw = { lastOff: null, lastOffT: 0, pending: [], frameIdx: 0, points: [], frames: 0, stats: newStats(), laserFrac: 1.0 };
  function newStats() { return { n: 0, ok: 0, sat: 0, multi: 0, errSum2: 0, errMax: 0, angErr2: 0, rangeErrs: [] }; }
  let t = 0;
  const timeline = { nextFrameStart: 0 };

  function frameTiming() {
    // TCD1201D: every element is clocked out; ROI is sampled by the ADC (500 kS/s), the rest dumped at the clock rate
    const roiPx = Math.min(S.nPix, Math.ceil(2 * P.roiMM / S.pitch));
    const adcRate = P.adcRate || 500e3;               // RP2040 ADC; an external fast ADC (e.g. 8-bit 20 MS/s, PIO capture) can go higher
    const tRead = roiPx / Math.min(adcRate, S.clockHz) + (S.nPix + S.dummy - roiPx) / S.clockHz;
    const tInt = S.shutter ? Math.max(tRead, P.tIntS || 0) : tRead;
    return { roiPx, tRead, tInt, tFrame: Math.max(tRead, tInt) };
  }

  // head pose: module frame -> world (true pose, or a given estimated one)
  function headToWorld(theta, mount = P.mount, yawDeg = P.mountYaw, pitchOverride = null) {
    // world <- tilt <- robot yaw <- flip (hanging) <- head spin <- module frame  (same order as the 3D model)
    const ch = Math.cos(theta), sh = Math.sin(theta), yaw = yawDeg * D2R, c = Math.cos(yaw), s = Math.sin(yaw);
    const tl = P.tiltDeg * D2R, ct = Math.cos(tl), st = Math.sin(tl);
    const inv = P.inverted ? -1 : 1;                              // hanging: module turned 180 deg about its x axis
    const pr = (pitchOverride ?? body6.pitch) * D2R, cp = Math.cos(pr), sp = Math.sin(pr);   // nose down = positive
    const rot = p => { const hx0 = ch * p[0] - sh * p[1], hy = sh * p[0] + ch * p[1];
      const py = inv * hy, pz0 = inv * p[2];
      const hx = cp * hx0 + sp * pz0, pz = -sp * hx0 + cp * pz0;
      const x = c * hx - s * py, y = s * hx + c * py, z = pz;
      return [x, ct * y - st * z, st * y + ct * z]; };            // tilt about world x
    return { pt: p => add(mount, rot(p)), dir: d => rot(d) };
  }
  // ---------------- robot motion along the maze tour (turn on the spot, then drive), and the odometry estimate
  const legs = [];
  (function buildTour() {
    let yaw = 0, tt = 0;
    for (let k = 1; k < MAZE_TOUR.length; k++) {
      const a = MAZE_TOUR[k - 1].map(v => v * 250), b = MAZE_TOUR[k].map(v => v * 250);
      const ny = Math.atan2(b[1] - a[1], b[0] - a[0]) / D2R; let dy = ((ny - yaw) % 360 + 540) % 360 - 180;
      const tTurn = Math.abs(dy) / P.turnRate, L = Math.hypot(b[0] - a[0], b[1] - a[1]), tMove = L / P.driveSpeed;
      legs.push({ t0: tt, tTurn, tMove, a, b, yaw0: yaw, yaw1: yaw + dy }); tt += tTurn + tMove; yaw += dy;
    }
  })();
  const odo = { ex: 0, ey: 0, eyaw: 0, last: null, path: [] };
  function poseAt(tq) {
    if (!P.drive || P.scene !== 'maze') return null;
    tq -= P.driveDelay;
    const ahead = p => (p ? { ...p, x: p.x + lidarAhead() * Math.cos(p.yaw * D2R), y: p.y + lidarAhead() * Math.sin(p.yaw * D2R) } : p);
    if (tq < 0) return ahead({ x: 0, y: 0, yaw: 0 });
    return ahead(poseOnTour(tq));
  }
  function poseOnTour(tq) {
    for (const L of legs) {
      if (tq < L.t0 + L.tTurn) { const f = (tq - L.t0) / L.tTurn; return { x: L.a[0], y: L.a[1], yaw: L.yaw0 + (L.yaw1 - L.yaw0) * Math.max(0, f) }; }
      if (tq < L.t0 + L.tTurn + L.tMove) { const f = (tq - L.t0 - L.tTurn) / L.tMove; return { x: L.a[0] + (L.b[0] - L.a[0]) * f, y: L.a[1] + (L.b[1] - L.a[1]) * f, yaw: L.yaw1 }; }
    }
    const L = legs[legs.length - 1]; return { x: L.b[0], y: L.b[1], yaw: L.yaw1, done: true };
  }
  // keyboard driving: P.manualCmd = { v: mm/s, w: deg/s }, integrated here; blocked if the robot would touch a wall
  const man = { x: P.mount[0], y: P.mount[1], yaw: P.mountYaw, t: null };
  // ---- exact robot-vs-world collision (2D separating axes per part, with height overlap): returns the deepest penetration (mm, 0 = clear)
  function partsAt(x, y, yawDeg) {
    const yr = yawDeg * D2R, c = Math.cos(yr), s2 = Math.sin(yr), out = [];
    const H = P.headR ?? 46;                                             // spinning head / its cover, round
    out.push({ cyl: true, c: [x, y], r: H, z0: P.mount[2] + 30, z1: P.mount[2] + 80 });
    if (P.robotBody) for (const b of bodyParts()) {
      const wc = [x + c * b.cx - s2 * b.cy, y + s2 * b.cx + c * b.cy];
      out.push(b.cyl ? { cyl: true, c: wc, r: b.r, z0: b.z0, z1: b.z1 } : { c: wc, h: [b.hx, b.hy], yaw: yr, z0: b.z0, z1: b.z1 });
    }
    return out;
  }
  function obbAxes(o) { const c = Math.cos(o.yaw), s2 = Math.sin(o.yaw); return [[c, s2], [-s2, c]]; }
  function obbProj(o, ax) { const [u, v] = obbAxes(o), m = o.c[0] * ax[0] + o.c[1] * ax[1]; const r = o.h[0] * Math.abs(u[0] * ax[0] + u[1] * ax[1]) + o.h[1] * Math.abs(v[0] * ax[0] + v[1] * ax[1]); return [m - r, m + r]; }
  function penBoxBox(a, b) {                     // separating axis theorem: min overlap over the 4 axes (0 = separated)
    let best = 1e9;
    for (const ax of [...obbAxes(a), ...obbAxes(b)]) { const [a0, a1] = obbProj(a, ax), [b0, b1] = obbProj(b, ax), ov = Math.min(a1, b1) - Math.max(a0, b0); if (ov <= 0) return 0; best = Math.min(best, ov); }
    return best;
  }
  function penCircBox(cc, r, b) {                // circle vs oriented box
    const c = Math.cos(-b.yaw), s2 = Math.sin(-b.yaw), dx = cc[0] - b.c[0], dy = cc[1] - b.c[1], lx = c * dx - s2 * dy, ly = s2 * dx + c * dy;
    const qx = Math.max(-b.h[0], Math.min(b.h[0], lx)), qy = Math.max(-b.h[1], Math.min(b.h[1], ly)), d = Math.hypot(lx - qx, ly - qy);
    if (d > 0) return Math.max(0, r - d);
    return r + Math.min(b.h[0] - Math.abs(lx), b.h[1] - Math.abs(ly));  // centre inside the box
  }
  function robotPen(x, y, yawDeg) {
    let worst = 0;
    const parts = partsAt(x, y, yawDeg);
    for (const ob of scene.objs) {
      if (ob.self) continue;
      for (const pt of parts) {
        if (pt.z1 <= ob.z0 || pt.z0 >= ob.z1) continue;                  // no height overlap (e.g. a 50 mm piece under the head)
        let pen;
        if (ob.kind === 'box') pen = pt.cyl ? penCircBox(pt.c, pt.r, ob) : penBoxBox(pt, ob);
        else pen = pt.cyl ? Math.max(0, pt.r + ob.r - Math.hypot(pt.c[0] - ob.c[0], pt.c[1] - ob.c[1])) : penCircBox(ob.c, ob.r, pt);
        if (pen > worst) worst = pen;
      }
    }
    return worst;
  }
  // a move is allowed if it ends clear, or (already stuck, e.g. after a teleport) if it reduces the penetration
  const moveOK = (p0, p1) => p1 <= 1e-6 || p1 < p0 - 1e-6;
  function manualPose(tq) {
    if (man.t === null) { man.t = tq; man.x = P.mount[0]; man.y = P.mount[1]; man.yaw = P.mountYaw; }
    const dt = Math.max(0, tq - man.t); man.t = tq;
    const cmd = P.manualCmd || { v: 0, w: 0 };
    const now = robotPen(man.x, man.y, man.yaw), A = lidarAhead();
    // turn on the spot about the robot centre (the LiDAR swings round it)
    const cx = man.x - A * Math.cos(man.yaw * D2R), cy = man.y - A * Math.sin(man.yaw * D2R), yaw = man.yaw + cmd.w * dt;
    const tx = cx + A * Math.cos(yaw * D2R), ty = cy + A * Math.sin(yaw * D2R);
    if (cmd.w && moveOK(now, robotPen(tx, ty, yaw))) { man.x = tx; man.y = ty; man.yaw = yaw; } else if (cmd.w) man.bumped = tq;
    const nx = man.x + cmd.v * dt * Math.cos(man.yaw * D2R), ny = man.y + cmd.v * dt * Math.sin(man.yaw * D2R);
    if (cmd.v && moveOK(robotPen(man.x, man.y, man.yaw), robotPen(nx, ny, man.yaw))) { man.x = nx; man.y = ny; } else if (cmd.v) man.bumped = tq;
    return { x: man.x, y: man.y, yaw: man.yaw };
  }
  // ---------------- autonomous exploration: the robot's OWN map -> maze edges -> Dijkstra over the cells
  const own = createMapper();                           // firmware map (top layer only when layering: walls, not pieces)
  const ex = { state: 'start', t: null, until: 0, cell: [0, 0], yaw: 0, x: 0, y: 0, path: [], target: null, done: false,
               blocked: new Set(), visited: new Map(), edges: new Map(), edgesT: -1, from: null, msg: 'waiting for the LiDAR' };
  const N = 4, PITCH = 250, inGrid = (i, j) => i >= 0 && j >= 0 && i < N && j < N;
  const edgeKey = (a, b) => (a[0] !== b[0] ? `v${Math.max(a[0], b[0])},${a[1]}` : `h${a[0]},${Math.max(a[1], b[1])}`);
  function refreshEdges(tq, force) {
    if (!force && tq - ex.edgesT < 0.25) return; ex.edgesT = tq; ex.edges.clear();
    for (const e of own.walls(scene)) {
      if (Math.abs(e.x0 - e.x1) < 1) ex.edges.set(`v${Math.round((e.x0 + 125) / PITCH)},${Math.round((Math.min(e.y0, e.y1) + 125) / PITCH)}`, e.state);
      else ex.edges.set(`h${Math.round((Math.min(e.x0, e.x1) + 125) / PITCH)},${Math.round((e.y0 + 125) / PITCH)}`, e.state);
    }
  }
  const edgeState = (a, b) => (ex.blocked.has(edgeKey(a, b)) ? 'wall' : ex.edges.get(edgeKey(a, b)) || 'unknown');
  const NB = [[1, 0], [0, 1], [-1, 0], [0, -1]];
  const unknownEdges = c => NB.filter(([di, dj]) => edgeState(c, [c[0] + di, c[1] + dj]) === 'unknown').length;
  function dijkstra(start, startDir) {                   // states = (cell, heading); a move costs 1, a turn 0.3 extra
    const key = (c, d) => `${c[0]},${c[1]},${d}`, dist = new Map([[key(start, startDir), 0]]), prev = new Map(), q = [[0, start, startDir]];
    while (q.length) {
      q.sort((a, b) => a[0] - b[0]); const [dcost, c, d] = q.shift();
      if (dcost > (dist.get(key(c, d)) ?? Infinity)) continue;
      NB.forEach(([di, dj], nd) => {
        const n = [c[0] + di, c[1] + dj]; if (!inGrid(...n) || edgeState(c, n) === 'wall') return;
        const nc = dcost + 1 + (nd === d ? 0 : nd === (d + 2) % 4 ? 0.6 : 0.3), k = key(n, nd);
        if (nc < (dist.get(k) ?? Infinity)) { dist.set(k, nc); prev.set(k, key(c, d)); q.push([nc, n, nd]); }
      });
    }
    const best = new Map();                              // cheapest way to reach each cell (any heading)
    for (const [k, v] of dist) { const [i, j] = k.split(',').map(Number); const ck = `${i},${j}`; if (!best.has(ck) || v < best.get(ck).cost) best.set(ck, { cost: v, k }); }
    const pathTo = ck => { const out = []; let k = best.get(ck).k; while (k) { const [i, j] = k.split(',').map(Number); out.unshift([i, j]); k = prev.get(k); } return out.slice(1); };
    return { best, pathTo };
  }
  function plan(tq) {
    refreshEdges(tq, true);
    const dir = Math.round(((ex.yaw % 360) + 360) % 360 / 90) % 4, D = dijkstra(ex.cell, dir);
    let goal = null, gc = Infinity;
    for (const [ck, v] of D.best) {                     // nearest cell that still has unknown edges (and was not already scanned twice)
      const c = ck.split(',').map(Number); if (ck === `${ex.cell[0]},${ex.cell[1]}`) continue;
      if (unknownEdges(c) > 0 && (ex.visited.get(ck) || 0) < 2 && v.cost < gc) { gc = v.cost; goal = ck; }
    }
    if (!goal) { if (ex.cell[0] === 0 && ex.cell[1] === 0) { ex.done = true; ex.path = []; ex.msg = 'done: every reachable cell is mapped'; return; }
                 goal = '0,0'; ex.msg = 'map complete, driving home'; }
    else ex.msg = `exploring: heading for cell (${goal})`;
    ex.target = goal.split(',').map(Number); ex.path = D.best.has(goal) ? D.pathTo(goal) : [];
  }
  function explorePose(tq) {
    const A = lidarAhead(), out = () => ({ x: ex.x + A * Math.cos(ex.yaw * D2R), y: ex.y + A * Math.sin(ex.yaw * D2R), yaw: ex.yaw });
    if (ex.t === null) { ex.t = tq; ex.x = 0; ex.y = 0; ex.yaw = 0; ex.until = P.driveDelay + 0.8; ex.state = 'wait'; }
    const dt = Math.max(0, tq - ex.t); ex.t = tq;
    const dwell = lift.on ? P.layers.length * 0.9 : 0.8;                  // stand still long enough for a full scan (all layers)
    if (ex.state === 'wait') {
      if (tq >= ex.until && !ex.done) {
        const ck = `${ex.cell[0]},${ex.cell[1]}`; ex.visited.set(ck, (ex.visited.get(ck) || 0) + 1);
        plan(tq); ex.state = ex.path.length ? 'turn' : 'wait'; if (!ex.path.length) ex.until = tq + 1;
      }
      return out();
    }
    refreshEdges(tq);
    const next = ex.path[0];
    if (!next) { ex.state = 'wait'; ex.until = tq + dwell; return out(); }
    const want = Math.atan2(next[1] - ex.cell[1], next[0] - ex.cell[0]) / D2R;
    if (ex.state === 'turn') {
      let d = ((want - ex.yaw) % 360 + 540) % 360 - 180; const st = Math.sign(d) * Math.min(Math.abs(d), P.turnRate * dt);
      const lp0 = out(); if (!moveOK(robotPen(lp0.x, lp0.y, ex.yaw), robotPen(lp0.x, lp0.y, ex.yaw + st))) { ex.msg = 'turn blocked: backing to the cell centre'; ex.state = 'back'; return out(); }
      ex.yaw += st; if (Math.abs(d - st) < 0.01) { ex.yaw = want; ex.state = 'drive'; ex.from = [ex.x, ex.y]; }
      return out();
    }
    const tx = next[0] * PITCH, ty = next[1] * PITCH, rem = Math.hypot(tx - ex.x, ty - ex.y), crossed = PITCH - rem > PITCH / 2;
    if (ex.state === 'drive') {
      // the map now says this edge is a wall (and we are still on our side of it), or we bumped into something: back off, re-plan
      const lp = out(), cnt0 = robotPen(lp.x, lp.y, ex.yaw);
      const stepL = Math.min(rem, P.driveSpeed * dt), nx = ex.x + stepL * Math.cos(want * D2R), ny = ex.y + stepL * Math.sin(want * D2R);
      const cnt1 = robotPen(nx + A * Math.cos(ex.yaw * D2R), ny + A * Math.sin(ex.yaw * D2R), ex.yaw), bump = !moveOK(cnt0, cnt1);
      if ((!crossed && edgeState(ex.cell, next) === 'wall') || bump) {
        if (bump) { ex.blocked.add(edgeKey(ex.cell, next)); ex.bumps = (ex.bumps || 0) + 1; }
        ex.msg = `edge to (${next}) is ${bump ? 'blocked (bumped)' : 'a wall (just seen)'}: backing off`; ex.state = 'back'; return out();
      }
      ex.x = nx; ex.y = ny;
      if (rem - stepL < 0.5) { ex.cell = next; ex.path.shift(); ex.state = 'wait'; ex.until = tq + dwell; }
      return out();
    }
    if (ex.state === 'back') {                         // reverse to the centre of the cell we came from, then think again
      const hx = ex.cell[0] * PITCH, hy = ex.cell[1] * PITCH, r2 = Math.hypot(hx - ex.x, hy - ex.y), st = Math.min(r2, P.driveSpeed * dt);
      if (r2 > 0.5) { const bx = ex.x + st * (hx - ex.x) / r2, by = ex.y + st * (hy - ex.y) / r2;
        if (moveOK(robotPen(ex.x, ex.y, ex.yaw), robotPen(bx, by, ex.yaw))) { ex.x = bx; ex.y = by; } else { ex.state = 'wait'; ex.until = tq + 0.3; ex.path = []; } }
      else { ex.state = 'wait'; ex.until = tq + 0.3; ex.path = []; }
      return out();
    }
    return out();
  }
  function updatePose(tq) {
    const ps = P.manualDrive ? manualPose(tq) : (P.explore && P.scene === 'maze') ? explorePose(tq) : poseAt(tq); if (!ps) return;
    if (odo.last && P.odoDrift) {                     // wheel odometry: 1.5 % of distance, 2 % of turn, + 0.3 deg per metre heading creep
      const ds = Math.hypot(ps.x - odo.last.x, ps.y - odo.last.y), dyaw = ps.yaw - odo.last.yaw;
      odo.eyaw += 0.02 * dyaw * (R.u() < 0.5 ? 1 : 1) * 0.5 + 0.02 * Math.abs(dyaw) * R.n() * 0.2 + 0.3 * ds / 1000 * R.n();
      const h = (ps.yaw + odo.eyaw) * D2R;
      odo.ex += ds * (Math.cos(h) - Math.cos(ps.yaw * D2R)) + 0.015 * ds * R.n() * 0.3;
      odo.ey += ds * (Math.sin(h) - Math.sin(ps.yaw * D2R)) + 0.015 * ds * R.n() * 0.3;
    }
    odo.last = ps;
    P.mount = [ps.x, ps.y, P.mount[2]]; P.mountYaw = ps.yaw; placeBody();
    if (!odo.path.length || Math.hypot(ps.x - odo.path[odo.path.length - 1][0], ps.y - odo.path[odo.path.length - 1][1]) > 10) odo.path.push([ps.x + odo.ex, ps.y + odo.ey]);
  }
  const estMount = () => [P.mount[0] + odo.ex, P.mount[1] + odo.ey, P.mount[2]];

  // ---------------- mechanics step
  function torqueRipple(th) { return 1 + mech.ripple * Math.sin(th) * 0.6 + mech.ripple * 0.4 * Math.sin(3 * th + 1); }
  function stepMech(dt) {
    const m = mech;
    if (!P.spin) { m.wh = 0; m.wm = 0; m.thh = P.manualAngle * D2R; return; }
    const V = m.duty * m.Vs;
    const i = (V - m.ke * m.wm) / m.R;
    const tm = m.ke * i;
    let stretch = m.rm * m.thm - m.rh * m.thh;
    const rate = m.rm * m.wm - m.rh * m.wh;
    if (BE.te) stretch += BE.te * Math.sin(BE.nTeeth * m.thh) + BE.runout * Math.sin(m.thh + 0.7);   // printed-gear transmission error
    let F;
    if (BE.backlash) {                              // teeth only push once the play is taken up
      const hb = BE.backlash / 2, ex = Math.abs(stretch) - hb;
      F = ex > 0 ? Math.sign(stretch) * m.kb * ex + m.cb * rate : 0;
    } else F = m.kb * stretch + m.cb * rate;
    m.slip = Math.abs(F) > m.Fmax;
    if (m.slip) { F = Math.sign(F) * m.Fmax * 0.8; m.thm = (m.rh * m.thh + F / m.kb) / m.rm; }
    const fricM = (Math.abs(m.wm) > 1e-3 ? Math.sign(m.wm) : 0) * m.fm + m.bm * m.wm;
    const fricH = (Math.abs(m.wh) > 1e-3 ? Math.sign(m.wh) : 0) * m.fh * torqueRipple(m.thh) + m.bh * m.wh;
    let am = (tm - F * m.rm - fricM) / m.Jm, ah = (F * m.rh - fricH) / m.Jh;
    if (Math.abs(m.wm) <= 1e-3 && Math.abs(tm - F * m.rm) < m.fm) am = 0;
    if (Math.abs(m.wh) <= 1e-3 && Math.abs(F * m.rh) < m.fh) ah = 0;
    m.wm += am * dt; m.thm += m.wm * dt; m.wh += ah * dt; m.thh += m.wh * dt;
    m.current = i;
    m.encCount = Math.floor(m.thm / TAU * m.encPerRev);
    // hall index: switch point idxAngle (+ jitter) each turn
    const k = Math.floor((m.thh - m.idxAngle) / TAU);
    if (k >= m.nextIdxRev + 1 || (m.lastIdx === null && k >= 1)) {
      const tIdx = t + R.n() * m.idxJitter / Math.max(m.wh, 1);
      if (m.lastIdx !== null) m.period = tIdx - m.lastIdx;
      m.lastIdx = tIdx; m.revs++; m.nextIdxRev = k;
      if (m.encAtIdx !== undefined) m.encPerHeadRev = m.encCount - m.encAtIdx;   // learnt counts per head turn
      m.encAtIdx = m.encCount;
      // PI speed control on the measured period (runs at each index)
      if (m.period) {
        const err = P.revPerS - 1 / m.period;
        m.ctl.integ = Math.min(1, Math.max(0, m.ctl.integ + m.ctl.ki * err * m.period));
        m.duty = Math.min(1, Math.max(0, m.ctl.integ + m.ctl.kp * err));
      }
    }
    if (m.lastIdx === null) m.duty = 0.6;           // open-loop start until the first two index pulses
  }
  // the firmware's idea of the head angle at time tq (called at the end of a frame, tq <= t)
  const ringSlots = 90;
  function firmwareAngle(tq, thTrueAtTq) {
    const m = mech;
    if (!P.spin) return P.manualAngle * D2R;
    if (m.lastIdx === null || !m.period) return null;
    if (P.angleSource === 'index') return m.idxAngle + TAU * (tq - m.lastIdx) / m.period;
    if (P.angleSource === 'motorEnc') {
      if (!m.encPerHeadRev) return null;
      // encoder count at tq, from the motor angle history (sampled: we keep the motor angle at the frame mid-times)
      const cnt = Math.floor(m.thmAt(tq) / TAU * m.encPerRev);
      return m.idxAngle + TAU * (cnt - m.encAtIdx) / m.encPerHeadRev;
    }
    // slotted head ring: edges every 4 deg (opto edge jitter ~0.05 deg); interpolate between the last two edges in time
    const slot = TAU / ringSlots, th = thTrueAtTq;
    const edge = Math.floor(th / slot) * slot;
    return edge + (th - edge) * (1 + 0.02 * Math.sin(th * 7)) + 0.05 * D2R * R.n();
  }

  // ---------------- optics
  const filt = FILTERS[P.filter];
  function ambientE(n, tq) {   // in-band irradiance on a surface with normal n (W/m^2 "laser-equivalent")
    const L = LIGHTS[P.light]; const lux = P.lux ?? L.lux;
    if (!lux) return 0;
    const orient = 0.5 + 0.5 * Math.max(0, n[2]);         // floor gets 1.0, walls ~0.5 of the desk illuminance
    const fl = 1 + L.flicker * Math.sin(TAU * 100 * tq);
    return lux * L.wPerLux * filt[L.key] * orient * fl;
  }
  function camFrame(g, H) {
    const C = H.pt(g.lensC), ax = H.dir(g.camAxis), cy = H.dir(g.camY), up = cross(ax, cy);
    return { C, ax, cy, up };
  }
  const apertureArea = (() => {   // lens circle (D) clipped by the slit height (|z| < slitH/2), mm^2
    const r = geo.lensD / 2, h = Math.min(r, geo.slitH / 2);
    return 2 * (h * Math.sqrt(r * r - h * h) + r * r * Math.asin(h / r));
  })();

  // render one sub-sample: adds energy (J) per pixel into E[]; returns the spot info
  function renderSub(E, tq, dtSub, laserOn, info, frac = 1, ambMul = 1) {
    const g = G, H = headToWorld(mech.thh);
    const cf = camFrame(g, H);
    const v = 1 / (1 / g.f - 1 / g.focus);               // sensor stays where it was focused at assembly
    const Apix = S.pitch * S.pixH * 1e-6;               // m^2
    const Tl = 0.92 * filt.tLaser;
    // ---- laser spot
    let spot = null;
    if (laserOn) {
      let lo = H.pt(g.laserO), ld = norm(H.dir(g.laserDir)), Tout = 1, ghost = null;
      const lo0 = lo;
      if (WIN) {
        const tr = traceShell(lo, ld, WIN, winAxis(), true);
        if (tr) { Tout = tr.T; ghost = { p: tr.pIn, n: norm([winAxis()[0] - tr.pIn[0], winAxis()[1] - tr.pIn[1], 0]) }; lo = tr.p; ld = tr.d; }
      }
      const hit = Tout > 0 ? intersect(scene, lo, ld, 5000) : null;
      if (hit) {
        const d = len(sub(hit.p, lo0)), w = Math.hypot(LZ.waist, LZ.divergence * d);
        const toC = sub(cf.C, hit.p), dc = len(toC), wo = mul(toC, 1 / dc);
        const vis = !(intersect(scene, hit.p, wo, dc - 0.5, null) );
        const mat = MATERIALS[hit.mat];
        const cosI = Math.max(0, -dot(ld, hit.n)), cosO = Math.max(0, dot(wo, hit.n));
        spot = { p: hit.p, n: hit.n, mat, d, w, ld, vis, cosI, obj: hit.obj, t: d };
        if (vis && cosI > 0 && cosO > 0) {
          const field = Math.acos(Math.min(1, -dot(wo, cf.ax)));
          const omega = apertureArea * Math.cos(field) / (dc * dc);      // sr (mm^2 / mm^2)
          const wa = WIN ? winApparent(hit.p, cf.C, winAxis(), WIN) : { p: hit.p, T: 1 };
          const Pl = P.laserP * Tout * wa.T * brdf(mat, hit.n, mul(ld, -1), wo) * cosO * omega * Tl;
          // image position: chief ray through the lens centre (from where the window makes the dot appear)
          const rel = sub(wa.p, cf.C), za = dot(rel, cf.ax);
          const u = -v * dot(rel, cf.cy) / za + g.sensorShift, zimg = -v * dot(rel, cf.up) / za;
          const m = v / za;
          // footprint along the view (in-plane), stretched by incidence and seen from the lens
          const tIn = norm(cross(hit.n, cf.up));                          // surface tangent in the scan plane
          const ePerp = norm(sub(cf.cy, mul(wo, dot(cf.cy, wo))));
          const sigObj = (w / 2) / Math.max(cosI, 0.05) * Math.abs(dot(tIn, ePerp));
          const sigImg = Math.hypot(sigObj * m, 0.42 * LZ.lambda * 1e3 * (v / geo.lensD));
          const vo = 1 / (1 / g.f - 1 / za), c = geo.lensD * Math.abs(v - vo) / vo;   // defocus blur diameter (y)
          const rf = Math.abs(u) / geo.imgR;
          const sigAb = 0.004 + 0.012 * rf * rf + (rf > 1 ? 0.08 * (rf - 1) : 0);   // ASSUMED cheap M12 aberration
          const vign = rf > 1 ? Math.exp(-6 * (rf - 1)) : 1 - 0.1 * rf * rf;
          // z: fraction of the spot image landing on the 200 um row
          const sz = Math.hypot((w / 2) * m, geo.slitH * Math.abs(v - vo) / vo / 2, sigAb);
          const fz = P.cylLens ? P.cylEff : Phi((S.pixH / 2 - zimg) / sz) - Phi((-S.pixH / 2 - zimg) / sz);   // cylindrical lens squeezes any height onto the row
          const Ptot = Pl * fz * vign;
          // 1D profile along the sensor: Gaussian (spot + aberration) convolved with the aperture's defocus profile
          const sg = Math.hypot(sigImg, sigAb), half = c / 2;
          const iC = S.i0 + u / S.pitch, span = Math.ceil((4 * sg + half) / S.pitch) + 2;
          const i0 = Math.max(0, Math.floor(iC - span)), i1 = Math.min(S.nPix - 1, Math.ceil(iC + span));
          const NS = 9, wts = []; let wsum = 0;
          for (let k = 0; k < NS; k++) { const x = NS > 1 ? -1 + 2 * k / (NS - 1) : 0; const wk = Math.sqrt(Math.max(0, 1 - x * x)) + 1e-3; wts.push([x * half, wk]); wsum += wk; }
          // speckle: grains on the sensor ~ lambda*N (y) x lambda*N (z); averaging over a pixel + the motion
          const lamMM = LZ.lambda * 1e3, Ny = v / geo.lensD, Nz = v / geo.slitH;
          const Msp = Math.max(1, (S.pitch * Math.min(S.pixH, 4 * sz)) / ((lamMM * Ny) * (lamMM * Nz))) * (P.spin ? 3 : 1);
          for (let i = i0; i <= i1; i++) {
            const a = (i - iC - 0.5) * S.pitch, b = (i - iC + 0.5) * S.pitch;
            let fr = 0;
            for (const [off, wk] of wts) fr += wk * (Phi((b - off) / sg) - Phi((a - off) / sg));
            fr /= wsum;
            const spk = Math.max(0, 1 + R.n() / Math.sqrt(Msp));
            E[i] += Ptot * fr * spk * dtSub * frac;
          }
          spot.u = u; spot.zimg = zimg; spot.Pimg = Ptot; spot.blurC = c; spot.sig = sg; spot.iC = iC;
        }
      }
      if (ghost && WIN.haze > 0) {             // haze / dust on the inner face scatters a little of the beam: a near, very blurred spot
        const toC = sub(cf.C, ghost.p), dc = len(toC), wo = mul(toC, 1 / dc), cosO = Math.max(0, dot(wo, ghost.n));
        const rel = sub(ghost.p, cf.C), za = dot(rel, cf.ax);
        if (cosO > 0 && za > 1) {
          const field = Math.acos(Math.min(1, -dot(wo, cf.ax))), omega = apertureArea * Math.cos(field) / (dc * dc);
          const Pg = P.laserP * WIN.haze * cosO / Math.PI * omega * Tl;
          const u = -v * dot(rel, cf.cy) / za + g.sensorShift, vo = 1 / (1 / g.f - 1 / za), c = geo.lensD * Math.abs(v - vo) / vo;
          const rf = Math.abs(u) / geo.imgR, vign = rf > 1 ? Math.exp(-6 * (rf - 1)) : 1 - 0.1 * rf * rf;
          const Pt = Pg * (P.cylLens ? P.cylEff : 0.3) * vign, iC = S.i0 + u / S.pitch, half = Math.max(c / 2, S.pitch);
          const i0 = Math.max(0, Math.floor(iC - half / S.pitch) - 1), i1 = Math.min(S.nPix - 1, Math.ceil(iC + half / S.pitch) + 1);
          for (let i = i0; i <= i1; i++) { const x = ((i - iC) * S.pitch) / half; if (Math.abs(x) <= 1) E[i] += Pt * (2 / Math.PI) * Math.sqrt(1 - x * x) * (S.pitch / half) * dtSub * frac; }
          info.ghost = { p: ghost.p, iC, P: Pt };
        }
      }
      info.spot = spot;
    }
    // ---- ambient + one-bounce laser light, per pixel through the lens centre (smooth: every 2nd pixel in the ROI)
    if (!ambMul) return;
    const roi = Math.ceil(P.roiMM / S.pitch), step = P.ambStep || (S.nPix > 512 ? 2 : 1);
    const lo = Math.max(0, S.i0 - roi), hi = Math.min(S.nPix - 1, S.i0 + roi);
    const k0 = Apix * apertureArea / (v * v) * 0.92;    // E_pix = L * T * A_ap cos^4 / v^2 ; times pixel area -> W
    for (let i = lo; i <= hi; i += step) {
      const u = (i - S.i0) * S.pitch - g.sensorShift;
      const ps = add(add(cf.C, mul(cf.ax, -v)), mul(cf.cy, u));
      const dir = norm(sub(cf.C, ps));
      const cos4 = Math.pow(dot(dir, cf.ax), 4);
      const hit = intersect(scene, cf.C, dir, 5000);
      let Lr = 0;
      if (hit) {
        const mat = MATERIALS[hit.mat];
        Lr = mat.rho / Math.PI * ambientE(hit.n, tq);
        if (spot && laserOn) {                       // light scattered from the spot lands here (one bounce)
          const toQ = sub(hit.p, spot.p), dq = len(toQ);
          if (dq > 2) {
            const wq = mul(toQ, 1 / dq), cosOut = dot(wq, spot.n), cosIn = -dot(wq, hit.n);
            if (cosOut > 0 && cosIn > 0 && !intersect(scene, spot.p, wq, dq - 0.5)) {
              const Iint = P.laserP * brdf(spot.mat, spot.n, mul(spot.ld, -1), wq) * cosOut;   // W/sr
              const E2 = Iint * cosIn / (dq * dq) * 1e6;                                     // W/m^2
              Lr += brdf(mat, hit.n, mul(wq, -1), mul(dir, -1)) * E2 * filt.tLaser * frac;
            }
          }
        }
      }
      const Wpix = Lr * k0 * cos4 * dtSub * ambMul * (P.cylLens ? P.cylAmb : 1) * (WIN ? 0.92 : 1);
      for (let j = i; j < Math.min(i + step, hi + 1); j++) E[j] += Wpix;
    }
  }

  // CCD + AFE + ADC: energy per pixel (J) -> ADC codes
  function readout(E, tInt) {
    const Apix = S.pitch * S.pixH * 1e-2;                // cm^2
    const codes = new Uint16Array(S.nPix), volts = new Float32Array(S.nPix);
    const darkScale = (tInt / S.darkRefS) * Math.pow(2, (P.tempC - 25) / 7);
    const full = (1 << P.adcBits) - 1, cg = S.vsat / S.fullWell;
    let over = 0;
    const rr = Math.ceil(P.roiMM / S.pitch) + 6, r0 = P.roiReadout ? Math.max(0, S.i0 - rr) : 0, r1 = P.roiReadout ? Math.min(S.nPix, S.i0 + rr + 1) : S.nPix;
    for (let i = r0; i < r1; i++) {
      const H = E[i] * 1e6 / Apix;                       // uJ/cm^2
      let vs = S.Re * H * prnu[i] + over; over = 0;
      vs += S.darkV * darkScale + dsnu[i] * darkScale;
      const ne = Math.max(0, vs / cg);
      vs += Math.sqrt(ne) * cg * R.n() + S.readNoise * R.n();
      if (vs > S.vsat) { if (S.bloom) over = 0.5 * (vs - S.vsat); vs = S.vsat; }
      volts[i] = vs;
    }
    if (S.bloom) for (let i = S.nPix - 2; i >= 0; i--) if (volts[i + 1] >= S.vsat && volts[i] < S.vsat) volts[i] = Math.min(S.vsat, volts[i] + 0.3 * S.vsat * 0.2);
    for (let i = r0; i < r1; i++) {
      let a = volts[i] * S.afeGain / P.adcVref * full + 40;          // AFE: gain + 40-code offset
      a += P.adcNoiseLSB * R.n();
      if (P.adcDNL) { const r = a % 512; if (r > 509.5 && r < 512) a += 4; }   // RP2040 ADC: missing-code steps near 512*k
      codes[i] = Math.max(0, Math.min(full, Math.round(a)));
    }
    return { codes, volts };
  }

  const satCode = Math.min((1 << P.adcBits) - 2, Math.round(S.vsat * S.afeGain / P.adcVref * ((1 << P.adcBits) - 1) + 40) - 6);
  // firmware: find the dot, return (pixel, quality, flags)
  function findDot(on, off) {
    const roi = Math.ceil(P.roiMM / S.pitch);
    let lo = Math.max(2, S.i0 - roi), hi = Math.min(S.nPix - 3, S.i0 + roi);
    if (gatePix) { if (gatePix.nearHigh) hi = Math.min(hi, Math.floor(gatePix.i)); else lo = Math.max(lo, Math.ceil(gatePix.i)); }
    if (hi - lo < 8) return { peak: 0, thr: 0, mad: 0, lo, hi: Math.max(hi, lo), diff: new Float32Array(1), base: 0, ok: false };
    const n = hi - lo + 1, d = new Float32Array(n);
    for (let k = 0; k < n; k++) { const i = lo + k; d[k] = (on[i - 1] + 2 * on[i] + on[i + 1]) / 4 - (off ? (off[i - 1] + 2 * off[i] + off[i + 1]) / 4 : 0); }
    const sorted = Float32Array.from(d).sort(), med = sorted[n >> 1];          // typed-array sort: numeric, same result, much faster
    const dev = new Float32Array(n); for (let k = 0; k < n; k++) dev[k] = Math.abs(d[k] - med);
    const mad = dev.sort()[n >> 1] * 1.4826 + 0.5;
    let pk = 0, pv = -1e9;
    for (let k = 0; k < n; k++) if (d[k] - med > pv) { pv = d[k] - med; pk = k; }
    const thr = Math.max(8 * mad, 20);
    const res = { peak: pv, thr, mad, lo, hi, diff: d, base: med, ok: false };
    if (pv < thr) return res;
    const cut = med + 0.3 * pv;
    let a = pk, b = pk;
    while (a > 0 && d[a - 1] > cut) a--; while (b < n - 1 && d[b + 1] > cut) b++;
    let sw = 0, sx = 0;
    for (let k = a; k <= b; k++) { const wv = d[k] - cut; sw += wv; sx += wv * k; }
    res.pix = lo + sx / sw; res.width = b - a + 1; res.ok = true;
    let sat = false; for (let i = lo + a - 2; i <= lo + b + 2; i++) if (on[i] >= satCode) sat = true;
    res.sat = sat;
    let second = 0; for (let k = 0; k < n; k++) if ((k < a - 6 || k > b + 6) && d[k] - med > second) second = d[k] - med;
    res.multi = second > 0.35 * pv;
    return res;
  }
  // pixel of a module-frame point (chief ray, optionally through the window)
  function pixOf(g, pt, withWin) {
    const v = 1 / (1 / g.f - 1 / g.focus), Wm = WIN && Object.assign({}, WIN, { z0: WIN.z0 - P.mount[2], z1: WIN.z1 - P.mount[2] });
    const q = withWin && WIN ? winApparent(pt, g.lensC, [0, 0, 0], Wm).p : pt;
    const rel = sub(q, g.lensC), za = dot(rel, g.camAxis);
    return S.i0 + (-v * dot(rel, g.camY) / za + (g.sensorShift || 0)) / S.pitch;
  }
  function laserAtRadius(g, r) {          // point on the laser line r mm from the spin axis (module frame)
    const o = g.laserO, d = norm(g.laserDir), t = cylHit(o, d, [0, 0, 0], r, true); return t === null ? null : add(o, mul(d, t));
  }
  let gatePix = null, calLUT = null;
  function buildWindowCal() {
    gatePix = null; calLUT = null; if (!WIN) return;
    const pn = laserAtRadius(G0, WIN.gate), pf = laserAtRadius(G0, 2000);
    if (pn && pf) { const iN = pixOf(G0, pn, false), iF = pixOf(G0, pf, false); gatePix = { i: iN, nearHigh: iN > iF }; }   // near ranges sit at the high-pixel end when iN > iF
    if (!P.calibrated) return;
    // jig calibration WITH the ring fitted: targets along the real (refracted) beam, pixel -> true point table
    const Wm = Object.assign({}, WIN, { z0: WIN.z0 - P.mount[2], z1: WIN.z1 - P.mount[2] });
    let o = G.laserO, d = norm(G.laserDir); const tr = traceShell(o, d, Wm, [0, 0, 0], true); if (tr && tr.T > 0) { o = tr.p; d = tr.d; }
    const rows = [];
    for (let t = 2; t < 3000; t *= 1.01) { const p = add(o, mul(d, t)); rows.push([pixOf(G, p, true), p, len(sub(p, G.laserO))]); }
    rows.sort((a, b) => a[0] - b[0]); calLUT = rows;
  }
  // pixel -> point on the (nominal or calibrated) laser line, in the module frame
  function pixToPoint(pix) {
    if (calLUT) {
      let a = 0, b = calLUT.length - 1; if (pix <= calLUT[a][0] || pix >= calLUT[b][0]) return null;
      while (b - a > 1) { const m = (a + b) >> 1; if (calLUT[m][0] <= pix) a = m; else b = m; }
      const [ia, pa, ta] = calLUT[a], [ib, pb, tb] = calLUT[b], f = (pix - ia) / (ib - ia);
      return { p: add(pa, mul(sub(pb, pa), f)), t: ta + (tb - ta) * f };
    }
    const g = P.calibrated ? G : G0;
    const v = 1 / (1 / g.f - 1 / g.focus);
    const u = (pix - S.i0) * S.pitch - (P.calibrated ? g.sensorShift : 0);
    const C = g.lensC, ps = add(add(C, mul(g.camAxis, -v)), mul(g.camY, u)), dir = norm(sub(C, ps));
    const L0 = g.laserO, Ld = norm(g.laserDir);
    // closest approach of the view ray (C + s dir) and the laser line (L0 + t Ld), in the plane
    const w0 = sub(C, L0), a = dot(dir, dir), b = dot(dir, Ld), c = dot(Ld, Ld), dd = dot(dir, w0), e = dot(Ld, w0);
    const den = a * c - b * b; if (Math.abs(den) < 1e-12) return null;
    const tl = (a * e - b * dd) / den;
    return { p: add(L0, mul(Ld, tl)), t: tl };
  }

  // ---------------- run the simulation forward to time tEnd (s)
  buildWindowCal();
  const DT = P.dtMech;
  let lastFrame = null;
  function processOn(ctx, off, onPoint) {
    const { frame, info = { spot: ctx.spot }, tMid, thMidTrue } = ctx;
    const dres = findDot(ctx.codes, off);
    frame.det = dres; frame.laserFrac = ctx.frac; frame.off = off; fw.lastOn = frame;
    if (P.autoExposure) {                  // laser pulse width inside the frame: aim the dot peak at aeTarget of full scale
      const room = satCode - 40 - (dres.base || 0);
      if (dres.ok && dres.sat) fw.laserFrac *= 0.3;
      else if (dres.ok) fw.laserFrac *= Math.min(4, Math.max(0.25, P.aeTarget * room / Math.max(dres.peak, 1)));
      else fw.laserFrac *= 2;
      fw.laserFrac = Math.min(1, Math.max(2e-4, fw.laserFrac));
    }
    mech.thmAt = () => ctx.thmMid;
    const thFw = firmwareAngle(tMid, thMidTrue);
    const st = fw.stats; if (thFw !== null) st.n++;     // before the angle is known (start-up) frames are not counted
    // phantom checks. (1) a dot hidden from the lens leaves only dim, wide light: compare the width with the blur the
    // lens must give at the range this pixel implies. (2) the dot must stand clear of the room light there (flicker residue).
    if (dres.ok) {
      const pq = pixToPoint(dres.pix);
      if (pq) {
        const g0 = G0, v0 = 1 / (1 / g0.f - 1 / g0.focus), za = dot(sub(pq.p, g0.lensC), g0.camAxis);
        const vo = 1 / (1 / g0.f - 1 / Math.max(za, g0.f * 1.5)), expW = geo.lensD * Math.abs(v0 - vo) / vo / S.pitch + 6;
        const room = satCode - 40 - (dres.base || 0);
        const amb = off ? Math.max(0, off[Math.round(dres.pix)] - 40) : 0;
        dres.phantom = (dres.width > 2 * expW + 8 && dres.peak < 0.35 * P.aeTarget * room) || dres.peak < 0.3 * amb || dres.peak < P.minPeak;
      }
    }
    if (dres.ok && (dres.sat || dres.multi || dres.phantom)) {
      if (dres.sat) st.satDrop = (st.satDrop || 0) + 1; else if (dres.multi) st.multiDrop = (st.multiDrop || 0) + 1; else st.phantomDrop = (st.phantomDrop || 0) + 1; }
    if (dres.ok && thFw !== null && !(P.rejectFlagged && (dres.sat || dres.multi || dres.phantom))) {
      const pp = pixToPoint(dres.pix);
      if (pp && pp.t > 0 && pp.t < 4000) {
        const em = ctx.em, Hfw = headToWorld(thFw, em, ctx.yawEst, 0);      // firmware assumes the robot is level
        const pw = Hfw.pt(pp.p);
        if (P.robotBody) {                        // the firmware knows its own body: drop points that land on it
          const yy = ctx.yawEst * D2R, dx = pw[0] - em[0], dy = pw[1] - em[1];
          const rx = Math.cos(yy) * dx + Math.sin(yy) * dy, ry = -Math.sin(yy) * dx + Math.cos(yy) * dy;
          for (const bp of bodyParts()) {
            const inZ = pw[2] >= bp.z0 - 5 && pw[2] <= bp.z1 + 5;
            const hit = bp.cyl ? Math.hypot(rx - bp.cx, ry - bp.cy) < bp.r + 15 : Math.abs(rx - bp.cx) < bp.hx + 15 && Math.abs(ry - bp.cy) < bp.hy + 15;
            if (inZ && hit) { st.selfDrop = (st.selfDrop || 0) + 1; return; }
          }
        }
        if (ctx.layer === -1) { st.liftDrop = (st.liftDrop || 0) + 1; return; }    // lift moving and not scanning-while-lifting
        const pt = { layer: ctx.layer, beamH: ctx.beamH, x: pw[0], y: pw[1], z: pw[2], ox: em[0], oy: em[1], range: pp.t, width: dres.width, frac: ctx.frac, q: dres.peak, sat: dres.sat, multi: dres.multi, pix: dres.pix, t: tMid };
        if (info.spot) {
          const tr = info.spot.p; pt.true = tr;
          pt.err = surfaceDist(scene, pw[0], pw[1], pw[2]);          // how far the point is from any real surface
          pt.rangeErr = pp.t - info.spot.d; st.errSum2 += pt.err * pt.err; st.errMax = Math.max(st.errMax, pt.err);
          st.rangeErrs.push(pt.rangeErr); if (st.rangeErrs.length > 2000) st.rangeErrs.shift();
        }
        st.angErr2 += Math.pow(((thFw - thMidTrue) % TAU + 3 * Math.PI) % TAU - Math.PI, 2);
        st.ok++; if (dres.sat) st.sat++; if (dres.multi) st.multi++;
        fw.points.push(pt); if (fw.points.length > 4000) fw.points.shift();
        if (!dres.multi && (!lift.on || ctx.beamH === Math.max(...P.layers))) own.add(em[0], em[1], pw[0], pw[1]);
        if (onPoint) onPoint(pt);
      }
    }
  }
  function advance(tEnd, onPoint) {
    const ft = frameTiming();
    while (t < tEnd) {
      // one CCD frame: integrate, then read out
      updatePose(t); updateLift(ft.tFrame); updatePitch(ft.tFrame);
      const tf0 = t, tf1 = t + ft.tFrame, laserOn = P.pattern === 'on' || (P.pattern === 'onoff' ? fw.frameIdx % 2 === 0 : fw.frameIdx % 4 !== 3);
      const E = new Float64Array(S.nPix), info = {};
      const ns = P.subSamples, dtSub = ft.tInt / ns;
      const thStart = mech.thh, thmStart = mech.thm;
      for (let k = 0; k < ns; k++) {
        const tk = tf0 + (k + 0.5) * ft.tFrame / ns;
        while (t < tk) { stepMech(Math.min(DT, tk - t)); t = Math.min(tk, t + DT); }
        renderSub(E, tk, dtSub, laserOn, info, fw.laserFrac, P.ambOnce ? (k === 0 ? ns : 0) : 1);
      }
      while (t < tf1) { stepMech(Math.min(DT, tf1 - t)); t = Math.min(tf1, t + DT); }
      const rd = readout(E, ft.tInt);
      const frame = { t0: tf0, t1: tf1, laserOn, codes: rd.codes, spot: info.spot, thStart, thEnd: mech.thh };
      if (!laserOn) {
        // flicker-safe subtraction: each laser-on frame waits for the next dark frame and uses the time-weighted
        // mix of the dark frames before and after it (the room light changes at 100 Hz between frames)
        const prev = fw.lastOff, prevT = fw.lastOffT, cur = rd.codes, curT = (tf0 + tf1) / 2;
        for (const ctx of fw.pending) {
          let off = cur;
          if (prev) { const w = (ctx.tMid - prevT) / (curT - prevT), mix = new Float32Array(S.nPix);
            for (let i = 0; i < S.nPix; i++) mix[i] = prev[i] * (1 - w) + cur[i] * w; off = mix; }
          processOn(ctx, off, onPoint);
        }
        fw.pending.length = 0; fw.lastOff = cur; fw.lastOffT = curT;
      } else {
        const ctx = { frame, codes: rd.codes, spot: info.spot, tMid: (tf0 + tf1) / 2, thMidTrue: (thStart + mech.thh) / 2,
                      thmMid: (thmStart + mech.thm) / 2, em: estMount(), yawEst: P.mountYaw + odo.eyaw, frac: fw.laserFrac,
                      layer: !lift.on ? 0 : lift.settled ? lift.idx : P.scanWhileLifting ? nearLayer(lift.h) : -1, beamH: lift.on ? lift.h : null };
        if (P.pattern === 'on') processOn(ctx, null, onPoint); else fw.pending.push(ctx);
      }
      fw.frameIdx++; fw.frames++;
      lastFrame = frame;
    }
    return lastFrame;
  }

  return {
    P, G, G0, S, mech, fw, get t() { return t; }, get scene() { return scene; }, frameTiming, advance, findDot, pixToPoint,
    lastFrame: () => lastFrame, lastOn: () => fw.lastOn || null, headToWorld, odo, poseAt, estMount, pitch: () => body6.pitch, body: () => bodyObjs, bodyParts, lift, man, explore: ex, ownMap: own,
    setScene(kind, o) { P.scene = kind; P.sceneOpts = o || {}; scene = makeScene(kind, P.sceneOpts); fw.stats = newStats(); fw.points.length = 0; },
    setTol(tol) { P.tol = tol; G = buildGeo(tol); this.G = G; fw.stats = newStats(); },
    // ---- floor sensors at the current pose (robot frame sensors -> world). def = robot.sensors. ASSUMED part constants marked.
    floorSensors(def) {
      const y = P.mountYaw * D2R, c = Math.cos(y), sn = Math.sin(y), W = (u, v) => [P.mount[0] + c * u - sn * v, P.mount[1] + sn * u + c * v];
      const lux = (P.lux ?? LIGHTS[P.light].lux), shade = def.shade ?? 0.04;           // under the robot only ~4 % of the room light reaches the floor (ASSUMED)
      const qre = (def.qre || []).map(q => {               // QRE1113GR, IR LED pulsed 20 mA, 4.7k load, 12-bit ADC; code = reflected IR
        const [x, yy] = W(q.x, q.y), sp = floorSpot(scene, x, yy, 0.55 * q.h + 0.5);
        const geom = Math.pow(3.0 / q.h, 2) / (1 + Math.pow(q.h / 6, 2));                 // ASSUMED fall-off, 1 at 3 mm
        const on = 3300 * sp[3] * geom, amb = lux * shade * 0.02 * sp[3];                   // ADC codes
        const adc = v => Math.max(0, Math.min(4095, v + 30 + 3 * R.n()));
        return { code: Math.round(adc(on + amb) - adc(amb) + 30), truth: floorAt(scene, x, yy), xy: [x, yy] };
      });
      const tcs = (def.tcs || []).map(t => {               // TCS34725: gain 4x, 24 ms (10 cycles -> max 10240 counts), white LED pulsed on/off
        const [x, yy] = W(t.x, t.y), sp = floorSpot(scene, x, yy, 0.45 * t.h + 1.0);
        const geom = Math.pow(4.0 / t.h, 2) / (1 + Math.pow(t.h / 8, 2));
        const LED = [0.62, 1.0, 0.92], AMB = [1.0, 1.0, 0.75], k = 5200 * geom, ka = lux * shade * 0.9;
        const ch = i => sp[i] * (k * LED[i] + ka * AMB[i]), am = i => sp[i] * ka * AMB[i];
        const cnt = v => Math.max(0, Math.min(10240, v + 4 + Math.sqrt(Math.max(v, 1)) * 0.4 * R.n()));
        const raw = [0, 1, 2].map(i => cnt(ch(i)) - cnt(am(i)));
        const C = cnt(ch(0) + ch(1) + ch(2)) - cnt(am(0) + am(1) + am(2));
        return { rgbc: [...raw, C].map(v => Math.round(Math.max(0, v))), truth: floorAt(scene, x, yy), xy: [x, yy] };
      });
      return { qre, tcs };
    },
    robotPen: (x, y, yaw) => robotPen(x ?? P.mount[0], y ?? P.mount[1], yaw ?? P.mountYaw),
    setPose(x, y, yawDeg) { P.mount[0] = x; P.mount[1] = y; P.mountYaw = yawDeg; man.x = x; man.y = y; man.yaw = yawDeg; man.t = null; placeBody(); },
    setLaserZ(dz) { P.tol = Object.assign({}, P.tol, { laserZ: dz }); G = buildGeo(P.tol); this.G = G; buildWindowCal(); },   // move the laser without resetting the stats
    resetStats() { fw.stats = newStats(); fw.points.length = 0; },
    stats() { const s = fw.stats, re = s.rangeErrs; const mean = re.length ? re.reduce((a, b) => a + b, 0) / re.length : 0;
      const sd = re.length ? Math.sqrt(re.reduce((a, b) => a + (b - mean) ** 2, 0) / re.length) : 0;
      return { frames: fw.frames, attempts: s.n, points: s.ok, dropout: s.n ? 1 - s.ok / s.n : 0, sat: s.satDrop || 0, multi: s.multiDrop || 0, phantom: s.phantomDrop || 0,
        rmsErr: s.ok ? Math.sqrt(s.errSum2 / s.ok) : 0, maxErr: s.errMax, rangeBias: mean, rangeSD: sd,
        angErrDeg: s.ok ? Math.sqrt(s.angErr2 / s.ok) / D2R : 0 }; },
  };
}

const API = { create, createMapper, insideScene, surfaceDist, makeScene, intersect, CALIB_STATIONS, CAL, floorAt, floorSpot, SENSORS, LASERS, FILTERS, LIGHTS, MATERIALS, MOTORS, BELTS, DRIVES: BELTS, ANGLE_SOURCES };
if (typeof module !== 'undefined' && module.exports) module.exports = API; else { root.LidarPhysics = API; root.SimEngine = API; }
})(typeof window !== 'undefined' ? window : globalThis);
