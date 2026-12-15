// JS side of the cross-check: node tests/engine_check.js
const SE = require('../third_party/sim_engine/sim_engine.js'), RB = require('../third_party/sim_engine/robot_design5l.js'), G = RB.info;
for (const [scene, win, cal] of [['box', false, false], ['box', true, false], ['box', true, true], ['maze', true, true]]) {
  const E = SE.create(RB.geo, { scene, mount: [0, 0, G.baseZ], robotBody: true, customBody: G.foot, headR: G.win.ro + 1.6, casters: 2, ratio: 2.5, revPerS: 3.1, cylLens: true,
    window: win ? G.win : null, calibrated: cal, ambOnce: true, ambStep: 6, subSamples: 2, roiReadout: true, dtMech: 60e-6, clockHz: 4e6, adcRate: 3.6e6, tol: { laserZ: 72 - G.baseZ - G.optZ } });
  const t0 = Date.now(); while (E.t < 3) E.advance(E.t + 0.003, () => {}); const s = E.stats();
  console.log(`${scene.padEnd(5)} window ${(win ? 'on' : 'off').padEnd(3)} cal ${(cal ? 'yes' : 'no').padEnd(3)}: points ${String(s.points).padStart(5)}  rms ${s.rmsErr.toFixed(2).padStart(6)}  bias ${s.rangeBias.toFixed(2).padStart(7)}  drop ${(100 * s.dropout).toFixed(1).padStart(4)}%  head ${(E.mech.wh / 2 / Math.PI).toFixed(2)} rev/s  | ${((Date.now() - t0) / 3).toFixed(0).padStart(4)} ms per sim-s`);
}
