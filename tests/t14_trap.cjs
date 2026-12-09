const R = require('@dimforge/rapier3d-compat');
const { runTrial } = require('../core.js');
const B = { g: 3.71, dt: 1/240, iters: 8, mass: 0.45, r: 0.027, baseF: 0.08, baseR: 0.06, track: 0.175, wheelW: 0.025, pivH: 0.040, bogH: 0.040, rockX: 0.0195, lug: 0.002,
  tauS: 0.06, rpm: 150, Is: 0.6, I0: 0.05, Iel: 0.08, U: 7.4, duty: 1, Ig: 1e-4, acc: 0.12, settle: 0.5, rocks: 0, goal: 1.2 };
const KS = 0.027 / 0.25, M90 = { bk: { kc: 572.1e3, kp: 4915.3e3, n: 1.3, c: 2000, phi: 35, K: 0.0254, ks: 1, kScale: KS } }, LOOSE = { bk: { kc: 25, kp: 0.05e6, n: 0.6, c: 25, phi: 28, K: 0.0254, ks: 1.5, kScale: KS } };
(async () => { await R.init();
 for (const a of [0, 5, 10]) { const r = runTrial(R, { ...B, angle: a, soil: M90, trap: { x1: 0.4, x2: 0.9, soil: LOOSE } }, 25); console.log('trap', a, r.ok ? 'OK' : 'STUCK', 'x', r.dist.toFixed(2), 'slip', Math.round(r.slip * 100) + '%', 'z', (r.zMax * 1000).toFixed(1)); }
 for (const a of [0, 10, 15, 18, 20, 22]) { const r = runTrial(R, { ...B, angle: a, soil: M90 }, 25); console.log('M90', a, r.ok ? 'OK' : 'FAIL', Math.round(r.slip * 100) + '%'); }
})();
