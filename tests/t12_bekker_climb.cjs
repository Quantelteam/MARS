const R = require('@dimforge/rapier3d-compat');
const { runTrial } = require('../core.js');
// Papaya Pathfinder Mini geometry from CAD (mass/rpm = estimates)
const B = { g: 3.71, angle: 0, dt: 1/240, iters: 8, mass: 0.45, r: 0.027, baseF: 0.08, baseR: 0.06, track: 0.175, wheelW: 0.025,
  pivH: 0.066, bogH: 0.040, rockX: 0.0195, lug: 0.002,
  tauS: 0.06, rpm: 150, Is: 0.6, I0: 0.05, Iel: 0.08, U: 7.4, duty: 1, Ig: 1e-4, acc: 0.12, settle: 0.5, rocks: 0, goal: 1.0 };
const KS = 0.027/0.25;
const S = {
  M90:   { bk: { kc: 572.1e3, kp: 4915.3e3, n: 1.3, c: 2000, phi: 35, K: 0.0254, ks: 1, kScale: KS } },
  lunar: { bk: { kc: 1.4e3, kp: 820e3, n: 1, c: 170, phi: 35, K: 0.0178, ks: 1, kScale: KS } },
  sand:  { bk: { kc: 0.99e3, kp: 1528.43e3, n: 1.1, c: 1040, phi: 28, K: 0.015, ks: 1, kScale: KS } },
  loose: { bk: { kc: 25, kp: 0.05e6, n: 0.6, c: 25, phi: 28, K: 0.0254, ks: 1.5, kScale: KS } },
};
(async () => { await R.init();
 for (const [n, g] of [['M90', 3.71], ['lunar', 1.62], ['sand', 9.81], ['loose', 3.71]]) {
   const row = []; for (const a of [0, 4, 8, 12, 16, 20]) { const r = runTrial(R, { ...B, g, soil: S[n], angle: a }, 20);
     row.push(a + ':' + (r.ok ? '' : 'X') + Math.round(r.slip * 100) + '%/' + (r.zMax * 1000).toFixed(1) + 'mm v' + r.v.toFixed(2)); }
   console.log(n.padEnd(6), row.join('  '));
 }
})();
