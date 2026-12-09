const R = require('@dimforge/rapier3d-compat');
const { createSim, stepSim, runTrial } = require('../core.js');
const B = { g: 3.71, mass: 0.45, r: 0.027, baseF: 0.08, baseR: 0.06, track: 0.175, wheelW: 0.025, pivH: 0.040, bogH: 0.040, rockX: 0.0195, lug: 0.002,
  tauS: 0.06, rpm: 150, Is: 0.6, I0: 0.05, Iel: 0.08, U: 7.4, duty: 1, Ig: 1e-4, acc: 0.12, settle: 0.5, goal: 1.5, rockH: 0.015, rockGap: 0.2, iters: 8, dt: 1/240 };
const KS = 0.108, M90 = { bk: { kc: 572.1e3, kp: 4915.3e3, n: 1.3, c: 2000, phi: 35, K: 0.0254, ks: 1, kScale: KS } }, LUN = { bk: { kc: 1.4e3, kp: 820e3, n: 1, c: 170, phi: 35, K: 0.0178, ks: 1, kScale: KS } },
 SAND = { bk: { kc: 0.99e3, kp: 1528.43e3, n: 1.1, c: 1040, phi: 28, K: 0.015, ks: 1, kScale: KS } }, LOOSE = { bk: { kc: 25, kp: 0.05e6, n: 0.6, c: 25, phi: 28, K: 0.0254, ks: 1.5, kScale: KS } };
(async () => { await R.init();
 for (const [name, soil, g, rough, ripple, rocks] of [['Mars M90', M90, 3.71, 0.03, 0.002, 6], ['Moon', LUN, 1.62, 0.03, 0, 8], ['Earth sand', SAND, 9.81, 0.025, 0.004, 0]]) {
  const res = []; let t0 = Date.now();
  for (const seed of [1, 3, 7, 11, 19, 23]) { const S = createSim(R, { ...B, g, soil, rough, ripple, rocks, seed, angle: 5 }); let rk = 0, pm = 0, rm = 0, bad = false;
   for (let i = 0; i < 240 * 12; i++) { const T = stepSim(S, S.t >= 0.5); rk = Math.max(rk, Math.abs(T.rockL), Math.abs(T.rockR)); pm = Math.max(pm, Math.abs(T.pitch)); rm = Math.max(rm, Math.abs(T.roll)); if (S.wheels.some(w => w.b.translation().y < -0.03)) bad = true; if (T.x > 1.5) break; }
   res.push(`s${seed}:${S.tel.x >= 1.5 ? 'OK' : 'x' + S.tel.x.toFixed(2)} rk${rk.toFixed(0)} p${pm.toFixed(0)} r${rm.toFixed(0)} z${(S.tel.z*1000).toFixed(1)}${bad ? ' FELL' : ''}`); S.world.free(); }
  console.log(name.padEnd(10), res.join(' | '), ((Date.now() - t0) / 1000).toFixed(0) + 's'); }
 for (const a of [0, 5, 8]) { const r = runTrial(R, { ...B, g: 3.71, angle: a, soil: M90, trap: { x1: 0.4, x2: 0.9, soil: LOOSE }, rough: 0.02, ripple: 0.003, rocks: 0, seed: 7, goal: 1.2 }, 25); console.log('trap', a, r.ok ? 'OK' : 'STUCK', r.dist.toFixed(2), Math.round(r.slip * 100) + '%', (r.zMax * 1000).toFixed(1) + 'mm'); }
 const row = []; for (const a of [0, 10, 16, 20, 22]) { const r = runTrial(R, { ...B, g: 3.71, seed: 7, rocks: 0, angle: a, soil: M90, rough: 0.03, ripple: 0.002, goal: 1.0 }, 20); row.push(a + ':' + (r.ok ? '' : 'X') + Math.round(r.slip * 100) + '%'); } console.log('climb M90 rough 30mm', row.join(' '));
})();
