const R = require('@dimforge/rapier3d-compat'); const C = require('cannon-es');
const core = require('../core.js'); Object.assign(global, core); const { createSimCannonImpl } = require('../core_cannon.js'); core.setCannonFactory(createSimCannonImpl);
const { createSim, stepSim, runTrial } = core; const fs = require('fs');
const B = { g: 3.71, mass: 0.45, r: 0.027, baseF: 0.08, baseR: 0.06, track: 0.175, wheelW: 0.025, pivH: 0.040, bogH: 0.040, rockX: 0.0195, lug: 0.002,
  tauS: 0.06, rpm: 150, Is: 0.6, I0: 0.05, Iel: 0.08, U: 7.4, duty: 1, Ig: 1e-4, acc: 0.12, settle: 0.5, iters: 8, dt: 1/240, rockH: 0.015, rockGap: 0.2 };
const KS = 0.108, M90 = { bk: { kc: 572.1e3, kp: 4915.3e3, n: 1.3, c: 2000, phi: 35, K: 0.0254, ks: 1, kScale: KS } }, LUN = { bk: { kc: 1.4e3, kp: 820e3, n: 1, c: 170, phi: 35, K: 0.0178, ks: 1, kScale: KS } },
 SAND = { bk: { kc: 0.99e3, kp: 1528.43e3, n: 1.1, c: 1040, phi: 28, K: 0.015, ks: 1, kScale: KS } }, LOOSE = { bk: { kc: 25, kp: 0.05e6, n: 0.6, c: 25, phi: 28, K: 0.0254, ks: 1.5, kScale: KS } };
const mk = (eng, P) => eng === 'cannon' ? createSimCannonImpl(C, P) : createSim(R, P), Rr = eng => eng === 'cannon' ? C : R;
(async () => { await R.init(); const out = { sweep: [], rough: [], trap: [], cpu: {} };
 for (const eng of ['rapier', 'cannon']) {
  // 1. flat climb sweep, Mars M90 (same scenario as the Chrono comparison)
  let t0 = Date.now(), simT = 0;
  for (let a = 0; a <= 28; a += 2) { const r = runTrial(Rr(eng), { ...B, engine: eng, g: 3.71, soil: M90, angle: a, rough: 0, ripple: 0, rocks: 0, goal: 1.0 }, 20); simT += r.dist / Math.max(0.01, r.v) || 20; out.sweep.push({ eng, angle: a, ok: r.ok ? 1 : 0, slip: +(r.slip * 100).toFixed(1), zmax: +(r.zMax * 1000).toFixed(2) }); }
  out.cpu[eng] = { sweep_s: (Date.now() - t0) / 1000 };
  // 2. rough-terrain stability: 6 seeds × 3 planets (soil presets)
  t0 = Date.now();
  for (const [pl, soil, g, rough, ripple, rocks] of [['mars', M90, 3.71, 0.03, 0.002, 6], ['moon', LUN, 1.62, 0.03, 0, 8], ['earth', SAND, 9.81, 0.025, 0.004, 0]])
   for (const seed of [1, 3, 7, 11, 19, 23]) { const S = mk(eng, { ...B, g, soil, rough, ripple, rocks, seed, angle: 5, goal: 1.5 }); let rk = 0, tilt = 0, fell = 0, steps = 0;
    for (let i = 0; i < 240 * 12; i++) { const T = stepSim(S, S.t >= 0.5); steps++; rk = Math.max(rk, Math.abs(T.rockL), Math.abs(T.rockR)); tilt = Math.max(tilt, Math.abs(T.pitch), Math.abs(T.roll)); if (S.wheels.some(w => w.b.translation().y < -0.03)) fell = 1; if (T.x > 1.5 || tilt > 70) break; }
    out.rough.push({ eng, planet: pl, seed, x: +S.tel.x.toFixed(3), ok: S.tel.x >= 1.5 ? 1 : 0, rocker_max: +rk.toFixed(1), tilt_max: +tilt.toFixed(1), fell, sim_s: +(steps / 240).toFixed(2) }); S.free(); }
  out.cpu[eng].rough_s = (Date.now() - t0) / 1000;
  out.cpu[eng].rough_sim_s = out.rough.filter(r => r.eng === eng).reduce((a, r) => a + r.sim_s, 0);
  // 3. trap
  for (const a of [0, 5, 8]) { const r = runTrial(Rr(eng), { ...B, engine: eng, g: 3.71, angle: a, soil: M90, trap: { x1: 0.4, x2: 0.9, soil: LOOSE }, rough: 0.02, ripple: 0.003, rocks: 0, seed: 7, goal: 1.2 }, 25); out.trap.push({ eng, angle: a, ok: r.ok ? 1 : 0, dist: +r.dist.toFixed(2), slip: +(r.slip * 100).toFixed(0), zmax: +(r.zMax * 1000).toFixed(1) }); }
  console.error(eng, 'done', JSON.stringify(out.cpu[eng]));
 }
 fs.writeFileSync('/tmp/engine_compare.json', JSON.stringify(out, null, 1));
 const p = (rows, f) => rows.map(f).join('  ');
 for (const eng of ['rapier', 'cannon']) {
  console.log('\n==', eng);
  console.log('sweep', p(out.sweep.filter(r => r.eng === eng), r => `${r.angle}:${r.ok ? '' : 'X'}${r.slip}%`));
  console.log('rough', p(out.rough.filter(r => r.eng === eng), r => `${r.planet[0]}${r.seed}:${r.ok ? 'OK' : 'x' + r.x}${r.fell ? 'F' : ''} rk${r.rocker_max} t${r.tilt_max}`));
  console.log('trap', p(out.trap.filter(r => r.eng === eng), r => `${r.angle}:${r.ok ? 'OK' : 'STUCK'} ${r.dist}m ${r.slip}% ${r.zmax}mm`));
 }
})();
