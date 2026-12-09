// Stress test: does the rover come apart? Measures how far every joint drifts from its anchor (mm)
// over a set of hard scenarios (big rocks, steep slopes, strong motors, low/high mass, coarse time steps).
const R = require('@dimforge/rapier3d-compat');
const core = require('../core.js'); const { createSim, stepSim } = core;
const B = { g: 3.71, mass: 0.45, r: 0.027, baseF: 0.08, baseR: 0.06, track: 0.175, wheelW: 0.025, pivH: 0.040, bogH: 0.040, rockX: 0.0195, lug: 0.002,
  tauS: 0.06, rpm: 150, Is: 0.6, I0: 0.05, Iel: 0.08, U: 7.4, duty: 1, Ig: 1e-4, acc: 0.12, settle: 0.5, iters: 8, dt: 1 / 240, rockH: 0.015, rockGap: 0.2, goal: 1.5, angle: 0 };
const KS = 0.108, M90 = { bk: { kc: 572.1e3, kp: 4915.3e3, n: 1.3, c: 2000, phi: 35, K: 0.0254, ks: 1, kScale: KS } }, LUN = { bk: { kc: 1.4e3, kp: 820e3, n: 1, c: 170, phi: 35, K: 0.0178, ks: 1, kScale: KS } },
  SAND = { bk: { kc: 0.99e3, kp: 1528.43e3, n: 1.1, c: 1040, phi: 28, K: 0.015, ks: 1, kScale: KS } }, LOOSE = { bk: { kc: 25, kp: 0.05e6, n: 0.6, c: 25, phi: 28, K: 0.0254, ks: 1.5, kScale: KS } },
  CARPET = { mu: 0.55, c0: 0.08, z1: 0, k: 0, s0: 0.03 }, RUBBER = { mu: 0.9, c0: 0.05, z1: 0, k: 0, s0: 0.02 };
const SC = [
  ['mars default', { soil: M90, rough: 0.03, ripple: 0.002, rocks: 6, angle: 5 }],
  ['mars big rocks 40mm', { soil: M90, rough: 0.03, ripple: 0.002, rocks: 6, rockH: 0.04, angle: 5 }],
  ['mars rocks 60mm', { soil: M90, rough: 0.03, rocks: 8, rockH: 0.06, rockGap: 0.15, angle: 0 }],
  ['moon rocks', { g: 1.62, soil: LUN, rough: 0.03, rocks: 8, angle: 5 }],
  ['moon loose 20°', { g: 1.62, soil: { bk: { ...LUN.bk, kp: 410e3, c: 50, phi: 30, ks: 2 } }, rough: 0.03, rocks: 4, angle: 20 }],
  ['earth sand fast', { g: 9.81, soil: SAND, rough: 0.025, ripple: 0.004, rpm: 400, tauS: 0.2, acc: 1, angle: 10 }],
  ['earth rubber 40°', { g: 9.81, soil: RUBBER, angle: 40, tauS: 0.3 }],
  ['earth carpet strong', { g: 9.81, soil: CARPET, tauS: 0.5, rpm: 600, acc: 3 }],
  ['trap loose', { soil: M90, trap: { x1: 0.4, x2: 0.9, soil: LOOSE }, rough: 0.02, ripple: 0.003, angle: 8 }],
  ['heavy 3kg rocks', { g: 9.81, mass: 3, soil: SAND, rough: 0.03, rocks: 6, rockH: 0.03, tauS: 0.5 }],
  ['light 0.2kg moon', { g: 1.62, mass: 0.2, soil: LUN, rough: 0.03, rocks: 8, rockH: 0.03 }],
  ['coarse 120Hz 2 iters', { soil: M90, rough: 0.03, rocks: 6, rockH: 0.03, dt: 1 / 120, iters: 2 }],
];
function pairs(S) {
  const L = [];
  const loc = (p, c) => { const pt = p.translation(), ct = c.translation(), q = p.rotation(), qi = { x: -q.x, y: -q.y, z: -q.z, w: q.w };
    return core.quatRotZ(qi, { x: ct.x - pt.x, y: ct.y - pt.y, z: ct.z - pt.z }); };
  for (const a of S.arms) { L.push(['rocker', S.body, a.rk]); L.push(['bogie', a.rk, a.bg]); }
  for (const w of S.wheels) L.push(['wheel ' + w.name, w.parent, w.b]);
  return L.map(([n, p, c]) => ({ n, p, c, o: loc(p, c) }));
}
function gap(J) { const pt = J.p.translation(), w = core.quatRotZ(J.p.rotation(), J.o), ct = J.c.translation();
  return Math.hypot(pt.x + w.x - ct.x, pt.y + w.y - ct.y, pt.z + w.z - ct.z); }
(async () => {
  await R.init();
  const only = process.argv[2];
  let worst = 0;
  for (const [name, o] of SC) {
    if (only && !name.includes(only)) continue;
    for (const seed of [1, 7, 19]) {
      const P = { ...B, ...o, seed, ...JSON.parse(process.env.OVR || '{}') }; const S = createSim(R, P); const J = pairs(S);
      let g = 0, gn = '', nan = false, tilt = 0, t0 = Date.now(), steps = 0;
      for (let i = 0; i < Math.round(10 / P.dt); i++) {
        const T = stepSim(S, S.t >= 0.5); steps++;
        for (const j of J) { const d = gap(j); if (!(d < 1e9)) nan = true; if (d > g) { g = d; gn = j.n; } }
        tilt = Math.max(tilt, Math.abs(T.pitch), Math.abs(T.roll));
        if (nan || T.x > P.goal || tilt > (+process.env.TILT || 55)) break;
      }
      worst = Math.max(worst, g);
      console.log(`${name.padEnd(22)} s${String(seed).padEnd(3)} gap ${(g * 1000).toFixed(1).padStart(6)} mm (${gn.padEnd(8)}) x ${S.tel.x.toFixed(2)} tilt ${tilt.toFixed(0).padStart(3)}° ${nan ? "NaN!" : ""} st${steps} ${(Date.now() - t0) / steps * 1000 | 0}µs/step`);
      S.free();
    }
  }
  console.log('WORST gap mm', (worst * 1000).toFixed(1));
})();
