const R = require('@dimforge/rapier3d-compat');
const { runTrial, THEORY } = require('./core.js');
const B = { g: 9.81, angle: 0, dt: 1/240, iters: 8, mu: 0.55, c: 0.08, mass: 0.6, r: 0.025, base: 0.065, track: 0.13, wheelW: 0.018,
  tauS: 0.06, rpm: 150, Is: 0.6, I0: 0.05, Iel: 0.08, U: 7.4, duty: 1, Ig: 1e-4, acc: 0.12, settle: 0.5, diffK: 8, diffD: 0.08, rocks: 0, rockH: 0.012, rockGap: 0.25, goal: 0.5 };
(async () => { await R.init();
 const lim = P => { let best=-1; for (let a=0;a<=30;a+=1){ const r=runTrial(R,{...P,angle:a},5); if(r.ok) best=a; else if(a>best+2) break;} return best; };
 for (const [n,m] of [['base',{}],['iters16',{iters:16}],['dt480',{dt:1/480}],['diffK20',{diffK:20,diffD:0.15}]]) {
   const out=[]; for (const s of [{mu:0.30,c:0.03},{mu:0.55,c:0.08},{mu:0.62,c:0.22}]) { const P={...B,...m,...s}; out.push(lim(P)+'/'+THEORY(P).traction.toFixed(1)); }
   const f=runTrial(R,{...B,...m},3); console.log(n.padEnd(12), out.join('  '), 'flat slip', f.slip.toFixed(2));
 }})();
