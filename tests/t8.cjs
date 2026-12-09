const R = require('@dimforge/rapier3d-compat');
const core = require('./core.js');
const B = { g: 1.62, angle: 0, dt: 1/240, iters: 8, mass: 0.6, r: 0.025, base: 0.065, track: 0.13, wheelW: 0.018,
  tauS: 0.06, rpm: 150, Is: 0.6, I0: 0.05, Iel: 0.08, U: 7.4, duty: 1, Ig: 1e-4, ramp: 1.5, settle: 0.5, rocks: 0, soil:{mu:.84,c0:.03,z1:.0,k:0}, goal: 0.5 };
(async () => { await R.init();
 for (const [n,m] of [['base',{}],['iters16',{iters:16}],['dt480',{dt:1/480}],['dt960',{dt:1/960}],['Ig.3',{Ig:3e-5}],['earth',{g:9.81}]]) {
  const S=core.createSim(R,{...B,...m}); let err=0,k=0, wsp=0;
  for(let i=0;i<Math.round(2/S.P.dt);i++){ core.stepSim(S,false); if(S.t>1){ for(const w of S.wheels){err+=Math.abs(w.b.translation().y-0.02484); wsp+=Math.abs(w.wr);} k+=6; } }
  console.log(n.padEnd(8),'mean hover mm',(err/k*1000).toFixed(3),'mean |w| rad/s',(wsp/k).toFixed(2));
 }})();
