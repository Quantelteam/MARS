const R = require('@dimforge/rapier3d-compat');
const { createSim, stepSim } = require('./core.js');
const B = { g: 1.62, angle: 10, dt: 1/240, iters: 8, mass: 0.6, r: 0.025, base: 0.065, track: 0.13, wheelW: 0.018,
  tauS: 0.06, rpm: 150, Is: 0.6, I0: 0.05, Iel: 0.08, U: 7.4, duty: 1, Ig: 1e-4, ramp: 1.5, settle: 0.5, rocks: 0, soil:{mu:.84,c0:.03,z1:.006,k:2}, goal: 0.5 };
(async () => { await R.init();
 const S=createSim(R,{...B, ...JSON.parse(process.argv[2]||'{}')});
 for(let i=0;i<1440;i++){ const T=stepSim(S,S.t>=0.5); if(i%60==0) console.log(T.t.toFixed(2),'x',T.x.toFixed(3),'v',T.v.toFixed(3),'s',S.wheels.map(w=>w.s.toFixed(2)).join(','),'z',S.wheels.map(w=>(w.z*1000).toFixed(1)).join(','),'N',S.wheels.map(w=>w.N.toFixed(2)).join(','),'c',T.c.toFixed(2)); }
})();
