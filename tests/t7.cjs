const R = require('@dimforge/rapier3d-compat');
const { createSim, stepSim } = require('./core.js');
const B = { g: 1.62, angle: 0, dt: 1/240, iters: 8, mass: 0.6, r: 0.025, base: 0.065, track: 0.13, wheelW: 0.018,
  tauS: 0.06, rpm: 150, Is: 0.6, I0: 0.05, Iel: 0.08, U: 7.4, duty: 1, Ig: 1e-4, ramp: 1.5, settle: 0.5, rocks: 0, soil:{mu:.84,c0:.03,z1:.0,k:0}, goal: 0.5 };
(async () => { await R.init();
 for (const g of [9.81, 1.62]) {
 const S=createSim(R,{...B,g});
 for(let i=0;i<480;i++){ stepSim(S,false); if(i%120==119) console.log('g',g,'t',S.t.toFixed(2),'wheel y',S.wheels.map(w=>(w.b.translation().y*1000).toFixed(2)).join(','),'Nf',S.wheels.map(w=>w.Nf.toFixed(2)).join(','),'body y',(S.body.translation().y*1000).toFixed(1),'pitch',S.tel.pitch.toFixed(1)); }
 }
})();
