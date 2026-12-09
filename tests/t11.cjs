const R = require('@dimforge/rapier3d-compat');
const { runTrial } = require('./core.js');
const B = { g: 3.71, angle: 0, dt: 1/240, iters: 8, mass: 0.6, r: 0.025, base: 0.065, track: 0.13, wheelW: 0.018,
  tauS: 0.06, rpm: 150, Is: 0.6, I0: 0.05, Iel: 0.08, U: 7.4, duty: 1, Ig: 1e-4, acc: 0.12, settle: 0.5, rocks: 0, goal: 1.0 };
(async () => { await R.init();
 for (const [n,s] of [['drift A',{mu:.36,c0:.03,z1:.004,k:1.5,s0:.12}],['drift B',{mu:.36,c0:.03,z1:.003,k:1.2,s0:.10}],['troy',{mu:.40,c0:.03,z1:.009,k:2.5,s0:.15}]]) {
   const row=[]; for (const a of [0,2,4,6,8,10]) { const r=runTrial(R,{...B,soil:s,angle:a},16); row.push(a+':'+(r.ok?'':'X')+Math.round(r.slip*100)+'%/'+(r.zMax*1000).toFixed(1)); }
   console.log(n.padEnd(8), row.join('  '));
 }
 const dense={mu:.66,c0:.03,z1:.0025,k:1,s0:.08}, troy={mu:.40,c0:.03,z1:.009,k:2.5,s0:.15};
 for (const a of [0,3,6,9]) { const r=runTrial(R,{...B,soil:dense,trap:{x1:0.3,x2:0.8,soil:troy},angle:a,goal:1.2},25); console.log('trap',a,r.ok?'OK':'STUCK','x',r.dist.toFixed(2),'slip',Math.round(r.slip*100)+'%','zmax',(r.zMax*1000).toFixed(1)); }
})();
