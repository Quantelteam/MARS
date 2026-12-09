const R = require('@dimforge/rapier3d-compat');
const { runTrial } = require('./core.js');
const B = { g: 9.81, angle: 0, dt: 1/240, iters: 8, mass: 0.6, r: 0.025, base: 0.065, track: 0.13, wheelW: 0.018,
  tauS: 0.06, rpm: 150, Is: 0.6, I0: 0.05, Iel: 0.08, U: 7.4, duty: 1, Ig: 1e-4, acc: 0.12, settle: 0.5, rocks: 0, goal: 1.0 };
(async () => { await R.init();
 for (const [n,s,g] of [['tile',{mu:.30,c0:.03,z1:0,k:0,s0:.02},9.81],['carpet',{mu:.55,c0:.08,z1:0,k:0,s0:.03},9.81],['sand',{mu:.60,c0:.03,z1:.003,k:1.5,s0:.10},9.81],['marsDense',{mu:.66,c0:.03,z1:.0025,k:1,s0:.08},3.71],['marsDrift',{mu:.33,c0:.03,z1:.005,k:2,s0:.14},3.71],['moon',{mu:.84,c0:.03,z1:.006,k:1.5,s0:.08},1.62]]) {
   const row=[]; for (const a of [0,3,6,9,12,15,18,21,24,27]) { const r=runTrial(R,{...B,soil:s,g,angle:a},14); row.push(a+':'+(r.ok?'':'X')+Math.round(r.slip*100)+'%/'+(r.zMax*1000).toFixed(1)); }
   console.log(n.padEnd(10), row.join('  '));
 }})();
