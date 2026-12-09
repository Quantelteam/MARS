const R = require('@dimforge/rapier3d-compat');
const { runTrial, THEORY, createSim, stepSim } = require('./core.js');
const B = { g: 9.81, angle: 0, dt: 1/240, iters: 8, mass: 0.6, r: 0.025, base: 0.065, track: 0.13, wheelW: 0.018,
  tauS: 0.06, rpm: 150, Is: 0.6, I0: 0.05, Iel: 0.08, U: 7.4, duty: 1, Ig: 1e-4, acc: 0.12, settle: 0.5, rocks: 0, rockH: 0.012, rockGap: 0.25, goal: 0.5 };
const SO = {
  tile:{mu:.30,c0:.03,z1:0,k:0}, carpet:{mu:.55,c0:.08,z1:0,k:0}, sand:{mu:.60,c0:.03,z1:.003,k:2.5},
  marsDense:{mu:.66,c0:.03,z1:.0025,k:1.5}, marsDrift:{mu:.33,c0:.03,z1:.005,k:3}, troy:{mu:.40,c0:.03,z1:.010,k:4},
  moon:{mu:.84,c0:.03,z1:.006,k:2}, moonLoose:{mu:.62,c0:.03,z1:.012,k:3} };
(async () => { await R.init();
 // load check
 { const S=createSim(R,{...B,soil:SO.carpet,angle:10}); for(let i=0;i<200;i++) stepSim(S,false);
   const N=S.wheels.reduce((a,w)=>a+w.N,0); console.log('sum N',N.toFixed(3),'expected m g cos', (0.6*9.81*Math.cos(10*Math.PI/180)).toFixed(3), 'per wheel', S.wheels.map(w=>w.N.toFixed(2)).join(',')); }
 const lim = P => { let best=-1; for (let a=0;a<=40;a+=1){ const r=runTrial(R,{...P,angle:a},6); if(r.ok) best=a; else if(a>best+2) break;} return best; };
 for (const [n,s,g] of [['tile',SO.tile,9.81],['carpet',SO.carpet,9.81],['sand',SO.sand,9.81],['marsDense',SO.marsDense,3.71],['marsDrift',SO.marsDrift,3.71],['troy',SO.troy,3.71],['moon',SO.moon,1.62],['moonLoose',SO.moonLoose,1.62]]) {
   const P={...B,soil:s,g}; const th=THEORY({...P,angle:0}); console.log(n.padEnd(10),'g',g,'sim',lim(P),'theory',th.traction.toFixed(1),'c0eff',th.c.toFixed(3),'z mm',(th.z*1000).toFixed(2));
 }
 // trap scenario: Mars, 6 deg, dense then Troy sand from 0.3 to 0.9 m
 for (const a of [0,3,6,10]) { const P={...B,g:3.71,soil:SO.marsDense,trap:{x1:0.3,x2:0.9,soil:SO.troy},angle:a,goal:1.2}; const r=runTrial(R,P,25); console.log('trap',a,'deg',r.ok?'OK':'STUCK','x',r.dist.toFixed(2),'slip avg',r.slip.toFixed(2),'end',r.slipEnd.toFixed(2),'zmax mm',(r.zMax*1000).toFixed(1)); }
})();
