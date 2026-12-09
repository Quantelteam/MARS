const R = require('@dimforge/rapier3d-compat');
const { createSim, stepSim } = require('./core.js');
const B = { g: 1.62, angle: 10, dt: 1/240, iters: 8, mass: 0.6, r: 0.025, base: 0.065, track: 0.13, wheelW: 0.018,
  tauS: 0.06, rpm: 150, Is: 0.6, I0: 0.05, Iel: 0.08, U: 7.4, duty: 1, Ig: 1e-4, ramp: 1.5, settle: 0.5, rocks: 0, soil:{mu:.84,c0:.03,z1:.0,k:0}, goal: 0.5 };
(async () => { await R.init();
 const S=createSim(R,{...B, ...JSON.parse(process.argv[2]||'{}')});
 const bc = S.body.collider(0);
 for(let i=0;i<1200;i++){ const T=stepSim(S,S.t>=0.5); if(i%60==0){ let bodyN=0; S.world.contactPairsWith(bc,o=>S.world.contactPair(bc,o,m=>{for(let j=0;j<m.numContacts();j++) bodyN+=m.contactImpulse(j)/S.P.dt;}));
  console.log(T.t.toFixed(2),'x',T.x.toFixed(3),'v',T.v.toFixed(3),'pitch',T.pitch.toFixed(1),'rk',T.rockL.toFixed(1),T.rockR.toFixed(1),'bodyN',bodyN.toFixed(2),'Nf',S.wheels.map(w=>w.Nf.toFixed(2)).join(','),'wr',S.wheels.map(w=>w.wr.toFixed(1)).join(','),'tau',S.wheels.map(w=>w.tau.toFixed(3)).join(',')); } }
})();
