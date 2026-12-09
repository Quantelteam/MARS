// ===== ROVER PHYSICS CORE v2 (Rapier) — shared by the page and the Node test =====
// Uphill = +x. The slope is made by tilting gravity: g = (-g sinθ, -g cosθ, 0),
// so distance along the slope is simply the x coordinate.
// Soil model (simplified, per wheel):
//   load N from the solver's contact impulses;  static sinkage z = z1·N (z1 = sinkage at 1 N);
//   slip-sinkage: a slipping wheel digs itself in, z → z·(1 + k·s);
//   rolling resistance of a sunk rigid wheel: c = c0 + tg(α/2),  cos α = 1 − z/r  (α = entry angle);
//   traction grows with slip (Janosi–Hanamoto): F ≤ μ·N·(1 − e^(−s/s0)), so a soft soil needs some slip to pull.
const SOIL_DEFAULT = { mu: 0.55, c0: 0.08, z1: 0, k: 0, s0: 0.02 };
function soilAt(P, x) { return P.trap && x >= P.trap.x1 && x <= P.trap.x2 ? P.trap.soil : P.soil; }
function sinkC(soil, z, r) { const a = Math.acos(Math.max(-1, 1 - Math.min(z, 0.7 * r) / r)); return soil.c0 + Math.tan(a / 2); }

function createSim(R, P) {
  const th = P.angle * Math.PI / 180;
  const g = P.g;
  P.soil = P.soil || SOIL_DEFAULT;
  const world = new R.World({ x: -g * Math.sin(th), y: -g * Math.cos(th), z: 0 });
  world.timestep = P.dt;
  world.numSolverIterations = P.iters;
  world.lengthUnit = 0.05;            // our objects are ~5 cm, not ~1 m: scale contact tolerances accordingly
  const ROVER = 0x00020001; // rover parts collide only with ground
  const groundGroups = (0x0001 << 16) | 0x0002;
  const MUL = R.CoefficientCombineRule.Multiply;

  // ground: slabs with the friction of their soil (wheel friction = 1, rule = multiply)
  const gb = world.createRigidBody(R.RigidBodyDesc.fixed());
  const segs = P.trap ? [[-12, P.trap.x1, P.soil], [P.trap.x1, P.trap.x2, P.trap.soil], [P.trap.x2, 28, P.soil]] : [[-12, 28, P.soil]];
  for (const [a, b, s] of segs) world.createCollider(R.ColliderDesc.cuboid((b - a) / 2, 0.05, 2).setTranslation((a + b) / 2, -0.05, 0)
    .setFriction(s.mu).setFrictionCombineRule(MUL).setCollisionGroups(groundGroups), gb);
  const rocks = [], rockH = new Set();
  let seed = P.seed || 7;
  const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  for (let i = 0; i < P.rocks; i++) {
    const x = 0.35 + i * (P.rockGap) + rnd() * 0.08, z = (rnd() - 0.5) * 0.18, h = P.rockH * (0.6 + 0.4 * rnd());
    const c = world.createCollider(R.ColliderDesc.ball(h).setTranslation(x, 0, z).setFriction(0.8)
      .setFrictionCombineRule(MUL).setCollisionGroups(groundGroups), gb);
    rocks.push({ x, z, h }); rockH.add(c.handle);
  }

  // geometry (m)
  const r = P.r, a = P.base, tr = P.track / 2, ww = P.wheelW;
  const mW = 0.015, mRock = 0.02, mBog = 0.015;
  const mBody = Math.max(0.05, P.mass - 6 * mW - 2 * mRock - 2 * mBog);
  const pivY = r + 0.035, bogY = r + 0.018;
  const y0 = 0.002;
  const dyn = (x, y, z, Iz) => {
    const d = R.RigidBodyDesc.dynamic().setTranslation(x, y + y0, z).setCanSleep(false).setLinearDamping(0).setAngularDamping(0);
    if (Iz) d.setAdditionalMassProperties(0, { x: 0, y: 0, z: 0 }, { x: Iz * 0.5, y: Iz * 0.5, z: Iz }, { x: 0, y: 0, z: 0, w: 1 });
    return world.createRigidBody(d);
  };

  const body = dyn(0.0, pivY + 0.01, 0);
  world.createCollider(R.ColliderDesc.cuboid(0.08, 0.02, 0.045).setMass(mBody).setCollisionGroups(ROVER), body);

  const wheels = [], arms = [];
  const qWheel = { x: Math.SQRT1_2, y: 0, z: 0, w: Math.SQRT1_2 }; // cylinder axis Y -> Z
  const names = ['ЛП', 'ЛС', 'ЛЗ', 'ПП', 'ПС', 'ПЗ'];
  function wheelAt(parent, pPos, x, y, z) {
    const w = dyn(x, y, z, P.Ig); // + reflected inertia of motor rotor through the gearbox
    const col = world.createCollider(R.ColliderDesc.cylinder(ww / 2, r).setRotation(qWheel).setMass(mW)
      .setFriction(1).setFrictionCombineRule(MUL).setCollisionGroups(ROVER), w);
    const jd = R.JointData.revolute({ x: x - pPos.x, y: y - pPos.y, z: z - pPos.z }, { x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 1 });
    world.createImpulseJoint(jd, parent, w, true);
    wheels.push({ b: w, col, parent, name: names[wheels.length], N: 0, Nf: 0, F: 0, Ff: 0, sf: 0, fac: 1, z: 0, s: 0, vx: 0, wr: 0, tau: 0, rock: false, c: 0, touch: false });
  }
  for (const side of [-1, 1]) {
    const z = side * tr;
    const rp = { x: 0.015, y: pivY, z };
    const rk = dyn(rp.x, rp.y, rp.z);
    world.createCollider(R.ColliderDesc.cuboid(0.04, 0.005, 0.004).setMass(mRock).setCollisionGroups(0x00040000), rk);
    const jr = R.JointData.revolute({ x: rp.x, y: rp.y - (pivY + 0.01), z }, { x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 1 });
    jr.limitsEnabled = true; jr.limits = [-0.6, 0.6];
    world.createImpulseJoint(jr, body, rk, true);
    const bp = { x: -a / 2, y: bogY, z };
    const bg = dyn(bp.x, bp.y, bp.z);
    world.createCollider(R.ColliderDesc.cuboid(0.035, 0.004, 0.004).setMass(mBog).setCollisionGroups(0x00040000), bg);
    const jb = R.JointData.revolute({ x: bp.x - rp.x, y: bp.y - rp.y, z: 0 }, { x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 1 });
    jb.limitsEnabled = true; jb.limits = [-0.7, 0.7];
    world.createImpulseJoint(jb, rk, bg, true);
    wheelAt(rk, rp, a, r, z);
    wheelAt(bg, bp, 0, r, z);
    wheelAt(bg, bp, -a, r, z);
    arms.push({ rk, bg, rp, bp, side });
  }
  // differential bar (as on Curiosity / Perseverance): a see-saw beam on top of the body turning about
  // the fore-aft X axis; vertical rods link its ends to forward levers on the rockers
  const NC = 0x00040000, lev = 0.03, hb = pivY + 0.045, rodL = hb - pivY, bx = 0.015 + lev;
  const bar = dyn(bx, hb, 0);
  world.createCollider(R.ColliderDesc.cuboid(0.004, 0.003, tr).setMass(0.006).setCollisionGroups(NC), bar);
  world.createImpulseJoint(R.JointData.revolute({ x: bx, y: hb - (pivY + 0.01), z: 0 }, { x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }), body, bar, true);
  const rods = [];
  for (const A of arms) {
    const z = A.side * tr;
    const rod = dyn(bx, pivY + rodL / 2, z);
    world.createCollider(R.ColliderDesc.cuboid(0.002, rodL / 2, 0.002).setMass(0.002).setCollisionGroups(NC), rod);
    world.createImpulseJoint(R.JointData.spherical({ x: 0, y: 0, z: z }, { x: 0, y: rodL / 2, z: 0 }), bar, rod, true);
    world.createImpulseJoint(R.JointData.spherical({ x: lev, y: 0, z: 0 }, { x: 0, y: -rodL / 2, z: 0 }), A.rk, rod, true);
    rods.push(rod);
  }
  const S = { world, body, wheels, arms, rocks, rockH, bar, rods, rodL, lev, P, th, t: 0, x0: null, E: 0, Eel: 0, Q: 0, Erol: 0,
    tel: { t: 0, x: 0, v: 0, w: 0, slip: 0, Pm: 0, Pel: 0, I: 0, tau: 0, pitch: 0, roll: 0, z: 0, c: 0 } };
  return S;
}

function quatRotZ(q, v) { // rotate v by quaternion q
  const { x, y, z, w } = q, ix = w * v.x + y * v.z - z * v.y, iy = w * v.y + z * v.x - x * v.z,
    iz = w * v.z + x * v.y - y * v.x, iw = -x * v.x - y * v.y - z * v.z;
  return { x: ix * w + iw * -x + iy * -z - iz * -y, y: iy * w + iw * -y + iz * -x - ix * -z, z: iz * w + iw * -z + ix * -y - iy * -x };
}
function relAngleZ(qa, qb) { // angle of b relative to a about z
  const c = { x: -qa.x, y: -qa.y, z: -qa.z, w: qa.w };
  const w = c.w * qb.w - c.x * qb.x - c.y * qb.y - c.z * qb.z;
  const z = c.w * qb.z + c.x * qb.y - c.y * qb.x + c.z * qb.w;
  return 2 * Math.atan2(z, w);
}

function stepSim(S, drive = true) {
  const { P, body, wheels, arms, world } = S;
  const q = body.rotation();
  const ax = quatRotZ(q, { x: 0, y: 0, z: 1 });
  body.resetForces(true); body.resetTorques(true);
  for (const w of wheels) { w.b.resetTorques(true); w.b.resetForces(true); }
  for (const a of arms) { a.rk.resetTorques(true); a.bg.resetTorques(true); }
  // drive: DC gear-motor characteristic per wheel  τ = d·τs − (τs/ω0)·ω,  I = I0 + (Is − I0)·τ/τs
  // soft start: the commanded speed d·v0 grows no faster than the acceleration limit P.acc (m/s²)
  const w0 = P.rpm * Math.PI / 30, ts = P.tauS, v0 = w0 * P.r;
  if (drive && S.tDrive === undefined) S.tDrive = S.t;
  const d = drive ? Math.min(P.duty, P.acc * (S.t - S.tDrive) / v0) : 0;
  let Pm = 0, wsum = 0, tsum = 0, Isum = 0, Prol = 0;
  for (const w of wheels) {
    const ww = w.b.angvel(), wp = w.parent.angvel();
    const wr = -((ww.x - wp.x) * ax.x + (ww.y - wp.y) * ax.y + (ww.z - wp.z) * ax.z); // forward = +
    let tau = d * ts - (ts / w0) * wr;
    if (!drive) tau = -Math.min(0.02, 0.4 * P.Ig / P.dt) * wr; // motor off: gearbox holds the wheel (gain kept below the explicit stability limit)
    tau = Math.max(-ts, Math.min(ts, tau));
    w.b.addTorque({ x: -ax.x * tau, y: -ax.y * tau, z: -ax.z * tau }, true);
    w.parent.addTorque({ x: ax.x * tau, y: ax.y * tau, z: ax.z * tau }, true);
    w.wr = wr; w.tau = tau;
    Pm += tau * wr; wsum += wr; tsum += tau;
    if (drive) Isum += P.I0 * d + (P.Is - P.I0) * Math.max(0, tau) / ts;
    // rolling resistance of this wheel from its load (previous step) and sinkage, against its motion
    const vx = w.b.linvel().x;
    const soil = soilAt(P, w.b.translation().x);
    w.c = w.rock ? 0.02 : sinkC(soil, w.z, P.r);
    // Coulomb-like resistance, clamped so one step never reverses the wheel's motion (stable explicit scheme)
    const Fr = Math.sign(vx) * Math.min(w.c * w.Nf, (P.mass / 6) * Math.abs(vx) / P.dt);
    w.b.addForce({ x: -Fr, y: 0, z: 0 }, true);
    Prol += Fr * vx;
  }
  const phL = relAngleZ(q, arms[0].rk.rotation()), phR = relAngleZ(q, arms[1].rk.rotation());
  world.step();
  S.t += P.dt;
  // contact forces, slip and sinkage of every wheel
  let zs = 0, cs = 0, nt = 0;
  for (const w of wheels) {
    let ni = 0, tx = 0, ty = 0, rock = false;
    world.contactPairsWith(w.col, other => {
      world.contactPair(w.col, other, m => {
        for (let i = 0; i < m.numContacts(); i++) { ni += m.contactImpulse(i); tx += m.contactTangentImpulseX(i); ty += m.contactTangentImpulseY(i); }
      });
      if (S.rockH.has(other.handle)) rock = true;
    });
    w.N = ni / P.dt; w.F = Math.hypot(tx, ty) / P.dt; w.rock = rock; w.touch = w.N > 0.01;
    w.Nf += (w.N - w.Nf) * Math.min(1, P.dt / 0.03); w.Ff += (w.F - w.Ff) * Math.min(1, P.dt / 0.03);
    w.vx = w.b.linvel().x;
    const vs = w.wr * P.r;                                    // speed of the wheel rim
    w.s = Math.abs(vs) > 0.003 || Math.abs(w.vx) > 0.003 ? Math.max(-1, Math.min(1, (vs - w.vx) / Math.max(Math.abs(vs), Math.abs(w.vx)))) : 0;
    const soil = soilAt(P, w.b.translation().x);
    // slip-dependent traction (Janosi–Hanamoto): wheel friction factor 1 − e^(−s/s0); kept while standing still
    if (Math.abs(vs) > 0.003 || Math.abs(w.vx) > 0.003) {
      w.sf += (Math.abs(w.s) - w.sf) * Math.min(1, P.dt / 0.06);
      w.fac = rock ? 1 : Math.max(0.08, 1 - Math.exp(-w.sf / (soil.s0 || 0.02)));
      w.col.setFriction(w.fac);
    }
    const zt = rock ? 0 : Math.min(0.7 * P.r, soil.z1 * w.Nf * (1 + soil.k * Math.max(0, w.s)));
    const L = P.r;
    if (zt > w.z) w.z += (zt - w.z) * Math.min(1, Math.abs(vs) * P.dt / L);   // digging: the rim must turn
    else w.z += (zt - w.z) * Math.min(1, (Math.abs(w.vx) * P.dt + (rock ? 0.002 : 0)) / L); // back up only on fresh soil
    zs += w.z; cs += w.c; nt++;
  }
  const p = body.translation(), v = body.linvel();
  if (S.x0 === null && S.t >= P.settle) S.x0 = p.x;
  const wm = wsum / 6;
  const Imot = Isum, Pel = P.U * (Imot + P.Iel);   // whole rover: motors + electronics (ESP32)
  if (S.x0 !== null) { S.E += Math.max(0, Pm) * P.dt; S.Eel += Pel * P.dt; S.Q += (Imot + P.Iel) * P.dt; S.Erol += Math.max(0, Prol) * P.dt; }
  const T = S.tel;
  T.t = S.t; T.x = S.x0 === null ? 0 : p.x - S.x0; T.v = v.x; T.w = wm;
  T.slip = wm * P.r > 0.005 ? Math.max(-1, Math.min(1, 1 - v.x / (wm * P.r))) : 0;
  T.Pm = Pm; T.Pel = Pel; T.I = Imot + P.Iel; T.tau = tsum / 6; T.duty = d;
  T.rockL = phL * 180 / Math.PI; T.rockR = phR * 180 / Math.PI;
  T.pitch = Math.asin(Math.max(-1, Math.min(1, quatRotZ(q, { x: 1, y: 0, z: 0 }).y))) * 180 / Math.PI;
  T.roll = Math.asin(Math.max(-1, Math.min(1, quatRotZ(q, { x: 0, y: 0, z: 1 }).y))) * 180 / Math.PI;
  T.z = zs / nt; T.c = cs / nt;
  T.ePerM = T.x > 0.02 ? S.Eel / T.x : NaN;
  return T;
}

// one headless run: returns the verdict and the averages
function runTrial(R, P, seconds) {
  const S = createSim(R, P);
  const n = Math.round(seconds / P.dt);
  let T, slipSum = 0, k = 0, zMax = 0;
  for (let i = 0; i < n; i++) {
    T = stepSim(S, S.t >= P.settle);
    if (S.x0 !== null) { slipSum += Math.max(0, T.slip); k++; zMax = Math.max(zMax, T.z); }
    if (T.x >= P.goal || T.x < -0.1 || Math.abs(T.pitch) > 55) break;
  }
  seconds = S.t;
  const ok = T.x >= P.goal;
  const out = { angle: P.angle, ok, dist: T.x, v: T.x / Math.max(1e-6, seconds - P.settle), slip: k ? slipSum / k : 0, slipEnd: T.slip, zMax,
    ePerM: ok ? S.Eel / T.x : NaN, Emech: S.E, Eel: S.Eel, I: S.Q / Math.max(1e-6, seconds - P.settle) };
  S.world.free();
  return out;
}
// Theory for a quasi-static climb: per-wheel load N = m g cosθ / 6, static sinkage, c_eff = c0 + tg(α/2)
const THEORY = (P, soil = P.soil || SOIL_DEFAULT) => {
  const ceff = th => sinkC(soil, soil.z1 * P.mass * P.g * Math.cos(th) / 6, P.r);
  const solve = f => { if (f(0) <= 0) return 0; let lo = 0, hi = Math.PI / 2 - 1e-6; for (let i = 0; i < 60; i++) { const m = (lo + hi) / 2; f(m) > 0 ? lo = m : hi = m; } return lo * 180 / Math.PI; };
  const tr = solve(t => soil.mu * Math.cos(t) - Math.sin(t) - ceff(t) * Math.cos(t));               // tgθ = μ − c
  const Fm = 6 * P.tauS * P.duty / P.r;
  const mot = solve(t => Fm - P.mass * P.g * (Math.sin(t) + ceff(t) * Math.cos(t)));
  const t0 = P.angle * Math.PI / 180;
  return { traction: tr, torque: mot >= 89.9 ? 90 : mot, limit: Math.min(tr, mot), c: ceff(t0), z: Math.min(0.7 * P.r, soil.z1 * P.mass * P.g * Math.cos(t0) / 6) };
};
if (typeof module !== 'undefined') module.exports = { createSim, stepSim, runTrial, THEORY, sinkC, soilAt };
