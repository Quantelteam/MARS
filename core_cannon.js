// ===== ROVER PHYSICS CORE — cannon-es variant (same S interface as createSim in core.js) =====
// Everything except the rigid-body engine is shared with the Rapier version: terrain, Bekker–Wong soil,
// motors, steering and telemetry live in core.js (stepSim). This file only builds bodies, joints and
// contacts in cannon-es and adapts them to the small Rapier-like API stepSim uses.
//
// Two cannon-es specifics matter for a rover:
//  1. Friction: cannon-es bounds each friction equation by μ·|g|·m_reduced, NOT by the real normal load.
//     For a wheel on static ground m_reduced = m_wheel, so the bound would ignore load transfer completely.
//     The solver also clamps the impulse-like λ against this "force" while reporting force = λ/dt, so the real
//     limit is 1/dt times larger. We compensate every step: μ_set = fac·N·dt / (|g|·m_wheel·n_contacts),
//     using N from the previous step.
//  2. Hinge joints have no angle limits; the rocker/bogie stops (±0,6 / ±0,7 rad) are stiff springs.
function createSimCannonImpl(C, P) {
  const th = P.angle * Math.PI / 180, g = P.g;
  P.soil = P.soil || SOIL_DEFAULT;
  P.wheelShape = 'cyl';                 // sharp-edged cylinder: the core must not subtract the Rapier tyre rounding
  const world = new C.World({ gravity: new C.Vec3(-g * Math.sin(th), -g * Math.cos(th), 0) });
  world.allowSleep = false;
  world.solver.iterations = P.cIters || Math.max(20, 2 * P.iters);
  world.solver.tolerance = 1e-7;
  world.defaultContactMaterial.contactEquationStiffness = 2e7;
  world.defaultContactMaterial.contactEquationRelaxation = 3;
  world.defaultContactMaterial.frictionEquationStiffness = 2e7;
  const G_GROUND = 1, G_WHEEL = 2;
  const terr = makeTerrain(P);
  const gMag = g;

  // ---- adapters: Rapier-like body API on top of CANNON.Body ----
  const wrap = b => ({
    cb: b,
    translation: () => b.position, rotation: () => b.quaternion, linvel: () => b.velocity, angvel: () => b.angularVelocity,
    addTorque: (v) => { b.torque.x += v.x; b.torque.y += v.y; b.torque.z += v.z; },
    addForce: (v) => { b.force.x += v.x; b.force.y += v.y; b.force.z += v.z; },
    resetForces: () => {}, resetTorques: () => {},       // cannon-es clears force/torque after every step
  });
  const body6 = (mass, pos, inertia) => {
    const b = new C.Body({ mass, position: new C.Vec3(pos.x, pos.y, pos.z), collisionFilterGroup: 0, collisionFilterMask: 0, linearDamping: 0, angularDamping: 0 });
    b.addShape(new C.Sphere(0.001));                   // dummy shape so that mass properties exist
    if (inertia) { b.inertia.set(inertia.x, inertia.y, inertia.z); b.invInertia.set(1 / inertia.x, 1 / inertia.y, 1 / inertia.z); b.updateInertiaWorld(true); }
    world.addBody(b); return b;
  };
  const boxI = (m, hx, hy, hz) => ({ x: m * (hy * hy + hz * hz) / 3, y: m * (hx * hx + hz * hz) / 3, z: m * (hx * hx + hy * hy) / 3 });

  // ---- ground: heightfield (1 cm cells, base relief) inside the relief region, boxes elsewhere ----
  const groundMats = [];
  const gb = new C.Body({ mass: 0, type: C.Body.STATIC }); world.addBody(gb);
  const segs = P.trap ? [[-12, P.trap.x1, P.soil], [P.trap.x1, P.trap.x2, P.trap.soil], [P.trap.x2, 28, P.soil]] : [[-12, 28, P.soil]];
  const addBox = (u, v, zc, hz, mat, y = -0.05) => {
    const b = new C.Body({ mass: 0, type: C.Body.STATIC, material: mat, collisionFilterGroup: G_GROUND, collisionFilterMask: G_WHEEL });
    b.addShape(new C.Box(new C.Vec3((v - u) / 2, 0.05, hz))); b.position.set((u + v) / 2, y, zc); world.addBody(b);
  };
  for (const [a, b, s] of segs) {
    const mat = new C.Material('ground'); mat.soil = s; groundMats.push(mat);
    const u = Math.max(a, terr.X0), v = Math.min(b, terr.X1);
    if (v <= u) { addBox(a, b, 0, 2, mat); continue; }
    if (u > a) addBox(a, u, 0, 2, mat); if (b > v) addBox(v, b, 0, 2, mat);
    for (const sz of [-1, 1]) addBox(u, v, sz * (terr.Z1 + 1), 1, mat);
    const relief = Math.max(Math.abs(P.rough || 0), Math.abs(P.ripple || 0)) > 0 || terr.rocks.length;
    if (!relief) { addBox(u, v, 0, terr.Z1, mat); continue; }
    const es = 0.01, nc = Math.max(1, Math.ceil((v - u) / es)), nr = Math.ceil((terr.Z1 - terr.Z0) / es), data = [];
    for (let i = 0; i <= nc; i++) { const col = []; for (let j = 0; j <= nr; j++) col.push(terr.base(u + i * es, terr.Z1 - j * es)); data.push(col); }
    const hb = new C.Body({ mass: 0, type: C.Body.STATIC, material: mat, collisionFilterGroup: G_GROUND, collisionFilterMask: G_WHEEL });
    hb.addShape(new C.Heightfield(data, { elementSize: es }));
    hb.quaternion.setFromAxisAngle(new C.Vec3(1, 0, 0), -Math.PI / 2);   // local z (height) → world +y, local y → world −z
    hb.position.set(u, 0, terr.Z1); world.addBody(hb);
    addBox(u, v, 0, 2, null, -0.12);                                       // safety floor far below
  }

  // ---- rover (same geometry and masses as the Rapier version) ----
  const r = P.r, tr = P.track / 2, ww = P.wheelW;
  const aF = P.baseF || P.base, aR = P.baseR || P.base;
  const mW = 0.015, mRock = 0.02, mBog = 0.015;
  const mBody = Math.max(0.05, P.mass - 6 * mW - 2 * mRock - 2 * mBog);
  const pivY = r + (P.pivH || 0.035), bogY = r + (P.bogH || 0.018), y0 = 0.002;
  const bX = P.rockX !== undefined ? P.rockX : 0;
  const bodyC = body6(mBody, { x: bX, y: pivY + 0.01 + y0, z: 0 }, boxI(mBody, 0.08, 0.02, 0.045));
  const body = wrap(bodyC);
  const wheels = [], arms = [], names = ['ЛП', 'ЛС', 'ЛЗ', 'ПП', 'ПС', 'ПЗ'];
  const qY2Z = new C.Quaternion(); qY2Z.setFromAxisAngle(new C.Vec3(1, 0, 0), Math.PI / 2);   // cylinder axis y → z
  const hinge = (A, pA, B, pB, axis) => {   // pivots given in world coordinates at build time (no rotation yet)
    const c = new C.HingeConstraint(A, B, { pivotA: new C.Vec3(pA.x - A.position.x, pA.y - A.position.y, pA.z - A.position.z), axisA: axis,
      pivotB: new C.Vec3(pB.x - B.position.x, pB.y - B.position.y, pB.z - B.position.z), axisB: axis, maxForce: 1e6 });
    world.addConstraint(c); return c;
  };
  const Z = new C.Vec3(0, 0, 1), X = new C.Vec3(1, 0, 0);
  function wheelAt(parentC, x, y, z) {
    const wb = new C.Body({ mass: mW, position: new C.Vec3(x, y + y0, z), collisionFilterGroup: G_WHEEL, collisionFilterMask: G_GROUND, linearDamping: 0, angularDamping: 0 });
    const mat = new C.Material('wheel'); wb.material = mat;
    const shape = new C.Cylinder(r, r, ww, 32); wb.addShape(shape, new C.Vec3(), qY2Z);
    const Ia = mW * r * r / 2 + P.Ig, It = mW * (3 * r * r + ww * ww) / 12;   // gearbox inertia about the axle only (as in core.js)
    wb.inertia.set(It, It, Ia); wb.invInertia.set(1 / It, 1 / It, 1 / Ia); wb.updateInertiaWorld(true);
    world.addBody(wb);
    hinge(wb, wb.position, parentC, wb.position, Z);
    // one contact material per wheel × ground segment; its friction is set every step from the soil model
    const cms = groundMats.map(gm => { const cm = new C.ContactMaterial(mat, gm, { friction: 0.5, restitution: 0 }); world.addContactMaterial(cm); return cm; });
    const w = wrap(wb), parent = parentC === bodyC ? body : null;
    const W = { b: w, parent: null, side: z < 0 ? -1 : 1, name: names[wheels.length], N: 0, Nf: 0, F: 0, Ff: 0, sf: 0, fac: 1, z: 0, s: 0, vx: 0, wr: 0, tau: 0, rock: false, c: 0, touch: false, nc: 1, _cb: wb, _cms: cms, _shape: shape, _r: r };
    W.col = {
      setFriction: f => { W.fac = f; },                 // applied per contact material in stepWorld (needs N and n_contacts)
      setRadius: rn => { wb.removeShape(W._shape); W._shape = new C.Cylinder(rn, rn, ww, 32); wb.addShape(W._shape, new C.Vec3(), qY2Z);
        wb.inertia.set(It, It, Ia); wb.invInertia.set(1 / It, 1 / It, 1 / Ia); wb.updateInertiaWorld(true); W._r = rn; },
      radius: () => W._r, handle: wb.id,
    };
    wheels.push(W); return W;
  }
  const springs = [];
  for (const side of [-1, 1]) {
    const z = side * tr;
    const rp = { x: P.rockX !== undefined ? P.rockX : 0.015, y: pivY + y0, z };
    const rk = body6(mRock, rp, boxI(mRock, 0.04, 0.005, 0.004));
    hinge(rk, rp, bodyC, rp, Z);
    const bp = { x: -aR / 2, y: bogY + y0, z };
    const bg = body6(mBog, bp, boxI(mBog, 0.035, 0.004, 0.004));
    hinge(bg, bp, rk, bp, Z);
    const wF = wheelAt(rk, aF, r, z), wM = wheelAt(bg, 0, r, z), wR = wheelAt(bg, -aR, r, z);
    const rkW = wrap(rk), bgW = wrap(bg);
    wF.parent = rkW; wM.parent = bgW; wR.parent = bgW;
    arms.push({ rk: rkW, bg: bgW, rp, bp, side });
    springs.push([bodyC, rk, 0.6], [rk, bg, 0.7]);         // joint stops as stiff springs (cannon hinges have no limits)
  }
  // differential bar on the body (turns about x), rods to levers on the rockers (point-to-point joints)
  const lev = 0.03, hb = pivY + 0.045 + y0, rodL = hb - (pivY + y0), bx = (P.rockX !== undefined ? P.rockX : 0.015) + lev;
  const barC = body6(0.006, { x: bx, y: hb, z: 0 }, boxI(0.006, 0.004, 0.003, tr));
  hinge(barC, { x: bx, y: hb, z: 0 }, bodyC, { x: bx, y: hb, z: 0 }, X);
  const rods = [];
  for (const A of arms) {
    const z = A.side * tr, rodC = body6(0.002, { x: bx, y: pivY + y0 + rodL / 2, z }, boxI(0.002, 0.002, rodL / 2, 0.002));
    world.addConstraint(new C.PointToPointConstraint(barC, new C.Vec3(0, 0, z), rodC, new C.Vec3(0, rodL / 2, 0)));
    world.addConstraint(new C.PointToPointConstraint(A.rk.cb, new C.Vec3(lev, 0, 0), rodC, new C.Vec3(0, -rodL / 2, 0)));
    rods.push(wrap(rodC));
  }

  const S = { engine: 'cannon', world, body, wheels, arms, rocks: terr.rocks, rockH: new Set(), bar: wrap(barC), rods, rodL, lev, P, th, terr, t: 0, x0: null, E: 0, Eel: 0, Q: 0, Erol: 0,
    tel: { t: 0, x: 0, v: 0, w: 0, slip: 0, Pm: 0, Pel: 0, I: 0, tau: 0, pitch: 0, roll: 0, z: 0, c: 0 } };
  const byId = new Map(wheels.map(w => [w._cb.id, w]));
  const relZ = (qa, qb) => relAngleZ(qa, qb);
  S.stepWorld = () => {
    // joint stops: torque k·(|φ| − φmax) when a rocker/bogie passes its limit
    for (const [A, B, lim] of springs) {
      const phi = relZ(A.quaternion, B.quaternion), ex = Math.abs(phi) - lim;
      if (ex > 0) { const k = 4.0, cdmp = 0.02, axw = A.quaternion.vmult(Z), wrel = (B.angularVelocity.x - A.angularVelocity.x) * axw.x + (B.angularVelocity.y - A.angularVelocity.y) * axw.y + (B.angularVelocity.z - A.angularVelocity.z) * axw.z;
        const t = -Math.sign(phi) * k * ex - cdmp * wrel; B.torque.x += axw.x * t; B.torque.y += axw.y * t; B.torque.z += axw.z * t; A.torque.x -= axw.x * t; A.torque.y -= axw.y * t; A.torque.z -= axw.z * t; }
    }
    // friction bound compensation (see header): μ_set = fac·N·dt / (|g|·m_wheel·n_contacts)
    for (const w of wheels) {
      const Nref = Math.max(w.Nf, 0.05 * P.mass * P.g / 6);
      w._cms.forEach((cm, i) => { const s = groundMats[i].soil; const base = s.bk ? 1 : s.mu; cm.friction = Math.max(1e-6, w.fac * base * Nref * P.dt / (gMag * mW * Math.max(1, w.nc))); });
    }
    world.step(P.dt);
    for (const w of wheels) { w._N = 0; w._ft = 0; w.nc = 0; }
    for (const eq of world.contacts) { const w = byId.get(eq.bi.id) || byId.get(eq.bj.id); if (!w) continue; w._N += Math.abs(eq.multiplier); w.nc++; }
    const fe = world.frictionEquations;
    for (let i = 0; i + 1 < fe.length; i += 2) { const w = byId.get(fe[i].bi.id) || byId.get(fe[i].bj.id); if (!w) continue; w._ft += Math.hypot(fe[i].multiplier, fe[i + 1].multiplier); }
  };
  S.wheelContact = w => ({ N: w._N || 0, F: w._ft || 0, rock: false });
  S.free = () => {};
  return S;
}
if (typeof module !== 'undefined') module.exports = { createSimCannonImpl };
