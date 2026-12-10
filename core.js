// ===== ROVER PHYSICS CORE v3 (Rapier) — shared by the page and the Node test =====
// v3: deformable soils use the Bekker–Wong / Janosi–Hanamoto terramechanics model (closed form for a rigid wheel):
//   static sinkage   z0 = [3W / ((3−n)·k·b·√D)]^(2/(2n+1)),  k = kc/b + kφ        (Bekker)
//   slip-sinkage     z  = z0·(1 + ks·s)                                         (model assumption, ks per soil)
//   compaction drag  Rc = b·k·z^(n+1)/(n+1)                                     (Bekker)
//   contact length   ℓ  = r·arccos(1 − z/r),  A = b·ℓ
//   thrust           H  = (A·c·(1+2h/b) + W·tgφ·(1 + 0.64·(h/b)·arctg(b/h)))·[1 − K/(sℓ)·(1 − e^(−sℓ/K))]
//                         (Bekker; grouser factors for lug height h; Janosi–Hanamoto slip function)
// hard surfaces (tile, carpet, …) keep the Coulomb model: friction μ, rolling resistance c0.
// Uphill = +x. The slope is made by tilting gravity: g = (-g sinθ, -g cosθ, 0),
// so distance along the slope is simply the x coordinate.
// Soil model (simplified, per wheel):
//   load N from the solver's contact impulses;  static sinkage z = z1·N (z1 = sinkage at 1 N);
//   slip-sinkage: a slipping wheel digs itself in, z → z·(1 + k·s);
//   rolling resistance of a sunk rigid wheel: c = c0 + tg(α/2),  cos α = 1 − z/r  (α = entry angle);
//   traction grows with slip (Janosi–Hanamoto): F ≤ μ·N·(1 − e^(−s/s0)), so a soft soil needs some slip to pull.
const SOIL_DEFAULT = { mu: 0.55, c0: 0.08, z1: 0, k: 0, s0: 0.02 };
function soilAt(P, x) { return P.trap && x >= P.trap.x1 && x <= P.trap.x2 ? P.trap.soil : P.soil; }
// ---- Bekker–Wong helpers (SI units: kc in N/m^(n+1), kφ in N/m^(n+2), c in Pa, K in m) ----
function bkK(bk, b) { return bk.kc / b + bk.kp; }
function bkSink(bk, W, r, b) { const n = bk.n, k = bkK(bk, b); return Math.pow(3 * Math.max(0, W) / ((3 - n) * k * b * Math.sqrt(2 * r)), 2 / (2 * n + 1)); }
function bkRc(bk, z, b) { const n = bk.n; return b * bkK(bk, b) * Math.pow(Math.max(0, z), n + 1) / (n + 1); }
function bkLen(z, r) { return r * Math.acos(Math.max(-1, 1 - Math.min(z, 0.9 * r) / r)); }
function bkH0(bk, W, z, r, b, h) { // Mohr–Coulomb thrust limit of the contact patch, with lug (grouser) factors
  const A = b * bkLen(z, r), hb = h > 0 ? h / b : 0;
  return A * bk.c * (1 + 2 * hb) + Math.max(0, W) * Math.tan(bk.phi * Math.PI / 180) * (1 + (h > 0 ? 0.64 * hb * Math.atan(b / h) : 0));
}
function bkSlipF(bk, s, z, r) { const l = Math.max(1e-5, bkLen(z, r)), x = Math.max(1e-6, Math.abs(s)) * l / (bk.K * (bk.kScale || 1)); return 1 - (1 - Math.exp(-x)) / x; }
// thrust coefficient H/W at slip s (what the wheel can push with, per newton of load)
function bkMu(bk, W, s, r, b, h, z) { if (z === undefined) z = Math.min(0.7 * r, bkSink(bk, W, r, b) * (1 + (bk.ks || 0) * Math.max(0, s))); return W > 1e-4 ? bkH0(bk, W, z, r, b, h) * bkSlipF(bk, s, z, r) / W : 0; }
// Li-ion cell open-circuit voltage vs state of charge (typical NMC/NCA 18650 curve; an assumption, not a measurement)
const OCV_CELL = [[0, 3.0], [0.05, 3.45], [0.1, 3.55], [0.2, 3.62], [0.3, 3.68], [0.4, 3.73], [0.5, 3.78], [0.6, 3.84], [0.7, 3.91], [0.8, 3.98], [0.9, 4.07], [1, 4.18]];
function batSOC(P, S) { return Math.max(0, (P.soc0 === undefined ? 1 : P.soc0) - (S.Q || 0) / ((P.cap || 2000) * 3.6)); }
function batOCV(P, S) { const q = batSOC(P, S), n = Math.max(1, Math.round(P.U / 3.7)); let i = 1; while (i < OCV_CELL.length - 1 && OCV_CELL[i][0] < q) i++;
  const [a, va] = OCV_CELL[i - 1], [b, vb] = OCV_CELL[i]; return n * (va + (vb - va) * Math.max(0, Math.min(1, (q - a) / (b - a)))); }
function sinkC(soil, z, r) { const a = Math.acos(Math.max(-1, 1 - Math.min(z, 0.7 * r) / r)); return soil.c0 + Math.tan(a / 2); }

// ---- Terrain: uneven base relief (value noise + ripples) and a deformation grid (ruts and berms) ----
// Coordinates are in the slope frame: x uphill, y normal to the mean slope, z across.
// base(x,z) is fixed relief; def[i,j] > 0 is soil pushed down by the wheels (rut), < 0 is soil pushed up (berm).
function hash2(i, j, seed) { let h = (i * 374761393 + j * 668265263 + seed * 2147483647) | 0; h = (h ^ (h >>> 13)) * 1274126177 | 0; return ((h ^ (h >>> 16)) >>> 0) / 4294967295; }
function vnoise(x, z, seed) {
  const i = Math.floor(x), j = Math.floor(z), fx = x - i, fz = z - j, u = fx * fx * (3 - 2 * fx), v = fz * fz * (3 - 2 * fz);
  const a = hash2(i, j, seed), b = hash2(i + 1, j, seed), c = hash2(i, j + 1, seed), d = hash2(i + 1, j + 1, seed);
  return (a + (b - a) * u + (c - a) * v + (a - b - c + d) * u * v) * 2 - 1;
}
const smooth01 = (a, b, x) => { const t = Math.max(0, Math.min(1, (x - a) / (b - a))); return t * t * (3 - 2 * t); };
function makeTerrain(P) {
  const X0 = -0.6, X1 = Math.max(1.5, P.goal || 1.5) + 0.8, Z0 = -0.32, Z1 = 0.32, dx = 0.005;
  const nx = Math.ceil((X1 - X0) / dx), nz = Math.ceil((Z1 - Z0) / dx);
  const A = P.rough || 0, Ar = P.ripple || 0, seed = (P.seed || 7) * 13 + 5;
  const rocks = []; { let sd = P.seed || 7; const rnd = () => (sd = (sd * 16807) % 2147483647) / 2147483647;
    for (let i = 0; i < (P.rocks || 0); i++) { const x = 0.35 + i * (P.rockGap || 0.2) + rnd() * 0.08, z = (rnd() - 0.5) * 0.18, h = (P.rockH || 0.015) * (0.6 + 0.4 * rnd()); rocks.push({ x, z, h, R: 1.5 * h }); } }
  const rockAt = (x, z) => { let y = 0; for (const k of rocks) { const d = Math.hypot(x - k.x, z - k.z); if (d < k.R) { const c = Math.cos(Math.PI / 2 * d / k.R); y = Math.max(y, k.h * c * c); } } return y; };
  const win = (x, z) => smooth01(X0, X0 + 0.25, x) * (1 - smooth01(X1 - 0.25, X1, x)) * (1 - smooth01(0.22, 0.30, Math.abs(z)))
    * smooth01(0.12, 0.45, Math.abs(x));                                   // flat pad where the rover starts
  const relief = (x, z) => {
    if (x <= X0 || x >= X1 || Math.abs(z) >= 0.30 || (A <= 0 && Ar <= 0)) return 0;
    const w = win(x, z); if (w <= 0) return 0;
    const n = 0.40 * vnoise(x / 0.40, z / 0.40, seed) + 0.45 * vnoise(x / 0.12, z / 0.12, seed + 1) + 0.15 * vnoise(x / 0.04, z / 0.04, seed + 2);
    const rip = Ar > 0 ? Math.sin(2 * Math.PI * (x / 0.07 + 0.6 * vnoise(x / 0.3, z / 0.3, seed + 3))) * 0.5 * Ar : 0;
    return w * (0.9 * A * n + rip);          // 0,9·A·n: peak-to-peak of the relief ≈ A
  };
  const base = rocks.length ? (x, z) => relief(x, z) + rockAt(x, z) : relief;
  const T = { X0, X1, Z0, Z1, dx, nx, nz, base, relief, rocks, onRock: (x, z) => rocks.some(k => Math.hypot(x - k.x, z - k.z) < 0.8 * k.R), def: new Float32Array((nx + 1) * (nz + 1)), b0: null, dirty0: Infinity, dirty1: -1 };
  T.b0 = new Float32Array((nx + 1) * (nz + 1));
  for (let j = 0; j <= nx; j++) for (let i = 0; i <= nz; i++) T.b0[i + j * (nz + 1)] = base(X0 + j * dx, Z0 + i * dx);
  T.idx = (x, z) => [Math.round((x - X0) / dx), Math.round((z - Z0) / dx)];
  T.defAt = (x, z) => { // bilinear rut depth
    const fx = (x - X0) / dx, fz = (z - Z0) / dx, j = Math.floor(fx), i = Math.floor(fz);
    if (j < 0 || i < 0 || j >= nx || i >= nz) return 0;
    const u = fx - j, v = fz - i, k = i + j * (nz + 1), d = T.def;
    return (d[k] * (1 - u) + d[k + nz + 1] * u) * (1 - v) + (d[k + 1] * (1 - u) + d[k + nz + 2] * u) * v;
  };
  T.h = (x, z) => base(x, z) - T.defAt(x, z);
  // press a rigid wheel (radius r, width b) whose lowest point is zEff below the base surface into the soil
  T.carve = (x, z, r, b, zEff, berm) => {
    if (zEff <= 1e-5) return;
    const l = Math.sqrt(Math.max(0, r * r - (r - zEff) * (r - zEff))), j0 = Math.max(0, Math.floor((x - l - X0) / dx)), j1 = Math.min(nx, Math.ceil((x + l - X0) / dx));
    const wb = b / 2, bw = 0.006, i0 = Math.max(0, Math.floor((z - wb - bw - Z0) / dx)), i1 = Math.min(nz, Math.ceil((z + wb + bw - Z0) / dx));
    let any = false;
    for (let j = j0; j <= j1; j++) {
      const ddx = X0 + j * dx - x, lift = r - Math.sqrt(Math.max(0, r * r - ddx * ddx)), depth = zEff - lift;
      if (depth <= 0) continue;
      for (let i = i0; i <= i1; i++) {
        const dz = Math.abs(Z0 + i * dx - z), k = i + j * (nz + 1);
        if (dz <= wb) { if (depth > T.def[k]) { T.def[k] = depth; any = true; } }
        else if (berm > 0) { const v = -berm * depth * (1 - (dz - wb) / bw); if (v < T.def[k] && T.def[k] <= 0) { T.def[k] = v; any = true; } }
      }
    }
    if (any) { T.dirty0 = Math.min(T.dirty0, j0); T.dirty1 = Math.max(T.dirty1, j1); T.sl0 = Math.min(T.sl0, j0); T.sl1 = Math.max(T.sl1, j1); }
  };
  // granular slumping: loose soil cannot stand steeper than its angle of repose (≈ φ), so rut walls and berms
  // slide down; mass is conserved (soil moves from the higher cell to the lower one). Works on the deformation only.
  T.sl0 = Infinity; T.sl1 = -1;
  T.slump = (tanRep, passes = 2) => {
    if (T.sl1 < T.sl0) return;
    const j0 = Math.max(0, T.sl0 - 2), j1 = Math.min(nx, T.sl1 + 2), d = T.def, lim = tanRep * dx, NZ = nz + 1;
    let any = false;
    for (let p = 0; p < passes; p++) for (let j = j0; j <= j1; j++) for (let i = 0; i <= nz; i++) {
      const k = i + j * NZ;
      for (const kk of [i < nz ? k + 1 : -1, j < j1 ? k + NZ : -1]) {
        if (kk < 0) continue;
        const diff = d[kk] - d[k];                 // > 0: cell kk is lower (deeper rut) than cell k
        if (Math.abs(diff) <= lim) continue;
        const m = 0.25 * (Math.abs(diff) - lim) * Math.sign(diff);
        d[k] += m; d[kk] -= m; any = true;
      }
    }
    if (any) { T.dirty0 = Math.min(T.dirty0, j0); T.dirty1 = Math.max(T.dirty1, j1); }
    T.sl0 = Infinity; T.sl1 = -1;
  };
  return T;
}

const WBR = 0.003;   // rounded tyre edge (3 mm): robust contact with the heightfield relief
function createSim(R, P) {
  const th = P.angle * Math.PI / 180;
  const g = P.g;
  P.soil = P.soil || SOIL_DEFAULT;
  const world = new R.World({ x: -g * Math.sin(th), y: -g * Math.cos(th), z: 0 });
  // substeps: the solver runs at ≥ 480 Hz inside every physics step, so the suspension joints and contacts converge (stretch < 2 mm)
  const SUB = Math.max(1, Math.round(P.sub || Math.max(2, Math.ceil(P.dt * 480 - 1e-9))));
  world.timestep = P.dt / SUB;
  world.numSolverIterations = P.iters;
  if (P.pgs) world.numInternalPgsIterations = P.pgs;
  world.lengthUnit = P.lenUnit || 0.01;  // small rover (cm scale): tight contact/joint tolerances; 0.05 let the suspension joints stretch on rough ground
  const ROVER = 0x00020001; // rover parts collide only with ground
  const groundGroups = (0x0001 << 16) | 0x0002;
  const MUL = R.CoefficientCombineRule.Multiply;

  // ground: slabs with the friction of their soil (wheel friction = 1, rule = multiply)
  const gb = world.createRigidBody(R.RigidBodyDesc.fixed());
  const segs = P.trap ? [[-12, P.trap.x1, P.soil], [P.trap.x1, P.trap.x2, P.trap.soil], [P.trap.x2, 28, P.soil]] : [[-12, 28, P.soil]];
  const terr = makeTerrain(P);
  // flat slabs outside the relief region, heightfields (1 cm cells, base relief) inside it — one per soil segment
  const mkGround = (a, b, s) => {
    const fr = s.bk ? 1 : s.mu;
    const flat = (u, v) => { if (v - u > 1e-6) world.createCollider(R.ColliderDesc.cuboid((v - u) / 2, 0.05, 2).setTranslation((u + v) / 2, -0.05, 0)
      .setFriction(fr).setFrictionCombineRule(MUL).setCollisionGroups(groundGroups), gb); };
    const u = Math.max(a, terr.X0), v = Math.min(b, terr.X1);
    if (v <= u) { flat(a, b); return; }
    flat(a, u); flat(v, b);
    // flat ground beside the relief strip (|z| > Z1): base relief fades to 0 there, so the seam is smooth
    for (const sz of [-1, 1]) world.createCollider(R.ColliderDesc.cuboid((v - u) / 2, 0.05, 1).setTranslation((u + v) / 2, -0.05, sz * (terr.Z1 + 1))
      .setFriction(fr).setFrictionCombineRule(MUL).setCollisionGroups(groundGroups), gb);
    if (Math.max(Math.abs(P.rough || 0), Math.abs(P.ripple || 0)) <= 0 && !terr.rocks.length) { flat(u, v); return; }
    world.createCollider(R.ColliderDesc.cuboid((v - u) / 2, 0.05, 2).setTranslation((u + v) / 2, -0.12, 0).setCollisionGroups(groundGroups), gb); // safety floor
    const c = 0.01, nc = Math.max(1, Math.ceil((v - u) / c)), nr = Math.ceil((terr.Z1 - terr.Z0) / c), H = new Float32Array((nr + 1) * (nc + 1));
    for (let j = 0; j <= nc; j++) for (let i = 0; i <= nr; i++) H[i + j * (nr + 1)] = terr.base(u + (v - u) * j / nc, terr.Z0 + (terr.Z1 - terr.Z0) * i / nr);
    world.createCollider(R.ColliderDesc.heightfield(nr, nc, H, { x: v - u, y: 1, z: terr.Z1 - terr.Z0 }).setTranslation((u + v) / 2, 0, (terr.Z0 + terr.Z1) / 2)
      .setFriction(fr).setFrictionCombineRule(MUL).setCollisionGroups(groundGroups), gb);
  };
  for (const [a, b, s] of segs) mkGround(a, b, s);
  const rocks = terr.rocks, rockH = new Set();   // rocks are domes built into the relief (stable contact on low g)

  // geometry (m)
  const r = P.r, tr = P.track / 2, ww = P.wheelW;
  const aF = P.baseF || P.base, aR = P.baseR || P.base;   // front→middle and middle→rear axle spacing
  const mW = 0.015, mRock = 0.02, mBog = 0.015;
  const mBody = Math.max(0.05, P.mass - 6 * mW - 2 * mRock - 2 * mBog);
  const pivY = r + (P.pivH || 0.035), bogY = r + (P.bogH || 0.018);
  const y0 = 0.002;
  const dyn = (x, y, z, Iz) => {
    const d = R.RigidBodyDesc.dynamic().setTranslation(x, y + y0, z).setCanSleep(false).setLinearDamping(0).setAngularDamping(0);
    if (Iz) d.setAdditionalMassProperties(0, { x: 0, y: 0, z: 0 }, { x: Iz * (P.IgAx || 0), y: Iz * (P.IgAx || 0), z: Iz }, { x: 0, y: 0, z: 0, w: 1 });
    return world.createRigidBody(d);
  };

  const bX = P.rockX !== undefined ? P.rockX : 0;   // body (centre of mass) sits above the rocker pivot
  const body = dyn(bX, pivY + 0.01, 0);
  world.createCollider(R.ColliderDesc.cuboid(0.08, 0.02, 0.045).setMass(mBody).setCollisionGroups(ROVER), body);

  const wheels = [], arms = [];
  const qWheel = { x: Math.SQRT1_2, y: 0, z: 0, w: Math.SQRT1_2 }; // cylinder axis Y -> Z
  const names = ['ЛП', 'ЛС', 'ЛЗ', 'ПП', 'ПС', 'ПЗ'];

  function wheelAt(parent, pPos, x, y, z) {
    // + reflected inertia of the motor rotor through the gearbox — about the axle ONLY: on all three axes it made the wheel
    //   ~10× harder to swing than the bogie holding it, and the joints tore apart on rocks
    const w = dyn(x, y, z, P.Ig);
    const col = world.createCollider((P.wheelShape === 'cyl' ? R.ColliderDesc.cylinder(ww / 2, r) : R.ColliderDesc.roundCylinder(ww / 2 - WBR, r - WBR, WBR)).setRotation(qWheel).setMass(mW)
      .setFriction(1).setFrictionCombineRule(MUL).setCollisionGroups(ROVER), w);
    const jd = R.JointData.revolute({ x: x - pPos.x, y: y - pPos.y, z: z - pPos.z }, { x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 1 });
    const jh = world.createImpulseJoint(jd, parent, w, true);
    wheels.push({ joint: jh, broken: false, b: w, col, parent, side: z < 0 ? -1 : 1, name: names[wheels.length], N: 0, Nf: 0, F: 0, Ff: 0, sf: 0, fac: 1, z: 0, s: 0, vx: 0, wr: 0, tau: 0, rock: false, c: 0, touch: false });
  }
  for (const side of [-1, 1]) {
    const z = side * tr;
    const rp = { x: P.rockX !== undefined ? P.rockX : 0.015, y: pivY, z };
    const rk = dyn(rp.x, rp.y, rp.z);
    world.createCollider(R.ColliderDesc.cuboid(0.04, 0.005, 0.004).setMass(mRock).setCollisionGroups(0x00040000), rk);
    const jr = R.JointData.revolute({ x: rp.x - bX, y: rp.y - (pivY + 0.01), z }, { x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 1 });
    jr.limitsEnabled = true; jr.limits = [-(P.rkLim || 0.6), P.rkLim || 0.6];
    world.createImpulseJoint(jr, body, rk, true);
    const bp = { x: -aR / 2, y: bogY, z };
    const bg = dyn(bp.x, bp.y, bp.z);
    world.createCollider(R.ColliderDesc.cuboid(0.035, 0.004, 0.004).setMass(mBog).setCollisionGroups(0x00040000), bg);
    const jb = R.JointData.revolute({ x: bp.x - rp.x, y: bp.y - rp.y, z: 0 }, { x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 1 });
    jb.limitsEnabled = true; jb.limits = [-(P.bgLim || 0.7), P.bgLim || 0.7];
    world.createImpulseJoint(jb, rk, bg, true);
    wheelAt(rk, rp, aF, r, z);
    wheelAt(bg, bp, 0, r, z);
    wheelAt(bg, bp, -aR, r, z);
    arms.push({ rk, bg, rp, bp, side });
  }
  // differential bar (as on Curiosity / Perseverance): a see-saw beam on top of the body turning about
  // the fore-aft X axis; vertical rods link its ends to forward levers on the rockers
  const NC = 0x00040000, lev = 0.03, hb = pivY + 0.045, rodL = hb - pivY, bx = (P.rockX !== undefined ? P.rockX : 0.015) + lev;
  const bar = P.diff === false ? null : dyn(bx, hb, 0), rods = [];
  if (bar) {
  world.createCollider(R.ColliderDesc.cuboid(0.004, 0.003, tr).setMass(P.mBar || 0.006).setCollisionGroups(NC), bar);
  world.createImpulseJoint(R.JointData.revolute({ x: bx - bX, y: hb - (pivY + 0.01), z: 0 }, { x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }), body, bar, true);
  for (const A of arms) {
    const z = A.side * tr;
    const rod = dyn(bx, pivY + rodL / 2, z);
    world.createCollider(R.ColliderDesc.cuboid(0.002, rodL / 2, 0.002).setMass(P.mRod || 0.002).setCollisionGroups(NC), rod);
    world.createImpulseJoint(R.JointData.spherical({ x: 0, y: 0, z: z }, { x: 0, y: rodL / 2, z: 0 }), bar, rod, true);
    world.createImpulseJoint(R.JointData.spherical({ x: lev, y: 0, z: 0 }, { x: 0, y: -rodL / 2, z: 0 }), A.rk, rod, true);
    rods.push(rod);
  }
  }
  // joint repair list (parent, child, child's anchor in the parent frame): after every step any stretch above 1 mm is pulled back
  const jointList = [];
  { const link = (pa, ch) => { const a = pa.translation(), b = ch.translation(); jointList.push({ p: pa, c: ch, o: { x: b.x - a.x, y: b.y - a.y, z: b.z - a.z } }); };
    for (const A of arms) link(body, A.rk); for (const A of arms) link(A.rk, A.bg); for (const w of wheels) link(w.parent, w.b);
    // hard mechanical stops: the rocker turns at most ±rkLim, the bogie ±bgLim relative to its parent
    for (let i = 0; i < arms.length; i++) { jointList[i].lim = P.rkLim || 0.6; jointList[arms.length + i].lim = P.bgLim || 0.7; }
    for (const w of wheels) w.jl = jointList.find(j => j.c === w.b); }
  const eq = new R.EventQueue(true), wheelByHandle = new Map();
  for (const w of wheels) { w.col.setActiveEvents(R.ActiveEvents.CONTACT_FORCE_EVENTS); w.col.setContactForceEventThreshold(0); wheelByHandle.set(w.col.handle, w); }
  const S = { engine: 'rapier', jointList, world, eq, wheelByHandle, body, wheels, arms, rocks, rockH, bar, rods, rodL, lev, P, th, terr, t: 0, x0: null, E: 0, Eel: 0, Q: 0, Erol: 0,
    tel: { t: 0, x: 0, v: 0, w: 0, slip: 0, Pm: 0, Pel: 0, I: 0, tau: 0, pitch: 0, roll: 0, z: 0, c: 0 } };
  // contact forces come from force events (contactPair impulses are not reported for heightfield ground)
  S.stepWorld = () => {
    for (const w of wheels) { w._fx = 0; w._fy = 0; w._fz = 0; }
    for (let k = 0; k < SUB; k++) {
      world.step(eq);
      eq.drainContactForceEvents(e => { const w = wheelByHandle.get(e.collider1()) || wheelByHandle.get(e.collider2()); if (!w) return; const f = e.totalForce(); w._fx += f.x / SUB; w._fy += f.y / SUB; w._fz += f.z / SUB; });
    }
  };
  S.wheelContact = w => {
    let rock = false, nx = 0, ny = 0, nz = 0;
    world.contactPairsWith(w.col, other => {
      world.contactPair(w.col, other, m => { const k = m.numContacts(); if (!k) return; const n = m.normal(), sg = n.y < 0 ? -1 : 1; nx += sg * n.x * k; ny += sg * n.y * k; nz += sg * n.z * k; });
      if (rockH.has(other.handle)) rock = true;
    });
    const nl = Math.hypot(nx, ny, nz) || 1; nx /= nl; ny = nl > 1e-9 && ny ? ny / nl : 1; nz /= nl;
    const Fn = Math.abs(w._fx * nx + w._fy * ny + w._fz * nz), Fall = Math.hypot(w._fx, w._fy, w._fz);
    return { N: Fn, F: Math.sqrt(Math.max(0, Fall * Fall - Fn * Fn)), rock };
  };
  S.free = () => { world.free(); eq.free(); };
  return S;
}
// pull stretched joints back (position projection): impacts on rocks can tear the soft joints apart for a few steps
function repairJoints(S) {
  if (!S.jointList) return;
  for (const j of S.jointList) {
    if (j.off) continue;
    if (j.lim) {   // hard stop: Rapier's limits are soft and a hard knock spun the bogie a full turn
      const qp = j.p.rotation(), qc = j.c.rotation(), a = relAngleZ(qp, qc);
      if (Math.abs(a) > j.lim) {
        const h = Math.sign(a) * j.lim / 2, qz = { x: 0, y: 0, z: Math.sin(h), w: Math.cos(h) };
        j.c.setRotation({ w: qp.w * qz.w - qp.z * qz.z, x: qp.x * qz.w + qp.y * qz.z, y: qp.y * qz.w - qp.x * qz.z, z: qp.w * qz.z + qp.z * qz.w }, true);
        const wp = j.p.angvel(), wc = j.c.angvel(), rel = wc.z - wp.z;
        if (rel * a > 0) {   // moving further into the stop: the stop takes the blow (its impulse is used for breakage)
          j.hit = Math.abs(rel); j.c.setAngvel({ x: wc.x, y: wc.y, z: wp.z }, true);
        }
        S.stopHits = (S.stopHits || 0) + 1;
      }
    }
    const pt = j.p.translation(), w = quatRotZ(j.p.rotation(), j.o), ct = j.c.translation();
    const ex = pt.x + w.x - ct.x, ey = pt.y + w.y - ct.y, ez = pt.z + w.z - ct.z, d = Math.hypot(ex, ey, ez);
    const TH = S.P.jTol || 0.0007; if (d > TH) { const k = (S.P.jK || 0.9) * (d - TH) / d; j.c.setTranslation({ x: ct.x + ex * k, y: ct.y + ey * k, z: ct.z + ez * k }, true); }
  }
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
  // heading hold (skid steering, like an operator keeping the rover straight up the slope):
  // yaw ψ is the angle of the body's forward axis from +x; the left/right sides get duty d·(1 ∓ k·ψ)
  const fwd = quatRotZ(q, { x: 1, y: 0, z: 0 }), yaw = Math.atan2(fwd.z, fwd.x);
  // the operator also steers back to the centre line: wanted heading ψ* = −kz·z (limited to ±0,3 rad)
  const zc = body.translation().z, psiRef = Math.max(-0.3, Math.min(0.3, -3 * zc)), e = yaw - psiRef;
  const kSteer = P.steer === false ? 0 : 1.5, dSide = side => Math.max(0, Math.min(1, d * (1 + side * kSteer * e)));
  S.yaw = yaw;
  let Pm = 0, wsum = 0, tsum = 0, Isum = 0, Prol = 0;
  // DC gear motor + battery. Per motor: x = d·V/U − ω/ω0 (V — battery voltage under load, U — nominal),
  //   τ = τs·x,  I = I0 + (Is − I0)·max(0, x)   (linear DC-motor curves, back-EMF ∝ ω).
  // Battery (Li-ion, cells in series): V = OCV(SOC) − R·I_total, solved together with the motor currents.
  for (const w of wheels) { const ww = w.b.angvel(), wp = w.parent.angvel();
    w.wr = -((ww.x - wp.x) * ax.x + (ww.y - wp.y) * ax.y + (ww.z - wp.z) * ax.z); } // forward = +
  let V = P.U;
  if (P.bat) {
    const ocv = batOCV(P, S), Iel = P.Iel || 0;
    for (let it = 0; it < 6; it++) {
      let I = Iel; if (drive) for (const w of wheels) { const ds = dSide(w.side); I += (ds > 0 ? P.I0 * ds : 0) + (P.Is - P.I0) * Math.max(0, Math.min(1, ds * V / P.U - w.wr / w0)); }
      V += (Math.max(0.3 * ocv, ocv - P.Rint * I) - V) * 0.7;
    }
  }
  S.V = V;
  for (const w of wheels) {
    if (w.broken) { w.tau = 0; w.N = w.Nf = 0; w.touch = false; continue; }
    const wr = w.wr, ds = dSide(w.side);
    let tau = ts * (ds * V / P.U - wr / w0);
    if (!drive) tau = -Math.min(0.02, 0.4 * P.Ig / P.dt) * wr; // motor off: gearbox holds the wheel (gain kept below the explicit stability limit)
    tau = Math.max(-ts, Math.min(ts, tau));
    w.b.addTorque({ x: -ax.x * tau, y: -ax.y * tau, z: -ax.z * tau }, true);
    w.parent.addTorque({ x: ax.x * tau, y: ax.y * tau, z: ax.z * tau }, true);
    w.tau = tau;
    Pm += tau * wr; wsum += wr; tsum += tau;
    if (drive) Isum += P.I0 * ds + (P.Is - P.I0) * Math.max(0, Math.min(1, ds * V / P.U - wr / w0));
    // rolling resistance of this wheel from its load (previous step) and sinkage, against its motion
    const vx = w.b.linvel().x;
    const soil = soilAt(P, w.b.translation().x);
    // compaction resistance only for soil not yet compacted: a wheel running in an older rut of depth d pays Rc(z) − Rc(d)
    const tw = w.b.translation(), dOld = S.terr.defAt(tw.x, tw.z);
    const Frmax = w.rock ? 0.02 * w.Nf : soil.bk ? Math.max(0.15 * bkRc(soil.bk, w.z, P.wheelW), bkRc(soil.bk, w.z, P.wheelW) - bkRc(soil.bk, Math.min(Math.max(0, dOld), w.z), P.wheelW))
      : sinkC(soil, Math.max(0, w.z - Math.max(0, dOld)), P.r) * w.Nf;
    w.c = w.Nf > 1e-3 ? Frmax / w.Nf : 0;
    // Coulomb-like resistance, clamped so one step never reverses the wheel's motion (stable explicit scheme)
    const Fr = Math.sign(vx) * Math.min(Frmax, (P.mass / 6) * Math.abs(vx) / P.dt);
    w.b.addForce({ x: -Fr, y: 0, z: 0 }, true);
    Prol += Fr * vx;
  }
  const phL = relAngleZ(q, arms[0].rk.rotation()), phR = relAngleZ(q, arms[1].rk.rotation());
  S.stepWorld();                       // engine-specific: Rapier or cannon-es
  repairJoints(S);
  // breakage: a wheel whose load (averaged over 50 ms) exceeds the part strength breaks off its bogie/rocker
  if (S.engine === 'rapier' && P.breakN > 0) for (const w of wheels) {
    if (w.broken) continue;
    w.Nlp = (w.Nlp || 0) + (w.N - (w.Nlp || 0)) * Math.min(1, P.dt / 0.05);
    if (S.t > P.settle + 0.2 && w.Nlp > P.breakN) {
      S.world.removeImpulseJoint(w.joint, true); w.broken = true; if (w.jl) w.jl.off = true;
      (S.broken = S.broken || []).push({ name: w.name, N: w.Nlp, t: S.t });
    }
  }
  S.t += P.dt;
  // contact forces, slip and sinkage of every wheel
  let zs = 0, cs = 0, nt = 0;
  for (const w of wheels) {
    const ct = S.wheelContact(w);        // engine-specific: normal load N and tangential force F of this wheel
    let rock = ct.rock;
    { const tr = w.b.translation(); if (S.terr.rocks.length && S.terr.onRock(tr.x, tr.z)) rock = true; }
    w.N = ct.N; w.F = ct.F; w.rock = rock; w.touch = w.N > 0.01;
    w.Nf += (w.N - w.Nf) * Math.min(1, P.dt / 0.03); w.Ff += (w.F - w.Ff) * Math.min(1, P.dt / 0.03);
    w.vx = w.b.linvel().x;
    const vs = w.wr * P.r;                                    // speed of the wheel rim
    w.s = Math.abs(vs) > 0.003 || Math.abs(w.vx) > 0.003 ? Math.max(-1, Math.min(1, (vs - w.vx) / Math.max(Math.abs(vs), Math.abs(w.vx)))) : 0;
    const soil = soilAt(P, w.b.translation().x);
    // slip-dependent traction (Janosi–Hanamoto): wheel friction factor 1 − e^(−s/s0); kept while standing still
    if (Math.abs(vs) > 0.003 || Math.abs(w.vx) > 0.003) {
      w.sf += (Math.abs(w.s) - w.sf) * Math.min(1, P.dt / 0.06);
      w.fac = rock ? 1 : soil.bk ? Math.max(0.03, Math.min(1.2, bkMu(soil.bk, Math.max(w.Nf, 0.25 * P.mass * P.g / 6), w.sf, P.r, P.wheelW, P.lug || 0, w.z)))
        : Math.max(0.08, 1 - Math.exp(-w.sf / (soil.s0 || 0.02)));
      w.col.setFriction(w.fac);
    }
    // static sinkage (load only) settles at once — a standing wheel sinks too; slip-sinkage (digging) needs the rim to turn
    const zst = rock ? 0 : soil.bk ? Math.min(0.7 * P.r, bkSink(soil.bk, w.Nf, P.r, P.wheelW)) : Math.min(0.7 * P.r, soil.z1 * w.Nf);
    const zt = rock ? 0 : Math.min(0.7 * P.r, zst * (1 + (soil.bk ? soil.bk.ks || 0 : soil.k) * Math.max(0, w.s)));
    const L = P.r;
    if (zt > w.z) w.z = Math.max(w.z + (zst - w.z) * Math.min(1, P.dt / 0.03), w.z + (zt - w.z) * Math.min(1, Math.abs(vs) * P.dt / L));
    else w.z += (zt - w.z) * Math.min(1, (Math.abs(w.vx) * P.dt + (rock ? 0.002 : 0)) / L); // back up only on fresh soil
    // the wheel really sinks: its contact radius shrinks by the sinkage, and the soil under it is pressed into a rut
    const tp = w.b.translation(), d = S.terr.defAt(tp.x, tp.z);
    const zEff = rock ? 0 : Math.min(0.7 * P.r, Math.max(w.z, d > 0 ? d : 0));
    if (Math.abs(zEff - (w.zEff || 0)) > 5e-5) { w.col.setRadius(Math.max(0.3 * P.r, P.r - zEff - (P.wheelShape === 'cyl' ? 0 : WBR))); w.zEff = zEff; }
    if (!rock && w.touch && (soil.bk || soil.z1 > 0)) S.terr.carve(tp.x, tp.z, P.r, P.wheelW, zEff, soil.bk ? 0.4 : 0.25);
    zs += w.zEff || 0; cs += w.c; nt++;
  }
  // the soil around the ruts slides down to its angle of repose (every ~20 ms)
  if ((S.slT = (S.slT || 0) + P.dt) >= 0.02) { S.slT = 0; const so = P.soil.bk ? P.soil : P.trap && P.trap.soil.bk ? P.trap.soil : P.soil;
    S.terr.slump(Math.tan((so.bk ? so.bk.phi : 32) * Math.PI / 180)); }
  const p = body.translation(), v = body.linvel();
  if (S.x0 === null && S.t >= P.settle) S.x0 = p.x;
  const wm = wsum / 6;
  const Imot = Isum, Pel = V * (Imot + P.Iel);   // whole rover: motors + electronics (ESP32), at the battery terminals
  if (S.x0 !== null) { S.E += Math.max(0, Pm) * P.dt; S.Eel += Pel * P.dt; S.Q += (Imot + P.Iel) * P.dt; S.Erol += Math.max(0, Prol) * P.dt; }
  const T = S.tel;
  T.t = S.t; T.x = S.x0 === null ? 0 : p.x - S.x0; T.v = v.x; T.w = wm;
  T.slip = wm * P.r > 0.005 ? Math.max(-1, Math.min(1, 1 - v.x / (wm * P.r))) : 0;
  T.Pm = Pm; T.Pel = Pel; T.V = V; T.soc = batSOC(P, S); T.I = Imot + P.Iel; T.tau = tsum / 6; T.duty = d;
  T.rockL = phL * 180 / Math.PI; T.rockR = phR * 180 / Math.PI;
  T.pitch = Math.asin(Math.max(-1, Math.min(1, quatRotZ(q, { x: 1, y: 0, z: 0 }).y))) * 180 / Math.PI;
  T.roll = Math.asin(Math.max(-1, Math.min(1, quatRotZ(q, { x: 0, y: 0, z: 1 }).y))) * 180 / Math.PI;
  T.z = zs / nt; T.c = cs / nt;
  T.ePerM = T.x > 0.02 ? S.Eel / T.x : NaN;
  return T;
}

// cannon-es variant of createSim lives in core_cannon.js (same S interface); the page/test installs it here
var createSimCannon = typeof createSimCannon !== 'undefined' ? createSimCannon : null;
// one headless run: returns the verdict and the averages
function runTrial(R, P, seconds) {
  const S = P.engine === 'cannon' ? createSimCannon(R, P) : createSim(R, P);
  const n = Math.round(seconds / P.dt);
  let T, slipSum = 0, k = 0, zMax = 0;
  for (let i = 0; i < n; i++) {
    T = stepSim(S, S.t >= P.settle);
    if (S.x0 !== null) { slipSum += Math.max(0, T.slip); k++; zMax = Math.max(zMax, T.z); }
    if (T.x >= P.goal || T.x < -0.1 || Math.abs(T.pitch) > 55 || Math.abs(T.roll) > 55) break;
  }
  seconds = S.t;
  const ok = T.x >= P.goal;
  const out = { angle: P.angle, ok, dist: T.x, v: T.x / Math.max(1e-6, seconds - P.settle), slip: k ? slipSum / k : 0, slipEnd: T.slip, zMax,
    ePerM: ok ? S.Eel / T.x : NaN, Emech: S.E, Eel: S.Eel, I: S.Q / Math.max(1e-6, seconds - P.settle) };
  S.free();
  return out;
}
// battery voltage at near-stall (slow climb) relative to the nominal U: OCV at the start charge minus the sag R·I
function vRatio(P) { if (!P.bat) return 1; const ocv = batOCV(P, { Q: 0 }), I = (P.Iel || 0) + 6 * P.Is * P.duty; return Math.max(0.3 * ocv, ocv - P.Rint * I) / P.U; }
// Theory for a quasi-static climb: per-wheel load N = m g cosθ / 6, static sinkage, c_eff = c0 + tg(α/2)
const THEORY = (P, soil = P.soil || SOIL_DEFAULT) => {
  if (soil.bk) { // Bekker–Wong: quasi-static climb, W = m g cosθ / 6 per wheel
    const bk = soil.bk, b = P.wheelW, h = P.lug || 0, Wt = t => P.mass * P.g * Math.cos(t) / 6;
    const zt = t => Math.min(0.7 * P.r, bkSink(bk, Wt(t), P.r, b));
    const Rc = t => bkRc(bk, zt(t), b), Hs = (t, s) => bkH0(bk, Wt(t), zt(t), P.r, b, h) * bkSlipF(bk, s, zt(t), P.r);
    const solve = f => { if (f(0) <= 0) return 0; let lo = 0, hi = Math.PI / 2 - 1e-6; for (let i = 0; i < 60; i++) { const m = (lo + hi) / 2; f(m) > 0 ? lo = m : hi = m; } return lo * 180 / Math.PI; };
    const tr = solve(t => 6 * (Hs(t, 1) - Rc(t)) - P.mass * P.g * Math.sin(t));        // thrust at full slip (upper bound)
    const tr30 = solve(t => 6 * (Hs(t, 0.3) - Rc(t)) - P.mass * P.g * Math.sin(t));    // with 30 % slip
    const Fm = 6 * P.tauS * P.duty * vRatio(P) / P.r;
    const mot = solve(t => Fm - P.mass * P.g * Math.sin(t) - 6 * Rc(t));
    const t0 = P.angle * Math.PI / 180, W0 = Wt(t0);
    return { bk: true, traction: tr30, traction30: tr30, tractionFull: tr, torque: mot >= 89.9 ? 90 : mot, limit: Math.min(tr30, mot), c: W0 > 0 ? Rc(t0) / W0 : 0, z: zt(t0),
      W: W0, Rc: Rc(t0), H0: bkH0(bk, W0, zt(t0), P.r, b, h), l: bkLen(zt(t0), P.r), kEff: bkK(bk, b), Keff: bk.K * (bk.kScale || 1), mu30: W0 > 0 ? Hs(t0, 0.3) / W0 : 0 };
  }
  const ceff = th => sinkC(soil, soil.z1 * P.mass * P.g * Math.cos(th) / 6, P.r);
  const solve = f => { if (f(0) <= 0) return 0; let lo = 0, hi = Math.PI / 2 - 1e-6; for (let i = 0; i < 60; i++) { const m = (lo + hi) / 2; f(m) > 0 ? lo = m : hi = m; } return lo * 180 / Math.PI; };
  const tr = solve(t => soil.mu * Math.cos(t) - Math.sin(t) - ceff(t) * Math.cos(t));               // tgθ = μ − c
  const Fm = 6 * P.tauS * P.duty * vRatio(P) / P.r;
  const mot = solve(t => Fm - P.mass * P.g * (Math.sin(t) + ceff(t) * Math.cos(t)));
  const t0 = P.angle * Math.PI / 180;
  return { traction: tr, torque: mot >= 89.9 ? 90 : mot, limit: Math.min(tr, mot), c: ceff(t0), z: Math.min(0.7 * P.r, soil.z1 * P.mass * P.g * Math.cos(t0) / 6) };
};
if (typeof module !== 'undefined') module.exports = { batOCV, batSOC, createSim, stepSim, runTrial, THEORY, sinkC, soilAt, bkMu, bkSink, bkH0, bkSlipF, bkRc, makeTerrain, quatRotZ, relAngleZ, setCannonFactory: f => { createSimCannon = f; } };
