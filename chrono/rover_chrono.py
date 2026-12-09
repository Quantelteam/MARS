#!/usr/bin/env python3
"""
Papaya Pathfinder Mini в Project Chrono: проверка браузерного симулятора MARS.

Ровер с подвеской рокер-боги и дифференциалом едет вверх по склону по деформируемому
грунту SCM (Bekker–Wong + Janosi–Hanamoto). На выходе — CSV и графики.

Примеры:
  python rover_chrono.py                                    # Марс, M90, 10°, с 3D-окном
  python rover_chrono.py --planet moon --soil lunar --angle 8
  python rover_chrono.py --planet mars --soil m90 --sweep 0 24 2 --novis    # серия углов
  python rover_chrono.py --frames                           # + кадры для видео (ffmpeg)

Требуется PyChrono 10 с канала projectchrono (в сборке conda-forge нет модуля vehicle):
  conda install -c projectchrono -c conda-forge projectchrono::pychrono matplotlib pandas

Система координат: x — вверх по склону, y — вверх, z — вбок. Склон задаётся наклоном
вектора g (как в браузерном симуляторе), поэтому грунт остаётся плоским.
"""
import argparse, csv, math, os, sys, time

import pychrono.core as ch
import pychrono.vehicle as veh

# ----------------------------------------------------------------------------------
# 1. Ровер: Papaya Pathfinder Mini (размеры сняты с CAD: github.com/tronxi/papaya-pathfinder)
#    Масса и обороты — ОЦЕНКИ. Впишите сюда то, что намерили на настоящем ровере.
# ----------------------------------------------------------------------------------
ROVER = dict(
    mass=0.45,        # кг, весь ровер с аккумулятором  <-- ВЗВЕСИТЬ
    rpm=150,          # об/мин колеса без нагрузки      <-- маркировка N20
    tau_stall=0.06,   # Н·м, пусковой момент на колесе (оценка для N20)
    duty=1.0,         # доля ШИМ (1 = полная мощность)
    r=0.027,          # м, радиус шины (CAD: Ø54 мм)
    b=0.025,          # м, ширина шины (CAD)
    base_f=0.080,     # м, ось передняя → средняя (CAD)
    base_r=0.060,     # м, ось средняя → задняя (CAD)
    track=0.175,      # м, между центрами левых и правых колёс (CAD, ≈)
    piv_h=0.040,      # м, шарниры рокера и тележки выше оси колеса (CAD)
    rock_x=0.0195,    # м, шарнир рокера впереди средней оси (CAD)
    m_wheel=0.015, m_rocker=0.020, m_bogie=0.015,   # кг (оценка)
)

PLANETS = {'earth': 9.81, 'mars': 3.71, 'moon': 1.62}

# ----------------------------------------------------------------------------------
# 2. Грунты: параметры Беккера–Вонга с источниками (те же, что в браузерном симуляторе)
#    kc [Н/м^(n+1)], kphi [Н/м^(n+2)], n, c [Па], phi [°], K [м]
# ----------------------------------------------------------------------------------
SOILS = {
    'm90':   dict(name='Марсианский симулянт M90', kc=572.1e3, kphi=4915.3e3, n=1.3, c=2000, phi=35.0, K=0.0254,
                  src='arXiv 2606.06790, табл. 2'),
    'lunar': dict(name='Лунный реголит (Lunar Sourcebook)', kc=1.4e3, kphi=820e3, n=1.0, c=170, phi=35.0, K=0.0178,
                  src='Lunar Sourcebook, табл. 9.14; демо Curiosity в Chrono'),
    'sand':  dict(name='Сухой песок (Wong, LLL)', kc=0.99e3, kphi=1528.43e3, n=1.1, c=1040, phi=28.0, K=0.015,
                  src='Wong, Theory of Ground Vehicles; K — arXiv 2606.06790'),
    'loose': dict(name='Рыхлый сухой песок', kc=25.0, kphi=0.05e6, n=0.6, c=25, phi=28.0, K=0.0254,
                  src='arXiv 2512.05008, табл. 3.1 (K — допущение)'),
}


def parse():
    p = argparse.ArgumentParser(description='Papaya Pathfinder Mini на грунте SCM (Project Chrono)')
    p.add_argument('--planet', default='mars', choices=PLANETS)
    p.add_argument('--soil', default='m90', choices=SOILS)
    p.add_argument('--angle', type=float, default=10.0, help='угол склона, °')
    p.add_argument('--sweep', type=float, nargs=3, metavar=('ОТ', 'ДО', 'ШАГ'), help='серия углов без окна')
    p.add_argument('--goal', type=float, default=1.0, help='дистанция вверх по склону, м')
    p.add_argument('--tmax', type=float, default=20.0, help='лимит времени заезда, с')
    p.add_argument('--k-scale', default='similar', choices=['similar', 'paper'],
                   help="K Яноши: 'similar' — уменьшить по подобию r/0,25 м (как в браузере), 'paper' — как в статье")
    p.add_argument('--tire', default='cylinder', choices=['cylinder', 'mesh'],
                   help="'mesh' — настоящая шина с грунтозацепами из tire.stl (медленнее)")
    p.add_argument('--stl', default='', help='путь к tire.stl (для --tire mesh)')
    p.add_argument('--dt', type=float, default=2.5e-4, help='шаг интегрирования, с')
    p.add_argument('--grid', type=float, default=0.003, help='шаг сетки грунта SCM, м')
    p.add_argument('--mass', type=float, help='масса ровера, кг (перекрывает ROVER)')
    p.add_argument('--rpm', type=float, help='обороты колеса, об/мин')
    p.add_argument('--novis', action='store_true', help='без 3D-окна (быстрее)')
    p.add_argument('--frames', action='store_true', help='сохранять кадры в frames/ для видео')
    p.add_argument('--out', default='results', help='папка для CSV и графиков')
    return p.parse_args()


# ----------------------------------------------------------------------------------
# 3. Сборка модели
# ----------------------------------------------------------------------------------
def make_body(sys, mass, inertia, pos, collide=False):
    b = ch.ChBody()
    b.SetMass(mass)
    b.SetInertiaXX(ch.ChVector3d(*inertia))
    b.SetPos(ch.ChVector3d(*pos))
    b.EnableCollision(collide)
    sys.Add(b)
    return b


def add_box_vis(body, size, color, offset=(0, 0, 0)):
    s = ch.ChVisualShapeBox(*size)
    s.SetColor(ch.ChColor(*color))
    body.AddVisualShape(s, ch.ChFramed(ch.ChVector3d(*offset)))


def build(args, R, soil, g, angle_deg):
    th = math.radians(angle_deg)
    sys = ch.ChSystemSMC()
    sys.SetCollisionSystemType(ch.ChCollisionSystem.Type_BULLET)
    sys.SetGravitationalAcceleration(ch.ChVector3d(-g * math.sin(th), -g * math.cos(th), 0))
    sys.SetSolverType(ch.ChSolver.Type_BARZILAIBORWEIN)
    sys.GetSolver().AsIterative().SetMaxIterations(150)

    r, b, tr, H = R['r'], R['b'], R['track'] / 2, R['piv_h']
    y0 = r + 0.003                                    # ровер ставим на 3 мм выше грунта: он опустится сам
    m_body = R['mass'] - 6 * R['m_wheel'] - 2 * R['m_rocker'] - 2 * R['m_bogie']
    gnd = ch.ChBody(); gnd.SetFixed(True); sys.Add(gnd)

    # корпус: центр масс над шарниром рокера (CAD)
    body = make_body(sys, m_body, (m_body * (0.036**2 + 0.09**2) / 12, m_body * (0.08**2 + 0.09**2) / 12,
                                   m_body * (0.08**2 + 0.036**2) / 12), (R['rock_x'], y0 + H + 0.010, 0))
    add_box_vis(body, (0.09, 0.036, 0.08), (0.94, 0.54, 0.24))

    mat = ch.ChContactMaterialSMC()
    wheels, names = [], ['ЛП', 'ЛС', 'ЛЗ', 'ПП', 'ПС', 'ПЗ']
    arms = []
    tire_mesh = None
    if args.tire == 'mesh':
        path = args.stl or os.path.join(os.path.dirname(__file__), 'tire.stl')
        tire_mesh = ch.ChTriangleMeshConnected.CreateFromSTLFile(path)
        # tire.stl: мм, ось вдоль z, центр (−140; 100; 12,5) → метры, ось вдоль z, центр в нуле
        tire_mesh.Transform(ch.ChVector3d(0.140, -0.100, -0.0125), ch.ChMatrix33d(0.001))

    def wheel(parent, x, z, name):
        Iw = R['m_wheel'] * r * r / 2
        w = make_body(sys, R['m_wheel'], (R['m_wheel'] * (3 * r * r + b * b) / 12,) * 2 + (Iw,), (x, y0, z), collide=True)
        if tire_mesh is not None:
            w.AddCollisionShape(ch.ChCollisionShapeTriangleMesh(mat, tire_mesh, False, False, 0.0005))
            vs = ch.ChVisualShapeTriangleMesh(); vs.SetMesh(tire_mesh); vs.SetColor(ch.ChColor(0.15, 0.15, 0.17)); w.AddVisualShape(vs)
        else:
            q = ch.QuatFromAngleX(0)                  # цилиндр Chrono направлен вдоль z — это и есть ось колеса
            w.AddCollisionShape(ch.ChCollisionShapeCylinder(mat, r, b), ch.ChFramed(ch.VNULL, q))
            cv = ch.ChVisualShapeCylinder(r, b); cv.SetColor(ch.ChColor(0.15, 0.15, 0.17)); w.AddVisualShape(cv)
        hub = ch.ChVisualShapeBox(r * 1.3, r * 0.2, b * 1.05); hub.SetColor(ch.ChColor(0.35, 0.8, 0.45)); w.AddVisualShape(hub)
        # мотор N20: момент задаём каждый шаг по характеристике τ = d·τs − (τs/ω0)·ω
        mot = ch.ChLinkMotorRotationTorque()
        mot.Initialize(w, parent, ch.ChFramed(ch.ChVector3d(x, y0, z)))   # ось вращения — z (вбок)
        f = ch.ChFunctionConst(0.0); mot.SetTorqueFunction(f)
        sys.Add(mot)
        wheels.append(dict(body=w, motor=mot, fn=f, parent=parent, name=name))

    xF, xM, xR = R['base_f'], 0.0, -R['base_r']
    for side in (-1, 1):
        z = side * tr
        rp = (R['rock_x'], y0 + H, z)                   # шарнир рокера
        bp = (-R['base_r'] / 2, y0 + H, z)              # шарнир тележки (боги)
        rk = make_body(sys, R['m_rocker'], (2e-6, 2e-5, 2e-5), rp)
        add_box_vis(rk, (0.14, 0.008, 0.008), (0.94, 0.54, 0.24))
        bg = make_body(sys, R['m_bogie'], (1e-6, 1e-5, 1e-5), bp)
        add_box_vis(bg, (0.07, 0.008, 0.008), (0.94, 0.54, 0.24))
        j = ch.ChLinkLockRevolute(); j.Initialize(rk, body, ch.ChFramed(ch.ChVector3d(*rp))); sys.Add(j)
        j = ch.ChLinkLockRevolute(); j.Initialize(bg, rk, ch.ChFramed(ch.ChVector3d(*bp))); sys.Add(j)
        wheel(rk, xF, z, names[len(wheels)])
        wheel(bg, xM, z, names[len(wheels)])
        wheel(bg, xR, z, names[len(wheels)])
        arms.append((rk, rp))

    # дифференциал (как у Curiosity): балка на корпусе качается вокруг продольной оси x,
    # тяги связывают её концы с рычагами рокеров → рокеры поворачиваются в разные стороны
    lev, hb = 0.03, y0 + H + 0.045
    bx = R['rock_x'] + lev
    bar = make_body(sys, 0.006, (1e-5, 1e-7, 1e-5), (bx, hb, 0))
    add_box_vis(bar, (0.008, 0.006, 2 * tr), (0.25, 0.25, 0.28))
    jb = ch.ChLinkLockRevolute(); jb.Initialize(bar, body, ch.ChFramed(ch.ChVector3d(bx, hb, 0), ch.QuatFromAngleY(math.pi / 2))); sys.Add(jb)
    for rk, rp in arms:
        rod = ch.ChLinkDistance()
        rod.Initialize(bar, rk, False, ch.ChVector3d(bx, hb, rp[2]), ch.ChVector3d(rp[0] + lev, rp[1], rp[2]))
        sys.Add(rod)

    # грунт SCM. SCMTerrain по умолчанию z-вверх (ISO), поворачиваем в нашу y-вверх систему
    terrain = veh.SCMTerrain(sys)
    terrain.SetReferenceFrame(ch.ChCoordsysd(ch.ChVector3d(0, 0, 0), ch.QuatFromAngleX(-math.pi / 2)))
    k_scale = (r / 0.25) if args.k_scale == 'similar' else 1.0
    terrain.SetSoilParameters(soil['kphi'], soil['kc'], soil['n'], soil['c'], soil['phi'], soil['K'] * k_scale,
                              max(2e8, 5 * soil['kphi']), 3e4)
    L = args.goal + 0.6
    terrain.Initialize(L, 0.40, args.grid)
    terrain.SetReferenceFrame(ch.ChCoordsysd(ch.ChVector3d(L / 2 - 0.25, 0, 0), ch.QuatFromAngleX(-math.pi / 2)))
    terrain.AddActiveDomain(body, ch.ChVector3d(0, -0.05, 0), ch.ChVector3d(0.30, 0.15, 0.30))
    terrain.SetPlotType(veh.SCMTerrain.PLOT_SINKAGE, 0, 0.01)
    return sys, terrain, body, wheels, k_scale


# ----------------------------------------------------------------------------------
# 4. Заезд
# ----------------------------------------------------------------------------------
def run(args, R, soil_key, planet, angle, vis_on, log_rows=None):
    soil, g = SOILS[soil_key], PLANETS[planet]
    sys, terrain, body, wheels, k_scale = build(args, R, soil, g, angle)
    w0 = R['rpm'] * math.pi / 30; ts = R['tau_stall']; r = R['r']
    settle, dt = 0.4, args.dt
    vis = None
    if vis_on:
        import pychrono.irrlicht as irr
        vis = irr.ChVisualSystemIrrlicht()
        vis.AttachSystem(sys); vis.SetWindowSize(1280, 720)
        vis.SetWindowTitle(f'Papaya Pathfinder Mini — {planet}, {soil["name"]}, {angle:.0f}°')
        vis.Initialize(); vis.AddSkyBox(); vis.AddTypicalLights()
        vis.AddCamera(ch.ChVector3d(-0.25, 0.20, 0.45), ch.ChVector3d(0, 0.03, 0))
        if args.frames: os.makedirs('frames', exist_ok=True)
    x0, t, k, frame = None, 0.0, 0, 0
    slip_sum, slip_n, z_max = 0.0, 0, 0.0
    F, T = ch.ChVector3d(), ch.ChVector3d()
    ok, reason = False, 'время вышло'
    while t < settle + args.tmax:
        drive = t >= settle
        d = min(R['duty'], 0.12 * (t - settle) / (w0 * r)) if drive else 0.0   # плавный разгон, как в браузере
        for w in wheels:
            wr = -(w['body'].GetAngVelParent().z - w['parent'].GetAngVelParent().z)   # вперёд = +
            tau = max(-ts, min(ts, d * ts - ts / w0 * wr)) if drive else -0.02 * wr
            w['fn'].SetConstant(-tau)
            w['wr'] = wr
        sys.DoStepDynamics(dt); t += dt; k += 1
        if drive and x0 is None: x0 = body.GetPos().x
        if vis is not None and k % int(1 / 60 / dt) == 0:
            if not vis.Run(): break
            p = body.GetPos()
            vis.GetActiveCamera().setTarget(irr.vector3dfCH(p))
            vis.GetActiveCamera().setPosition(irr.vector3dfCH(p + ch.ChVector3d(-0.25, 0.18, 0.42)))
            vis.BeginScene(); vis.Render(); vis.EndScene()
            if args.frames: vis.WriteImageToFile(f'frames/{frame:05d}.png'); frame += 1
        if k % int(0.01 / dt) == 0 and x0 is not None:       # 100 Гц записи
            p, v = body.GetPos(), body.GetPosDt()
            wm = sum(w['wr'] for w in wheels) / 6
            slip = max(-1, min(1, 1 - v.x / (wm * r))) if wm * r > 0.005 else 0.0
            row = dict(t=round(t - settle, 3), x=p.x - x0, v=v.x, slip=slip)
            zs = []
            for w in wheels:
                wp = w['body'].GetPos(); z = max(0.0, r - wp.y); zs.append(z)
                terrain.GetContactForceBody(w['body'], F, T)
                vw = w['body'].GetPosDt().x; vr = w['wr'] * r
                sw = (vr - vw) / max(abs(vr), abs(vw)) if max(abs(vr), abs(vw)) > 0.003 else 0.0
                row[f'N_{w["name"]}'] = F.y; row[f'z_{w["name"]}_mm'] = z * 1000; row[f's_{w["name"]}'] = sw
            row['z_mean_mm'] = 1000 * sum(zs) / 6
            pitch = math.degrees(math.asin(max(-1, min(1, body.GetRot().GetAxisX().y))))
            row['pitch_deg'] = pitch
            if log_rows is not None: log_rows.append(row)
            if t - settle > 0.5: slip_sum += max(0, slip); slip_n += 1
            z_max = max(z_max, row['z_mean_mm'])
            if p.x - x0 >= args.goal: ok, reason = True, 'доехал'; break
            if p.x - x0 < -0.15: reason = 'скатился назад'; break
            if abs(pitch) > 55: reason = 'опрокинулся'; break
    dist = body.GetPos().x - (x0 or 0)
    return dict(angle=angle, ok=ok, reason=reason, dist=dist, t=t - settle, slip=slip_sum / max(1, slip_n), z_max_mm=z_max,
                k_scale=k_scale)


def save_csv(path, rows):
    if not rows: return
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()), delimiter=';'); w.writeheader(); w.writerows(rows)


def plots(out, rows, title):
    try:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib не установлен — графики пропущены'); return
    t = [r['t'] for r in rows]
    fig, ax = plt.subplots(3, 1, figsize=(7.2, 7.5), sharex=True)
    ax[0].plot(t, [r['x'] for r in rows], color='#ee7a40'); ax[0].set_ylabel('путь, м')
    ax[1].plot(t, [100 * r['slip'] for r in rows], color='#c0392b'); ax[1].set_ylabel('буксование, %')
    ax[2].plot(t, [r['z_mean_mm'] for r in rows], color='#2c6b3f'); ax[2].set_ylabel('погружение, мм'); ax[2].set_xlabel('время, с')
    ax[0].set_title(title, loc='left', fontsize=10)
    for a in ax: a.spines[['top', 'right']].set_visible(False)
    fig.tight_layout(); fig.savefig(os.path.join(out, 'run_plot.png'), dpi=200); plt.close(fig)


def sweep_plot(out, res, title):
    try:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(figsize=(7.2, 4))
    a = [r['angle'] for r in res]
    ax.plot(a, [100 * r['slip'] for r in res], '-', color='#c0392b', lw=1)
    ax.scatter([r['angle'] for r in res if r['ok']], [100 * r['slip'] for r in res if r['ok']], color='#2c6b3f', label='доехал', zorder=3)
    ax.scatter([r['angle'] for r in res if not r['ok']], [100 * r['slip'] for r in res if not r['ok']], color='#c0392b', marker='x', label='не доехал', zorder=3)
    ax.set_xlabel('угол склона, °'); ax.set_ylabel('среднее буксование, %'); ax.set_ylim(0, 100)
    ax.set_title(title, loc='left', fontsize=10); ax.legend(frameon=False)
    ax.spines[['top', 'right']].set_visible(False)
    fig.tight_layout(); fig.savefig(os.path.join(out, 'sweep_plot.png'), dpi=200); plt.close(fig)


def main():
    args = parse()
    R = dict(ROVER)
    if args.mass: R['mass'] = args.mass
    if args.rpm: R['rpm'] = args.rpm
    os.makedirs(args.out, exist_ok=True)
    soil = SOILS[args.soil]
    head = (f"{args.planet}, g = {PLANETS[args.planet]} м/с², грунт: {soil['name']} ({soil['src']}), "
            f"K {'по подобию' if args.k_scale == 'similar' else 'как в статье'}, m = {R['mass']} кг, {R['rpm']} об/мин")
    print('Papaya Pathfinder Mini · Project Chrono', ch.GetChronoVersion() if hasattr(ch, 'GetChronoVersion') else '')
    print(head)
    if args.sweep:
        a0, a1, st = args.sweep
        res, a = [], a0
        while a <= a1 + 1e-9:
            t0 = time.time(); r = run(args, R, args.soil, args.planet, a, False)
            print(f"  θ = {a:5.1f}°  {'ДОЕХАЛ ' if r['ok'] else 'НЕТ    '} {r['reason']:<15} путь {r['dist']:.2f} м, "
                  f"буксование {100 * r['slip']:.0f} %, погружение до {r['z_max_mm']:.1f} мм  ({time.time() - t0:.0f} с счёта)")
            res.append(r); a += st
        path = os.path.join(args.out, f'sweep_{args.planet}_{args.soil}.csv')
        save_csv(path, [dict(angle_deg=r['angle'], climbed=int(r['ok']), result=r['reason'], dist_m=round(r['dist'], 3),
                             slip_avg=round(r['slip'], 3), sinkage_max_mm=round(r['z_max_mm'], 2)) for r in res])
        okA = [r['angle'] for r in res if r['ok']]
        print(f"Максимальный угол подъёма: {max(okA) if okA else 'нет'}°.  Файл: {path}")
        sweep_plot(args.out, res, head)
    else:
        rows = []
        r = run(args, R, args.soil, args.planet, args.angle, not args.novis, rows)
        path = os.path.join(args.out, f'run_{args.planet}_{args.soil}_{args.angle:g}deg.csv')
        save_csv(path, rows); plots(args.out, rows, head + f', θ = {args.angle:g}°')
        print(f"Результат: {r['reason']}, путь {r['dist']:.2f} м за {r['t']:.1f} с, среднее буксование {100 * r['slip']:.0f} %, "
              f"погружение до {r['z_max_mm']:.1f} мм.  Файл: {path}")
        if args.frames: print('Видео: ffmpeg -framerate 60 -i frames/%05d.png -pix_fmt yuv420p rover.mp4')


if __name__ == '__main__':
    main()
