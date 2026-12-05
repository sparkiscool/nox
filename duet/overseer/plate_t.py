"""Motor plate thickness (Spark 5 Dec: "should the motor plate be thicker?"; he agreed to a tested comparison of 3, 4, 5 and 6 mm).

Every thickness goes through the same pipeline, so the four rows compare like for like (t = 3 is rebuilt here, not read off pass5):

  prep T [--down]   the drone built with MOTOR_PLATE t = T, then topo_prep for motor plate 1 alone (pass5's options: --req --plates
                    --slide-first, body room 8 grown 3, the plate's room 3 / 2, h 1.0) into duet/overseer/topo/pt<T>/plate1/, the
                    setup's material PCTG-CF (the plate's, design.py; topo_prep gives PCTG-CF to nodes only). Where the extra goes:
                    "rise" (DEFAULT) keeps the plate's underside at -40 on the pods' bosses as built, so the motor and prop rise by
                    T - 3 (PROP_GAP 11 - (T - 3): the motor's base on the plate's top; the prop band in this build stays at z 0, the
                    rise is checked on the assembly by `clear`); --down keeps the motor and grows the plate down into the pods.
  job T             the GitHub job (duet/gh_runs/overseer_plate_t.json): duet/overseer/gh_job.sh (topo_run x 1.0, the h 1.0 rating,
                    nox/solid_check.py on the print file plain and at erode 1.0), then the drawn plate rated the same way (Drawn
                    first), the gate on both print files and their x-mirrors, the plate FE (below) on both, plate1_drone.stl, and
                    one summary <out>/plate_t.json.
  fe MESH AXIS      the plate's own stiffness and modes: voxel FE (Wilson's incompatible-mode brick, duet/topo/fem.py) in
                    PCTG-CF printed flat, the plate within 6 of its four pod screws held (the setup's support), the motor a rigid
                    body tied to the plate's top under its base (r 13.85). Static: 2 x 13 N thrust at the prop plane and every
                    landing and hit case of the setup (its motor force at the motor's CG); motor-axis deflection and tilt.
                    Modes: the motor (81 g, CG 13 over its base) and prop (10 g at 37) as one rigid body on the plate.
  frame             the pod mode the FC feels (the frame model, F): pods 2 and 3's 50.7 Hz with each plate's grams, and the same
                    model with each motor, prop and plate as a rigid body at its own CG on the pod node (the plain model lumps them
                    at the node with no rotary inertia), so the rise and the grams both show.
  clear             the motor-rise option's checks on the topo assembly: every carbon rod off the raised prop bands (12 mm rule,
                    design.py rod_clearance), every printed and bought part off the bands (2.0 wash), cage first (the props'
                    margin, system_check t6), the L2's field cone.
  screws T          the screw probe (duet/overseer/screws.py) on the topo assembly with plate T in place and the motors raised.
  table             every row in one JSON (duet/overseer/plate_t/table.json) for NOTES.md.

Numbers: M mesh, C CAD, E estimate, F frame model. Run from the repo root.
"""
import os, sys, json, math, time, argparse, subprocess, shutil, resource
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "2")
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DUET = os.path.dirname(HERE)
ROOT = os.path.dirname(DUET)
sys.path.insert(0, DUET)
sys.path.insert(0, ROOT)
import trimesh  # noqa: E402

TS = (3.0, 4.0, 5.0, 6.0)
BASE_T = 3.0
RHO_CF = 1.28            # g / cm3, PCTG-CF (duet/topo/material.py, E)
MOTOR = dict(m=81.0, r=13.85, h=26.0)            # g, mm: X2216 II with its screws (design.py MASS, M), body (baseline mesh M)
PROP = dict(m=10.0, L=254.0, z=37.0)             # 1045: 10 g, its plane 37 over the motor's base (design.py MOTOR_H + PROP_GAP)
THRUST_N = 13.0                                  # max thrust a motor (topo_prep MAX_THRUST_N, E)
R_SUP = 6.0                                      # the setup's support: the plate within 6 of each pod screw
OUT_DIR = os.path.join(HERE, "plate_t")
PREP_ARGS = ["--req", "--plates", "--slide-first", "--body-room", "8", "--room-grow", "3", "--room", "plate1=3,2", "--h", "plate1=1.0",
             "--only", "plate1"]


def pas_of(t, down=False):
    return f"pt{int(round(t))}" + ("d" if down else "")


# ------------------------------------------------------------------------------------------------------------------ prep
def prep(t, down=False, build=None):
    from duet.overseer import design as DS
    from duet.overseer import topo_prep as TP
    d = 0.0 if down else t - BASE_T
    DS.MOTOR_PLATE = dict(DS.MOTOR_PLATE, t=float(t))
    DS.P = dict(DS.P, PROP_GAP=DS.P["PROP_GAP"] - d)      # rise: the motor's base on the plate's top, its body the same 26 tall
    pas = pas_of(t, down)
    build = build or os.path.join("/tmp", f"duet_plate_t_{pas}")
    sys.argv = ["topo_prep", "--pass", pas, "--build", build] + PREP_ARGS
    TP.main()
    sd = os.path.join(HERE, "topo", pas, "plate1")
    js = json.load(open(os.path.join(sd, "setup.json")))
    js["material"] = "PCTG-CF"                             # the plate's own material (design.py motor plate: pctg_cf)
    js.setdefault("notes", []).append(f"plate {t:g} thick ({'grown down into the pods' if down else f'motor and prop up {d:g}'}); "
                                      "material PCTG-CF (plate_t.py)")
    json.dump(js, open(os.path.join(sd, "setup.json"), "w"), indent=1)
    A = json.load(open(os.path.join(build, "overseer_duet.assembly.json")))
    ax = axis_from_assembly(A, 1)
    ax.update(t=float(t), down=bool(down), rise=d, pas=pas)
    json.dump(ax, open(os.path.join(sd, "plate_axis.json"), "w"), indent=1)
    # the drawn plate's print file (orig.stl on the bed), for the gate and the rating (Drawn first)
    o = trimesh.load(os.path.join(sd, "orig.stl"), force="mesh"); o.apply_translation([0, 0, -o.bounds[0][2]])
    o.export(os.path.join(sd, "orig_print.stl"))
    shutil.copy(os.path.join(build, "overseer_duet.assembly.json"), os.path.join(sd, "build_assembly.json"))
    print(f"prep {pas}: t {t} rise {d} -> {sd}", flush=True)
    return sd


def axis_from_assembly(A, k=1):
    """motor k's axis and plate k's faces and screws, off the build's assembly (drone frame)"""
    sc = A.get("screws") or []
    pod = [s for s in sc if s["name"].startswith(f"plate {k} to pod")]
    mot = [s for s in sc if s["name"].startswith(f"motor {k} ")]
    pr = A["props"][k - 1]
    return dict(c=[float(pr["centre"][0]), float(pr["centre"][1])], z_top=float(pod[0]["seat"][2]), z_bot=float(mot[0]["seat"][2]),
                pod_xy=[s["seat"][:2] for s in pod], motor_xy=[s["seat"][:2] for s in mot], r_motor=MOTOR["r"], r_sup=R_SUP,
                pod_screw=pod[0]["size"], motor_screw=mot[0]["size"])


# ------------------------------------------------------------------------------------------------------------------ plate FE
def _skew(r):
    return np.array([[0.0, -r[2], r[1]], [r[2], 0.0, -r[0]], [-r[1], r[0], 0.0]])


def _rb_mass(bodies, P0):
    """6 x 6 mass matrix of rigid bodies [(m t, cg, J_cg 3x3 t mm2)] in (u at P0, theta)"""
    M = np.zeros((6, 6))
    for m, cg, J in bodies:
        S = _skew(np.asarray(cg, float) - P0)
        M[:3, :3] += m * np.eye(3); M[:3, 3:] += -m * S; M[3:, :3] += m * S; M[3:, 3:] += J - m * S @ S
    return M


class _factor:
    """K's factor: the engine's pypardiso Cholesky (duet/topo/fem.py _Factor) where pypardiso is installed (the GitHub runners),
    else SuperLU with a symmetric ordering (this box)"""
    def __init__(self, K):
        try:
            import pypardiso  # noqa: F401
            from topo.fem import _Factor
            self.f = _Factor(K.tocsr(), log=lambda *_: None); self.lu = None
        except ImportError:
            import scipy.sparse.linalg as sla
            self.lu = sla.splu(K.tocsc(), permc_spec="MMD_AT_PLUS_A")

    def solve(self, b):
        b = np.asarray(b, float)
        return self.lu.solve(b) if self.lu is not None else self.f.solve(b.reshape(len(b), -1)).reshape(b.shape)


def plate_fe(mesh, ax, h=0.5, cases=(), n_modes=6, log=print):
    """the plate in the drone frame (motor axis vertical at ax['c']): K and lumped M on the voxelised plate, supports and the motor
    tie as in the module doc; returns static rows, stiffnesses and modes"""
    import scipy.sparse as sp
    import scipy.sparse.linalg as sla
    from topo.fem import hex_ke_im, LOCAL
    from topo.material import MATERIALS, stiffness
    from topo.part import voxelise
    t0 = time.time()
    mat = MATERIALS["PCTG-CF"]; C = stiffness(mat, 2)            # printed flat: layers in the plane, build axis z
    lo, hi = np.asarray(mesh.bounds[0], float), np.asarray(mesh.bounds[1], float)
    zb = ax["z_bot"]
    kz0 = int(math.floor((lo[2] - zb) / h + 1e-6)); kz1 = int(math.ceil((hi[2] - zb) / h - 1e-6))
    z0 = zb + kz0 * h; nz = kz1 - kz0
    x0, y0 = lo[0] - 0.5 * h, lo[1] - 0.5 * h
    nx, ny = int(math.ceil((hi[0] - x0) / h)) + 1, int(math.ceil((hi[1] - y0) / h)) + 1
    xs, ys, zs = x0 + (np.arange(nx) + 0.5) * h, y0 + (np.arange(ny) + 0.5) * h, z0 + (np.arange(nz) + 0.5) * h
    A = voxelise(mesh, xs, ys, zs)
    ie, je, ke = np.nonzero(A); ne = len(ie)
    nid = lambda i, j, k: (i * (ny + 1) + j) * (nz + 1) + k
    en = np.stack([nid(ie + di, je + dj, ke + dk) for di, dj, dk in LOCAL], 1)
    used = np.unique(en); mp = -np.ones((nx + 1) * (ny + 1) * (nz + 1), np.int64); mp[used] = np.arange(len(used))
    enc = mp[en]; nn = len(used)
    ui, rem = np.divmod(used, (ny + 1) * (nz + 1)); uj, uk = np.divmod(rem, nz + 1)
    X = np.stack([x0 + ui * h, y0 + uj * h, z0 + uk * h], 1)
    KE, _, _ = hex_ke_im(h, C)
    edof = (enc[:, :, None] * 3 + np.arange(3)[None, None, :]).reshape(ne, 24).astype(np.int64)
    rows = np.repeat(edof, 24, axis=1).ravel(); cols = np.tile(edof, (1, 24)).ravel()
    K = sp.coo_matrix((np.tile(KE.ravel(), ne), (rows, cols)), shape=(3 * nn, 3 * nn)).tocsr()
    del rows, cols
    rho = RHO_CF * 1e-9                                           # t / mm3
    mn = np.zeros(nn); np.add.at(mn, enc.ravel(), rho * h ** 3 / 8.0)
    c = np.array([ax["c"][0], ax["c"][1]]); zt = ax["z_top"]
    rp = np.hypot(X[:, 0] - c[0], X[:, 1] - c[1])
    sup = np.zeros(nn, bool)
    for q in ax["pod_xy"]:
        sup |= np.hypot(X[:, 0] - q[0], X[:, 1] - q[1]) <= ax["r_sup"] + 1e-6
    tie = (np.abs(X[:, 2] - zt) < 1e-6) & (rp <= ax["r_motor"] + 1e-6) & ~sup
    free_n = ~sup & ~tie
    P0 = np.array([c[0], c[1], zt])
    fidx = np.where(np.repeat(free_n, 3))[0]; nf = len(fidx)
    Ti = list(fidx); Tj = list(range(nf)); Tv = [1.0] * nf
    for s in np.where(tie)[0]:
        R = np.hstack([np.eye(3), -_skew(X[s] - P0)])
        for i in range(3):
            for j in range(6):
                if R[i, j] != 0.0:
                    Ti.append(3 * s + i); Tj.append(nf + j); Tv.append(R[i, j])
    T = sp.coo_matrix((Tv, (Ti, Tj)), shape=(3 * nn, nf + 6)).tocsr()
    Kr = (T.T @ K @ T).tocsc()
    Ml = sp.diags(np.repeat(mn, 3))
    Mp = (T.T @ Ml @ T).tocsc()
    mm, pm = MOTOR["m"] * 1e-6, PROP["m"] * 1e-6
    Jm = np.diag([mm * (3 * MOTOR["r"] ** 2 + MOTOR["h"] ** 2) / 12] * 2 + [mm * MOTOR["r"] ** 2 / 2])
    Ip = pm * PROP["L"] ** 2 / 12.0
    Jp = np.diag([Ip / 2, Ip / 2, Ip])                           # a two-blade prop averaged over its angle (E)
    cg_m, cg_p = P0 + [0, 0, MOTOR["h"] / 2], P0 + [0, 0, PROP["z"]]
    Mrb = _rb_mass([(mm, cg_m, Jm), (pm, cg_p, Jp)], P0)
    Mr = Mp.tolil(); Mr[nf:, nf:] = Mr[nf:, nf:].toarray() + Mrb; Mr = Mr.tocsc()
    log(f"plate FE: {ne} cells, {nf + 6} dofs assembled in {time.time() - t0:.1f} s")
    lu = _factor(Kr)
    log(f"plate FE: factored in {time.time() - t0:.1f} s")

    def solve_at(F, Q):
        f = np.zeros(nf + 6); f[nf:nf + 3] = F; f[nf + 3:] = np.cross(np.asarray(Q, float) - P0, F)
        q = lu.solve(f); return q[nf:nf + 3], q[nf + 3:]

    def row(name, F, Q, note=""):
        u, th = solve_at(np.asarray(F, float), Q)
        hub = u + np.cross(th, [0, 0, PROP["z"]])
        return dict(case=name, F_N=[round(float(v), 2) for v in F], at=note, axial_um=round(float(u[2]) * 1e3, 2),
                    tilt_mrad=round(float(np.hypot(th[0], th[1])) * 1e3, 4), lateral_um=round(float(np.hypot(u[0], u[1])) * 1e3, 2),
                    hub_lateral_um=round(float(np.hypot(hub[0], hub[1])) * 1e3, 2))
    out = [row("thrust 2 x 13 N", [0, 0, 2 * THRUST_N], cg_p, "prop plane")]
    for cs in cases:
        F = np.sum([np.asarray(f, float) for _, f in cs["pieces"]], axis=0)
        out.append(row(cs["name"], F, cg_m, "motor CG"))
    u, _ = solve_at([0, 0, 1.0], P0); k_ax = 1.0 / u[2]
    f = np.zeros(nf + 6); f[nf + 3] = 1000.0; q = lu.solve(f); k_tilt_x = 1.0 / q[nf + 3]          # 1 N m about x
    f = np.zeros(nf + 6); f[nf + 4] = 1000.0; q = lu.solve(f); k_tilt_y = 1.0 / q[nf + 4]
    f = np.zeros(nf + 6); f[nf + 5] = 1000.0; q = lu.solve(f); k_twist = 1.0 / q[nf + 5]
    hl = []
    for d_ in ([1.0, 0, 0], [0, 1.0, 0]):
        uu, th_ = solve_at(d_, cg_p); hub = uu + np.cross(th_, [0, 0, PROP["z"]]); hl.append(1.0 / float(hub @ d_))
    stiff = dict(axial_N_per_mm=round(float(k_ax), 0), tilt_Nm_per_rad=round(float(min(k_tilt_x, k_tilt_y)), 1),
                 twist_Nm_per_rad=round(float(k_twist), 1), hub_lateral_N_per_mm=round(float(min(hl)), 1))
    op = sla.LinearOperator(Kr.shape, matvec=lambda x: lu.solve(np.asarray(x, float).ravel()), dtype=float)
    w, V = sla.eigsh(Kr, k=n_modes, M=Mr, sigma=0.0, which="LM", OPinv=op)
    order = np.argsort(w); w, V = w[order], V[:, order]
    modes = []
    for i in range(len(w)):
        v = V[:, i]; vm = v[nf:]
        ke_tot = float(v @ (Mr @ v)); ke_rb = float(vm @ Mrb @ vm)
        ucg = vm[:3] + np.cross(vm[3:], [0, 0, MOTOR["h"] / 2])
        ind = dict(axial=abs(ucg[2]), lateral=float(np.hypot(ucg[0], ucg[1])), rock=float(np.hypot(vm[3], vm[4])) * PROP["z"],
                   twist=abs(vm[5]) * MOTOR["r"])
        kind = max(ind, key=ind.get) if ke_rb / ke_tot > 0.25 else "plate"
        modes.append(dict(hz=round(float(np.sqrt(max(w[i], 0.0))) / (2 * np.pi), 1), kind=kind, motor_ke=round(ke_rb / ke_tot, 3)))
    vol = float(A.sum()) * h ** 3
    log(f"plate FE h {h}: {ne} cells ({vol:.0f} mm3), {nf + 6} dofs, {time.time() - t0:.1f} s, "
        f"peak {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6:.2f} GB")
    return dict(h=h, cells=int(ne), vox_mm3=round(vol, 1), dofs=int(nf + 6), material="PCTG-CF printed flat (E 3571 / 2857 MPa, E)",
                support=f"the plate within {ax['r_sup']:g} of each pod screw, held", motor="rigid on the plate's top within r 13.85",
                static=out, stiffness=stiff, modes=modes, s=round(time.time() - t0, 1), tag="E (voxel FE on the M mesh)")


def fe_main(mesh_path, axis_path, h=0.5, setup=None, out=None):
    ax = json.load(open(axis_path))
    cases = json.load(open(setup))["cases"] if setup else []
    cases = [c for c in cases if c["pieces"] and not c["name"].startswith("max thrust")]
    m = trimesh.load(mesh_path, force="mesh")
    res = plate_fe(m, ax, h=h, cases=cases)
    res.update(mesh=os.path.relpath(os.path.abspath(mesh_path), ROOT), mass_g=round(float(m.volume) * RHO_CF * 1e-3, 2),
               t=ax.get("t"))
    if out:
        json.dump(res, open(out, "w"), indent=1)
    return res


# ------------------------------------------------------------------------------------------------------------------ the job
def sh(cmd, log):
    log(f"$ {cmd}")
    r = subprocess.run(cmd, shell=True, cwd=ROOT, capture_output=True, text=True)
    log((r.stdout or "")[-3000:] + (r.stderr or "")[-2000:])
    return r


def gate(path, log):
    """nox/solid_check.py plain and at erode 1.0 on a print file and on its x-mirror (the twin's view, as the pass5 picks were read)"""
    res = {}
    mir = path[:-4] + "_mirror.stl"
    t = trimesh.load(path, force="mesh"); t.apply_transform(np.diag([-1.0, 1, 1, 1]))
    if t.volume < 0:                                      # as duet/gh_runs/node_job.py makes the twin
        t.invert()
    t.export(mir)
    for nm, p_ in (("print", path), ("mirror", mir)):
        for tag, extra in (("plain", ""), ("erode1.0", " --erode 1.0")):
            r = sh(f"python3 nox/solid_check.py {p_}{extra}", log)
            line = [ln for ln in (r.stdout or "").splitlines() if "PASS" in ln or "FAIL" in ln]
            res[f"{nm}_{tag}"] = dict(rc=r.returncode, ok=r.returncode == 0, line=(line[-1] if line else (r.stdout or "")[-300:]))
    res["ok"] = all(v["ok"] for v in res.values())
    return res


def job(t, down=False):
    """one thickness on a GitHub runner: prep, the engine and its rating (gh_job.sh), Drawn first, gates, FE, the screw probe"""
    pas = pas_of(t, down)
    sd = os.path.join(HERE, "topo", pas, "plate1"); od = os.path.join(HERE, "topo_runs", "plate1", pas)
    os.makedirs(od, exist_ok=True)
    logf = open(os.path.join(od, "plate_t.log"), "a")
    t0 = time.time()

    def log(s):
        print(s, flush=True); logf.write(s + "\n"); logf.flush()
    log(f"plate_t job {pas}: t {t}, {'down into the pods' if down else 'motor and prop up ' + str(t - BASE_T)}")
    r = sh(f"{sys.executable} duet/overseer/plate_t.py prep {t}" + (" --down" if down else ""), log)
    if r.returncode or not os.path.exists(os.path.join(sd, "setup.json")):
        log("prep failed"); return 1
    shutil.copytree(sd, os.path.join(od, "setup"), dirs_exist_ok=True)
    shutil.copy(os.path.join(HERE, "topo", pas, "prep.json"), os.path.join(od, "setup", "prep.json"))
    log(f"prep done {time.time() - t0:.0f} s")
    env = "NOX_STRENGTH_MEASURE=vm:1.54 NOX_STRENGTH_ELEMENT=im"
    r = sh(f"{env} GH_PASS={pas} bash duet/overseer/gh_job.sh plate1 - 1.0 3000 --set early_beta=0", log)
    rc_engine = r.returncode
    log(f"engine and rating done {time.time() - t0:.0f} s, rc {rc_engine}")
    # Drawn first: the drawn plate (orig.stl) rated on the same cases and grid, and gated
    sh(f"{env} python3 -u duet/overseer/topo_rate.py plate1 --pass {pas} --h 1.0 --tag drawn --mem-gb 12 "
       f"--copy-to {od}/rate_drawn.json", log)
    shutil.copy(os.path.join(sd, "orig_print.stl"), os.path.join(od, "drawn_print.stl"))
    shutil.copy(os.path.join(sd, "orig.stl"), os.path.join(od, "drawn_drone.stl"))
    shutil.copy(os.path.join(sd, "plate_axis.json"), os.path.join(od, "plate_axis.json"))
    res = dict(t=t, pas=pas, down=down, rise=json.load(open(os.path.join(sd, "plate_axis.json")))["rise"], engine_rc=rc_engine)
    variants = [("drawn", os.path.join(sd, "orig.stl"), os.path.join(od, "rate_drawn.json"), os.path.join(od, "drawn_print.stl"))]
    if os.path.exists(os.path.join(od, "plate1.stl")):
        variants.append(("grown", os.path.join(od, "plate1.stl"), os.path.join(od, "rate.json"), os.path.join(od, "plate1_print.stl")))
    else:
        res["grown"] = dict(fail="no plate1.stl (the engine refused or stopped)")
    for nm, mesh, rate_p, print_p in variants:
        v = dict(mass_g=round(float(trimesh.load(mesh, force="mesh").volume) * RHO_CF * 1e-3, 2), rate=_rate_short(rate_p),
                 gate=gate(print_p, log))
        for h in (1.0, 0.5):
            try:
                v[f"fe_h{h:g}"] = fe_main(mesh, os.path.join(sd, "plate_axis.json"), h, os.path.join(sd, "setup.json"))
            except Exception as e:                                                # noqa: BLE001
                v[f"fe_h{h:g}"] = dict(fail=f"{type(e).__name__}: {e}")
            log(f"{nm} FE h {h} done {time.time() - t0:.0f} s")
        res[nm] = v
    if os.path.exists(os.path.join(od, "summary.json")):
        s_ = json.load(open(os.path.join(od, "summary.json")))
        res.setdefault("grown", {})["engine"] = {q: s_.get(q) for q in ("gen_cm3", "iterations", "layout_stop", "total_s", "peak_rss_gb",
                                                                        "accepted", "status", "fail", "mass_drawn_g", "mass_topo_g")}
    # the pick at this thickness: the lighter of drawn and grown that passes the rating and the gate (Drawn first: the drawn
    # plate is saved as drawn when it passes and the run is no lighter)
    ok = {k: res[k] for k in ("drawn", "grown") if isinstance(res.get(k), dict) and (res[k].get("rate") or {}).get("passed")
          and (res[k].get("gate") or {}).get("ok")}
    res["pick"] = min(ok, key=lambda k: ok[k]["mass_g"]) if ok else None
    res["pick_mesh"] = {"drawn": "drawn_drone.stl", "grown": "plate1_drone.stl"}.get(res["pick"])
    res["screw_sums"] = screw_sums(t)
    res["screws_planned"] = PLATE_SCREW.get(pas)
    json.dump(res, open(os.path.join(od, "plate_t.json"), "w"), indent=1, default=str)
    res["screw_probe"] = {}
    for opt in PLATE_SCREW.get(pas_of(t), []):
        for pods in ("drawn", "grown"):
            k = f"{opt['label']}_{pods}"
            try:
                sc = screws(t, down, sd=os.path.join("/tmp", f"plate_t_screws_{pas}_{k}"), opt=opt, pods=pods)
                res["screw_probe"][k] = dict(passed=sc["passed"], all=sc["all_screws"],
                                             fails=[(r["name"], r["final_blocked_by"] or r["head_blocked_by"] or r["tool_blocked_by"])
                                                    for r in sc["screws"] if r["result"] != "pass"][:8])
            except Exception as e:                                                # noqa: BLE001
                import traceback
                res["screw_probe"][k] = dict(fail=f"{type(e).__name__}: {e}"); log(traceback.format_exc()[-2000:])
            log(f"screw probe {k} done {time.time() - t0:.0f} s")
    res["s"] = round(time.time() - t0)
    json.dump(res, open(os.path.join(od, "plate_t.json"), "w"), indent=1, default=str)
    log("PLATE_T " + json.dumps(dict(t=t, pick=res["pick"], drawn=[res["drawn"]["mass_g"], res["drawn"]["rate"].get("worst"),
                                                                   res["drawn"]["gate"]["ok"]],
                                     grown=[(res.get("grown") or {}).get("mass_g"), ((res.get("grown") or {}).get("rate") or {}).get("worst"),
                                            ((res.get("grown") or {}).get("gate") or {}).get("ok")],
                                     screws=res["screw_probe"], s=res["s"])))
    return 0


def _rate_short(p):
    if not os.path.exists(p):
        return dict(passed=False, fail="no rating")
    r = json.load(open(p))
    fam = {}
    for w in r.get("rows") or []:
        k = (w["case"] or "").split(" ")[0]
        if k not in fam or w["reading"] > fam[k]["reading"]:
            fam[k] = dict(reading=w["reading"], as_built=w["as_built"], limit=w["limit"], inlayer=w["inlayer"], across=w["across"],
                          case=w["case"])
    return dict(worst=r.get("worst"), worst_case=r.get("worst_case"), passed=r.get("passed"), fail=r.get("fail"), hot=r.get("hot"),
                measure=r.get("measure"), families=fam)


# ------------------------------------------------------------------------------------------------------------------ frame
def frame_modes(dm_g, rise, offset=True, frame_path=None, assembly_path=None):
    """the frame model (duet/tests/frame.py, T5's held modes, the pack held) with each plate's extra grams; offset: each pod's
    motor, prop and plate as a rigid body at its own CG on the pod node (with their rotary inertia), the rest lumped at the node"""
    sys.path.insert(0, os.path.join(DUET, "tests"))
    import frame as F
    from scipy.linalg import eigh
    frame_path = frame_path or os.path.join(HERE, "overseer_duet_topo.frame.json")
    assembly_path = assembly_path or os.path.join(HERE, "overseer_duet_topo.assembly.json")
    data = json.load(open(frame_path)); A = json.load(open(assembly_path))
    pods = {p["node"]: p["name"] for p in data["pods"]}
    plate_g = next(p["mass_g"] for p in A["parts"] if p["name"] == "motor plate 1")
    for m in data["masses"]:
        if m["node"] in pods:
            m["mass_g"] = float(m["mass_g"]) + dm_g
    if offset:
        for node, name in pods.items():
            k = int(name.split()[-1]); pr = np.asarray(A["props"][k - 1]["centre"], float)
            zb = -37.0 + rise                                  # the motor's base (design.py), raised by the rise
            mm, pm, pg = MOTOR["m"], PROP["m"], plate_g + dm_g
            parts = [(mm, pr + [0, 0, zb + MOTOR["h"] / 2 - pr[2]]), (pm, pr + [0, 0, rise]), (pg, pr + [0, 0, zb - (BASE_T + rise) / 2 - pr[2]])]
            mt = sum(p_[0] for p_ in parts); cg = sum(p_[0] * p_[1] for p_ in parts) / mt
            J = np.zeros(3)
            Jm = np.array([mm * (3 * MOTOR["r"] ** 2 + MOTOR["h"] ** 2) / 12] * 2 + [mm * MOTOR["r"] ** 2 / 2])
            Ip = pm * PROP["L"] ** 2 / 12.0
            for (m_, c_), Jc in zip(parts, (Jm, np.array([Ip / 2, Ip / 2, Ip]), np.array([pg * 21.0 ** 2 / 4] * 2 + [pg * 21.0 ** 2 / 2]))):
                r_ = c_ - cg; J += Jc + m_ * (r_ @ r_ - r_ ** 2)
            for m in data["masses"]:
                if m["node"] == node:
                    m["mass_g"] = float(m["mass_g"]) - mt
            data.setdefault("rigid_bodies", []).append(dict(name=f"rotor {k}", cg=cg.tolist(), mass_g=mt, I_gmm2=J.tolist(), nodes=[node]))
    model = F.Model(data, layers=False)
    base = max([b for b in model.bodies if not b["name"].startswith("rotor")], key=lambda b: b["mass"])
    bd = F.body_dofs(model, base["master"])
    K, _ = model.assemble(); Kr = model.T.T @ K @ model.T; Mr = model.mass_matrix()
    dg = np.diag(Kr); free = [i for i in np.where(dg > 1e-9 * dg.max())[0] if i not in bd]
    Kf, Mf = Kr[np.ix_(free, free)], Mr[np.ix_(free, free)]
    w, Vh = eigh(Kf, Mf); fh = np.sqrt(np.clip(w, 0, None)) * 1000.0 / (2 * np.pi)
    tot = np.einsum("ij,ij->j", Vh, Mf @ Vh); pos = {dd: i for i, dd in enumerate(free)}
    out = {}
    for node, name in pods.items():
        ns = [node] + ([b["master"] for b in model.bodies if b["name"] == f"rotor {name.split()[-1]}"])
        dofs = [pos[x] for n_ in ns if n_ in model.col for x in range(model.col[n_], model.col[n_] + 6) if x in pos]
        part = np.einsum("ij,ij->j", Vh[dofs], Mf[np.ix_(dofs, dofs)] @ Vh[dofs]) / np.maximum(tot, 1e-30)
        hit = [i for i in range(len(fh)) if part[i] >= 0.25]
        out[name] = dict(hz=round(float(fh[hit[0]]), 1) if hit else None, ke=round(float(part[hit[0]]), 3) if hit else None)
    return dict(held_hz=[round(float(x), 1) for x in fh[:6]], pods=out, base=base["name"], dm_g=dm_g, rise=rise, offset=offset)


# ------------------------------------------------------------------------------------------------------------------ clear
def clear(rises=(0.0, 1.0, 2.0, 3.0), assembly_path=None):
    """the motor-rise option on the topo assembly: rods off the raised bands (design.py's rule, 12), printed and bought parts off
    them (wash 2.0), cage first for the props (system_check t6's margin, E), the L2's field cone"""
    from duet.lib import geom as G
    from duet.overseer import design as _DS  # noqa: F401  (its sections: rod3d and the rest)
    from duet.lib.design import SECTIONS
    assembly_path = assembly_path or os.path.join(HERE, "overseer_duet_topo.assembly.json")
    A = json.load(open(assembly_path))
    props = [np.asarray(p["centre"], float) for p in A["props"]]; R, HT = A["props"][0]["r_mm"], A["props"][0]["half_t_mm"]
    meshes = {}
    for p in A["parts"]:
        if not p.get("mesh") or p.get("group") in ("props", "motors") or p["name"].startswith(("motor plate", "prop", "motor ")):
            continue
        f = os.path.join(ROOT, p["mesh"])
        if not os.path.exists(f):
            f = os.path.join(HERE, "meshes", os.path.basename(p["mesh"]))
        if not os.path.exists(f):
            continue
        t = trimesh.load(f, force="mesh")
        if p.get("pose"):
            t.apply_transform(np.asarray(p["pose"], float))
        meshes[p["name"]] = (t, p.get("printed", False))
    rows = []
    l2 = next((o for o in A["openings"] if o["part"] == "Unitree L2"), None)
    l2m = (meshes.get("Unitree L2") or (None,))[0]
    for d in rises:
        cs = [c + [0, 0, d] for c in props]
        rods = []
        for r in A["carbon"]:
            if r.get("role") == "arm":
                continue
            a_, b_ = np.asarray(r["ends"][0], float), np.asarray(r["ends"][1], float)
            sec = SECTIONS.get(r["section"]) or SECTIONS[r["section"][:-1]]          # an "L" section: the landing socket's,
            dd = min(G.seg_to_disc(a_, b_, c, R, HT) for c in cs) - sec["d_out"] / 2  # the same tube
            rods.append((round(float(dd), 2), r["name"]))
        rods.sort()

        def band_d(V):
            best = 1e9
            for c in cs:
                rr = np.hypot(V[:, 0] - c[0], V[:, 1] - c[1]); dz = np.abs(V[:, 2] - c[2])
                dist = np.hypot(np.maximum(rr - R, 0.0), np.maximum(dz - HT, 0.0))
                best = min(best, float(dist.min()))
            return best
        parts = sorted((round(band_d(np.asarray(t.vertices)), 2), nm, pr_) for nm, (t, pr_) in meshes.items())
        cone = None
        if l2 is not None and l2m is not None:              # the L2's field: no prop inside its cone (75 deg, apex 10 ahead of
            axv = np.asarray(l2["axis"], float); axv /= np.linalg.norm(axv)   # the L2's centre, as topo_prep cuts it)
            apex = l2m.bounds.mean(0) + axv * 10.0; half = math.radians(min(l2["half_angle_deg"], 80.0))
            worst = 1e9
            for c in cs:
                th = np.linspace(0, 2 * np.pi, 720, endpoint=False)
                for z_ in (c[2] - HT, c[2], c[2] + HT):
                    P = np.stack([c[0] + R * np.cos(th), c[1] + R * np.sin(th), np.full_like(th, z_)], 1)
                    v = P - apex; ang = np.arccos(np.clip((v @ axv) / np.linalg.norm(v, axis=1), -1, 1))
                    worst = min(worst, float(np.degrees(ang - half).min()))
            cone = round(worst, 2)
        rows.append(dict(rise=d, rods_min=rods[:5], rods_under_12=[r for r in rods if r[0] < 12.0],
                         parts_min=[(a, b) for a, b, _ in parts[:6]],
                         printed_under_wash=[(a, b) for a, b, p_ in parts if p_ and a < 2.0],
                         l2_field_margin_deg=cone))
    cf = A.get("self_checks", {})
    return dict(rows=rows, rule="rods >= 12 off the prop bands (design.py rod_clearance; v2.py '12 needed'), printed bodies >= 2.0 (wash), "
                                "cage first >= 3 (the props read 21.1 to 24.2 in system_check t6, E; a rise of d moves a disc's support "
                                "by d at most)", topo_self_checks=dict(rod_clearance_min_mm=cf.get("rod_clearance_min_mm")))


# ------------------------------------------------------------------------------------------------------------------ screws
def screws(t, down=False, sd=None, od=None, opt=None, pods="grown"):
    """the screw probe (screws.py) on the topo assembly with plate t posed on pod 1 to 4 and every motor raised by the rise;
    opt: one of PLATE_SCREW[pas] (default the first); pods: "grown" (the assembly's picks, meshes_topo) or "drawn" (meshes/motor_pod_k,
    drone frame). Every mesh is linked into <work>/meshes (screws.py finds a bare file name there; it used to read only that folder and
    skip a mesh it could not find, so the topo assembly's own probe never saw its meshes_topo parts; it now stops on a missing mesh)"""
    from duet.overseer import screws as SC
    pas = pas_of(t, down)
    opt = opt or PLATE_SCREW[pas_of(t)][0]
    od = od or os.path.join(HERE, "topo_runs", "plate1", pas)
    os.makedirs(od, exist_ok=True)
    A = json.load(open(os.path.join(HERE, "overseer_duet_topo.assembly.json")))
    ax = json.load(open(os.path.join(HERE, "topo", pas, "plate1", "plate_axis.json")))
    d = ax["rise"]
    work = os.path.join(sd or os.path.join("/tmp", f"plate_t_screws_{pas}")); mdir = os.path.join(work, "meshes")
    os.makedirs(mdir, exist_ok=True)
    pj = json.load(open(os.path.join(od, "plate_t.json"))) if os.path.exists(os.path.join(od, "plate_t.json")) else {}
    src = os.path.join(od, pj.get("pick_mesh") or "drawn_drone.stl")
    if not os.path.exists(src):
        src = os.path.join(HERE, "topo", pas, "plate1", "orig.stl")
    P1 = trimesh.load(src, force="mesh")
    base = next(p for p in A["parts"] if p["name"] == "motor plate 1")
    T1 = np.asarray(base["pose"], float)          # plate 1's pose in the topo assembly (its mesh in the setup frame -> drone)
    T1inv = np.linalg.inv(T1)
    for p in A["parts"]:
        if not p.get("mesh"):
            continue
        f = os.path.join(ROOT, p["mesh"])
        if not os.path.exists(f):
            f = os.path.join(HERE, "meshes", os.path.basename(p["mesh"]))
        if pods == "drawn" and p["name"].startswith("motor pod"):
            f = os.path.join(HERE, "meshes", f"motor_pod_{p['name'].split()[-1]}.stl"); p["mesh"] = os.path.basename(f); p.pop("pose", None)
        if os.path.exists(f):
            dst = os.path.join(mdir, os.path.basename(p["mesh"]))
            if not os.path.exists(dst):
                os.symlink(os.path.abspath(f), dst)
        if p["name"].startswith("motor plate"):
            k = int(p["name"].split()[-1])
            # plate k = plate 1's result carried by the drawn poses (pose_drawn k . pose_drawn 1^-1), as topo_swap poses the twins
            Pk = np.asarray(p["pose_drawn"], float) @ np.linalg.inv(np.asarray(base["pose_drawn"], float))
            mk = P1.copy(); mk.apply_transform(Pk)
            nm = f"plate_t_{pas}_{k}.stl"; mk.export(os.path.join(mdir, nm)); p["mesh"] = nm; p.pop("pose", None)
        if p["name"].startswith("motor ") and p.get("group") == "motors":
            if p.get("pose"):
                q = np.asarray(p["pose"], float); q[2, 3] += d; p["pose"] = q.tolist()
            else:
                p["pose"] = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, d], [0, 0, 0, 1]]
    ms, nw = opt["motor"]; L_m = float(ms.split("x")[1]); L_p = float(opt["pod"].split("x")[1])
    for s in A.get("screws", []):
        if s["group"] == "motor plate":
            s["seat"][2] = ax["z_top"]; s["size"] = opt["pod"]
            s["into"] = f"Ruthex M3 insert in the pod boss: {L_p:g} - 0.8 washer - {t:g} plate = {L_p - 0.8 - t:g} in (insert 5.7)"
        elif s["group"] == "motor":
            w1 = s["washer_t"] or 0.8
            s["seat"][2] = ax["z_bot"]; s["size"] = ms
            s["washer_t"] = w1 * nw
            if nw == 0:
                s["washer_d"] = 0.0
            s["into"] = (f"the motor's base, M3 x 0.5, 2.8 deep (spec): {L_m:g} - {t:g} plate - {nw} x {w1:g} washer = "
                         f"{L_m - t - nw * w1:g} in")
    ap = os.path.join(work, "assembly.json"); json.dump(A, open(ap, "w"))
    res = SC.run(ap, log=lambda s_: None)
    keep = [r for r in res["screws"] if r["group"] in ("motor", "motor plate")]
    out = dict(t=t, pas=pas, option=opt, pods=pods, passed=f"{sum(r['result'] == 'pass' for r in keep)} of {len(keep)}", screws=keep,
               all_screws=res["passed"], rule=res["rule"])
    json.dump(out, open(os.path.join(od, f"screws_{opt['label']}_{pods}.json"), "w"), indent=1)
    return out


# the screws a thickness takes (design: M3 x 9 x 0.8 washers, the X2216's threads 2.8 deep, Ruthex M3 5.7 long in a 6.7 hole).
# Motor: in = L - t - washers x 0.8 must stay under 2.8 and near 2.0 to 2.2 (4 threads at 0.5); pod: in = L - 0.8 - t into the
# insert, under its 5.7 and the hole's 6.7, 4.2 or more. At t 4 and 6 no sold length takes one washer (it bottoms or runs short):
# "bare" = no washer under the motor screw's head, "two" = two washers (their head stack is 0.8 deeper into the pod's pocket)
PLATE_SCREW = {
    "pt3": [dict(label="std", motor=("M3 x 6", 1), pod="M3 x 8")],
    "pt4": [dict(label="two", motor=("M3 x 8", 2), pod="M3 x 10"), dict(label="bare", motor=("M3 x 6", 0), pod="M3 x 10")],
    "pt5": [dict(label="std", motor=("M3 x 8", 1), pod="M3 x 10")],
    "pt6": [dict(label="two", motor=("M3 x 10", 2), pod="M3 x 12"), dict(label="bare", motor=("M3 x 8", 0), pod="M3 x 12")]}


def screw_sums(t):
    rows = {}
    for L in (6, 8, 10, 12):
        for n in (0, 1, 2):
            e = L - t - 0.8 * n
            rows[f"motor M3 x {L}, {n} washer"] = dict(in_mm=round(e, 2), threads=round(e / 0.5, 1), ok=bool(1.9 <= e <= 2.5),
                                                      note="bottoms" if e >= 2.8 else ("short" if e < 1.9 else "ok"))
        p = L - 0.8 - t
        rows[f"pod M3 x {L}"] = dict(in_mm=round(p, 2), ok=bool(4.2 <= p <= 5.7), note="past the insert" if p > 5.7 else
                                     ("short" if p < 4.2 else "ok"))
    return rows


# ------------------------------------------------------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    a1 = sub.add_parser("prep"); a1.add_argument("t", type=float); a1.add_argument("--down", action="store_true"); a1.add_argument("--build")
    a2 = sub.add_parser("job"); a2.add_argument("t", type=float); a2.add_argument("--down", action="store_true")
    a3 = sub.add_parser("fe"); a3.add_argument("mesh"); a3.add_argument("axis"); a3.add_argument("--h", type=float, default=0.5)
    a3.add_argument("--setup"); a3.add_argument("--out")
    a4 = sub.add_parser("frame"); a4.add_argument("--out")
    a4.add_argument("--grams", help="t:g,... each plate's grams (M); default the drawn 3.0 plate's 4.19 g scaled with t (E)")
    a5 = sub.add_parser("clear"); a5.add_argument("--out")
    a6 = sub.add_parser("screws"); a6.add_argument("t", type=float); a6.add_argument("--down", action="store_true")
    a6.add_argument("--work"); a6.add_argument("--od"); a6.add_argument("--opt", help="a PLATE_SCREW label (std, bare, two)")
    a6.add_argument("--pods", default="grown", choices=("grown", "drawn"))
    a = ap.parse_args()
    if a.cmd == "prep":
        prep(a.t, a.down, a.build)
    elif a.cmd == "job":
        sys.exit(job(a.t, a.down))
    elif a.cmd == "fe":
        r = fe_main(a.mesh, a.axis, a.h, a.setup, a.out)
        print(json.dumps({k: r[k] for k in ("mass_g", "cells", "dofs", "stiffness", "modes", "s")}))
        for w in r["static"]:
            print(w)
    elif a.cmd == "frame":
        A = json.load(open(os.path.join(HERE, "overseer_duet_topo.assembly.json")))
        pg = next(p["mass_g"] for p in A["parts"] if p["name"] == "motor plate 1")    # the frame model's plate (3.47 g)
        gr = {float(k): float(v) for k, v in (x.split(":") for x in a.grams.split(","))} if a.grams else \
            {t: 4.19 * t / BASE_T for t in TS}
        rows = []
        for t in TS:
            dm = gr[t] - pg                                       # each plate's grams over the frame model's
            rows.append(dict(t=t, plate_g=round(gr[t], 2), dm_g=round(dm, 2), plain=frame_modes(dm, t - BASE_T, offset=False),
                             offset=frame_modes(dm, t - BASE_T, offset=True)))
        os.makedirs(OUT_DIR, exist_ok=True)
        json.dump(rows, open(a.out or os.path.join(OUT_DIR, "frame.json"), "w"), indent=1)
        for r in rows:
            print(r["t"], "plain", r["plain"]["pods"], "offset", r["offset"]["pods"])
    elif a.cmd == "clear":
        r = clear()
        os.makedirs(OUT_DIR, exist_ok=True)
        json.dump(r, open(a.out or os.path.join(OUT_DIR, "clear.json"), "w"), indent=1)
        for w in r["rows"]:
            print(w["rise"], w["rods_min"][:3], "under 12:", w["rods_under_12"][:4], "parts", w["parts_min"][:3], "wash", w["printed_under_wash"],
                  "L2", w["l2_field_margin_deg"])
    elif a.cmd == "screws":
        opt = next((o for o in PLATE_SCREW[pas_of(a.t)] if o["label"] == a.opt), None) if a.opt else None
        r = screws(a.t, a.down, sd=a.work, od=a.od, opt=opt, pods=a.pods)
        print(r["passed"], r["all_screws"])


if __name__ == "__main__":
    main()
