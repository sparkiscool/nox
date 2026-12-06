"""One Overseer node's topology run as a GitHub job (duet/gh_runs/overseer_nodes.json; Spark 5 Dec: every V2 topology run on
GitHub's runners, no local runs). From a fresh checkout: the drone build (design.main: V2 as committed, or a nose layout's), the
node's setup on that layout when --layout (duet/tools/nose_layout.py; the committed setups otherwise), the run
(duet/overseer/topo_run.py at the roll-out's grid and volume: h = the setup's h x 2.25 / 1.95, the generated volume = the drawn node
less its fixed bodies, x --scale, the requirement folded in with --max-worst 1.0), then the accept checks into <run>/post.json:
nox/solid_check.py on the print file and on its x-mirror (the twin), plain and --erode 1.0 (the 2.0 wall); the requirement on every
case (duet/tools/node_req_check.py); no grown solid in a sensor field (node_room_fields.py); the assembled landing v1 at 30 cm or over
(node_landing.py, each socket at its bonded depth from node_skin_check.py); for B7 also the 30 cm dynamic landing (l30, reported).
    python3 duet/gh_runs/node_job.py --part B1 --pass rq_full26 --scale 1.6
    python3 duet/gh_runs/node_job.py --part B7 --pass rq_full26_b7x_x --scale 1.0 --layout x
    python3 duet/gh_runs/node_job.py --part T3 --pass rq_full26_nd --scale 1.0 --post-only
The run folder duet/overseer/topo_runs/<part>/<pass>_q<scale x 100> is the job's out (its artifact); a layout's setup is copied
into <run>/setup (and its prep record into <run>/setup_pass) so it can be committed with the result."""
import os, sys, json, time, glob, shutil, argparse, subprocess
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
H_SCALE = 2.25 / 1.95          # B1's field grid over its rod-room setup grid; every node's runs at that ratio (DEFAULT, the roll-out)
CAPS = ["--set", "min_stage=3", "--set", "max_stage=5", "--set", "hold_stage=6"]
RESERVE_S = 45 * 60            # the build (if after), the checks and the upload after the run's time limit
NPROC = str(os.cpu_count() or 4)
ENV = dict(os.environ, OMP_NUM_THREADS=NPROC, MKL_NUM_THREADS=NPROC, OPENBLAS_NUM_THREADS=NPROC, PYTHONUNBUFFERED="1")
T0 = time.time()


def say(*a):
    print(f"[node_job {time.time() - T0:7.0f} s]", *a, flush=True)


def run(cmd, capture=True):
    say(" ".join(str(x) for x in cmd))
    r = subprocess.run([str(x) for x in cmd], cwd=ROOT, env=ENV, capture_output=capture, text=True)
    if capture:
        txt = (r.stdout or "") + (r.stderr or "")
        if r.returncode:
            say(f"rc {r.returncode}:", txt[-1500:])
        return r.returncode, txt
    return r.returncode, ""


SEAT_SRC = "duet/overseer/topo/rq_full26_nd/seat_room/meshes"   # the domed build's T nodes (node_room VARIANTS full26_nd seat_room)


def seats():
    """the T nodes' prep takes its freed seat from the domed build's T meshes at node_room's seat_room path: put the committed copies there"""
    sys.path[:0] = [ROOT, os.path.join(ROOT, "duet")]
    from duet.lib import node_room as NR
    dst = NR.VARIANTS["full26_nd"]["seat_room"]
    os.makedirs(os.path.join(dst, "meshes"), exist_ok=True)
    for f in glob.glob(os.path.join(ROOT, SEAT_SRC, "*.stl")):
        if not os.path.exists(os.path.join(dst, "meshes", os.path.basename(f))):
            shutil.copy(f, os.path.join(dst, "meshes"))


def build(work, layout, part, pas):
    """the drone build in work/ (not uploaded); with a layout, the node's setup on it (nose_layout.py: v2 patched in its process)"""
    if os.path.exists(os.path.join(work, "overseer_duet.assembly.json")):
        return
    if "_nd" in pas:
        seats()
    if layout:
        variant = pas[len("rq_"):-len("_" + layout)]
        rc, _ = run([sys.executable, "duet/tools/nose_layout.py", layout, "--parts", part, "--plan", f"{variant}={part}", "--build", work,
                     "--out", os.path.join(work, "layout"), "--no-drawn", "--no-field"], capture=False)
    else:
        rc, _ = run([sys.executable, "-c", "import sys; sys.path[:0] = ['.', 'duet']; import duet.overseer.design as DS; "
                     f"DS.main(DS.P, outdir={work!r}, quiet=True)"], capture=False)
    if rc or not os.path.exists(os.path.join(work, "overseer_duet.assembly.json")):
        raise SystemExit(f"build failed (rc {rc})")


def frame_depth(F, part, other):
    """the frame's own depth of the part's socket toward other (skin_spec: a deep socket's k is over the drawn depth)"""
    NN = F["node_names"]
    for m in F["members"]:
        a, b = NN[m["i"]], NN[m["j"]]
        if (a, b) == (part, other) and m.get("socket_i"):
            return float(m["socket_i"]["depth_mm"])
        if (b, a) == (part, other) and m.get("socket_j"):
            return float(m["socket_j"]["depth_mm"])
    return None


def last_json(txt):
    ln = [x for x in txt.splitlines() if x.startswith("{")]
    try:
        return json.loads(ln[-1]) if ln else None
    except ValueError:
        return None


def l2_blocked(part, drone, work, grids=(2.0, 1.0)):
    """the L2's blocked share (duet/tests/l2_field.py, equal-area rays every 2 deg (as the design quotes it) and every 1 deg) on the build as drawn and with the grown node
    in place of the drawn one (its twin across y = 0 mirrored in too, where the drawn twin is the drawn node's mirror); M"""
    import trimesh
    sys.path[:0] = [ROOT, os.path.join(ROOT, "duet"), os.path.join(ROOT, "duet/tests")]
    import l2_field as LF
    import math
    asm = os.path.join(work, "overseer_duet.assembly.json")
    A = json.load(open(asm))

    def share(path, d_az):                                       # l2_field.run's grid and scene, the rays cast in chunks (memory)
        B = json.load(open(path)); L2 = B["design_params"]["L2"]; t = math.radians(L2["tilt"])
        a, e1, e2 = LF.frame(np.array([math.cos(t), 0.0, -math.sin(t)]))
        O = np.asarray(L2["base"], float) + LF.OPT_H * a
        n_az = int(round(360.0 / d_az)); s0 = math.sin(math.radians(-LF.NEG_DEG))
        n_el = int(round((1.0 - s0) / math.radians(d_az)))
        el = np.arcsin(s0 + (np.arange(n_el) + 0.5) * (1.0 - s0) / n_el); az = np.radians((np.arange(n_az) + 0.5) * d_az)
        E, Z = np.meshgrid(el, az, indexing="ij")
        D = (np.cos(E)[..., None] * (np.cos(Z)[..., None] * e1 + np.sin(Z)[..., None] * e2) + np.sin(E)[..., None] * a).reshape(-1, 3)
        S, _, _ = LF.scene(B, path, {"Unitree L2"})
        hit = np.concatenate([S.ray.intersects_first(np.tile(O, (len(D[i:i + 4000]), 1)), D[i:i + 4000]) >= 0
                              for i in range(0, len(D), 4000)])
        elv = np.degrees(E.ravel())
        return {m: round(100.0 * float((hit & (elv >= lo)).sum()) / int((elv >= lo).sum()), 3)
                for m, lo in (("normal", 0.0), ("negative", -LF.NEG_DEG))}
    out = dict(grids_deg=list(grids), tag="M", note="share of the L2 field's solid angle whose first hit is a part of the drone (l2_field.py); "
               "before: the drone as drawn; after: the grown node (and its mirror twin) in place of the drawn one")
    try:
        out["before"] = {f"{d:g} deg": share(asm, d) for d in grids}
        P = {p["name"]: p for p in A["parts"]}
        me = P.get(f"node {part}")
        if me is None:
            out["err"] = f"no part 'node {part}' in the assembly"; return out

        def drawn(p):
            m = trimesh.load(LF.resolve(p["mesh"], asm), force="mesh")
            if p.get("pose"):
                m.apply_transform(np.asarray(p["pose"], float))
            return m
        g = trimesh.load(os.path.join(ROOT, drone), force="mesh")
        me.update(mesh=os.path.abspath(os.path.join(ROOT, drone))); me.pop("pose", None)
        twin = None
        A0 = json.load(open(asm)); P0 = {p["name"]: p for p in A0["parts"]}
        lo0, hi0 = drawn(P0[f"node {part}"]).bounds
        mlo, mhi = np.array([lo0[0], -hi0[1], lo0[2]]), np.array([hi0[0], -lo0[1], hi0[2]])
        if abs(lo0[1] + hi0[1]) > 1.0:                       # off the mid-plane: look for its mirror twin
            for nm, p in P0.items():
                if nm.startswith("node ") and nm != f"node {part}" and p.get("mesh"):
                    lo, hi = drawn(p).bounds
                    if np.abs(lo - mlo).max() < 0.5 and np.abs(hi - mhi).max() < 0.5:
                        twin = nm; break
        if twin:
            gm = g.copy(); gm.apply_transform(np.diag([1.0, -1.0, 1.0, 1.0]))
            if gm.volume < 0:
                gm.invert()
            tf = os.path.join(work, f"{part}_drone_twin.stl"); gm.export(tf)
            P[twin].update(mesh=tf); P[twin].pop("pose", None)
        out["twin"] = twin
        a2 = os.path.join(work, "overseer_duet.grown_l2.assembly.json")
        json.dump(A, open(a2, "w"), indent=1)
        out["after"] = {f"{d:g} deg": share(a2, d) for d in grids}
        out["change_pct"] = {g: {m: round(out["after"][g][m] - out["before"][g][m], 3) for m in ("normal", "negative")} for g in out["before"]}
    except Exception as e:                                   # noqa: BLE001
        out["err"] = repr(e)[:600]
    return out


def post(part, pas, d, work, s, h_check=None):
    S_ = os.path.join("duet/overseer/topo", pas, part)
    row = dict(node=part, run=os.path.basename(d), mass_g=s.get("mass_topo_g"), drawn_g=s.get("mass_drawn_g"),
               worst_drawn=s.get("worst_drawn"), worst_topo=s.get("worst_topo"), accepted=s.get("accepted"))
    drone, pr = os.path.join(d, f"{part}_drone.stl"), os.path.join(d, f"{part}_print.stl")
    if not (os.path.exists(drone) and os.path.exists(pr)):
        row.update(ok=False, why=f"no mesh ({str(s.get('fail') or s.get('status'))[:300]})")
        return row
    # the gate and the 2.0 wall on the exact print file and on its x-mirror (the twin, as printset.py writes it)
    import trimesh
    m = trimesh.load(os.path.join(ROOT, pr), force="mesh")
    m.apply_transform(np.diag([-1.0, 1.0, 1.0, 1.0]))
    if m.volume < 0:
        m.invert()
    mp = os.path.join(work, f"{part}_print_mirror.stl"); m.export(mp)
    row["solid"] = {}
    for k, f, ex in (("solid_check_print", pr, []), ("wall2_print", pr, ["--erode", "1.0"]),
                     ("solid_check_mirror", mp, []), ("wall2_mirror", mp, ["--erode", "1.0"])):
        rc, txt = run([sys.executable, "nox/solid_check.py", f] + ex)
        line = txt.strip().splitlines()[-1] if txt.strip() else ""
        row["solid"][k] = " PASS " in line
        row.setdefault("solid_lines", {})[k] = line[:400]
    # the requirement on every case
    rj = os.path.join(d, "req_check.json")
    rc, txt = run([sys.executable, "duet/tools/node_req_check.py", S_, "--drone", drone, "--out", rj] +
                  (["--h", h_check] if h_check else []))
    rq = json.load(open(os.path.join(ROOT, rj))) if os.path.exists(os.path.join(ROOT, rj)) else {}
    row["req"] = {f: x.get("index") for f, x in (rq.get("families") or {}).items()}
    row["req_pass"] = bool(rq.get("passes"))
    row["pullout"] = max((x["ratio"] for x in rq.get("sockets", [])), default=None)
    if not rq:
        row["req_err"] = txt[-600:]
    # no grown solid in a sensor field
    fj = os.path.join(d, "fields.json")
    rc, txt = run([sys.executable, "duet/tools/node_room_fields.py", "overseer", part, "--pass", pas, "--build", work, "--mesh", drone,
                   "--out", fj])
    if os.path.exists(os.path.join(ROOT, fj)):
        F = json.load(open(os.path.join(ROOT, fj)))["fields"]
        if any("less its shadow" in nm for nm in F):      # full26_l2s (nodes12): the shadow of main()'s 75 deg L2 cone is the node's
            F = {nm: f for nm, f in F.items() if not nm.startswith("L2 field (75")}   # room; the L2 is judged on its field less the
        # shadow. Growth = the mesh in a field beyond what was fixed there (NA / S0 sit in the L2's field as drawn)
        row["fields_grown_mm3"] = round(sum(max(0.0, float(x) - float(f.get("fixed_in_field_mm3", 0.0))
                                                - (1.0 if float(f.get("fixed_in_field_mm3", 0.0)) > 0 else 0.0))
                                            for f in F.values() for k, x in f.items() if k.endswith(".stl")), 2)
        row["fields_room_mm3"] = round(sum(float(f.get("room_in_field_mm3", 0.0)) for f in F.values()), 2)
    else:
        row["fields_err"] = txt[-600:]
    # full26_l2s (the coordinator, 5 Dec): the node grows in the L2 field's shadow, so the L2's blocked share is read on the drone as
    # drawn and with the grown node (and its mirror twin) in place; it must not rise (M)
    if os.path.exists(os.path.join("duet/overseer/topo", pas, f"l2_shadow_{part}.stl")):
        row["l2_blocked_pct"] = l2_blocked(part, drone, work)
    # each socket's bonded depth (node_skin_check), then the assembled landing v1 with those depths
    sk = os.path.join(d, "skin_check.json")
    rc, txt = run([sys.executable, "duet/tools/node_skin_check.py", S_, drone, "--out", sk])
    ks = []
    if os.path.exists(os.path.join(ROOT, sk)):
        FR = json.load(open(os.path.join(work, "overseer_duet.frame.json")))
        for r in json.load(open(os.path.join(ROOT, sk)))["sockets"]:
            other = r["socket"].split()[-1].split("-")[-1]
            fd = frame_depth(FR, part, other) or r["depth_mm"]
            k = min(r["depth_mm"], r["L_full_mm"]) / fd
            if abs(k - 1.0) > 0.005:
                ks.append(f"{other}:{k:.3f}")
    else:
        row["skin_err"] = txt[-600:]
    lab = row["run"].replace(pas + "_", "")
    spec = f"{lab}={d}" + ("@" + ",".join(ks) if ks else "")
    row["landing_spec"] = spec
    rc, txt = run([sys.executable, "duet/tools/node_landing.py", "overseer", part, "--models", "v1", "--out", os.path.join(d, "landing_v1.json"),
                   "--run", spec, "--base", work])
    L1 = last_json(txt) or {}
    row.update(land_v1_cm=L1.get("worst_cm"), land_v1_fail=L1.get("worst_fail"), land_v1_node_cm=L1.get("node_min_req_cm"), land_v1_rc=L1.get("rc"))
    if not L1:
        row["land_v1_err"] = txt[-600:]
    if part == "B7":                       # the 30 cm dynamic landing of the front foot (counts as failing until the assembly passes)
        rc, txt = run([sys.executable, "duet/tools/node_landing.py", "overseer", part, "--models", "l30", "--out", os.path.join(d, "landing30.json"),
                       "--run", spec, "--base", work])
        L2 = last_json(txt) or {}
        row["l30"] = {k: L2.get(k) for k in ("worst_u", "passes", "worst_fail", "worst_case", "node_k_need", "node_k_socket", "node_passes")}
        if not L2:
            row["l30_err"] = txt[-600:]
    # the print-face rule (Spark 6 Dec, duet/tools/print_face.py): an organic node may print on supports, but none on, landing in or
    # through a socket bore, insert, screw hole or seat; on a fail it tries 26 directions (a 180 deg turn keeps the layer planes, so
    # the rating stands: it passes; any other direction needs its own setup)
    pf = os.path.join(d, "print_face.json")
    rc, txt = run([sys.executable, "-c", "import sys, json; sys.path.insert(0, 'duet/tools'); import print_face as P; "
                   "A, F = json.load(open(P.ASM)), json.load(open(P.FRAME)); "
                   "r = P.run_one(dict(part=sys.argv[1], file=sys.argv[2], drone=sys.argv[3], source='node_job', copies=[]), A, F, "
                   "orient=True, pics=False); json.dump(r, open(sys.argv[4], 'w'), indent=1, "
                   "default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))",
                   f"node {part}", os.path.join(ROOT, pr), os.path.join(ROOT, drone), os.path.join(ROOT, pf)])
    if os.path.exists(os.path.join(ROOT, pf)):
        P_ = json.load(open(os.path.join(ROOT, pf)))
        ors = P_.get("orientations") or []
        flip = next((o for o in ors if o["ok"] and o["same_layers"]), None)
        row["print_face"] = dict(passes=bool(P_.get("pass")), error=P_.get("error"),
                                 hits=sum(h.get("cells", 0) for h in P_.get("support_hits", [])),
                                 flip_clear=flip["down_in_file"] if flip else None,
                                 best=[(o["down_in_file"], o["ok"], o["same_layers"], o["hits"]) for o in ors[:4]])
        row["print_face_ok"] = bool(P_.get("pass") or flip)
    else:
        row["print_face_ok"] = False
        row["print_face_err"] = txt[-600:]
    row["ok"] = bool(all(row["solid"].values()) and row["req_pass"] and row.get("fields_grown_mm3", 1) == 0 and row.get("land_v1_rc") == 0
                     and (row.get("land_v1_node_cm") is None or row["land_v1_node_cm"] >= 30.0) and row["print_face_ok"])
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--part", required=True)
    ap.add_argument("--pass", dest="pas", required=True)
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--layout", default="", help="a nose layout (duet/tools/nose_layout.py letters); the pass is rq_<variant>_<layout>")
    ap.add_argument("--minutes", type=float, default=335.0, help="the job's limit (the run list's minutes)")
    ap.add_argument("--post-only", action="store_true", help="the checks on a committed run folder")
    ap.add_argument("--h-scale", type=float, default=H_SCALE, help="the run's grid over the setup's (the roll-out's 2.25 / 1.95; 1.0 "
                    "runs on the check's own grid: the first GitHub runs read 15 %% coarser than node_req_check and under-read, T3's "
                    "RC-T3 handling 0.942 in the run, 1.286 in the check)")
    ap.add_argument("--h-abs", type=float, default=0.0, help="the run's grid in mm, whatever the setup's (nodes10: the parts' h 1.0); "
                    "its own folder <pass>_a<scale>h<h x 100>, the requirement checked on it")
    ap.add_argument("--all-cases", action="store_true", help="the run on every case the check rates (setup.json cases_all), not each "
                    "family's governing cases picked on the drawn node: the first GitHub runs (5 Dec) failed on handling cases they never "
                    "saw (T1, T3, B2, RB at a long rod's middle); run folders <pass>_a<scale x 100>")
    ap.add_argument("--set", dest="sets", action="append", default=[], help="key=value for topo_run's Settings (nodes12: finish=drawn keeps "
                    "the drawn bodies whole; the organic finish keeps them as 2.5 mm skins and left B1's and T2's walls at 1.1 to 1.6 "
                    "round the cuts, as on pod 1); the run's folder gets a suffix per setting (finish=drawn: fd)")
    ap.add_argument("--sfx", default="", help="a suffix on the run's folder (nodes13, 6 Dec: mf, the merged frame: the KB lugs and the "
                    "front arm tube; a run on a new frame never lands in an older frame's folder)")
    a = ap.parse_args()
    os.chdir(ROOT)
    part, pas = a.part, a.pas
    if a.layout and not pas.endswith("_" + a.layout):
        raise SystemExit(f"pass {pas} is not on layout {a.layout}")
    tag = ("a" if a.all_cases else "q") + f"{int(round(a.scale * 100))}"
    # a finer grid than the check's (h-scale under 1; nodes9, 5 Dec: T2's drawn node reads 0.78 / 2.71 / 3.18 at h 1.4 / 1.2 / 1.0,
    # thin skins in bending under-read on a coarse grid): its own folder <pass>_a<scale>h<h-scale x 100>, and the requirement checked
    # on the run's grid (post)
    fine = a.h_scale < 0.999 or a.h_abs > 0
    if a.h_abs > 0:                         # nodes10 (5 Dec): every node on the parts' grid, h 1.0 mm: <pass>_a<scale>h100
        tag += f"h{int(round(a.h_abs * 100))}"
    elif fine:
        tag += f"h{int(round(a.h_scale * 100))}"
    for kv in a.sets:                       # a run with other settings never lands in an older run's folder
        k_, v_ = kv.split("=", 1)
        tag += {"finish=drawn": "fd"}.get(kv, "".join(w[0] for w in k_.split("_")) + v_.replace(".", "p")[:6])
    tag += a.sfx
    d = os.path.join("duet/overseer/topo_runs", part, f"{pas}_{tag}")
    work = os.path.join(ROOT, "duet/gh_runs/work", f"{part}_{pas}_{tag}")
    os.makedirs(d, exist_ok=True); os.makedirs(work, exist_ok=True)
    say(f"{part} {pas} {tag} on {NPROC} cores; layout {a.layout or 'as committed'}")
    try:
        import pypardiso  # noqa: F401
        say("pypardiso here")
    except ImportError:
        say("no pypardiso: the engine's default solver")
    build(work, a.layout, part, pas)
    sd = os.path.join("duet/overseer/topo", pas, part)
    if a.layout:                            # the layout's setup goes back with the result
        shutil.copytree(sd, os.path.join(d, "setup"), dirs_exist_ok=True)
        os.makedirs(os.path.join(d, "setup_pass"), exist_ok=True)
        for f in glob.glob(os.path.join("duet/overseer/topo", pas, "*.json")) + glob.glob(os.path.join("duet/overseer/topo", pas, "l2_shadow_*.stl")):
            shutil.copy(f, os.path.join(d, "setup_pass"))
        if os.path.isdir(os.path.join(work, "layout")):
            shutil.copytree(os.path.join(work, "layout"), os.path.join(d, "layout"), dirs_exist_ok=True)
    js = json.load(open(os.path.join(sd, "setup.json")))
    if a.all_cases and js.get("cases_all"):          # this checkout's setup only (the committed one keeps its governing cases)
        js["cases_gov"] = [c["name"] for c in js["cases"]]; js["cases"] = js["cases_all"]
        json.dump(js, open(os.path.join(sd, "setup.json"), "w"), indent=1)
        say(f"all cases: {len(js['cases'])} (governing {len(js['cases_gov'])})")
    h = a.h_abs if a.h_abs > 0 else round(js["h"] * a.h_scale, 2)
    gen = round((js["orig_mm3"] - js["rod_room"]["fixed_mm3"]) / 1000.0, 2)
    if gen <= 0.5:                          # the fixed bodies outweigh the drawn node: offer the fixed bodies' 15 %
        gen = round(0.15 * js["rod_room"]["fixed_mm3"] / 1000.0, 2)
    g = round(a.scale * gen, 2)
    sm = os.path.join(d, "summary.json")
    if not a.post_only:
        tl = max(1800, int(a.minutes * 60 - (time.time() - T0) - RESERVE_S))
        say(f"h {h}, gen {gen} cm3 x {a.scale} = {g}, time limit {tl} s")
        rc, _ = run([sys.executable, "duet/overseer/topo_run.py", part, "--pass", pas, "--h", h, "--tag", tag, "--gen-scale", a.scale,
                     "--time-limit", tl, "--max-worst", "1.0"] + CAPS + [x for kv in a.sets for x in ("--set", kv)] + ["--gen", g], capture=False)
        say(f"topo_run rc {rc}")
        if rc is not None and (rc < 0 or rc == 137):      # killed (memory): keep the checkpoints, the next attempt resumes
            sys.exit(137)
        for f in glob.glob(os.path.join(d, "*ck*.npz")) + glob.glob(os.path.join(d, f"{part}_view.stl")):
            os.remove(f)
    s = json.load(open(sm)) if os.path.exists(sm) else {}
    say(f"run: mass {s.get('mass_drawn_g')} -> {s.get('mass_topo_g')} g, worst {s.get('worst_drawn')} -> {s.get('worst_topo')}, "
        f"accepted {s.get('accepted')}")
    row = post(part, pas, d, work, s, h_check=h if fine else None)
    row.update(h=h, gen_cm3=g, scale=a.scale, layout=a.layout or None, sets=a.sets or None, run_cases=len(js["cases"]), job_s=round(time.time() - T0))
    json.dump(row, open(os.path.join(d, "post.json"), "w"), indent=1, default=float)
    say("POST", json.dumps({k: row.get(k) for k in ("node", "run", "ok", "mass_g", "drawn_g", "req", "req_pass", "solid", "fields_grown_mm3",
                                                     "land_v1_node_cm", "l30")}, default=float))


if __name__ == "__main__":
    main()
