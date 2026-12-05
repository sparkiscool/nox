"""Run Spark's v2 topology engine (duet/topo, vendored read-only from noxen d9773ad) on one Duet Scout part from its setup
(duet/scout/topo/<pass>/<part>/, written by topo_prep.py), then gate and record it.

  python3 duet/scout/topo_run.py <part> --pass pass1 --smoke            # ~3 iterations a stage: s / iteration, peak memory, the drawn index
  python3 duet/scout/topo_run.py <part> --pass pass1 --time-limit 14000  # the full run -> runs/duet_scout_topo/<part>/<pass>/

After the engine: nox/solid_check.py on the exact file (the gate, erode 0.9) and again at erode 1.0 (no wall under 2.0 mm); the drawn
part's own strength on the same grid and cases (topo.build.strength on orig.stl); the print-pose STL (<part>_print.stl, build axis
+z, on the bed) and the drone-pose STL (<part>_drone.stl, R^T). result.json carries fmm_path (skfmm or the scipy fallback) and the
factor path (pardiso or splu). Acceptance (summary.json "accepted"): gate PASS on the exact file, no wall under 2.0, worst index no
worse than the drawn part's (or under 1 where the drawn part reads none).
"""
import os, sys, json, time, argparse, subprocess, hashlib
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DUET = os.path.dirname(HERE)
ROOT = os.path.dirname(DUET)
sys.path.insert(0, DUET)                 # `topo` = duet/topo (v2), never nox/topo
import trimesh                           # noqa: E402
import manifold3d as mf                  # noqa: E402

# DEFAULT h (3 Dec, M7 smokes on this box, 3 runs sharing 4 cores, splu): h 0.8 read 25 s / it light and 75 s / it with the built hold on
# (41.7k dofs), mg at 0.8 12 s light; h 1.0 read 5.6 / 16.5 s (21.9k dofs). Each part's h keeps (room + drawn) / h^3 near 8k cells (M7 at
# 1.0) so a full pass-1 run fits by 13:30 UTC, clamped to 1.0 .. 2.5; the core takes 2.5 (860k mm3 of room) on its own lane.
# 09:20 (smokes on a box the other workers keep at a load of 6 on 4 cores): head at 1.6 read 40 s / it light and 125-180 held on 51k
# dofs, B3 at 1.8 30 / 92 on 33k; the direct solve grows ~ dofs^2, so the big ones go to multigrid and a coarser h (DEFAULT).
H_DEFAULT = dict(T0=1.25, T2=1.25, M1=1.1, M3=1.1, M7=1.0, B0=1.1, B1=1.5, B2=1.1, B3=2.0, B7=1.3, pod1=1.2, pod2=1.2,
                 core=2.5, head=2.0, cradle=1.4)   # core v2 (shell room, 147 cm3 design): 11.6k cells at 2.5
H_DEFAULT.update(LEDL1=0.8, LEDL2=0.8)   # pass 4: the LED clips (a 3 mm rod's C-clip and an O11 ring, ~30 mm across)
# pass 4 (3 Dec, Spark: "what's the point of topology if your cubes and rectangles are stronger and better"): pass 1 to 3 compared at
# unequal mass. Passes 2 and 3 drew each bumper node whole (design.py's node solid: hub, collars, seat; B1 6.57 cm3 drawn against its
# 4.85 cm3 part, 0.00 cm3 of it opened by the organic finish), so the engine could only add volume on top of the drawn part (gen = 10 %
# of the room, 0.82 cm3 on B1): heavier by construction (B1 7.15 g against 5.87 g) and its index the drawn one's plus build noise
# (0.095 against 0.086). The full runs were also cut to 300 to 800 s (PASS_CAPS max_stage 15, hold_stage 20) and stopped half
# converged. Pass 4 draws interfaces only (topo_prep.py --v4) and sets the generated volume so the part weighs what the drawn part
# does: gen = drawn part - interfaces, both exact (setup.json orig_mm3 - drawn_net_mm3), times GEN_SCALE; no stage caps.
GEN_SCALE = 1.0
BOUND_HEAD = 1.04          # pass 6: an interface-bound part's generated volume up to 1.04 x ref less its interfaces
BOUND_SHARE = 0.10        # pass 5: drawn part less interfaces under this share of it = interface-bound
GEN_FLOOR = 0.15          # cm3: a part whose interfaces are nearly all of it still gets this much to join them (pods, the LED clips)
NEAR_SYM = ("core", "head", "cradle")    # centre parts whose interfaces are not mirrored (held parts, the servo / pin sides): near_sym
SKIN_V4 = 2.8             # the organic finish's functional skin (engine 2.5): the WALL_MIN collars (2.6) stay whole as skins
MIRROR_TOL = 0.5          # mm: a centre-line part's surface off its own y-mirror (acceptance, pass 4)
MASS_TOL = 1.10           # acceptance (pass 4): the topology part at most 10 % over the drawn part's mass
# 10:40: multigrid off again (DEFAULT direct): on these grids (odd sizes, one level) its CG hit 300 iterations with residuals up to
# 12 (B3 pass 1), 8.8 (B1 smoke), 5.0 (head), 2.3 (core), so those solves were wrong; direct splu is exact, B3 at h 2.0 is 24k dofs.
BACKEND = {}
# DEFAULT pass-1 time box (3 Dec): every part must end by 13:30 UTC on two or three shared cores, so each beta stage stops at 15
# iterations (engine default min 10 / max 35) and each held stage at 20 (default 50; the engine notes a held run needs ~15 more).
# A part whose field is still moving then is built as it stands and gated like any other; pass 2 lifts the caps where time allows.
PASS_CAPS = dict(min_stage=6, max_stage=15, hold_stage=20)
PART_CAPS = dict(core=dict(min_stage=10, max_stage=25, hold_stage=25))   # the core: pass 1 stopped at max_stage (it 60) unjoined (3 Dec)
NODE_H = 1.0
# g / cm3 of each part's manifest material (duet/lib/materials.py): the pods print in PCTG-CF, the rest in PCTG. The engine models every
# part as PCTG (its material table), the drawn part's index on the same grid alike, so the comparison holds; masses use the real material.
RHO = dict(pod1=1.28, pod2=1.28)


def load_man(path):
    t = trimesh.load(path, force="mesh")
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))


def setup_hash(sd):
    hs = hashlib.sha256()
    for root, _, files in sorted(os.walk(sd)):
        for f in sorted(files):
            if f.endswith((".stl", ".json")) and f not in ("drawn_strength.json", "smoke.json"):
                hs.update(f.encode()); hs.update(open(os.path.join(root, f), "rb").read())
    return hs.hexdigest()[:12]


def make_setup(sd, log=print):
    from topo import Part
    js = json.load(open(os.path.join(sd, "setup.json")))
    drawn, cuts, env = (load_man(os.path.join(sd, f"{k}.stl")) for k in ("drawn", "cuts", "env"))
    regs = {nm: load_man(os.path.join(sd, fn)) for nm, fn in js["regions"].items()}

    def setup(h):
        p = Part(js["key"], h, drawn, cuts, env, build="+z", material=js["material"], log=log)
        p.support("default", regs[js["support"]])
        for nm, lst in (js.get("supports_extra") or {}).items():
            r = None
            for q in lst:
                r = regs[q] if r is None else r + regs[q]
            p.support(nm, r)
        for c in js["cases"]:
            pcs = [(regs[nm], tuple(F)) for nm, F in c["pieces"]]
            if pcs:
                p.load_multi(c["name"], pcs, cls=c["cls"], support=c["support"], accel=c["accel"])
            else:
                p.accel_case(c["name"], c["accel"], cls=c["cls"], support=c["support"])
        return p
    return setup, js


def at_floor(line):
    """the 2.0 wall check's FAIL read only walls at the 2.0 floor (4 Dec, pass 8: at erode 1.0 the check's opening takes a 2.0 wall
    whole, so the drawn core, a gate PASS, fails it on 12 walls of 1.8 to 2.0, its rear wall at the bed's edge among them; the Hard rule
    is nothing under 2.0): one eroded body, no neck, every drawn body in it, and every thin wall it lists reading 2.0 or more, the list
    short of the check's 12-wall cap (a capped list may hide a thinner one)"""
    import ast
    try:
        info = ast.literal_eval(line[line.index(" FAIL ") + 6:].strip())
    except (ValueError, SyntaxError):
        return False
    tw = info.get("thin_walls") or []
    return bool(info.get("bodies_plain") == 1 and info.get("bodies_eroded") == 1 and not info.get("necks") and not info.get("drawn_not_in_main")
                and 0 < len(tw) < 12 and all(float(t["thick_mm"]) >= 2.0 for t in tw))


def gate(path):
    out = {}
    for tag, er in (("gate", 0.9), ("wall2", 1.0)):
        r = subprocess.run([sys.executable, os.path.join(ROOT, "nox", "solid_check.py"), path, "--erode", str(er)],
                           capture_output=True, text=True, cwd=ROOT)
        ln = (r.stdout.strip().splitlines() or [r.stderr.strip()[-300:]])[-1]
        out[tag] = dict(ok=r.returncode == 0, line=ln[:600])
        if tag == "wall2" and r.returncode != 0 and at_floor(ln):
            out[tag].update(ok=True, strict_ok=False, at_floor=True)      # walls of 2.0 only: the rule holds (see at_floor)
    return out


def drawn_strength(setup, h, gen, settings, orig, log):
    from topo import Layout
    from topo.build import strength
    from dataclasses import replace
    from topo.layout import gate_member_mm
    part = setup(h)
    s = replace(settings, min_member_mm=round(gate_member_mm(part, settings.min_member_mm, log=lambda *_: None), 2))
    L = Layout(part, gen_cm3=gen, settings=s, log=lambda *_: None)
    st = strength(L, part_mesh=trimesh.load(orig, force="mesh"), log=log)
    return dict(worst=st["worst"], worst_case=st["worst_case"], worst_at=st["worst_at"], fail=st.get("fail"),
                rows=[{k: r.get(k) for k in ("case", "inlayer", "across")} for r in st.get("rows", [])])


def bed_square(t, bed=180.0):
    """the smallest square, over turns about z (0 to 90 deg, 0.5 steps), that holds the part's footprint on the bed (its convex
    hull): (side mm, turn deg); the part fits the A1 mini when side <= 180 and its height <= 180"""
    from scipy.spatial import ConvexHull
    p = np.asarray(t.vertices, float)[:, :2]
    h = p[ConvexHull(p).vertices]
    best = (1e9, 0.0)
    for a in np.arange(0.0, 90.01, 0.5):
        r = np.radians(a); q = h @ np.array([[np.cos(r), np.sin(r)], [-np.sin(r), np.cos(r)]])
        side = float(max(q.max(0) - q.min(0)))
        if side < best[0] - 1e-9:
            best = (side, float(a))
    return round(best[0], 1), best[1]


def accept_v4(part, js, summ, out, t_print, t_drone):
    """pass 4 acceptance, all must hold: the gate (erode 0.9) and the 2.0 wall check (erode 1.0) on the exact print file, and on its
    x-mirror for one of a pair (the twin prints that file, printset.py); a centre-line part within MIRROR_TOL of its own y-mirror in the
    drone frame (the parts whose interfaces are not mirrored, core / head / cradle, report it only); the worst index no weaker than
    the drawn part's on the same grid and cases; the mass at most MASS_TOL x the drawn part's"""
    sys.path.insert(0, HERE)
    from mirror_check import mirror_offset
    r = {}
    if js.get("pair"):
        mp = os.path.join(out, f"{part}_print_mirror.stl")
        mm = t_print.copy(); mm.apply_transform(np.diag([-1.0, 1.0, 1.0, 1.0]))     # as printset.py writes the twin (still on the bed)
        if mm.volume < 0:
            mm.invert()
        mm.export(mp)
        r["gate_mirror"] = gate(mp)
        os.remove(mp)                     # (rebuilt from the print file whenever it is wanted: printset.py writes the twin's)
    if js.get("centre") or part in NEAR_SYM:
        r["mirror"] = mirror_offset(t_drone, 12000)
    wt, wd = summ.get("worst_topo"), summ.get("worst_drawn")
    md, mt = summ.get("mass_drawn_g") or 0.0, summ.get("mass_topo_g") or 0.0
    mr = max(md, summ.get("mass_ref_g") or 0.0)      # the drawn part at the wall rule (ref.stl), never under the drawn part
    why = []
    if not summ["gate"]["gate"]["ok"]:
        why.append("gate FAIL")
    if not summ["gate"]["wall2"]["ok"]:
        why.append("wall under 2.0")
    if r.get("gate_mirror") and not (r["gate_mirror"]["gate"]["ok"] and r["gate_mirror"]["wall2"]["ok"]):
        why.append("mirrored print FAIL" + ("" if r["gate_mirror"]["gate"]["ok"] else " (gate)") + ("" if r["gate_mirror"]["wall2"]["ok"] else " (2.0 wall)"))
    if js.get("centre") and r.get("mirror", {}).get("max_mm", 0.0) > MIRROR_TOL:
        why.append(f"off its mirror {r['mirror']['max_mm']} mm")
    if wt is None or (wd is not None and wt > wd + 1e-9):
        why.append(f"weaker ({wt} vs drawn {wd})")
    if mt > MASS_TOL * mr + 1e-9:
        why.append(f"heavier ({mt} g vs drawn {md} g, {mr} g at the wall rule, limit x {MASS_TOL})")
    if (summ.get("bed_square_mm") or max(summ.get("print_extent_mm") or [0])) > 180 or (summ.get("print_extent_mm") or [0, 0, 0])[2] > 180:
        why.append("over the 180 bed")
    r["accepted"] = not why
    r["accept_fail"] = why
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("part")
    ap.add_argument("--pass", dest="pas", default="pass1")
    ap.add_argument("--smoke", action="store_true")
    ap.add_argument("--smoke-it", type=int, default=2, help="iterations a stage in a smoke (DEFAULT 2; the cradle field (4 Dec): 3)")
    ap.add_argument("--h", type=float)
    ap.add_argument("--gen", type=float, help="generated volume, cm3 (default 0.9 x (drawn part - interfaces))")
    ap.add_argument("--time-limit", type=float, default=4 * 3600)
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--tag", default="", help="suffix of the run folder (a variant of the same pass)")
    ap.add_argument("--gen-scale", type=float, default=None, help="pass 4: x the equal-mass generated volume")
    ap.add_argument("--bound-head", type=float, default=None, help="pass 6: an interface-bound part's generated volume up to this x ref "
                    "less its interfaces (default BOUND_HEAD 1.04; 1.10 is the mass limit itself, the strike-3 runs: their finish read "
                    "0.95 to 0.97 of interfaces + gen in the pass 6 smokes, so the acceptance's mass check stays the guard)")
    ap.add_argument("--rebuild-from", default=None, help="build and check again from RUN_DIR/density.npz (its h and gen; the layout not rerun)")
    ap.add_argument("--resume", action="store_true", help="keep the folder's checkpoints when its last log opened with the same run line "
                    "(part, pass, h, gen, setup hash): a run cut off by a restart goes on where it stopped (3 Dec, the 23:10 container restart)")
    ap.add_argument("--export-pose", default=None, help="the engine's export_pose (bed, bed_mirror); pass 5 sets it from the setup")
    a = ap.parse_args()
    from topo import Settings, optimise
    from topo.run import parse_sets, Tee
    from topo import build as B
    sd = os.path.join(HERE, "topo", a.pas, a.part)
    out = os.path.join(ROOT, "runs", "duet_scout_topo", a.part, a.pas + ("_smoke" if a.smoke else "") + (("_" + a.tag) if a.tag else ""))
    os.makedirs(out, exist_ok=True)
    for f in ("log.txt", "summary.json", "result.json", "estimate.json"):     # a rerun of the same folder starts clean (Tee appends)
        if os.path.exists(os.path.join(out, f)):
            os.replace(os.path.join(out, f), os.path.join(out, f + ".prev"))
    import glob as _g                       # and never resumes an older run's checkpoint: the engine ties a checkpoint to part.py's sha,
    for f in ([] if a.resume else _g.glob(os.path.join(out, "*ck*.npz"))):   # which this setup (STLs, no part.py) does not have; a head
        os.remove(f)                                    # smoke at h 1.8 resumed the h 1.6 smoke's ck.npz (3 Dec: 13275 values into 10301 cells)
    log = Tee(os.path.join(out, "log.txt"))
    setup, js = make_setup(sd, log=log)
    h = a.h or H_DEFAULT.get(a.part, NODE_H)
    gen = a.gen
    if a.rebuild_from:                # the source run's grid and volume, so its density fits
        f0 = os.path.join(a.rebuild_from, "summary.json")
        if os.path.exists(f0):
            s0 = json.load(open(f0))
            h, gen = s0["h"], s0["gen_cm3"]
        elif not (a.h and a.gen):     # a run killed in its build (4 Dec: core g200, the box's memory) wrote no summary: its h and gen
            raise SystemExit("--rebuild-from a run with no summary.json needs --h and --gen (its log's gen line)")   # come from its log
    if not gen and js.get("v4"):      # pass 4: equal mass (the drawn part less its interfaces, exact), GEN_FLOOR at least; the drawn part
        ref = js.get("ref_mm3") or js["orig_mm3"]     # at the wall rule (ref) is the acceptance's mass limit only, never the target
        g0 = (js["orig_mm3"] - js["drawn_net_mm3"]) / 1000.0
        bound = bool(js.get("v5") and g0 < BOUND_SHARE * js["orig_mm3"] / 1000.0)
        if bound:
            # pass 5: an interface-bound part (its interfaces at the wall rule are all or nearly all of the drawn part: the nodes, pods,
            # LED clips) at equal mass with the drawn part brought to the wall rule (ref), so the engine gets the drawn hub's volume
            g0 = max(g0, (ref - js["drawn_net_mm3"]) / 1000.0)
            if js.get("v6"):          # pass 6 (B1, B0, pods pass 5: weaker or necked on the hub's volume alone): ref + BOUND_HEAD, inside
                g0 = max(g0, ((a.bound_head or BOUND_HEAD) * ref - js["drawn_net_mm3"]) / 1000.0)   # the 1.10 limit with the finish's 3 to 8 % (M)
            log(f"interface-bound: equal mass with the wall-rule reference ({ref:.0f} mm3)"
                + (f" x {a.bound_head or BOUND_HEAD}" if js.get("v6") else ""))
        gen = round(max(g0, GEN_FLOOR) * (a.gen_scale or GEN_SCALE), 3)
        log(f"gen (equal mass): drawn part {js['orig_mm3']:.0f} mm3 ({ref:.0f} at the wall rule), interfaces {js['drawn_net_mm3']:.0f} "
            f"(exact), room {js.get('room_mm3', 0):.0f} -> {gen} cm3 (x {a.gen_scale or GEN_SCALE})")
    if not gen:                       # DEFAULT: the drawn part's volume less the interfaces as the grid holds them, at least 10 % of the room
        #   for a node or pod (their collars and pads are most of the drawn node, so it needs some volume to join them) and 3 % for the
        #   core, head and cradle (at 10 % the head's 7.9 cm3 and the cradle's 4.2 would double them)
        p0 = setup(h)
        solid_mm3 = float(p0.solid.sum()) * h ** 3; room_mm3 = float(p0.design.sum()) * h ** 3
        frac = 0.03 if a.part in ("core", "head", "cradle") else 0.1   # DEFAULT: the big parts' rooms are 10-15x their drawn volume
        gen = round(max(js["orig_mm3"] - solid_mm3, frac * room_mm3) / 1000.0, 2)
        log(f"gen: drawn part {js['orig_mm3']:.0f} mm3, interfaces {solid_mm3:.0f}, room {room_mm3:.0f} -> {gen} cm3")
        del p0
    # DEFAULT audit "warn" (3 Dec): the Duet's drawn bodies are interfaces only (collars, seats, pads, contact skins), yet on these small
    # nodes they are over the audit's 30 % drawn share (M7 61 %: the collars are most of a node); every audit finding stays in result.json
    base = dict(audit="warn", backend=BACKEND.get(a.part, "direct"))
    if js.get("v4"):                  # pass 4: engine stage limits (no caps), skins that keep the WALL_MIN collars whole
        base.update(skin_mm=SKIN_V4, near_sym=a.part in NEAR_SYM and not js.get("centre"))   # pass 7: a mirrored core is held exactly symmetric
        if js.get("v5"):              # pass 5: the engine cleans and writes the print pose (and the twin's mirror of it) itself
            base.update(export_pose="bed_mirror" if js.get("pair") else "bed")
    elif not a.smoke:
        base.update(PASS_CAPS); base.update(PART_CAPS.get(a.part, {}))
    if a.export_pose is not None:
        base["export_pose"] = a.export_pose
    sets = dict(base, **parse_sets(a.set))
    if a.smoke:
        # 09:55: 2 iterations a stage (was 3): a node's smoke read 15 min (B3 947 s, B1 ~16 min) of which the held stages are most,
        # and every smoke delays a full run on a shared box; 2 still gives the light and the held rate (each stage's first is a warm-up)
        sets = dict(sets, **dict(min_stage=a.smoke_it, max_stage=a.smoke_it, hold_stage=a.smoke_it, early_beta=0))
    ds_path = os.path.join(sd, "drawn_strength.json")
    s = Settings(time_limit_s=a.time_limit, **sets)
    try:
        import pypardiso  # noqa: F401
        factor = "pardiso"
    except ImportError:
        factor = "splu (scipy; pypardiso not installed)"
    shash = setup_hash(sd)
    extra = dict(fmm_path=B.FMM_PATH, factor=factor, setup_hash=shash, pass_=a.pas, print_build_axis="+z (print frame)",
                 print_down_drone=js["print_down_drone"], R_drone_to_print=js["R_drone_to_print"], engine="noxen d9773ad topo v2 (duet/topo copy)")
    head = f"duet scout topo: {a.part} pass {a.pas} h {h} gen {gen} cm3 fmm {B.FMM_PATH} factor {factor} setup {shash}"
    log(head)
    if a.resume:                                        # --resume: the checkpoints stay only for the very same run line
        prev = os.path.join(out, "log.txt.prev")
        first = next((ln.strip() for ln in open(prev) if "duet scout topo:" in ln), "") if os.path.exists(prev) else ""
        cks = _g.glob(os.path.join(out, "*ck*.npz"))
        if cks and first.endswith(head):
            log(f"resume: {len(cks)} checkpoint(s) of the same run line kept; the layout goes on from them")
        else:
            for f in cks:
                os.remove(f)
            if cks:
                log(f"resume: the last log opened with another run line ({first[:120]}); {len(cks)} checkpoint(s) removed, a fresh start")
    drawn = None
    if os.path.exists(ds_path):
        drawn = json.load(open(ds_path))
        if drawn.get("h") != h or drawn.get("setup_hash") != shash:
            drawn = None
    if drawn is None:
        t0 = time.time()
        try:
            drawn = drawn_strength(setup, h, gen, s, os.path.join(sd, "orig.stl"), log)
        except Exception as e:                                    # noqa: BLE001
            drawn = dict(worst=None, fail=f"{type(e).__name__}: {str(e)[:300]}")
        if os.path.exists(os.path.join(sd, "ref.stl")):          # pass 4: the drawn part at the wall rule, reported beside it
            try:
                drawn["ref"] = drawn_strength(setup, h, gen, s, os.path.join(sd, "ref.stl"), log)
            except Exception as e:                                # noqa: BLE001
                drawn["ref"] = dict(worst=None, fail=f"{type(e).__name__}: {str(e)[:300]}")
        drawn.update(h=h, setup_hash=shash, s=round(time.time() - t0, 1))
        json.dump(drawn, open(ds_path, "w"), indent=1, default=str)
    log(f"drawn part on the same grid and cases: worst {drawn.get('worst')} in {drawn.get('worst_case')} ({drawn.get('fail') or 'ok'})")
    max_worst = max(0.5, float(drawn["worst"] or 0.0)) if drawn.get("worst") else 1.0
    t0 = time.time()
    try:
        if a.rebuild_from:
            from topo.run import rebuild
            extra["rebuilt_from_run"] = os.path.relpath(a.rebuild_from, ROOT)
            res = rebuild(setup, h, gen, a.rebuild_from, out, js["key"], settings=s, log=log, extra=extra)
        else:
            res = optimise(setup, h, gen, out, js["key"], settings=s, coarse=True, git=False, log=log, extra=extra, max_worst=max_worst)
    except Exception as e:                                        # noqa: BLE001  (an audit refusal, a reachability error)
        import traceback
        res = dict(name=js["key"], status="refused", fail=f"{type(e).__name__}: {str(e)[:2000]}", solid_ok=False, mass_g=None,
                   strength=dict(worst=None), **extra)
        log("REFUSED: " + res["fail"]); log(traceback.format_exc()[-3000:])
        json.dump(res, open(os.path.join(out, "result.json"), "w"), indent=1, default=str)
    stl = os.path.join(out, f"{js['key']}.stl")
    summ = dict(part=a.part, name=js["name"], pas=a.pas, smoke=a.smoke, interface_bound=locals().get("bound", False), h=h, backend=s.backend, caps=dict(min_stage=s.min_stage,
                max_stage=s.max_stage, hold_stage=s.hold_stage), time_limit_s=a.time_limit, gen_cm3=gen, setup_hash=shash, fmm_path=B.FMM_PATH,
                factor=factor, print_down_drone=js["print_down_drone"], status=res.get("status"), fail=res.get("fail"),
                engine_solid_ok=res.get("solid_ok"), mass_topo_g=res.get("mass_g"),
                mass_drawn_g=round(js["orig_mm3"] * RHO.get(a.part, 1.21) * 1e-3, 2), mass_engine_g=res.get("mass_g"), worst_topo=(res.get("strength") or {}).get("worst"),
                worst_topo_case=(res.get("strength") or {}).get("worst_case"), worst_drawn=drawn.get("worst"),
                worst_drawn_case=drawn.get("worst_case"), worst_ref=(drawn.get("ref") or {}).get("worst"),
                mass_ref_g=round(js["ref_mm3"] * RHO.get(a.part, 1.21) * 1e-3, 2) if js.get("ref_mm3") else None, total_s=round(time.time() - t0), peak_gb=res.get("peak_gb"),
                iterations=len((res.get("layout") or {}).get("hist") or []) if isinstance(res.get("layout"), dict) else None)
    if os.path.exists(stl):
        import shutil
        zs = ((res.get("export_cleanup") or {}) if isinstance(res.get("export_cleanup"), dict) else {}).get("z_shift")
        pf = os.path.join(out, f"{a.part}_print.stl")
        t = trimesh.load(stl, force="mesh")
        if zs is not None:            # pass 5: the engine's file is the print pose (the one its cleanup read): copied byte for byte
            shutil.copyfile(stl, pf)
            pp = t
            t = t.copy(); t.apply_translation([0, 0, -zs])            # back in the setup's print frame
        else:
            pp = t.copy(); pp.apply_translation([0, 0, -pp.bounds[0][2]]); pp.export(pf)
        summ["gate"] = gate(pf)      # the exact print file (pass 4 and before: the engine's file, which the print file moved)
        summ["gate_engine_file"] = gate(stl) if zs is None else "the print file"
        summ["export_pose"] = (res.get("export_cleanup") or {}).get("posed") if isinstance(res.get("export_cleanup"), dict) else None
        R = np.asarray(js["R_drone_to_print"], float); T = np.eye(4); T[:3, :3] = R.T
        dd = t.copy(); dd.apply_transform(T); dd.export(os.path.join(out, f"{a.part}_drone.stl"))
        summ["print_extent_mm"] = np.round(pp.extents, 1).tolist()
        summ["bed_square_mm"], summ["bed_turn_deg"] = bed_square(pp)     # step 23's core is 181.9 long: it fits turned 45 deg (144.5)
        summ["mass_topo_g"] = round(float(t.volume) * RHO.get(a.part, 1.21) * 1e-3, 2)   # the row's own material, as the drawn mass
        wt, wd = summ["worst_topo"], summ["worst_drawn"]
        summ["accepted"] = bool(summ["gate"]["gate"]["ok"] and summ["gate"]["wall2"]["ok"] and wt is not None and
                                ((wd is not None and wt <= wd + 1e-9) or (wd is None and wt < 1.0)) and summ["bed_square_mm"] <= 180
                                and summ["print_extent_mm"][2] <= 180)
        if js.get("v4"):
            summ.update(accept_v4(a.part, js, summ, out, trimesh.load(pf, force="mesh"), dd))
    else:
        summ["accepted"] = False
    json.dump(summ, open(os.path.join(out, "summary.json"), "w"), indent=1, default=str)
    log("SUMMARY " + json.dumps(summ, default=str))


if __name__ == "__main__":
    main()
