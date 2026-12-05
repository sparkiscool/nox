"""Overseer V2 TPU field (5 Dec; duet/overseer/TPU_V2.md): the feet's and tops' force curves, their count, place, footprint and
height, the TPU soft core mount and their combinations, each on V2 with the joint pick ("overseer+j": duet/joints' overseer_through)
in the landing model v2 (dynamic, CAP_V2; duet/tests/soft_mount.py's DynIso, which is landing_model.Dyn with nothing isolated).

  laws            every pad variant's force curve, grams and energy (tpu2.py, E): duet/results/tpu2/laws.json
  screen [ids]    each candidate dropped from 30 cm on the five governing landings (tilt 20 and 30 at az 135, one foot first on
                  XB2 and XB1 at 30 deg, flat), the cases within 1.6 x the lowest dropped again at the height the first drop
                  points to (secant in sqrt(h)), side and front hits at 1.5 m/s; --jobs n runs n at once under the memory gate
  final ids       landing_model.run_v2 with the eight 30 deg tilts added (as duet/joints' full runs), a flat rebound from 30 cm,
                  hits in three directions and the modes: duet/results/tpu2/final_<id>.json
  collect         durability, the pick and its runners-up: duet/results/overseer_v2_tpu_field.json
  gh n items      a GitHub Actions job (duet/gh_runs/overseer_tpu.json): "<cmd>:<id>" items n at a time into TPU2_SAVE
  gather          the GitHub runs' results (duet/results/tpu2/gh/<run>/, after duet/gh_runs/pull.py) copied into duet/results/tpu2

Heights are the drop height (cm) at which the peak utilisation reaches 1 (F); grams are the whole drone's (F model's masses: frame
json + the part's E grams). Run at nice 10.
"""
import copy, json, math, os, subprocess, sys, time, resource
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[_v] = "1"
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import warnings  # noqa: E402
warnings.filterwarnings("ignore")
import numpy as np  # noqa: E402

from duet.overseer import tpu2 as T2  # noqa: E402

DRONE = "overseer+j"
OUT = os.path.join(ROOT, "duet", "results", "tpu2")
FIELD = os.path.join(ROOT, "duet", "results", "overseer_v2_tpu_field.json")
# GitHub Actions (Spark 5 Dec: heavy runs off the box; duet/gh_runs/overseer_tpu.json): a job writes its screens, skids and finals
# under TPU2_SAVE (its run folder, the artifact), and `gather` copies them back into OUT after duet/gh_runs/pull.py
SAVE = os.path.abspath(os.environ.get("TPU2_SAVE") or OUT)


def save_path(*parts):
    p = os.path.join(SAVE, *parts)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    return p
H0 = 30.0                                   # cm, the first drop (the target, DEFAULT 4 Dec)
V_WALL = 1.5                                # m/s, Spark 4 Dec
CASES = ["tilt20 az135", "tilt30 az135", "one foot XB2 tilt 30", "one foot XB1 tilt 30", "flat"]
PEAK_RSS_GB = 0.75                          # measured: 626 MB (probe, 6 drops), + isolators (E)
WATCH = ["B7-B0", "B6-B7", "B1-CS+", "B0-B1", "T7-T0", "B7-CM"]     # joints whose peaks the rows carry

ROLE = {"B": "feet", "T": "tops"}
# the top ring bare (Spark 5 Dec: "we don't need bumpers on the none bottom nodes I mainly worry about landing"; v2.py TOP_RING): every
# candidate is screened with T0 .. T7 as bare nodes, their seats gone (g per node: the seated node minus the bare one, M, design.main
# builds of 5 Dec); the domes' own grams leave with the tips
BARE = tuple(f"T{i}" for i in range(8))
BARE_DM = {"T0": -2.64, "T1": -2.50, "T2": -2.80, "T3": -2.59, "T4": -2.59, "T5": -2.80, "T6": -2.50, "T7": -2.64}
INF = T2.TODAY


# ------------------------------------------------------------------------------------------------ the field
def P(role, **kw):
    q = copy.deepcopy(INF[role]); q.update(kw); return q


def field():
    """every candidate: feet / tops part specs (tpu2.py; None = today's), feet_tilt (deg off vertical for the six splayed feet,
    today 15), drop (bumpered nodes left bare), fuse (N, mm) on the feet, iso (a soft_mount_field candidate), node_dm (g of PCTG
    added at each bumpered node of that role: a wider face)"""
    C = []

    def add(cid, fam, label, **kw):
        C.append(dict(id=cid, family=fam, label=label, **kw))
    B, T = (lambda **k: P("B", **k)), (lambda **k: P("T", **k))
    # 1. the feet's force curve (today's place, footprint and height)
    add("F00", "curve", "today: 5 mm at 15 % over 20 %")
    add("F01", "curve", "one rate 20 %", feet=B(layers=[(0, 0.20)]))
    add("F02", "curve", "one rate 22 %", feet=B(layers=[(0, 0.22)]))
    add("F03", "curve", "7 mm at 15 % over 20 %", feet=B(layers=[(0, 0.15), (7, 0.20)]))
    add("F04", "curve", "3 mm at 15 % over 20 %", feet=B(layers=[(0, 0.15), (3, 0.20)]))
    add("F05", "curve", "5 mm at 15 % over 22 %", feet=B(layers=[(0, 0.15), (5, 0.22)]))
    add("F06", "curve", "8 mm at 15 % over 25 %", feet=B(layers=[(0, 0.15), (8, 0.25)]))
    add("F07", "two-step", "two-step: 15 / 20 %, stop 30 % under 9 mm", feet=B(stop=(9.0, 0.30, 11.0)))
    add("F08", "two-step", "two-step: 15 / 20 %, stop 40 % under 10 mm", feet=B(stop=(10.0, 0.40, 11.0)))
    add("F09", "two-step", "two-step: 3 mm at 15 % over 20 %, stop 35 % under 9 mm", feet=B(layers=[(0, 0.15), (3, 0.20)],
                                                                                       stop=(9.0, 0.35, 11.0)))
    add("F10", "two-step", "two-step, parallel: ring 20 %, centre 35 % 4 low", feet=B(layers=[(0, 0.20)], step=(9.0, 4.0, 0.35, 1)))
    add("F11", "graded", "graded 12 / 18 / 24 %", feet=B(layers=[(0, 0.12), (4, 0.18), (9, 0.24)]))
    add("F12", "shape", "cubic 3D infill, 15 / 20 %", feet=B(pattern="cubic"))
    add("F13", "shape", "gyroid, 15 / 20 %", feet=B(pattern="gyroid"))
    add("F14", "shape", "concentric 30 %", feet=B(pattern="concentric", layers=[(0, 0.30)]))
    add("F15", "shape", "bellows wall 1.2", feet=B(kind="bellows", layers=[(0, 0.20)], wall=1.2))
    add("F16", "shape", "frustum top 10", feet=B(kind="frustum", at=10.0))
    # 2. height, footprint, place, count
    add("F20", "height", "crown 25", feet=B(H=25.0))
    add("F21", "height", "crown 29", feet=B(H=29.0))
    add("F22", "height", "crown 25, two-step: stop 35 % under 11 mm", feet=B(H=25.0, stop=(11.0, 0.35, 11.0)))
    add("F23", "height", "crown 29, two-step: stop 40 % under 13 mm", feet=B(H=29.0, stop=(13.0, 0.40, 11.0)))
    add("F24", "height", "crown 25, 5 mm at 15 % over 22 %", feet=B(H=25.0, layers=[(0, 0.15), (5, 0.22)]))
    add("F25", "footprint", "footprint 12", feet=B(a=12.0))
    add("F26", "footprint", "footprint 16 on a face r 13.2", feet=B(a=16.0, r_face=13.2), node_dm={"B": 0.4})
    add("F27", "place", "feet vertical", feet_tilt=0.0)
    add("F28", "place", "feet 30 deg out", feet_tilt=30.0)
    add("F29", "count", "7 feet (no XB3)", drop=["B3"])
    add("F30", "count", "6 feet (no XB1, XB5)", drop=["B1", "B5"])
    add("F31", "fuse", "today + crush fuse 900 N, 1.8 mm", fuse=(900.0, 1.8))
    # 3. the tops: none (Spark 5 Dec, the top ring bare: BARE); T01 .. T04 (tops 15 %, crown 15, 4 tops, bellows) were screened on
    # the topped drone only and leave the field
    # 4. the TPU soft core mount (duet/tests/soft_mount_field.py forms), today's bumpers; one non-TPU form for reference
    for cid, place, t, k, kw in (("I01", "full", "tpu_flex", 8, {}), ("I02", "full", "tpu_flex", 16, {}),
                                 ("I03", "full", "tpu_sleeve", 8, {}), ("I04", "lower", "tpu_flex", 8, {}),
                                 ("I05", "head", "tpu_flex", 16, {}), ("I06", "full", "tpu_flex", 8, dict(preload=15.0)),
                                 ("I07", "full", "flyability", 8, {})):
        add(cid, "soft mount", f"{place} {t.replace('_', ' ')} k{k}" + (" preload 15" if kw else ""),
            iso=dict(id=cid, place=place, type=t, k=k, **kw))
    return C


def by_id(cid):
    for c in field() + combos():
        if c["id"] == cid:
            return c
    raise KeyError(cid)


def combos():
    """round 2 (written after the screen, tpu2_field.json 'round2'): the best feet with the best tops, count and soft mount"""
    p = os.path.join(OUT, "round2.json")
    return json.load(open(p)) if os.path.exists(p) else []


# ------------------------------------------------------------------------------------------------ parts and the frame
_PART = {}


def part(spec, role):
    key = json.dumps(spec, sort_keys=True, default=str) + role
    if key not in _PART:
        q = {k: v for k, v in spec.items() if not k.startswith("_")}
        q["role"] = role
        L = T2.law(q)
        g = T2.grams(q)
        _PART[key] = dict(law=L, grams=g, top=round(T2.top(q), 3), E270=round(T2.energy(L, 270.0), 3),
                          E600=round(T2.energy(L, 600.0), 3), E1100=round(T2.energy(L, 1100.0), 3), E_all=round(T2.energy(L), 3),
                          stroke=round(L[-2][0], 2))
    return _PART[key]


def frame_data(c):
    """(frame dict, info): overseer+j with the candidate's bumper laws, tip masses and crowns, the feet's axes, the bare nodes, the
    fuse and the isolators"""
    import soft_mount as SM
    d = SM.load_data(DRONE)
    # the sockets' layer rule (frame.Model) reads each printed part's build direction from the assembly's meshes; the branch's
    # V2 rebuild (bare top ring) left overseer_duet_topo.assembly.json naming a node_t7.stl that is gone, so the rule switched
    # itself off and every socket took its in-plane capacity (1 / 0.585 = 1.7 x on B1-CS+, P1-B2, B7-B0: GitHub run 47503147212,
    # 5 Dec). The field pins the directions the local runs had (c7096fdb's assembly and meshes): duet/results/tpu2/print_dirs.json
    pdj = os.path.join(OUT, "print_dirs.json")
    if os.path.exists(pdj):
        d["print_dirs"] = json.load(open(pdj))
    nn = d["node_names"]
    pt = {r: part(c.get(ROLE[r]) or INF[r], r) for r in ("B", "T")}
    top0 = {r: part(INF[r], r)["top"] for r in ("B", "T")}
    drop = set(c.get("drop") or []) | set(BARE)
    law = {r: [list(x) for x in pt[r]["law"]] for r in ("B", "T")}
    if c.get("fuse"):
        law["B"] = T2.fuse(law["B"], *c["fuse"])
    at = {n: part(sp, n[0]) for n, sp in (c.get("feet_at") or {}).items()}      # a foot of its own at these nodes (mirror pairs)

    def pn(n):
        return at.get(n) or pt[n[0]]

    def lawn(n):
        return [list(x) for x in at[n]["law"]] if n in at else law[n[0]]
    tip_of = {}
    for s in d["springs"]:
        if s.get("role") != "bumper":
            continue
        n, x = nn[s["i"]], nn[s["j"]]
        tip_of[x] = n
        if n in drop:                                            # a bare node: the ground meets the node itself (its contact
            s["curve"] = [[1.0, 2.0], [100.0, 200.0]]; s["k_rigid"] = 2.0   # moves onto it below); the tip only rides along, on a
            # spring as soft as its mass (a 0.05 g tip on a stiff one rang the step into a 279 mm, 1e5 N artefact, 5 Dec)
        else:
            s["curve"] = lawn(n); s["k_rigid"] = lawn(n)[0][1] / lawn(n)[0][0]
    fuse_g = 0.6 if c.get("fuse") else 0.0                       # a PETG honeycomb fuse ring under the seat (E, research cand. 3)
    for m in d["masses"]:
        x = nn[m["node"]]
        if x in tip_of:
            n = tip_of[x]
            m["mass_g"] = 0.05 if n in drop else round(pn(n)["grams"]["tip"] + (fuse_g if n[0] == "B" else 0.0), 3)
        elif c.get("node_dm") and x in tip_of.values() and x[0] in c["node_dm"] and m.get("what") == "cage":
            m["mass_g"] = m["mass_g"] + c["node_dm"][x[0]]
        if x in BARE_DM and m.get("what") == "cage":
            m["mass_g"] = m["mass_g"] + BARE_DM[x]
    rch, cn = [], []
    tilt = c.get("feet_tilt")
    for i, r in zip(d["contact_nodes"], d["contact_reach"]):
        x = nn[i]
        if x not in tip_of:
            rch.append(r); cn.append(i); continue
        n = tip_of[x]; r = np.asarray(r, float); L0 = float(np.linalg.norm(r)); ax = r / L0
        if n in drop:                                              # the node's own shell, 5.5 out along the dome's axis (C)
            rch.append(np.round(ax * 5.5, 3).tolist()); cn.append(nn.index(n)); continue
        cn.append(i)
        L1 = L0 - top0[n[0]] + pn(n)["top"]
        if tilt is not None and n[0] == "B" and np.hypot(ax[0], ax[1]) > 0.05:
            h = ax[:2] / np.hypot(ax[0], ax[1]); t = math.radians(tilt)
            ax = np.array([h[0] * math.sin(t), h[1] * math.sin(t), -math.cos(t)])
        rch.append(np.round(ax * L1, 3).tolist())
    d["contact_reach"] = rch
    swap = {i: j for i, j in zip(d["contact_nodes"], cn) if i != j}
    d["contact_nodes"] = cn
    d["landing_nodes"] = [swap.get(i, i) for i in d["landing_nodes"]]
    info = dict(feet=pt["B"]["grams"], tops=pt["T"]["grams"], feet_top=pt["B"]["top"], tops_top=pt["T"]["top"],
                feet_E=dict(E270=pt["B"]["E270"], E600=pt["B"]["E600"], E1100=pt["B"]["E1100"], stroke=pt["B"]["stroke"]))
    if c.get("iso"):
        import soft_mount_field as SMF
        ic = c["iso"]
        members, group = SMF.placement(d, DRONE, ic["place"])
        sp = SMF.spec_fn(ic["type"], ic["k"], ic.get("stroke"), ic.get("preload", 0.0), ic.get("stage"), ic.get("k2"),
                         ic.get("zeta"), ic.get("rot_L2"))
        tot0 = sum(m["mass_g"] for m in d["masses"]) + sum(b["mass_g"] for b in d["rigid_bodies"])
        d = SM.with_isolators(d, DRONE, members=members, p=sp, tag=ic["id"], group=group)
        tot1 = sum(m["mass_g"] for m in d["masses"]) + sum(b["mass_g"] for b in d["rigid_bodies"])
        info["iso"] = dict(n_joints=len(members), added_g=round(tot1 - tot0, 1), type=ic["type"], k=ic["k"],
                           preload=ic.get("preload", 0.0))
    return d, info


# ------------------------------------------------------------------------------------------------ one candidate
def select(M):
    import landing_model as LM
    cs = LM.case_set(M, tilt=20.0)
    cs30 = LM.case_set(M, tilt=30.0, corners=False, flat=False, foot_tilt=0)
    allc = cs + [c for c in cs30 if c["name"].startswith("tilt30")]
    def find(nm):                    # a dropped foot's case is named after its bare node (XB1 -> B1)
        return next((c for c in allc if c["name"].startswith(nm)), None) or next(c for c in allc if c["name"].startswith(
            nm.replace(" XB", " B")))
    return [find(nm) for nm in CASES]


def member_peaks(M, H, caps):
    import landing_model as LM
    raw = LM.raw_loads(M, H["f"])
    U = LM.utils(M, caps, raw, H["buck"])
    um = U.max(axis=(0, 2))
    names = [m["name"] for m in M.members]
    top = [(names[k], round(float(um[k]), 3)) for k in np.argsort(-um)[:4]]
    w = {}
    for nm in WATCH:
        if nm in names:
            k = names.index(nm)
            w[nm] = dict(u=round(float(um[k]), 3), N=round(float(np.abs(raw["N"][:, k]).max()), 1))
    return top, w


def feet_peaks(M, D, H):
    sd = np.asarray(H["sd"], float)
    cr = np.linalg.norm(sd[:, :, :3], axis=2)
    out = []
    for q, s in enumerate(D.sp):
        if s["role"] != "bumper":
            continue
        mx = float(cr[:, q].max())
        if mx < 0.3:
            continue
        lw = s["laws"][0]
        f = np.interp(mx, [0] + [a for a, _, _ in lw.segs], [0] + [b for _, b, _ in lw.segs])
        out.append((M.node_names[s["j"]], round(mx, 2), round(float(f), 0)))
    return sorted(out, key=lambda x: -x[2])[:4]


def drop_one(M, D, c, h, caps):
    import soft_mount as SM
    (r1, r100), H, D = SM.drop(M, DRONE, c, h, list(caps), D=D)
    top, w = member_peaks(M, H, caps[0])
    import soft_mount_field as SMF
    return dict(h=round(h, 2), u=round(r1[0], 3), check=r1[1], where=str(r1[2])[:40], u100=round(r100[0], 3),
                feet=feet_peaks(M, D, H), members=top, watch=w, iso=SMF.iso_sum(M, H), clr_min_mm=SMF.clr_min(H)), D


WIDE = 1.2                                  # a bracket wider than this (hi / lo height) gets a drop inside it
V_SKID = 1.5                                # m/s, Spark's speed cap (4 Dec): the one-node corner hits are a skid at the ground
H_SKID = 100.0 * V_SKID ** 2 / (2 * 9.81)  # cm, the drop height of that speed (11.47)


def skid_one(cid, log=print):
    """the landing model's one-node corners (a hit mostly sideways on one foot, 72 deg off vertical; landing_model.case_set's
    corners) dropped at 1.5 m/s (H_SKID): with the top ring bare the side feet B1 / B5 are the first touch sideways, and a taller
    foot is a longer lever on the side tie's socket B1-CS+ (X06's full run: 13.3 cm, 1.62 m/s). -> duet/results/tpu2/skid/<id>.json"""
    import soft_mount as SM, landing_model as LM
    c = by_id(cid)
    t0 = time.time()
    d, info = frame_data(c)
    M = SM.model_of(d, DRONE)
    SM.install(DRONE)
    caps = SM.caps_pair(M)
    D = None
    rows = []
    for cs in LM.case_set(M, tilt=0.0, foot_tilt=None, flat=False):
        r, D = drop_one(M, D, cs, H_SKID, caps)
        rows.append(dict(case=cs["name"][:60], u=r["u"], check=r["check"], where=r["where"], feet=r["feet"][:2]))
        log(f"  {cs['name'][:50]:50s} {H_SKID:.1f} cm u {r['u']:.3f} {r['check']} {r['where']} [{time.time() - t0:.0f} s]", flush=True)
    um = max(x["u"] for x in rows) if rows else 0.0
    out = dict(id=cid, v=V_SKID, h_cm=round(H_SKID, 2), cases=rows, u_max=um, v_safe=round(V_SKID / max(um, 1e-3), 2),
               ok=um <= 1.0, s=round(time.time() - t0), tag="F")
    json.dump(out, open(save_path("skid", f"{cid}.json"), "w"), indent=1, default=float)
    log(f"=> skid {cid}: u {um:.3f} at {V_SKID} m/s, safe {out['v_safe']} m/s [{out['s']} s]", flush=True)
    return out


def screen_one(cid, log=print, resume=False, confirm=False):
    """the screen; resume=True reloads the saved result, keeps its drops and walls, and refines the wide brackets; confirm=True
    drops every case not yet dropped that high at the governing height once (a stop engaging makes the one-drop 30 / u^2 read
    high: X15's 30 deg tilt read 82 cm from 30 cm and held to 64), and ladders any case that fails there"""
    import soft_mount as SM, landing_model as LM, soft_mount_field as SMF
    c = by_id(cid)
    prev = json.load(open(os.path.join(OUT, "screen", f"{cid}.json"))) if resume else None
    t0 = time.time()
    d, info = frame_data(c)
    M = SM.model_of(d, DRONE)
    SM.install(DRONE)
    caps = SM.caps_pair(M)
    log(f"{cid} {c['label']}: mass {M.total_mass:.1f} g [{time.time() - t0:.0f} s]", flush=True)
    rows = []
    D = None
    for cs in select(M):
        if prev is not None:
            r = dict(next(x for x in prev["cases"] if x["case"] == cs["name"][:40]))
            r["runs"] = [tuple(x) for x in r["runs"]]; r.pop("done", None)
            rows.append((cs, r))
            continue
        r, D = drop_one(M, D, cs, H0, caps)
        r["case"] = cs["name"][:40]; r["runs"] = [(H0, r["u"])]
        r["h_est"] = round(H0 / max(r["u"], 1e-3) ** 2, 1)
        rows.append((cs, r))
        log(f"  {cs['name'][:30]:30s} {H0:.0f} cm u {r['u']:.3f} {r['check']} {r['where']} feet {r['feet'][:2]} [{time.time() - t0:.0f} s]",
            flush=True)
    # the ladder: a plateau foot holds one force until its next layer, so u does not grow as sqrt(h) and a one-drop 30 / u^2
    # overestimates; every case near the lowest gets real drops, the lowest until its height is bracketed or close to a drop
    def est(r):
        return r.get("h_cm", r["h_est"])

    def bracket(r):
        pts = sorted(r["runs"])
        lo = [a for a, b in pts if b < 1.0]; hi = [a for a, b in pts if b >= 1.0]
        return (max(lo), min(hi)) if lo and hi and max(lo) < min(hi) else None

    def wide(r):
        b = bracket(r)
        return b is not None and b[1] / b[0] > WIDE and len(r["runs"]) < 6

    def ladder(cs, r):
        pts = sorted(r["runs"])
        u_hi = [b for a, b in pts if b >= 1.0]; u_lo = [(a, b) for a, b in pts if b < 1.0]
        if u_hi and u_lo:
            h_next = None                                      # bracketed: interpolate, and drop inside a wide bracket
            if wide(r):
                lo, hi = bracket(r)
                ul = dict(pts)[lo]; uh = dict(pts)[hi]
                hx = (math.sqrt(lo) + (1.0 - ul) / max(uh - ul, 1e-6) * (math.sqrt(hi) - math.sqrt(lo))) ** 2
                h_next = float(np.clip(hx, 1.06 * lo, hi / 1.06))
        else:
            a, b = max(pts) if not u_hi else min(pts)
            h_next = float(np.clip(a / max(b, 1e-3) ** 2, 0.4 * H0, 4.0 * H0))
            if len(pts) > 1 and not u_hi:                      # under 1 and flat with height (a plateau): step up, at most x 1.6
                hx, _ = LM.ladder_height([q for q, _ in pts], [max(w, 1e-6) for _, w in pts])
                h_next = float(np.clip(hx, a + 2.5, min(1.6 * a, 4.0 * H0)))
            if abs(h_next - a) < 2.0:
                h_next = a + (2.5 if b < 1 else -2.5)
        if h_next is not None and any(abs(h_next - q) < 1.0 for q, _ in pts):
            h_next = None                                      # at the ladder's cap: no new height to try
        r["done"] = h_next is None
        if h_next is not None:
            r2, Dh[0] = drop_one(M, Dh[0], cs, h_next, caps)
            r["runs"].append((round(h_next, 2), r2["u"]))
            r["second"] = r2
            log(f"  {cs['name'][:30]:30s} {h_next:.1f} cm u {r2['u']:.3f} {r2['check']} {r2['where']} [{time.time() - t0:.0f} s]",
                flush=True)
        pts = sorted(r["runs"])
        h, fl = LM.ladder_height([a for a, _ in pts], [max(b, 1e-6) for _, b in pts])
        if fl == ">" and h > 1.25 * pts[-1][0]:                # an extrapolation far past the last drop is not trusted
            h, fl = 1.25 * pts[-1][0], ">cap"
        r["h_cm"], r["flag"] = round(h, 1), fl

    Dh = [D]
    for _ in range(12):
        m = min(est(r) for _, r in rows)
        todo = [(cs, r) for cs, r in rows if est(r) <= 1.3 * m and not r.get("done") and
                ("h_cm" not in r or (not r["flag"] and wide(r)) or (len(r["runs"]) < 4 and r["flag"] and
                                     abs(est(r) - min(r["runs"], key=lambda q: abs(q[0] - est(r)))[0]) > 0.1 * est(r)))]
        if not todo:
            break
        ladder(*min(todo, key=lambda q: est(q[1])))
    for cs, r in rows:
        if "h_cm" not in r:
            r["h_cm"], r["flag"] = r["h_est"], "1 drop"
    if confirm:                                    # as run_v2's confirm pass: every case dropped at the governing height
        for _ in range(3):
            hw = min(r["h_cm"] for _, r in rows)
            new = [(cs, r) for cs, r in rows if max(a for a, _ in r["runs"]) < 0.97 * hw]
            if not new:
                break
            for cs, r in new:
                r2, Dh[0] = drop_one(M, Dh[0], cs, hw, caps)
                r["runs"].append((round(hw, 2), r2["u"])); r["confirm_u"] = r2["u"]
                log(f"  {cs['name'][:30]:30s} {hw:.1f} cm u {r2['u']:.3f} {r2['check']} {r2['where']} (confirm) "
                    f"[{time.time() - t0:.0f} s]", flush=True)
                pts = sorted(r["runs"])
                h, fl = LM.ladder_height([a for a, _ in pts], [max(b, 1e-6) for _, b in pts])
                if fl == ">" and h > 1.25 * pts[-1][0]:
                    h, fl = 1.25 * pts[-1][0], ">cap"
                r["h_cm"], r["flag"] = round(h, 1), fl
            for _ in range(6):                     # a case that failed at the governing height: bracket it
                cs, r = min(rows, key=lambda q: q[1]["h_cm"])
                if r["flag"] or not wide(r):
                    break
                r.pop("done", None)
                ladder(cs, r)
    for cs, r in rows:
        log(f"  {cs['name'][:30]:30s} -> {r['h_cm']:.1f} cm {r['flag']} runs {r['runs']}", flush=True)
    if prev is not None:
        wl = prev["walls"]
    else:
        wl = SMF.walls(M, DRONE, V_WALL)
        for w in wl:
            w["v_safe"] = round(V_WALL / max(w["u"], 1e-3), 2)
    log(f"  walls " + ", ".join(f"{w['dir']} u {w['u']:.3f} {w['where']}" for w in wl) + f" [{time.time() - t0:.0f} s]", flush=True)
    out = dict(id=cid, family=c["family"], label=c["label"], spec={k: v for k, v in c.items() if k not in ("id", "family", "label")},
               mass_g=round(float(M.total_mass), 1), cg=np.round(M.cg, 2).tolist(), info=info,
               cases=[r for _, r in rows], walls=wl,
               h_land=min(r["h_cm"] for _, r in rows), worst_case=min(rows, key=lambda x: x[1]["h_cm"])[1]["case"],
               h_flat=next(r["h_cm"] for _, r in rows if r["case"].startswith("flat")),
               h_tilt=min(r["h_cm"] for _, r in rows if not r["case"].startswith("flat")),
               v_side=min(w["v_safe"] for w in wl), s=round(time.time() - t0),
               rss_mb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024), tag="F (grams E)")
    if c.get("iso"):
        out["vib"] = prev["vib"] if prev is not None and prev.get("vib") else SMF.vib(M, DRONE)
    if prev is not None:
        out["s"] = prev.get("s", 0) + out["s"]; out["refined"] = True
    if confirm:
        out["confirmed"] = True
    os.makedirs(os.path.join(OUT, "screen"), exist_ok=True)
    json.dump(out, open(save_path("screen", f"{cid}.json"), "w"), indent=1, default=float)
    log(f"=> {cid} land {out['h_land']} cm ({out['worst_case']}), flat {out['h_flat']}, side {out['v_side']} m/s, "
        f"{out['mass_g']} g [{out['s']} s]", flush=True)
    return out


# ------------------------------------------------------------------------------------------------ finals
CORNERS = os.environ.get("TPU2_CORNERS", "0") == "1"   # finals from 08:40, 5 Dec: the corners left to skid_one (F00, X06 ran with them)


def final_one(cid, log=print):
    """landing_model.run_v2 on the candidate with the eight 30 deg tilts added (duet/joints/study.py full --t30), the rebound,
    hits in three directions at 1.5 m/s and the modes"""
    import soft_mount as SM, landing_model as LM, soft_mount_field as SMF
    c = by_id(cid)
    t0 = time.time()
    d, info = frame_data(c)
    M = SM.model_of(d, DRONE)
    SM.install(DRONE)
    cs0 = LM.case_set

    def cs30(model, **kw):
        if kw:
            return cs0(model, **kw)
        return cs0(model, corners=CORNERS) + cs0(model, tilt=30.0, corners=False, flat=False, foot_tilt=None)
    LM.case_set = cs30
    try:
        r = LM.run_v2(M, log=lambda s: log(s, flush=True))
    finally:
        LM.case_set = cs0
    log(f"{cid} run_v2 worst {r['summary']['worst_cm']} cm {r['summary']['worst_case']} [{time.time() - t0:.0f} s]", flush=True)
    for x in r["cases"]:
        x.pop("c", None)
    rb = SM.rebound(M, DRONE, 30.0)
    wl = SMF.walls(M, DRONE, V_WALL, dirs=(("front", (1, 0, 0)), ("front 45", (1, 1, 0)), ("side", (0, 1, 0)),
                                           ("rear", (-1, 0, 0)), ("top", (0, 0, 1))))
    for w in wl:
        w["v_safe"] = round(V_WALL / max(w["u"], 1e-3), 2)
    vb = SMF.vib(M, DRONE)
    out = dict(id=cid, label=c["label"], mass_g=round(float(M.total_mass), 1), info=info, run_v2=r, rebound=rb, walls=wl, vib=vb,
               s=round(time.time() - t0), rss_mb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024), tag="F")
    json.dump(out, open(save_path(f"final_{cid}.json"), "w"), indent=1, default=float)
    log(f"=> final {cid}: {r['summary']['worst_cm']} cm, bounce {rb['bounce_cm']} cm [{out['s']} s]", flush=True)
    return out


# ------------------------------------------------------------------------------------------------ GitHub Actions
def gh_batch(par, items):
    """one GitHub Actions job (4 cores, 16 GB): items "<cmd>:<id>" run par at a time, one BLAS thread each when par > 1; a screen
    or refine is followed by its skid; logs in TPU2_SAVE/log"""
    import subprocess
    from concurrent.futures import ThreadPoolExecutor
    env = dict(os.environ)
    if par > 1:
        env.update(OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
    os.makedirs(os.path.join(SAVE, "log"), exist_ok=True)

    def one(item):
        cmd, cid = item.split(":")
        rc = []
        for s in [cmd] + (["skid1"] if cmd in ("screen1", "screenc1", "refine1") else []):
            t0 = time.time()
            with open(os.path.join(SAVE, "log", f"{s}_{cid}.log"), "w") as lg:
                rc.append(subprocess.run([sys.executable, os.path.abspath(__file__), s, cid], stdout=lg, stderr=subprocess.STDOUT,
                                         env=env).returncode)
            print(f"{s} {cid} rc {rc[-1]} [{time.time() - t0:.0f} s]", flush=True)
        return rc
    with ThreadPoolExecutor(par) as ex:
        res = list(ex.map(one, items))
    print("gh batch done,", sum(1 for r in res if any(r)), "with errors", flush=True)


def gather():
    """copy the GitHub runs' results (duet/results/tpu2/gh/<run>/, unpacked by duet/gh_runs/pull.py) into OUT"""
    import glob, shutil
    n = 0
    for d in sorted(glob.glob(os.path.join(OUT, "gh", "*"))):
        for f in glob.glob(os.path.join(d, "screen", "*.json")) + glob.glob(os.path.join(d, "skid", "*.json")) + \
                glob.glob(os.path.join(d, "final_*.json")) + glob.glob(os.path.join(d, "log", "*.log")):
            to = os.path.join(OUT, os.path.relpath(f, d))
            os.makedirs(os.path.dirname(to), exist_ok=True)
            shutil.copyfile(f, to); n += 1
    print("gathered", n, "files from", os.path.join(OUT, "gh"))


# ------------------------------------------------------------------------------------------------ the driver
def mem_avail_gb():
    for ln in open("/proc/meminfo"):
        if ln.startswith("MemAvailable"):
            return int(ln.split()[1]) / 1048576.0
    return 0.0


def disk_free_gb():
    st = os.statvfs(ROOT)
    return st.f_bavail * st.f_frsize / 1e9


def drive(cmd, ids, jobs, peak_gb):
    """runs `cmd id` for each id, at most jobs at once, each started only when MemAvailable > peak x 1.15 + 1 GB and the disk
    keeps 3 GB; logs in duet/results/tpu2/log/"""
    os.makedirs(os.path.join(OUT, "log"), exist_ok=True)
    todo = list(ids); run = {}
    while todo or run:
        for k, p in list(run.items()):
            if p.poll() is not None:
                print(f"done {k} rc {p.returncode} {time.strftime('%H:%M:%S')}", flush=True); run.pop(k)
        while todo and len(run) < jobs and mem_avail_gb() > peak_gb * 1.15 + 1.0 and disk_free_gb() > 3.0:
            k = todo.pop(0)
            lg = open(os.path.join(OUT, "log", f"{cmd}_{k}.log"), "w")
            run[k] = subprocess.Popen(["nice", "-n", "10", sys.executable, os.path.abspath(__file__), cmd + "1", k],
                                      stdout=lg, stderr=subprocess.STDOUT, cwd=ROOT)
            print(f"start {k} {time.strftime('%H:%M:%S')} mem {mem_avail_gb():.1f} GB", flush=True)
            time.sleep(20)
        time.sleep(15)


def laws():
    rows = []
    for c in field():
        for r in ("B", "T"):
            if c.get(ROLE[r]):
                q = part(c[ROLE[r]], r)
                rows.append(dict(id=c["id"], role=r, label=c["label"], **{k: v for k, v in q.items()}))
    for r in ("B", "T"):
        rows.append(dict(id="today", role=r, label="today", **part(INF[r], r)))
    os.makedirs(OUT, exist_ok=True)
    json.dump(rows, open(os.path.join(OUT, "laws.json"), "w"), indent=1)
    for x in rows:
        print(f"{x['id']:6s} {x['role']} {x['label'][:44]:44s} tip {x['grams']['tip']:.2f} g top {x['top']:.1f} E270 {x['E270']:.2f} "
              f"E600 {x['E600']:.2f} E1100 {x['E1100']:.2f} stroke {x['stroke']}")


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "laws":
        laws()
    elif cmd == "screen1":
        screen_one(sys.argv[2])
    elif cmd == "refine1":
        screen_one(sys.argv[2], resume=True, confirm=True)
    elif cmd == "final1":
        final_one(sys.argv[2])
    elif cmd == "screenc1":                     # the screen with the confirm pass (round 4 on)
        screen_one(sys.argv[2], confirm=True)
    elif cmd == "skid1":
        skid_one(sys.argv[2])
    elif cmd == "gh":                           # python3 duet/overseer/tpu2_field.py gh <par> <cmd>:<id> ... (TPU2_SAVE=<run folder>)
        gh_batch(int(sys.argv[2]), sys.argv[3:])
    elif cmd == "gather":
        gather()
    elif cmd in ("screen", "final", "refine"):
        a = sys.argv[2:]
        jobs = int(a[a.index("--jobs") + 1]) if "--jobs" in a else 3
        ids = [x for x in a if not x.startswith("--") and not x.isdigit()]
        if not ids:
            done = set(f[:-5] for f in os.listdir(os.path.join(OUT, "screen"))) if os.path.isdir(os.path.join(OUT, "screen")) else set()
            ids = [c["id"] for c in field() + combos() if c["id"] not in done]
        drive(cmd, ids, jobs, 1.0 if cmd == "final" else PEAK_RSS_GB)
    elif cmd == "collect":
        from duet.overseer import tpu2_collect as TC
        TC.collect()
