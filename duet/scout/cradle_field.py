"""Cradle system pass (4 Dec; the coordinator after the cradle's third strike, duet/SPEC.md 0: a broad tested field): the camera
cradle's interfaces as a field of candidates, all on the cradle's own system loads, each written as its own setup
(duet/scout/topo/crf<code>/cradle/) for topo_run.py, with its drawn interface volume, room share, the room's widest join between
the arms and the room audit of tools/run_estimate.py (its own function, read from that file). The field: duet/scout/topo/crf_field.json.

  python3 duet/scout/cradle_field.py [--only A,B,C,D,E2,E3,F,BCDF,...]

Loads (every candidate the same; pass 8 had the camera's 35 g in six axis directions on its skin's centroid):
- the camera (its mass from design.py, E) at its own CG (the case's centre, E): forces on the interface's pieces whose resultant is
  the camera's inertia and whose moment about the CG is nil (least norm);
- at each system case's acceleration: the frame's T3 cases (the cases of duet/results/loads_scout.json: crashes, corner hits, the
  frame's 6 g landings, flight, swap) and the landing cases of duet/tests/landing_s.py at 87.6 cm (pass 8's drop, every other part's;
  their decelerations run 64 to 214 g, F); per 25 deg cone of directions the case with the largest g (DEFAULT 25 deg: 18 of the 47
  cases; 20 deg gives 25, 30 gives 17, 40 gives 13);
- the SG90 stall (0.18 Nm) into the hard stop with 6 g;
- held at the horn paddle; the idler boss bears half of each camera load reversed (pass 6: the idler turns free, so the nod moment
  crosses the cradle to the horn).

Candidates, one letter per axis (a code combines them: 'BCDF' = B's camera, C's paddle, D's boss, F's room):
  camera  A today: the part within SKIN of the case and both rails WALL_MIN thick
          B the case's real contact strips: each side screw's slot with a 3.0 wall round it (the clamp) and the bar's underside
            over the case, 2.0 (the top stop)
          E2, E3 the rails as pads: each slot's 3.0-wall boss and one O12 pad over it (E2) or one over and one under (E3)
  paddle  A today: the arm's end over the horn as drawn (2.7 a side of the channel, the arm's full 3.9)
          C the horn's footprint plus a 3.0 wall: the horn's hull grown 3.0 and the horn and centre screws' 3.0-wall bosses
  boss    A today: 2.6 + 0.6 round the M3 tap (r 4.5)          D a 3.0 wall round the tap (r 4.3)
  room    A today: the drawn part's box grown 3; the head frame seen through the nod every 5 deg, the SG90 every 10
          F set again: the box grown 8; the frame and the SG90 every 2.5 deg
Every candidate (today's too, a fix): the side screws' slots, the horn's channel and its screw holes are cuts, so no run fills them.
"""
import os, sys, json, time, argparse, ast
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))

LAND_CM = 87.6
CONE_DEG = 25.0
MAX_INERTIAL = 99          # no cap: every cone (a cap of 12 dropped the eight 35 g corner hits after the nine landings)
CAMERA = "camera Arducam 12MP (metal case)"
CODES = ("A", "B", "C", "D", "E2", "E3", "F")


def parse(code):
    """'BCDF' -> dict(camera='B', paddle='C', boss='D', room='F'); 'A' today; 'E2' / 'E3' the pads"""
    out = dict(camera="A", paddle="A", boss="A", room="A")
    s = code
    if "E2" in s or "E3" in s:
        out["camera"] = "E2" if "E2" in s else "E3"
        s = s.replace("E2", "").replace("E3", "")
    for ch in s:
        if ch == "B":
            out["camera"] = "B"
        elif ch == "C":
            out["paddle"] = "C"
        elif ch == "D":
            out["boss"] = "D"
        elif ch == "F":
            out["room"] = "F"
        elif ch != "A":
            raise SystemExit(f"unknown candidate letter {ch} in {code}")
    return out


def room_audit_fn():
    """tools/run_estimate.py's own room_audit (and its constants), read from that file: the same check, no copy"""
    src = open(os.path.join(ROOT, "tools", "run_estimate.py")).read()
    tree = ast.parse(src)
    keep = [n for n in tree.body if (isinstance(n, ast.FunctionDef) and n.name == "room_audit")
            or (isinstance(n, ast.Assign) and any(getattr(t, "id", None) == "AUDIT_NEAR_MM" or
                                                  any(getattr(e, "id", None) == "AUDIT_NEAR_MM" for e in getattr(t, "elts", []))
                                                  for t in n.targets))]
    ns = {}
    exec(compile(ast.Module(body=keep, type_ignores=[]), "tools/run_estimate.py", "exec"), ns)
    return ns["room_audit"], ns["AUDIT_MIN_SHARE"]


def pick_inertial(cases):
    """per CONE_DEG cone of directions the case with the largest g (cases sorted by g, a case kept when no kept case lies within
    the cone), up to MAX_INERTIAL"""
    srt = sorted(cases, key=lambda c: -float(c["g"]))
    out = []
    for c in srt:
        d = np.asarray(c["d"], float); d = d / max(np.linalg.norm(d), 1e-9)
        if all(np.degrees(np.arccos(np.clip(d @ (np.asarray(k["d"], float) / np.linalg.norm(k["d"])), -1, 1))) > CONE_DEG for k in out):
            out.append(c)
        if len(out) >= MAX_INERTIAL:
            break
    return out


def at_cg(pieces, cg, F):
    """forces on the pieces (name, centroid) whose sum is F and whose moment about cg is nil, least norm"""
    n = len(pieces)
    A = np.zeros((6, 3 * n))
    for i, (_, c) in enumerate(pieces):
        r = np.asarray(c, float) - cg
        A[:3, 3 * i:3 * i + 3] = np.eye(3)
        A[3:, 3 * i:3 * i + 3] = np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
    b = np.concatenate([np.asarray(F, float), np.zeros(3)])
    f = np.linalg.pinv(A) @ b
    res = float(np.linalg.norm(A @ f - b))
    return [(nm, f[3 * i:3 * i + 3]) for i, (nm, _) in enumerate(pieces)], res


def centroid(m):
    import trimesh
    from duet.scout.topo_prep import to_tm
    t = to_tm(m)
    return np.asarray(t.center_mass if t.is_volume else t.bounds.mean(0), float)


def build(code, ctx):
    """the cradle's setup for one candidate (drone frame), as topo_prep_big.head_v2 sets pass 8's up, with this candidate's
    interfaces, room and the system loads"""
    import duet.scout.topo_prep as TP
    from duet.scout.topo_prep import U, box, to_man, SKIN
    from duet.scout.topo_prep_big import _skin, _bb, _rot_about, _hull_grow, G_ACC
    from duet.lib import geom as G
    from duet.scout import mounts as MT
    v = parse(code)
    D, p, keepout = ctx["D"], ctx["p"], ctx["keepout"]
    W = TP.WALL_MIN
    H, CAM = p["HEAD"], p["CAM"]
    cx0, cx1, zc = CAM["x1"] - CAM["L"], CAM["x1"], CAM["zc"]
    tx = H["tilt_x"]
    t = np.array([tx, 0.0, zc]); ty = [0, 1.0, 0]
    SO = MT.SO
    rho = {r["name"]: float(r.get("mass_g") or 0.0) for r in D.parts}
    m_cam = rho.get(CAMERA, 45.0)
    orig = to_man(D.solids["camera cradle"])
    cam = to_man(D.solids[CAMERA])
    servo = to_man(D.solids["tilt servo SG90"])
    hn = to_man(D.solids["SG90 horn (E)"]) if "SG90 horn (E)" in D.solids else None
    frame = to_man(D.solids["head frame"])
    cg = np.array([0.5 * (cx0 + cx1), 0.0, zc])                 # the case's centre (bought_box: E)

    def turned(m, deg):
        return _rot_about(m, t, ty, -deg)
    S = TP.Setup("cradle", "camera cradle", print_down=[0, -1.0, 0])
    yi, zr = SO - 2.0, 7.0
    # the cuts every candidate shares (a fix over pass 8, where only the tap and the centre screw's way were cut)
    a_ = SO - MT.ARM_P + MT.CH
    chan = [G.box([tx - MT.CHW / 2, SO - MT.ARM_P - 0.5, zc - MT.HORN["arm_r"] - 0.6], [tx + MT.CHW / 2, a_, zc]),
            G.cyl([tx, SO - MT.ARM_P - 0.5, zc], [tx, a_, zc], MT.CHW / 2)]
    hs_r = (10.0, 14.0)
    hs = [G.cyl([tx, a_ - 0.5, zc - r_], [tx, SO + 1.0, zc - r_], 0.95) for r_ in hs_r]
    slot_x = (cx0 + 5.0, cx0 + 12.0)
    slots = [G.hull([G.cyl([x_, sy * (yi - 0.5), zc], [x_, sy * (SO + 0.5), zc], 1.2) for x_ in slot_x]) for sy in (1, -1)]
    tap = G.cyl([tx, -SO - 1.0, zc], [tx, -13.0, zc], 1.3)
    S.bores += [tap, G.cyl([tx, a_ - 0.1, zc], [tx, SO + 1.0, zc], 2.3)] + chan + hs + slots
    # the camera's interface, as named pieces
    cam_pieces = []                                          # (name, manifold)
    if v["camera"] == "A":
        sk = _skin(orig, D, CAMERA, SKIN)
        rails = [box([cx0 - 1.0, sy * yi if sy > 0 else -(yi + W), zc - zr], [cx0 + 16.0, yi + W if sy > 0 else -yi, zc + zr]) for sy in (1, -1)]
        whole = U([sk] + rails) - cam
        big = 500.0
        for nm, lo, hi in (("cam +y back", [-big, 10.0, -big], [cg[0], big, big]), ("cam +y front", [cg[0], 10.0, -big], [big, big, big]),
                           ("cam -y back", [-big, -big, -big], [cg[0], -10.0, big]), ("cam -y front", [cg[0], -big, -big], [big, -10.0, big]),
                           ("cam top", [-big, -10.0, -big], [big, 10.0, big])):
            q = whole ^ box(lo, hi)
            if not q.is_empty() and q.volume() > 5.0:
                cam_pieces.append((nm, q))
    else:
        for sy, side in ((1, "+y"), (-1, "-y")):
            y0, y1 = sorted([sy * yi, sy * (yi + W)])
            boss = G.hull([G.cyl([x_, y0, zc], [x_, y1, zc], 1.2 + 3.0) for x_ in slot_x])      # a 3.0 wall round the slot
            if v["camera"] == "B":
                big = 500.0
                cam_pieces += [(f"cam {side} back", boss ^ box([-big, -big, -big], [cg[0], big, big])),
                               (f"cam {side} front", boss ^ box([cg[0], -big, -big], [big, big, big]))]
            else:
                cam_pieces.append((f"cam {side} screw", boss))
                # 12.5 off the slot's axis: 2.3 clear of its boss (at 12.0, 1.8 clear, the bridge filled 318 mm3 between: a rail again)
                pads = [("over", zc + 12.5)] + ([("under", zc - 12.5)] if v["camera"] == "E3" else [])
                for nm_, zp in pads:
                    cam_pieces.append((f"cam {side} pad {nm_}", G.cyl([cx0 + 6.0, y0, zp], [cx0 + 6.0, y1, zp], 6.0)))
        if v["camera"] == "B":
            zs = zc + CAM["H"] / 2 + 0.3
            xb0 = cx0 + 7.5
            cam_pieces.append(("cam top", box([xb0, -CAM["W"] / 2, zs], [xb0 + MT.RT, CAM["W"] / 2, zs + 2.0])))
    cam_pieces = [(nm, q - cam) for nm, q in cam_pieces if not q.is_empty() and q.volume() > 5.0]   # WALL_MIN thick, as pass 8's rails
    for nm, q in cam_pieces:
        S.drawn.append(q); S.region(nm, q)
    # the horn paddle (the support) and the idler boss
    if v["paddle"] == "A":
        paddle = orig ^ box([tx - 6.5, SO - MT.ARM_P, zc - MT.HORN["arm_r"] - 2.5], [tx + 6.5, SO, zc + 6.0])
    else:
        ys0, ys1 = SO - MT.ARM_P, SO
        parts_ = [G.cyl([tx, ys0, zc - r_], [tx, ys1, zc - r_], 0.95 + 3.0) for r_ in hs_r]
        parts_.append(G.cyl([tx, ys0, zc], [tx, ys1, zc], 2.3 + 3.0))
        if hn is not None:
            parts_.append(_hull_grow(hn, 3.0))
        paddle = orig ^ U(parts_)
    rb = 1.3 + W + 0.6 if v["boss"] == "A" else 1.3 + 3.0
    # the cylinder itself, not the drawn part's: mounts.head starts the drawn boss 0.01 off the arm's face (-(SO - ARM_P) + 0.01),
    # so the drawn part's boss is two bodies over a 0.01 gap (M), and pass 8's bridge filled 448 mm3 round it (Drawn added)
    boss = G.cyl([tx, -SO, zc], [tx, -13.9, zc], rb)
    S.drawn += [paddle, boss]
    hb = G.box([tx - MT.CHW / 2 - 1.0, SO - MT.ARM_P - 0.5, zc - MT.HORN["arm_r"] - 1.6], [tx + MT.CHW / 2 + 1.0, a_ + 1.0, zc + 1.0])
    ib = G.cyl([tx, -SO, zc], [tx, -13.9, zc], 1.3 + 1.0)
    S.region("hold", hb ^ paddle)
    S.region("idler", ib ^ boss)
    S.keep.append(G.cyl([tx, SO, zc], [tx, SO + 30.0, zc], 2.3))                                # the centre screw's driver from +y
    S.keep.append(cam)
    step = 2.5 if v["room"] == "F" else 5.0
    nod = [float(x) for x in np.arange(MT.NOD[0], MT.NOD[1] + 1e-6, step)]
    S.keep += [turned(frame, -x) for x in nod] + [turned(servo, -x) for x in (nod if v["room"] == "F" else nod[::2])]
    if hn is not None:
        S.keep.append(hn - U([paddle]))
    S.env = _bb(orig, 8.0 if v["room"] == "F" else 3.0) + U(S.drawn)
    S.keep.append(keepout)
    S.support = "hold"
    # the loads: the camera at its CG, the system's cases
    cpos = [(nm, centroid(q)) for nm, q in cam_pieces]
    rows = []
    for c in ctx["inertial"]:
        d = np.asarray(c["d"], float); g = float(c["g"])
        F = m_cam * G_ACC * g * d
        pcs, res = at_cg(cpos, cg, F)
        pcs = [(nm, f.tolist()) for nm, f in pcs] + [("idler", (-0.5 * F).tolist())]
        S.cases.append(dict(name=f"{c['name'][:70]} ({g:.0f} g): the camera at its CG",
                            cls="crash" if c["kind"] in ("crash", "corner", "corner hit", "landing") else "misuse",
                            support="default", pieces=pcs, accel=(g * d).tolist(), score=round(g, 1)))
        rows.append(dict(case=c["name"][:80], kind=c["kind"], g=round(g, 1), d=np.round(d, 3).tolist(), residual_N=round(res, 6)))
    lever = cg[0] - tx
    F = np.array([0.0, 0.0, 180.0 / lever + m_cam * G_ACC * 6.0])
    pcs, res = at_cg(cpos, cg, F)
    S.cases.append(dict(name="nod hard stop: SG90 stall 0.18 Nm into the stop + 6 g, the camera at its CG", cls="misuse", support="default",
                        pieces=[(nm, f.tolist()) for nm, f in pcs] + [("idler", (-0.5 * F).tolist())], accel=[0, 0, 6.0], score=0))
    S.notes.append(f"cradle field {code} ({v}): held at the horn paddle; the idler boss bears half of each camera load reversed; the "
                   f"camera ({m_cam:.0f} g, E) at its CG {np.round(cg, 1).tolist()} on {len(cam_pieces)} pieces; {len(rows)} system cases "
                   f"(max g per {CONE_DEG:.0f} deg cone of the frame's T3 and the {LAND_CM} cm landings) and the SG90 stall")
    S.field = dict(code=code, axes=v, cases=rows, cam_pieces=[nm for nm, _ in cam_pieces], cg=np.round(cg, 2).tolist(), m_cam_g=m_cam)
    return S, orig


def _sha(path):
    import hashlib
    return hashlib.sha1(open(path, "rb").read()).hexdigest()[:12]


def context(cached=None):
    """the system (design.py), the keep-outs and the picked cases; cached: a field's 'loads' record, reused when the frame and
    assembly files are unchanged (the frame's T3 and the 21 landings take most of an hour on a loaded box)"""
    import duet.scout.topo_prep as TP
    from duet.scout import topo_prep_big as TB
    from duet.scout.topo_prep import U, to_man, cone, SMALL_BORE, CLR
    from duet.lib import geom as G
    TP.V4 = TP.V5 = TP.V6 = TP.V7 = True
    TP.PASS_BUMPER = True
    TB.SOCKET_MOMENTS = TB.FORCE_DOWN = True
    TP.LAND_H_CM = LAND_CM
    fr, asm = os.path.join(HERE, "scout_duet.frame.json"), os.path.join(HERE, "scout_duet.assembly.json")
    shas = dict(frame_sha1=_sha(fr), assembly_sha1=_sha(asm))
    DS, D, props, p = TP.build_system()
    if cached and all(cached.get(k) == v for k, v in shas.items()) and cached.get("picked_full"):
        inertial = [dict(c, d=np.asarray(c["d"], float)) for c in cached["picked_full"]]
        n_cases, landing_g = cached["n_system_cases"], cached["landing_g"]
        print(f"cases: the field's {len(inertial)} picked cases reused (frame and assembly unchanged)", flush=True)
    else:
        _, cases, t3 = TP.frame_loads(fr)
        lc = TP.landing_loads(fr, asm, LAND_CM)
        allc = [dict(name=c["name"], kind=c["kind"], d=np.asarray(c["d"], float), g=float(c["g"])) for c in cases + lc]
        inertial = pick_inertial([c for c in allc if np.linalg.norm(c["d"]) > 1e-6 and c["g"] > 0])
        n_cases = len(allc)
        lg = [float(x["g"]) for x in lc]
        landing_g = [round(min(lg), 1), round(max(lg), 1)] if lg else None
    keep = []
    for k, pc in enumerate(props):
        pc = np.asarray(pc, float)
        keep.append(G.cyl(pc + [0, 0, -p["HALF_T"] - CLR], pc + [0, 0, p["HALF_T"] + CLR], p["R"] + CLR, seg=96))
    CAMP = p["CAM"]
    keep.append(cone([CAMP["x1"] - CAMP["L"] / 2, 0, CAMP["zc"]], [1, 0, 0], 30.0, 300.0))
    x1, z0 = p["CORE"]["x1"], p["CORE"]["z0"]
    keep.append(cone([x1 + 17.5, 0, z0 - 10.0], [0, 0, -1], 20.0, 200.0))
    bat = to_man(D.solids["battery 4S 1500"]); keep.append(U([bat, bat.translate([0, 0, -150.0])]).hull())
    keep_all = U(keep)
    solids = {nm: to_man(tt) for nm, tt in D.solids.items()}
    rods = []
    for r in D.carbon():
        sec = __import__("duet.lib.design", fromlist=["SECTIONS"]).SECTIONS[r["section"]]
        rods.append(G.cyl(np.asarray(r["ends"][0]), np.asarray(r["ends"][1]), (SMALL_BORE if sec["d_out"] < 3.3 else sec["bore"]) / 2, seg=20))
    rods_all = U(rods)
    near = solids["camera cradle"]
    bb = np.asarray(near.bounding_box(), float); clip = TP.box(bb[:3] - 30, bb[3:] + 30)
    ms = [m ^ clip for nm, m in solids.items() if nm != "camera cradle" and not nm.startswith("carbon") and not nm.startswith("head boom")
          and not nm.startswith("head truss")]
    keepout = U(ms + [rods_all ^ clip, keep_all ^ clip])
    return dict(DS=DS, D=D, p=p, keepout=keepout, inertial=inertial, n_cases=n_cases, landing_g=landing_g, **shas)


def audit(sd, h):
    """drawn interface volume and room share from setup.json (C), the room audit of tools/run_estimate.py on the run's grid, and the
    room's widest join between the two arms (the largest r at which the room's cells r from its edge still join hold and idler, h 1.0)"""
    from scipy import ndimage as ndi
    sys.path.insert(0, os.path.join(ROOT, "duet"))
    sys.path.insert(0, HERE)
    import topo_run as TR
    js = json.load(open(os.path.join(sd, "setup.json")))
    ra, amin = room_audit_fn()
    setup, _ = TR.make_setup(sd, log=lambda *a: None)
    rows = ra(setup(h))
    out = dict(drawn_net_mm3=js["drawn_net_mm3"], room_mm3=js["room_mm3"], orig_mm3=js["orig_mm3"],
               interface_share=round(js["drawn_net_mm3"] / js["orig_mm3"], 3),
               room_share=round(js["room_mm3"] / (js["room_mm3"] + js["drawn_net_mm3"]), 3),
               gen_equal_mass_cm3=round((js["orig_mm3"] - js["drawn_net_mm3"]) / 1000.0, 3),
               audit_min_share=rows[0]["share"] if rows else None, audit="PASS" if all(r["share"] >= amin for r in rows) else "FAIL",
               audit_rows=rows[:6])
    p = setup(1.0)
    sh = p.shape; des = p.design.reshape(sh)
    cells = {}
    for nm in ("hold", "idler"):
        el = p.elems(TR.load_man(os.path.join(sd, js["regions"][nm])), p.solid | p.design, what=nm)
        z = np.zeros(p.nel, bool); z[el] = True; cells[nm] = z.reshape(sh)
    edt = ndi.distance_transform_edt(des)
    st = np.ones((3, 3, 3), bool)
    best = 0.0
    for r in (0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 5.0, 6.0, 8.0):
        k = int(np.ceil(r)) + 1
        hg = ndi.binary_dilation(cells["hold"], st, iterations=k); ig = ndi.binary_dilation(cells["idler"], st, iterations=k)
        m = (edt >= r) | (hg & des) | (ig & des)
        lab, _ = ndi.label(m, st)
        if set(np.unique(lab[hg & m])) - {0} & set(np.unique(lab[ig & m])) - {0}:
            best = r
        else:
            break
    out["join_r_mm"] = best
    out["join_note"] = "the largest r (h 1.0) at which the room's cells r or more from its edge still join the horn paddle and the idler boss"
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default=",".join(CODES))
    ap.add_argument("--h", type=float, default=1.4)
    ap.add_argument("--audit-only", action="store_true", help="read the setups already written; audit them again")
    a = ap.parse_args()
    import duet.scout.topo_prep as TP
    codes = [c for c in a.only.split(",") if c]
    fj = os.path.join(HERE, "topo", "crf_field.json")
    field = json.load(open(fj)) if os.path.exists(fj) else dict(candidates={})
    if not a.audit_only:
        t0 = time.time()
        ctx = context(field.get("loads"))
        print(f"system and {ctx['n_cases']} cases in {time.time() - t0:.0f} s; {len(ctx['inertial'])} picked: "
              + "; ".join(f"{c['name'][:40]} {c['g']:.0f} g" for c in ctx["inertial"]), flush=True)
        field.update(loads=dict(land_cm=LAND_CM, cone_deg=CONE_DEG, max_inertial=MAX_INERTIAL, n_system_cases=ctx["n_cases"],
                                landing_g=ctx["landing_g"], frame_sha1=ctx["frame_sha1"], assembly_sha1=ctx["assembly_sha1"],
                                picked=[dict(name=c["name"][:90], kind=c["kind"], g=round(c["g"], 1), d=np.round(c["d"], 3).tolist()) for c in ctx["inertial"]],
                                picked_full=[dict(name=c["name"], kind=c["kind"], g=float(c["g"]), d=np.asarray(c["d"], float).tolist()) for c in ctx["inertial"]]))
        for code in codes:
            t1 = time.time()
            S, orig = build(code, ctx)
            TP.add_socket_cuts(S, ctx["D"])
            TP.add_screw_keep(S, ctx["D"])
            S.keep = [TP.U(S.keep) - TP.U([d for d in S.drawn])]
            TP.bridge_gaps(S, orig, reach=4.0)
            od = os.path.join(HERE, "topo", f"crf{code}", "cradle")
            js = TP.write(S, od)
            TP.to_tm(TP.xf(orig, S.R)).export(os.path.join(od, "orig.stl"))
            js["orig_mm3"] = round(float(orig.volume()), 1)
            js.update(TP.wall_ref(od))
            js["field"] = S.field
            json.dump(js, open(os.path.join(od, "setup.json"), "w"), indent=1)
            print(f"{code}: drawn {js['drawn_net_mm3']:.0f} mm3 net, room {js['room_mm3']:.0f}, orig {js['orig_mm3']:.0f} in {time.time() - t1:.0f} s",
                  flush=True)
    for code in codes:
        od = os.path.join(HERE, "topo", f"crf{code}", "cradle")
        au = audit(od, a.h)
        au["axes"] = parse(code)
        field["candidates"][code] = au
        print(f"{code}: interfaces {au['drawn_net_mm3']:.0f} mm3 ({au['interface_share']:.0%} of the drawn part), room {au['room_share']:.0%}, "
              f"gen {au['gen_equal_mass_cm3']} cm3, audit {au['audit']} (min {au['audit_min_share']}), join r {au['join_r_mm']}", flush=True)
        json.dump(field, open(fj, "w"), indent=1, default=str)


if __name__ == "__main__":
    main()
