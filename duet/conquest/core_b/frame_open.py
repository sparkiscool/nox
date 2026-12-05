"""The open core's frame check (frame model frame3d.py, F; geometry C from results/build.json, masses C/E): the arms, spines, pod
rods, the pack tower and the two side frames that carry the side bumpers' ball studs.

Model: one node per printed part at its centre (collars, cap, pods, motor pods, side nodes), every carbon member between its two
socket bottoms (design.py's ends) with stiff printed links from each end to its part's node; each stud a printed Ø14 boss
(checked as a 12 x 12 PCTG section, conservative) from its side node to the stud's face. Bought masses lumped on the part that
carries them (motors, props and plates on the motor pods; the lidar on the front pod; Pi, HAT, buck, flow and rear camera on the
back pod; the side cameras on the mid low side nodes; the pack a third on each collar; the power deck and harness on the cap).

Cases (DEFAULT, structure.py's set with the bumper's own loads):
  preload   the eight studs' spring preloads (load_static_N along each line of action), on in every case below
  flight    13 N a motor along a thrust axis tilted 0 / 25 deg (8 headings), 0.25 N m yaw each, inertia relief; index <= 0.5
  bumper    each stud at its peak (load_peak_N, the bumper's largest over every side hit and a 30 cm side fall) with the others at
            preload; then all four studs of one side at peak at once; the anti-tilt bar's 86.4 N either way on each inner pad;
            inertia relief; index <= 0.5 (2 on the bumper's worst hit)
  ground    the drone's weight x 3 up through the side frames' four low anchors, both sides and one side (DEFAULT placeholder:
            Spark 5 Dec, the bumpers become swing arms on wheels; the bumper's pivot and shock points replace it); index <= 0.5
  handling  50 N at any outer node (side nodes, pods, motor pods), 6 directions, the mid collar held; index <= 1.0
  modes     free-free: the motors' mount outside the 1P band (64 to 201 Hz, structure.py's), the lidar's pod, the side cameras
            and the back pod >= 100 Hz (Spark's rule)

    python3 -m duet.conquest.core_b.frame_open  -> results/frame_open.json (design.py reads the studs' indices into hardpoints.json)
"""
import json, math, os
import numpy as np

from duet.conquest.core_b import geom as G
from duet.conquest.core_b import frame3d as F3
from duet.conquest.core_b import design as D

HERE = os.path.dirname(os.path.abspath(__file__))
THRUST, YAW, HANDLE = 13.0, 250.0, 50.0                 # N, N mm, N
LIM = dict(flight=0.5, bumper=0.5, ground=0.5, handling=1.0)
GROUND_G = 3.0                                          # the drone's weight x 3 on its wheels (bumps), DEFAULT until the bumper's loads
MAX_1P = 175.0
HOVER_1P = 6144 / 60.0                                  # Hz (design.py summary, E)
BAND = (0.85 * HOVER_1P * math.sqrt(0.5), 1.15 * MAX_1P)
BOSS = F3.rect(12.0, 12.0, "stud boss")
SEC = {"6x4": F3.TUBE64, "3": F3.ROD3, "6x4t": F3.circ(6.0, 4.0, strength=600.0, depth=14.0, name="tube64 through")}


def host(name):
    """the printed part that carries a bought item (None: a printed part itself or carbon)"""
    if name.startswith("motor plate"):
        return f"motor pod {name.split()[-1]}"
    if name.startswith(("motor ", "prop ")) and not name.startswith("motor pod"):
        return f"motor pod {name.split()[1]}"
    if name.startswith("Tianmu"):
        return "front pod"
    if name.startswith(("Pi 5", "buck", "flow", "Waveshare", "camera rear")):
        return "back pod"
    if name == "camera left":
        return "side node left mid low"
    if name == "camera right":
        return "side node right mid low"
    if name.startswith(("battery", "XT60W-F")):
        return "pack"
    if name.startswith("GMSL cable"):
        return "collar mid"
    if name.startswith("carbon"):
        return None
    return None


def build():
    b = json.load(open(os.path.join(HERE, "results/build.json")))
    parts = {p["name"]: p for p in b["parts"]}
    f = F3.Frame()
    # part nodes: the mid collar first (node 0, held in solve)
    centre = {"collar mid": (0, 0, G.Z_COLLAR["mid"]), "collar low": (0, 0, G.Z_COLLAR["low"]), "collar top": (0, 0, G.Z_COLLAR["top"])}
    for k, (mx, my) in enumerate(G.MOTORS):
        centre[f"motor pod {k + 1}"] = (mx, my, G.Z_ARM)
    for sy in (1.0, -1.0):
        side, N, nm, *_ = D.side_layout(sy)
        for k, c in N.items():
            centre[nm(k)] = tuple(c)
    for nm_ in ("pack cap", "front pod", "back pod"):
        centre[nm_] = tuple(parts[nm_]["cg"])
    # each part's node at the centre of mass of the part and what it carries (the pods), else at its centre
    load = {k: [] for k in centre}
    for nm_, p in parts.items():
        h = host(nm_)
        if nm_ in centre:
            load[nm_].append((p["mass_g"], p["cg"]))
        elif h == "pack":
            for c in ("collar low", "collar mid", "collar top"):
                load[c].append((p["mass_g"] / 3, None))
        elif h is not None:
            load[h].append((p["mass_g"], p["cg"]))
        elif p["group"] == "electronics" or nm_.startswith("XT60W-M"):
            load["pack cap"].append((p["mass_g"], None))
    for nm_, c in centre.items():
        m = sum(g for g, _ in load[nm_])
        if nm_.startswith(("front pod", "back pod", "motor pod")):
            c = sum(g * np.asarray(x, float) for g, x in load[nm_]) / m
        f.node(nm_, c, m, r=20.0 if nm_.startswith(("collar", "pack", "front", "back")) else 10.0)
    # carbon members between socket bottoms, stiff printed links to their parts
    for c in b["carbon"]:
        ia = f.node(f"{c['name']} a", c["ends"][0]); ib = f.node(f"{c['name']} b", c["ends"][1])
        f.member(ia, ib, SEC[c["section"]], c["name"], sock=(True, True))
        f.member(c["a"], ia, F3.STIFF, f"{c['a']} link", sock=(False, False))
        f.member(c["b"], ib, F3.STIFF, f"{c['b']} link", sock=(False, False))
    # studs: a boss from the side node to the stud's face
    studs = []
    for sy in (1.0, -1.0):
        side, N, nm, *_ = D.side_layout(sy)
        for name, node, bx, d, pk, st in D.STUDS:
            d = D.unit(np.array(d) * [1, sy, 1])
            base = N[node] + [bx, 0, 0]
            face = base + d * D.STUD_L
            if abs(bx) > 1e-6:
                ib = f.node(f"{side} {name} base", base); f.member(nm(node), ib, F3.STIFF, f"{side} {name} base", sock=(False, False))
            else:
                ib = f.idx(nm(node))
            i = f.node(f"{side} {name}", face)
            f.member(ib, i, BOSS, f"{side} {name} boss", sock=(False, False))
            studs.append(dict(name=f"{side} {name}", side=side, idx=i, dir_on_core=-d, toward_shell=d, peak=pk, static=st,
                              inner=name.startswith("inner")))
    f.assemble()
    return f, studs


def preload(studs, skip=()):
    return {s["idx"]: s["static"] * s["dir_on_core"] for s in studs if s["name"] not in skip}


def worst(f, rows):
    w = max(rows, key=lambda r: r[0])
    return dict(index=round(w[0], 3), member=w[1]["label"], check=w[1]["check"], case=w[2])


def run():
    f, studs = build()
    mot = [f.idx(f"motor pod {k + 1}") for k in range(4)]
    res = dict(tags="F frame model on C geometry (results/build.json), masses C/E, loads E (the bumper's file)", limits=LIM,
               gap_mm=G.GAP, mount_band_hz=[round(x, 1) for x in BAND])
    out = {}
    # flight
    rows = []
    for th, ph in [(0, 0)] + [(25, p) for p in range(0, 360, 45)]:
        t = np.array([math.sin(math.radians(th)) * math.cos(math.radians(ph)), math.sin(math.radians(th)) * math.sin(math.radians(ph)),
                      math.cos(math.radians(th))])
        Fe = {k: np.r_[v, 0, 0, 0] for k, v in preload(studs).items()}
        for d, m in enumerate(mot):
            Fe[m] = np.r_[THRUST * t, 0, 0, YAW * (1 if d in (0, 2) else -1)]
        U = f.utils(f.solve(Fe))
        w = max(U, key=lambda r: r["util"]); rows.append((w["util"], w, f"thrust {th} deg, heading {ph}"))
    out["flight"] = worst(f, rows)
    # preload alone
    U = f.utils(f.solve(preload(studs)))
    w = max(U, key=lambda r: r["util"]); res["preload_index"] = round(w["util"], 3); res["preload_member"] = w["label"]
    # bumper: each stud at peak
    rows = []; per = {}
    for s in studs:
        Fe = preload(studs, skip=(s["name"],)); Fe[s["idx"]] = s["peak"] * s["dir_on_core"]
        U = f.utils(f.solve(Fe))
        w = max(U, key=lambda r: r["util"]); rows.append((w["util"], w, f"{s['name']} at {s['peak']} N"))
        boss = [r for r in U if r["label"] == f"{s['name']} boss"][0]["util"]
        per[s["name"]] = dict(index=round(w["util"], 3), member=w["label"], boss_index=round(boss, 3),
                              capacity_N=round(s["peak"] * LIM["bumper"] / max(w["util"], 1e-6)))
    for side in ("left", "right"):
        ss = [s for s in studs if s["side"] == side]
        for grp, lst in (("outer", [s for s in ss if not s["inner"]]), ("inner", [s for s in ss if s["inner"]]), ("all", ss)):
            Fg = preload(studs, skip=[s["name"] for s in lst])
            for s in lst:
                Fg[s["idx"]] = s["peak"] * s["dir_on_core"]
            U = f.utils(f.solve(Fg))
            w = max(U, key=lambda r: r["util"]); rows.append((w["util"], w, f"{side} {grp} studs at peak together"))
    # the anti-tilt bar on the inner pads, either way
    for s in [s for s in studs if s["inner"]]:
        for sg in (1, -1):
            Fe = preload(studs)
            Fe[s["idx"]] = Fe[s["idx"]] + sg * D.BAR_PEAK_N * s["toward_shell"]
            U = f.utils(f.solve(Fe))
            w = max(U, key=lambda r: r["util"]); rows.append((w["util"], w, f"bar block {s['name']} {'+' if sg > 0 else '-'}"))
    out["bumper"] = worst(f, rows)
    res["studs"] = per
    # ground mode (Spark 5 Dec: the bumpers become swing arms on wheels and the drone drives on them): until the bumper's pivot and
    # shock points land, the drone's weight x GROUND_G (DEFAULT) up through the four low anchors of each side, both sides, then one
    rows = []
    W = GROUND_G * 9.81e-3 * sum(f.mass)
    low = [s for s in studs if "lower" in s["name"]]
    for label, lst in (("both sides", low), ("left only", [s for s in low if s["side"] == "left"]),
                       ("right only", [s for s in low if s["side"] == "right"])):
        Fe = preload(studs)
        for s in lst:
            Fe[s["idx"]] = Fe[s["idx"]] + np.array([0, 0, W / len(lst)])
        U = f.utils(f.solve(Fe))
        w = max(U, key=lambda r: r["util"]); rows.append((w["util"], w, f"ground {label}: {W:.0f} N up through the low anchors"))
    out["ground"] = worst(f, rows)
    # handling
    rows = []
    held = [f.idx("collar mid")]
    outer = [n for n in f.names if n.startswith(("side node", "motor pod", "front pod", "back pod"))]
    for n in outer:
        for dvec in np.vstack([np.eye(3), -np.eye(3)]):
            U = f.utils(f.solve_held({f.idx(n): HANDLE * dvec}, held))
            w = max(U, key=lambda r: r["util"]); rows.append((w["util"], w, f"{HANDLE:.0f} N at {n}"))
    out["handling"] = worst(f, rows)
    # modes
    fr, V, Md = f.modes(48)
    el = [x for x in fr if x > 1.0]
    res["first_elastic_hz"] = round(el[0], 1) if el else None
    res["motor_mount_hz"] = round(f.mode_of(mot, fr, V, Md, 0.10), 1)
    res["lidar_pod_hz"] = round(f.mode_of([f.idx("front pod")], fr, V, Md, 0.10), 1)
    res["back_pod_hz"] = round(f.mode_of([f.idx("back pod")], fr, V, Md, 0.10), 1)
    res["fc_deck_hz"] = round(f.mode_of([f.idx("pack cap")], fr, V, Md, 0.10), 1)
    res["side_frame_hz"] = round(f.mode_of([f.idx("side node left mid high"), f.idx("side node right mid high")], fr, V, Md, 0.10), 1)
    res["camera_hz"] = round(f.mode_of([f.idx("side node left mid low"), f.idx("side node right mid low")], fr, V, Md, 0.10), 1)
    res["worst"] = out
    res["pass_strength"] = all(out[k]["index"] <= LIM[k] for k in LIM)
    res["pass_mount"] = res["motor_mount_hz"] >= BAND[1] or res["motor_mount_hz"] <= BAND[0]
    res["pass_sensors"] = min(res["lidar_pod_hz"], res["camera_hz"], res["back_pod_hz"], res["fc_deck_hz"]) >= 100.0
    res["pass"] = res["pass_strength"] and res["pass_mount"] and res["pass_sensors"]
    res["members_g"] = round(f.member_mass_g(carbon_only=True), 1)
    json.dump(res, open(os.path.join(HERE, "results/frame_open.json"), "w"), indent=1, default=float)
    return res


if __name__ == "__main__":
    r = run()
    print(json.dumps({k: v for k, v in r.items() if k != "studs"}, indent=1, default=float))
    for k, v in r["studs"].items():
        print(f"  {k:28s} {v}")
