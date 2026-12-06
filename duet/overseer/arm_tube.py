"""The front arm tube (5 Dec, DEFAULT, the controller's pick from the motor pod vibration study, duet/overseer/pod_vib.py):
pods 1 and 4's lower arm to the core (P0-CQF+, P3-CQF-) goes from a 3 x 1.5 rod to a 6 x 4 tube with 6.2 sockets at P0, P3 and
the core's CQF+- (v2.py FRONT_CHORD; DUET_FRONT_CHORD=rod3 builds the old rod, the alternative).

  python3 duet/overseer/arm_tube.py system <before> <after> [--out duet/overseer/plate_t/arm_tube.json]
      <before> / <after>: scratch builds (design.main(outdir=...); before with DUET_FRONT_CHORD=rod3), each swapped and tested there
      with topo_swap.py --picks duet/overseer/topo/pass8t/picks.json --asm ... --frame ... --out <dir>/topo. Reads both and writes the
      system pass: pod modes (rotor model, pod_vib.py), T3 to T6 and the landing (topo_check, landing.py), the tube off the prop bands
      (12, plate_t.py clear's rule), off the pack's swap path, the core on the 180 bed, the 3.0 walls round the new sockets, grams.
  python3 duet/overseer/arm_tube.py prep [--build /tmp/arm_tube_prep]
      topo/pass8t: pod1 on pass5h's options (pass5's prep, then the motor screw heads and washers cut, pod_heads.cut_heads) and the
      core on pass7's (room 16 / 10), both on the new frame.
  python3 duet/overseer/arm_tube.py job <part> <tag> <gen> [--h 1.2] [--tl 9000] [--set finish=drawn]
      one GitHub job (duet/gh_runs/overseer_arm_tube.json): tag "drawn" rates the drawn part on its setup (Drawn first); any other
      tag runs gh_job.sh on pass8t (engine, h 1.0 rating vm:1.54 on im), then the gate (nox/solid_check.py plain and at erode 1.0 on
      the print file and its x-mirror) and, for pod1, the screw probe. Summary <out>/arm_tube.json. --set goes on to topo_run
      (finish=drawn: every drawn body kept whole, so no socket collar is trimmed to its 2.5 skin; pod 1 pass5h's 1.12 wall).

Numbers: F frame model, M mesh, C CAD, E estimate. Run from the repo root.
"""
import os, sys, json, time, shutil, argparse, subprocess
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DUET = os.path.dirname(HERE)
ROOT = os.path.dirname(DUET)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(DUET, "tests"))
import trimesh  # noqa: E402

PAS = "pass8t"
MEMBERS = ("P0-CQF+", "P3-CQF-")
CLR = 12.0                                  # rods off the prop bands (design.py rod_clearance, plate_t.py clear)
SWAP_DOWN = 150.0                           # the pack's swap path, straight down (topo_prep)
STRENGTH_ENV = "NOX_STRENGTH_MEASURE=vm:1.54 NOX_STRENGTH_ELEMENT=im"
# pass5's prep options (pod1; pass5h = pass5 + the head keep-outs) and pass7's (core, room 16 / 10; NOTES.md round 7). The node
# picks (pass6 / 7) are left out: they sit on the rim nodes, outside both parts' rooms (the core's is its box + 7)
OPTS = dict(pod1="--req --plates --slide-first --body-room 8 --room-grow 3",
            core="--req --slide-first --body-room 8 --room-grow 3 --room core=16,10 --h core=2.3 --clip core=7 --lining core=0.5 "
                 "--patch-fit --hold-depth 3")


def _man(t):
    import manifold3d as mf
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))


def _mesh(A, name):
    r = next(p for p in A["parts"] if p["name"] == name)
    t = trimesh.load(os.path.join(ROOT, r["mesh"]), force="mesh")
    if r.get("pose"):
        t.apply_transform(np.asarray(r["pose"], float))
    return t, r


# ------------------------------------------------------------------------------------------------------------------ system
def pod_modes(d):
    """pods 1 to 4's first mode with the rotor (motor, prop, plate one rigid body: pod_vib.py) on the build's topo frame"""
    from duet.overseer import pod_vib as PV
    PV.FRAME = os.path.join(d, "topo", "overseer_duet_topo.frame.json")
    PV.ASM = os.path.join(d, "topo", "overseer_duet_topo.assembly.json")
    mo, low = PV.modes(PV.base_data())
    return {k: (v or {}).get("hz") for k, v in mo.items()}, low[:6], mo


def tube_checks(d):
    """the new members off the prop bands (rod surface, 12), off the pack's swap path, their sockets' walls (3.0 asked) on the core and
    the pods, the core on the 180 bed"""
    from duet.lib import geom as G
    from duet.lib.design import SECTIONS
    from duet.overseer import design as DS
    DS.set_sections(DS.final_params())                        # the build's sections (rod3x, the landing path's L sockets)
    A = json.load(open(os.path.join(d, "overseer_duet.assembly.json")))
    F_ = json.load(open(os.path.join(d, "overseer_duet.frame.json")))
    props = [np.asarray(p["centre"], float) for p in A["props"]]; R, HT = A["props"][0]["r_mm"], A["props"][0]["half_t_mm"]
    rows = {r["name"]: r for r in A["carbon"]}
    out = dict(members={})
    bat, _ = _mesh(A, next(p["name"] for p in A["parts"] if p["name"].startswith("battery")))
    sw = trimesh.convex.convex_hull(np.vstack([bat.vertices, bat.vertices - [0, 0, SWAP_DOWN]]))
    core, core_row = _mesh(A, "core")
    pods = {k: _mesh(A, f"motor pod {k}")[0] for k in (1, 4)}
    fm = {m["name"]: m for m in F_["members"]}
    for nm in MEMBERS:
        r = rows[nm]; a_, b_ = (np.asarray(e, float) for e in r["ends"])
        sec = SECTIONS.get(r["section"]) or SECTIONS[r["section"][:-1]]
        clr = min(G.seg_to_disc(a_, b_, c, R, HT) for c in props) - sec["d_out"] / 2
        pts = a_ + np.linspace(0, 1, 60)[:, None] * (b_ - a_)
        _, dist, _ = trimesh.proximity.closest_point(sw, pts)
        inside = sw.contains(pts)
        swap = float(np.min(np.where(inside, -dist, dist))) - sec["d_out"] / 2
        walls = {}
        u = (a_ - b_) / np.linalg.norm(a_ - b_)               # from the core's floor (b end) out to the pod
        sock = fm[nm]
        for end, floor, uu, body, sk in (("core", b_, u, core, sock["socket_j"]), ("pod", a_, -u, pods[1 if nm.startswith("P0") else 4],
                                                                                    sock["socket_i"])):
            R0 = sk["bore_mm"] / 2; w = sk["wall_mm"]; L = sk["depth_mm"]
            # the collar from past the vent (1.5 off the floor) to 1.0 short of the mouth's chamfer, out from the bore's teardrop
            # roof (+0.5) to 0.05 inside the full wall: filled 1.0 means the wall reaches R0 + w all round
            ring = (G.cyl(floor + uu * 1.5, floor + uu * (L - 1.0), R0 + w - 0.05, seg=64)
                    - G.cyl(floor + uu * 0.0, floor + uu * L, R0 + 0.7, seg=64))
            got = float((_man(body) ^ ring).volume()) / max(float(ring.volume()), 1e-9)
            walls[end] = dict(bore=sk["bore_mm"], depth=L, wall=w, wall_filled=round(got, 4))
        out["members"][nm] = dict(section=r["section"], d_out=sec["d_out"], band_clear_mm=round(float(clr), 2),
                                  band_ok=bool(clr >= CLR), swap_clear_mm=round(swap, 1), length_mm=r.get("cut_mm"), carbon_g=r.get("mass_g"),
                                  sockets=walls)
    rods = []
    for r in A["carbon"]:
        if r.get("role") == "arm":
            continue
        a_, b_ = (np.asarray(e, float) for e in r["ends"])
        sec = SECTIONS.get(r["section"]) or SECTIONS[r["section"][:-1]]
        rods.append((round(float(min(G.seg_to_disc(a_, b_, c, R, HT) for c in props) - sec["d_out"] / 2), 2), r["name"]))
    rods.sort()
    out["rods_min"] = rods[:3]
    ext = DS.bed_box(core, core_row.get("print_down"))
    out["core_bed_mm"] = [round(e, 1) for e in ext]
    out["core_bed_ok"] = bool(max(ext) <= 180.0)
    out["core_swap_overlap_mm3"] = round(float((_man(core) ^ _man(sw)).volume()), 2)
    out["self_checks"] = {k: A["self_checks"].get(k) for k in ("cg_pack_in_mm", "cg_pack_out_mm", "rod_clearance_min_mm",
                                                                 "cage_first_hull_margin_mm", "printed_over_180", "printed_largest_extent_mm")}
    out["mass_total_g"] = A.get("mass_total_g")
    out["parts_g"] = {p["name"]: p.get("mass_g") for p in A["parts"]}
    return out


def results(d):
    R = json.load(open(os.path.join(d, "topo", "results", "overseer_duet_topo.json")))
    L = json.load(open(os.path.join(d, "topo", "results", "overseer_duet_topo_landing.json")))
    st = R["struct"]
    land = {c["case"]: c["h_cm"] for c in L["cases"]}
    worst = min(L["cases"], key=lambda c: c["h_cm"])
    t4 = {}
    for x in st["T4"]["directions"]:
        t4[x["name"]] = dict(v=x["v_survive_mps"], first=(x.get("first_failure") or {}).get("where"))
    sens = {s["name"]: s["first_mode_hz"] for s in st["T5"]["sensors"]}
    pods = {p["name"]: p["first_mode_hz"] for p in st["T5"]["pods"]}
    t3 = {k: dict(value=v.get("value"), member=v.get("member") or v.get("part") or v.get("spring", "")[:24]) for k, v in st["T3"]["worst"].items()}
    t6 = R["t6"]
    return dict(mass_g=st["T1"]["mass_g"]["value"], cg_mm=st["T1"]["cg_offset_horizontal_mm"]["value"],
                hover_min=st["T2"]["hover_time_min"]["value"], landing=land,
                landing_worst=dict(case=worst["case"], h_cm=worst["h_cm"], fail=worst.get("fail"), where=worst.get("where")),
                t3=t3, t4=t4, t5_sensors=sens, t5_pods_no_rotor=pods, t5_held=st["T5"]["held_hz"][:6],
                t6=dict(summary=t6.get("summary"), pass_=t6.get("pass_gates"), cage_first=(t6.get("cage_first") or {}).get("margin_mm")),
                solid_fails=R.get("solid_fails"), solid_n=len(R.get("solid") or []))


def system(before, after, out):
    res = {}
    for tag, d in (("before", before), ("after", after)):
        pm, low, raw = pod_modes(d)
        res[tag] = dict(pods_rotor_hz=pm, held_rotor_hz=low, pods_rotor=raw, tube=tube_checks(d), **results(d))
        print(tag, json.dumps(dict(pods=pm, landing=res[tag]["landing_worst"], sens=res[tag]["t5_sensors"]), default=str), flush=True)
    b, a = res["before"], res["after"]
    cmp = dict(
        pods_rotor_hz={k: (b["pods_rotor_hz"][k], a["pods_rotor_hz"][k]) for k in a["pods_rotor_hz"]},
        sensors_hz={k: (b["t5_sensors"][k], a["t5_sensors"][k]) for k in a["t5_sensors"]},
        landing_worse=[(c, b["landing"][c], a["landing"][c]) for c in a["landing"] if c in b["landing"] and a["landing"][c] < b["landing"][c] - 0.05],
        landing_better=[(c, b["landing"][c], a["landing"][c]) for c in a["landing"] if c in b["landing"] and a["landing"][c] > b["landing"][c] + 0.05],
        landing_worst=(b["landing_worst"], a["landing_worst"]),
        t3_worse={k: (b["t3"][k], a["t3"][k]) for k in a["t3"] if k in b["t3"] and (a["t3"][k]["value"] or 0) > (b["t3"][k]["value"] or 0) + 1e-3},
        t4_worse={k: (b["t4"][k]["v"], a["t4"][k]["v"]) for k in a["t4"] if k in b["t4"] and a["t4"][k]["v"] < b["t4"][k]["v"] - 1e-3},
        t4={k: (b["t4"][k]["v"], a["t4"][k]["v"]) for k in a["t4"] if k in b["t4"]},
        cage_first=(b["t6"]["cage_first"], a["t6"]["cage_first"]),
        mass_drawn_g=(b["tube"]["mass_total_g"], a["tube"]["mass_total_g"]),
        mass_topo_g=(b["mass_g"], a["mass_g"]),
        parts_g={k: (b["tube"]["parts_g"].get(k), v) for k, v in a["tube"]["parts_g"].items() if b["tube"]["parts_g"].get(k) != v},
        cg_mm=(b["cg_mm"], a["cg_mm"]),
    )
    res["compare"] = cmp
    for k in ("before", "after"):
        res[k]["tube"].pop("parts_g", None)
        res[k].pop("pods_rotor", None)
    if out:
        json.dump(res, open(out, "w"), indent=1, default=str)
    print(json.dumps(cmp, indent=1, default=str))
    return res


# ------------------------------------------------------------------------------------------------------------------ prep
def prep(build):
    """topo/pass8t: pod1 (pass5's options, then the head keep-outs) and the core (pass7's options) on the frame with the tube"""
    from duet.overseer import pod_heads as PH
    t0 = time.time()
    for key in ("pod1", "core"):
        cmd = f"{sys.executable} -u -m duet.overseer.topo_prep --pass {PAS} --only {key} --build {build}_{key} {OPTS[key]}"
        print("$", cmd, flush=True)
        r = subprocess.run(cmd, shell=True, cwd=ROOT)
        if r.returncode:
            sys.exit(f"topo_prep {key} rc {r.returncode}")
        print(f"{key} prepped {time.time() - t0:.0f} s", flush=True)
    dst = os.path.join(HERE, "topo", PAS, "pod1")
    rep = dict(pod1=PH.cut_heads(dst, "pod1", label=PAS))
    json.dump(rep, open(os.path.join(HERE, "topo", PAS, "keepouts.json"), "w"), indent=1)
    pj = os.path.join(HERE, "topo", PAS, "prep.json"); P = json.load(open(pj))
    P["note_pass8t"] = ("the front arm tube (5 Dec): pods 1 and 4's lower arm P0-CQF+ / P3-CQF- a 6 x 4 tube with 6.2 sockets "
                        "(v2.py FRONT_CHORD). pod1 on pass5's prep options plus the motor screw heads and washers cut (as pass5h, "
                        "pod_heads.cut_heads); core on pass7's (room 16 / 10). Options: " + json.dumps(OPTS))
    json.dump(P, open(pj, "w"), indent=1)
    print(json.dumps(rep), flush=True)


# ------------------------------------------------------------------------------------------------------------------ job
def job(part, tag, gen, h=None, tl=9000, sets=()):
    from duet.overseer.plate_t import gate, sh
    if part == "pod1" and tag != "drawn":                   # the pod's job as pass5h's (engine, rating, gate, screw probe)
        from duet.overseer import pod_heads as PH
        return PH.job(part, tag, gen, h, tl, pas=PAS, sets=sets)
    od = os.path.join(HERE, "topo_runs", part, f"{PAS}_{tag}")
    os.makedirs(od, exist_ok=True)
    logf = open(os.path.join(od, "arm_tube.log"), "a"); t0 = time.time()

    def log(s):
        print(s, flush=True); logf.write(s + "\n"); logf.flush()
    res = dict(part=part, tag=tag, gen=gen, h=h, pas=PAS, sets=list(sets))
    if tag == "drawn":                                      # Drawn first: the drawn part rated on its setup and gated
        r = sh(f"{STRENGTH_ENV} {sys.executable} -u duet/overseer/topo_rate.py {part} --pass {PAS} --h 1.0 --tag {PAS}_drawn "
               f"--mem-gb 12 --copy-to {od}/rate.json", log)
        res["rate_rc"] = r.returncode
        pf = os.path.join(od, f"{part}_drawn_print.stl")
        shutil.copy(os.path.join(HERE, "topo", PAS, part, "orig.stl"), pf)
    else:
        r = sh(f"{STRENGTH_ENV} GH_PASS={PAS} bash duet/overseer/gh_job.sh {part} {tag} {gen} {tl}" + (f" --h {h}" if h else "")
               + "".join(f" --set {x}" for x in sets), log)
        res["engine_rc"] = r.returncode
        sp = os.path.join(od, "summary.json")
        if os.path.exists(sp):
            s_ = json.load(open(sp))
            res["engine"] = {q: s_.get(q) for q in ("gen_cm3", "iterations", "layout_stop", "total_s", "peak_rss_gb", "accepted",
                                                    "status", "fail", "mass_drawn_g", "mass_topo_g", "h")}
        pf = os.path.join(od, f"{part}_print.stl")
    rp = os.path.join(od, "rate.json")
    if os.path.exists(rp):
        r_ = json.load(open(rp))
        res["rate"] = {q: r_.get(q) for q in ("worst", "worst_case", "passed", "fail", "measure", "hot")}
    if os.path.exists(pf):
        res["gate"] = gate(pf, log)
        res["mass_g_pctg"] = round(float(trimesh.load(pf, force="mesh").volume) * 1.21e-3, 2)
    res["s"] = round(time.time() - t0)
    json.dump(res, open(os.path.join(od, "arm_tube.json"), "w"), indent=1, default=str)
    log("ARM_TUBE " + json.dumps(dict(part=part, tag=tag, rate=(res.get("rate") or {}).get("worst"),
                                      passed=(res.get("rate") or {}).get("passed"), gate=(res.get("gate") or {}).get("ok"), s=res["s"])))
    return res.get("engine_rc", res.get("rate_rc", 0))


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    a1 = sub.add_parser("system"); a1.add_argument("before"); a1.add_argument("after")
    a1.add_argument("--out", default=os.path.join(HERE, "plate_t", "arm_tube.json"))
    a2 = sub.add_parser("prep"); a2.add_argument("--build", default=os.path.join("/tmp", "arm_tube_prep"))
    a3 = sub.add_parser("job"); a3.add_argument("part"); a3.add_argument("tag"); a3.add_argument("gen")
    a3.add_argument("--h"); a3.add_argument("--tl", type=int, default=9000)
    a3.add_argument("--set", dest="sets", action="append", default=[], help="KEY=VALUE, an engine setting (topo_run --set)")
    a = ap.parse_args()
    if a.cmd == "system":
        system(a.before, a.after, a.out)
    elif a.cmd == "prep":
        prep(a.build)
    else:
        sys.exit(job(a.part, a.tag, a.gen, a.h, a.tl, a.sets))


if __name__ == "__main__":
    main()
