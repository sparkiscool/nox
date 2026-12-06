"""Motor pods 1 and 2 (3 and 4 their y-mirror twins) rerun with the motor-to-plate screw heads kept out (5 Dec, DEFAULT, the
plate-thick worker for the controller).

The pass5 picks (pod1 pass5_g100h12, pod2 pass5_g70) fill the pockets under the motor plate where the motor screws' heads and
washers sit: the probe (duet/overseer/screws.py on overseer_duet_topo.assembly.json, once it loads meshes_topo) reads 15 of 16
motor screws blocked by the grown pods, up to 247 mm3 a head. Their setups had that space in the room (env.stl) and not in the cuts.

pass5h = pass5's pod1 and pod2 setups unchanged (same loads, cases, supports, grid, drawn bodies) with one more cut: a cylinder
round each motor screw's head and washer, radius 4.5 (the 9 mm washer) + 0.3 fit, from 0.5 above the plate's underside (z -40) down
2 x 0.8 washers + 3.0 head + 0.3 fit = 4.9 (two washers: the 4 mm plate's motor screws; 3 and 5 mm take one, 0.8 less, so one
setup holds 3, 4 and 5 mm with the motor and prop rising, the plate's underside staying at -40). Each pod keeps out its own
motor's heads and the y-mirror of its twin's (pod 4 = pod 1 mirrored in y, but plate 4 is plate 1 turned, not mirrored, so its
holes mirror to other places).

  python3 duet/overseer/pod_heads.py prep                 # writes topo/pass5h/{prep.json, pod1, pod2}
  python3 duet/overseer/pod_heads.py job pod1 g100h12 1.0 --h 1.2    # one GitHub job (duet/gh_runs/overseer_pod_heads.json)
  python3 duet/overseer/pod_heads.py job pod1 g100h12 1.0 --h 1.2 --pass pass8t   # the same on another pass's setup (arm_tube.py)
  python3 duet/overseer/pod_heads.py probe <part> <out folder>       # the screw probe with that result as pod k and its twin

Numbers: M mesh, C CAD, E estimate. Run from the repo root.
"""
import os, sys, json, time, shutil, argparse, subprocess
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DUET = os.path.dirname(HERE)
ROOT = os.path.dirname(DUET)
sys.path.insert(0, DUET)
sys.path.insert(0, ROOT)
import trimesh  # noqa: E402
import manifold3d as mf  # noqa: E402

SRC, PAS = "pass5", "pass5h"
TWIN = {"pod1": (1, 4), "pod2": (2, 3)}           # part: (its motor, its twin's motor)
WASHER_R, FIT, SEAT_Z = 4.5, 0.3, -40.0           # 9 x 0.8 washer (C); the plate's underside (C)
DEPTH = 2 * 0.8 + 3.0 + FIT                       # two washers + ISO 4762 M3 head + fit
ABOVE = 0.5                                       # into the plate's own cut, so no sliver is left at the face
ASM = os.path.join(HERE, "overseer_duet_topo.assembly.json")


def M(t):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))


def T(m):
    g = m.to_mesh(); return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=True)


def seats(k):
    A = json.load(open(ASM))
    return [np.asarray(s["seat"][:2], float) for s in A["screws"] if s["group"] == "motor" and s["name"].startswith(f"motor {k} ")]


def keepouts(part):
    k, j = TWIN[part]
    xy = seats(k) + [p * [1.0, -1.0] for p in seats(j)]          # own heads + the twin's heads mirrored in y
    cyl = []
    for p in xy:
        c = trimesh.creation.cylinder(radius=WASHER_R + FIT, height=DEPTH + ABOVE, sections=48)
        c.apply_translation([p[0], p[1], SEAT_Z - DEPTH + (DEPTH + ABOVE) / 2])
        cyl.append(M(c))
    return mf.Manifold.batch_boolean(cyl, mf.OpType.Add), [list(map(float, p)) for p in xy]


def cut_heads(dst, part, label=PAS):
    """the 8 head-and-washer cylinders cut into one pod setup in place (topo/<pass>/<part>: cuts + keep-outs, room - keep-outs);
    its report row"""
    ko, xy = keepouts(part)
    cuts = trimesh.load(os.path.join(dst, "cuts.stl"), force="mesh"); env = trimesh.load(os.path.join(dst, "env.stl"), force="mesh")
    hit = {}
    for nm in ("drawn", "orig"):
        hit[nm] = round(float((M(trimesh.load(os.path.join(dst, f"{nm}.stl"), force="mesh")) ^ ko).volume()), 2)
    js = json.load(open(os.path.join(dst, "setup.json")))
    for rn, fn in js["regions"].items():
        v = float((M(trimesh.load(os.path.join(dst, fn), force="mesh")) ^ ko).volume())
        if v > 0.01:
            hit[f"region {rn}"] = round(v, 2)
    env_before = float(env.volume)
    new_cuts = T(M(cuts) + ko); new_env = T(M(env) - ko)
    new_cuts.export(os.path.join(dst, "cuts.stl")); new_env.export(os.path.join(dst, "env.stl"))
    js.setdefault("notes", []).append(
        f"{label}: the motor screw heads and washers cut (8 cylinders r {WASHER_R + FIT:g}, z {SEAT_Z - DEPTH:g} to "
        f"{SEAT_Z + ABOVE:g}: motor {TWIN[part][0]}'s and twin motor {TWIN[part][1]}'s mirrored in y; pod_heads.py)")
    js["env_mm3"] = round(float(new_env.volume), 1)
    json.dump(js, open(os.path.join(dst, "setup.json"), "w"), indent=1)
    row = dict(keepout_mm3=round(float(ko.volume()), 1), env_mm3=[round(env_before, 1), round(float(new_env.volume), 1)],
               keepout_in_drawn=hit, heads_xy=xy, cuts_watertight=bool(new_cuts.is_watertight),
               env_watertight=bool(new_env.is_watertight))
    print(part, json.dumps(row), flush=True)
    return row


def prep():
    os.makedirs(os.path.join(HERE, "topo", PAS), exist_ok=True)
    pj = json.load(open(os.path.join(HERE, "topo", SRC, "prep.json")))
    pj["note_pass5h"] = "pass5's pod1 and pod2 with the motor screw heads and washers cut (duet/overseer/pod_heads.py)"
    json.dump(pj, open(os.path.join(HERE, "topo", PAS, "prep.json"), "w"), indent=1)
    rep = {}
    for part in TWIN:
        src, dst = os.path.join(HERE, "topo", SRC, part), os.path.join(HERE, "topo", PAS, part)
        if os.path.exists(dst):
            shutil.rmtree(dst)
        shutil.copytree(src, dst, ignore=shutil.ignore_patterns("drawn_strength.json", "smoke.json"))
        rep[part] = cut_heads(dst, part)
    json.dump(rep, open(os.path.join(HERE, "topo", PAS, "keepouts.json"), "w"), indent=1)
    return rep


def mirror_y(t):
    m = t.copy(); m.apply_transform(np.diag([1.0, -1.0, 1.0, 1.0]))
    if m.volume < 0:
        m.invert()
    return m


def probe(part, od, opts=(("t3 one washer", "M3 x 6", 1), ("t4 two washers", "M3 x 8", 2))):
    """the screw probe on the topo assembly with this result as pod k (drone frame) and its y-mirror as the twin; the motor screws
    of motors k and j read (the other pods are still the assembly's)"""
    from duet.overseer import screws as SC
    k, j = TWIN[part]
    pk = trimesh.load(os.path.join(od, f"{part}_drone.stl"), force="mesh")
    work = os.path.join("/tmp", f"pod_heads_{os.path.basename(od)}_{part}"); os.makedirs(work, exist_ok=True)
    pk.export(os.path.join(work, f"pod{k}_new.stl")); mirror_y(pk).export(os.path.join(work, f"pod{j}_new.stl"))
    out = {}
    for label, size, nw in opts:
        A = json.load(open(ASM))
        for p in A["parts"]:
            if p.get("mesh") and not os.path.isabs(p["mesh"]):
                p["mesh"] = os.path.join(ROOT, p["mesh"])
            if p["name"] in (f"motor pod {k}", f"motor pod {j}"):
                p["mesh"] = os.path.join(work, f"pod{p['name'].split()[-1]}_new.stl"); p.pop("pose", None)
        for s in A["screws"]:
            if s["group"] == "motor":
                s["size"] = size; s["washer_t"] = 0.8 * nw
        ap = os.path.join(work, "assembly.json"); json.dump(A, open(ap, "w"))
        res = SC.run(ap, log=lambda s_: None)
        rows = [r for r in res["screws"] if r["group"] in ("motor", "motor plate") and
                (r["name"].startswith((f"motor {k} ", f"motor {j} ", f"plate {k} ", f"plate {j} ")))]
        out[label] = dict(passed=f"{sum(r['result'] == 'pass' for r in rows)} of {len(rows)}",
                          fails=[(r["name"], r["head_blocked_by"], r["tool_blocked_by"], r["final_blocked_by"]) for r in rows
                                 if r["result"] != "pass"])
    json.dump(out, open(os.path.join(od, "screw_probe.json"), "w"), indent=1)
    return out


def job(part, tag, gen, h=None, tl=9000, pas=PAS, sets=()):
    """one GitHub job on topo/<pas>/<part> (pas: pass5h, or another pass whose pod setups carry the same keep-outs, e.g. pass8t);
    sets: engine Settings overrides passed on to topo_run (arm_tube.py: finish=drawn, the drawn collars kept whole)"""
    from duet.overseer.plate_t import gate
    od = os.path.join(HERE, "topo_runs", part, f"{pas}_{tag}")
    os.makedirs(od, exist_ok=True)
    logf = open(os.path.join(od, "pod_heads.log"), "a"); t0 = time.time()

    def log(s):
        print(s, flush=True); logf.write(s + "\n"); logf.flush()
    env = f"NOX_STRENGTH_MEASURE=vm:1.54 NOX_STRENGTH_ELEMENT=im GH_PASS={pas}"
    cmd = f"{env} bash duet/overseer/gh_job.sh {part} {tag} {gen} {tl}" + (f" --h {h}" if h else "") + "".join(f" --set {x}" for x in sets)
    log(f"$ {cmd}")
    rc = subprocess.run(cmd, shell=True, cwd=ROOT).returncode
    log(f"gh_job rc {rc} {time.time() - t0:.0f} s")
    res = dict(part=part, tag=tag, gen=gen, h=h, sets=list(sets), engine_rc=rc)
    sp = os.path.join(od, "summary.json")
    if os.path.exists(sp):
        s_ = json.load(open(sp))
        res["engine"] = {q: s_.get(q) for q in ("gen_cm3", "iterations", "layout_stop", "total_s", "peak_rss_gb", "accepted", "status",
                                                "fail", "mass_drawn_g", "mass_topo_g", "h")}
    rp = os.path.join(od, "rate.json")
    if os.path.exists(rp):
        r = json.load(open(rp))
        res["rate"] = {q: r.get(q) for q in ("worst", "worst_case", "passed", "fail", "measure", "hot")}
    if os.path.exists(os.path.join(od, f"{part}_print.stl")):
        res["gate"] = gate(os.path.join(od, f"{part}_print.stl"), log)
        res["mass_g_cf"] = round(float(trimesh.load(os.path.join(od, f"{part}_drone.stl"), force="mesh").volume) * 1.28e-3, 2)
    if os.path.exists(os.path.join(od, f"{part}_drone.stl")):
        try:
            res["screw_probe"] = probe(part, od)
        except Exception as e:                                                    # noqa: BLE001
            import traceback
            res["screw_probe"] = dict(fail=f"{type(e).__name__}: {e}"); log(traceback.format_exc()[-2000:])
    res["s"] = round(time.time() - t0)
    json.dump(res, open(os.path.join(od, "pod_heads.json"), "w"), indent=1, default=str)
    log("POD_HEADS " + json.dumps(dict(part=part, tag=tag, rate=(res.get("rate") or {}).get("worst"),
                                       passed=(res.get("rate") or {}).get("passed"), gate=(res.get("gate") or {}).get("ok"),
                                       probe={k_: v.get("passed") for k_, v in (res.get("screw_probe") or {}).items()
                                              if isinstance(v, dict)}, s=res["s"])))
    return rc


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("prep")
    a2 = sub.add_parser("job"); a2.add_argument("part"); a2.add_argument("tag"); a2.add_argument("gen")
    a2.add_argument("--h"); a2.add_argument("--tl", type=int, default=9000); a2.add_argument("--pass", dest="pas", default=PAS)
    a2.add_argument("--set", dest="sets", action="append", default=[], help="KEY=VALUE, an engine setting (topo_run --set)")
    a3 = sub.add_parser("probe"); a3.add_argument("part"); a3.add_argument("od")
    a = ap.parse_args()
    if a.cmd == "prep":
        prep()
    elif a.cmd == "job":
        sys.exit(job(a.part, a.tag, a.gen, a.h, a.tl, a.pas, a.sets))
    else:
        print(json.dumps(probe(a.part, a.od), indent=1))


if __name__ == "__main__":
    main()
