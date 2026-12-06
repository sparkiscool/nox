"""Put each accepted topology part into the Duet Overseer's assembly in pose and rerun the checks on the assembled drone.

  python3 duet/overseer/topo_swap.py [--pass pass1] [--gate-index] [--no-tests]
  python3 duet/overseer/topo_swap.py --picks duet/overseer/topo/pass5/picks.json [--no-tests]
  python3 duet/overseer/topo_swap.py --picks <json> --asm <scratch>/overseer_duet.assembly.json --frame <...>.frame.json --out <scratch>
      (a scratch build, swapped and tested there, nothing in the repo written: before / after comparisons)

--picks (pass5, 5 Dec): a JSON {part key: run folder} of runs already picked on the requirement (rate.json, the solid gate and
the 2.0 wall on the print file and its x-mirror), taken as they are; every other part stays drawn. "plate1" swaps motor plate 1
and poses its result on plates 2 to 4 (one mesh, four poses). A node worker's pick (duet/overseer/topo/node_picks.json) goes in
the same way when its drone-pose mesh sits where the drawn node is (bounds within 3 mm).

Per part in topo_prep.run_parts: the lightest accepted full run of that pass (duet/overseer/topo_runs/<part>/<pass>[_<tag>]/summary.json
"accepted" and no heavier than the drawn part; --gate-index also takes one whose gate and 2.0 wall pass and whose index is no worse than the drawn part's at any mass)
gives <part>_print.stl, which goes into the manifest as the part's mesh with a pose (drone = pose @ print). A mirror twin
(topo_prep.TWIN_OF "mirror": T4 to T7, B5, pods 3 and 4) gets its own print file: the base's drone-pose result mirrored in y, laid
on the bed in the twin's own print orientation; a pose twin (B4, B6, CMR) takes the base's file with its manifest pose. Mass is the
exact volume x PCTG's density; the drawn mesh and mass stay on the row (mesh_drawn, mass_drawn_g). The frame model gets each part's
mass change on its node or rigid body. Then, on the swapped drone: duet/tests/landing.py (the one landing model), downwash + run_struct
(T1-T5: mass, hover, T3, T4, modes), protection's T6 system_check (cage first, shell), the solid check on every print file, and a
pairwise overlap check of each swapped part against every other part in pose. Writes duet/overseer/overseer_duet_topo.assembly.json,
.frame.json and duet/overseer/topo_swap.json; results to duet/results/overseer_duet_topo*.json.
"""
import os, sys, json, argparse, subprocess, shutil
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
import trimesh                                                  # noqa: E402
from duet.overseer.topo_prep import TWIN_OF, run_parts, key_of   # noqa: E402
from duet.scout.topo_prep import rot_to                          # noqa: E402

ASM = os.path.join(HERE, "overseer_duet.assembly.json")
FRAME = os.path.join(HERE, "overseer_duet.frame.json")
RUNS = os.path.join(HERE, "topo_runs")
from duet.lib import materials as MATS                          # noqa: E402  (each part's own density, Spark's spools 6 Dec)
ENV = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")


def pick(part, pas, gate_index):
    """the accepted full runs of the pass, <pass> (equal mass) or <pass>_<tag> (lighter: x 0.4 to 0.8 generated volume), no heavier
    than drawn: the lightest one whose worst index is 1 or under, else the lightest"""
    runs, passes = [], [q for q in pas.split(",") if q]          # several passes: "pass1,pass2"
    for d in sorted(os.path.join(RUNS, part, x) for x in (os.listdir(os.path.join(RUNS, part)) if os.path.isdir(os.path.join(RUNS, part)) else [])
                    if any(x == q or x.startswith(q + "_") for q in passes) and not x.endswith("_smoke") and "_smoke_" not in x
                    and not x.endswith("_layout")):
        f = os.path.join(d, "summary.json")
        if not os.path.exists(f):
            continue
        s = json.load(open(f))
        ok = s.get("accepted") or (gate_index and s.get("gate", {}).get("gate", {}).get("ok") and s.get("gate", {}).get("wall2", {}).get("ok")
                                   and s.get("worst_topo") is not None and s.get("worst_drawn") is not None and s["worst_topo"] <= s["worst_drawn"] + 1e-9)
        # DEFAULT: never heavier than the drawn part (V2's cost is its mass; alternative: take a stronger, heavier run)
        ok = ok and s.get("mass_topo_g") is not None and s.get("mass_drawn_g") is not None and s["mass_topo_g"] <= s["mass_drawn_g"] + 1e-9
        if ok and os.path.exists(os.path.join(d, f"{part}_print.stl")):
            runs.append((d, s))
    # DEFAULT: the lightest run that holds its cases (worst index 1 or under); if none holds, the lightest (alternative: always the lightest)
    holds = [r for r in runs if r[1]["worst_topo"] <= 1.0]
    return min(holds or runs, key=lambda r: r[1]["mass_topo_g"]) if runs else None


def on_bed(drone_mesh, print_down):
    """(print file, pose) for a drone-pose mesh printed with print_down: pose @ print = drone"""
    R = rot_to(print_down, [0, 0, -1.0])
    t = drone_mesh.copy(); T = np.eye(4); T[:3, :3] = R; t.apply_transform(T)
    z0 = float(t.bounds[0][2]); t.apply_translation([0, 0, -z0])
    P = np.eye(4); P[:3, :3] = R.T; P[:3, 3] = R.T @ np.array([0.0, 0.0, z0])
    return t, P


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pass", dest="pas", default="pass1")
    ap.add_argument("--gate-index", action="store_true")
    ap.add_argument("--no-tests", action="store_true")
    ap.add_argument("--picks", help="a JSON {part key: run folder}: those runs, as picked, and no others")
    ap.add_argument("--asm", default=ASM, help="the drawn assembly to swap into (default the committed build)")
    ap.add_argument("--frame", default=FRAME, help="its frame model")
    ap.add_argument("--out", help="write the topo assembly, frame, meshes_topo, topo_swap.json and results/ here (a scratch "
                    "build; default this folder and duet/results)")
    a = ap.parse_args()
    picks = {k: v for k, v in json.load(open(a.picks)).items() if not k.startswith("_")} if a.picks else None
    asm = json.load(open(a.asm)); fr = json.load(open(a.frame))
    od = a.out or HERE; os.makedirs(od, exist_ok=True)
    out_mesh = os.path.join(od, "meshes_topo"); os.makedirs(out_mesh, exist_ok=True)
    rows = {r["name"]: r for r in asm["parts"]}
    keys = run_parts(asm)
    plates = [r["name"] for r in asm["parts"] if r["name"].startswith("motor plate ")]
    if picks is not None and "plate1" in picks and "motor plate 1" in rows:
        keys["plate1"] = "motor plate 1"
    chosen, kept = {}, []
    for key, name in keys.items():
        if picks is not None:
            if key not in picks:
                kept.append(name); continue
            d = os.path.join(ROOT, picks[key]); s = json.load(open(os.path.join(d, "summary.json")))
            rj = os.path.join(d, "rate.json")
            if os.path.exists(rj):                     # the h 1.0 rating is the part's word (topo_rate.py)
                s = dict(s, worst_topo=json.load(open(rj)).get("worst"))
            s = dict(s, accepted=True)                 # picked on the requirement
        else:
            got = pick(key, a.pas, a.gate_index)
            if got is None:
                kept.append(name); continue
            d, s = got
        R = np.asarray(json.load(open(os.path.join(d, "result.json")))["R_drone_to_print"], float)
        dr = trimesh.load(os.path.join(d, f"{key}_drone.stl"), force="mesh")
        pr, P = on_bed(dr, R.T @ np.array([0, 0, -1.0]))
        fn = os.path.join(out_mesh, f"{key}_topo.stl"); shutil.copyfile(os.path.join(d, f"{key}_print.stl"), fn)
        t = trimesh.load(fn, force="mesh"); chk = t.copy(); chk.apply_transform(P)
        assert np.abs(chk.bounds - dr.bounds).max() < 0.05, f"{key}: print file + pose does not land on the drone-pose file"
        if picks is not None and rows[name].get("mesh"):   # a pick from another build must sit where the drawn part is
            t0 = trimesh.load(os.path.join(ROOT, rows[name]["mesh"]), force="mesh")
            if rows[name].get("pose"):
                t0.apply_transform(np.asarray(rows[name]["pose"], float))
            off = float(np.abs(t0.bounds - dr.bounds).max())
            if off > 3.0:
                print(f"{key}: the pick's drone-pose mesh is {off:.1f} mm off the drawn part's place: kept drawn")
                kept.append(name); continue
        chosen[name] = dict(key=key, run=os.path.relpath(d, ROOT), mesh=fn, drone=dr, P=P, accepted=bool(s.get("accepted")),
                            worst_topo=s.get("worst_topo"), worst_drawn=s.get("worst_drawn"))
    twins = dict(TWIN_OF)
    twins.update({pl: ("motor plate 1", "pose") for pl in plates if pl != "motor plate 1"})   # one plate mesh, four poses
    for tw, (base, how) in twins.items():          # twins of a swapped base
        if base not in chosen or tw not in rows:
            continue
        c = chosen[base]
        if how == "mirror":
            m = c["drone"].copy(); m.apply_transform(np.diag([1.0, -1.0, 1.0, 1.0]))
            if m.volume < 0:                         # trimesh 4+ already flips a reflection's faces; an extra invert() turned
                m.invert()                           # the twin inside out (motor pod 3 at -15.7 g, 5 Dec)
            pd = rows[tw].get("print_down") or (np.diag([1.0, -1.0, 1.0]) @ np.asarray(rows[base].get("print_down") or [0, 0, -1.0])).tolist()
            pr, P = on_bed(m, pd)
            fn = os.path.join(out_mesh, f"{key_of(tw)}_topo.stl"); pr.export(fn)
            chosen[tw] = dict(key=key_of(tw), run=c["run"] + " (mirrored in y)", mesh=fn, drone=m, P=P, accepted=c["accepted"],
                              worst_topo=c["worst_topo"], worst_drawn=c["worst_drawn"], twin_of=base)
        else:
            Pb = np.asarray(rows[tw]["pose"], float) if rows[tw].get("pose") else np.eye(4)
            Pbase = np.asarray(rows[base].get("pose") or np.eye(4), float)
            chosen[tw] = dict(c, P=Pb @ np.linalg.inv(Pbase) @ c["P"], twin_of=base, run=c["run"] + " (posed)")
    node_of = {f"node {n}": n for n in fr["node_names"]}
    node_of.update({f"motor pod {k + 1}": f"P{k}" for k in range(4)})
    node_of.update({f"motor plate {k + 1}": f"P{k}" for k in range(4)})
    body_of = {"core": "core", "head mount": "head", "pack carrier": "carrier", "pack rear stop": "carrier"}
    delta_node, delta_body, report = {}, {}, []
    for r in asm["parts"]:
        nm = r["name"]
        if nm not in chosen:
            continue
        c = chosen[nm]
        t = trimesh.load(c["mesh"], force="mesh")
        m_new = round(float(t.volume) * MATS.rho(r.get("material") or "pctg"), 2)   # g / mm3 of its material (was PCTG 1.21 for all)
        r["mesh_drawn"], r["mass_drawn_g"], r["cg_drawn"], r["pose_drawn"] = r.get("mesh"), r.get("mass_g"), r.get("cg"), r.get("pose")
        r["mesh"], r["mass_g"], r["pose"], r["tag"] = c["mesh"], m_new, np.round(c["P"], 9).tolist(), "M"
        r["cg"] = np.round(t.center_mass, 2).tolist()      # (the manifest keeps cg in the mesh's own frame; the tools apply pose)
        r["topo"] = dict(run=c["run"], accepted=c["accepted"], worst_topo=c["worst_topo"], worst_drawn=c["worst_drawn"], twin_of=c.get("twin_of"))
        dm = m_new - float(r["mass_drawn_g"] or 0.0)
        report.append(dict(part=nm, mass_drawn_g=r["mass_drawn_g"], mass_topo_g=m_new, delta_g=round(dm, 2), run=c["run"],
                           accepted=c["accepted"], worst_topo=c["worst_topo"], worst_drawn=c["worst_drawn"]))
        if nm in node_of:
            delta_node[node_of[nm]] = delta_node.get(node_of[nm], 0.0) + dm
        elif nm in body_of:
            delta_body[body_of[nm]] = delta_body.get(body_of[nm], 0.0) + dm
    tot = sum(r.get("mass_g", 0) or 0 for r in asm["parts"])
    asm["mass_total_g_drawn"] = asm.get("mass_total_g"); asm["mass_total_g"] = round(tot, 1)
    asm["topo_swap"] = dict(pass_=a.pas if picks is None else os.path.relpath(a.picks, ROOT), swapped=report, kept_drawn=kept)
    asm_out = os.path.join(od, "overseer_duet_topo.assembly.json")
    from duet.overseer.relpaths import rel as _rel
    json.dump(_rel(asm), open(asm_out, "w"), indent=1)   # repo-relative mesh paths (coordinator, 5 Dec)
    idx = {n: i for i, n in enumerate(fr["node_names"])}
    for n, dm in delta_node.items():
        fr.setdefault("masses", []).append(dict(node=idx[n], mass_g=round(dm, 3), what="topology swap (topo minus drawn)"))
    for b in fr["rigid_bodies"]:
        if b["name"] in delta_body:
            b["mass_g"] = round(b["mass_g"] + delta_body[b["name"]], 2)
    fr_out = os.path.join(od, "overseer_duet_topo.frame.json")
    json.dump(fr, open(fr_out, "w"), indent=1)
    # fit: each swapped part against every other part in pose
    import manifold3d as mf

    def man(t):
        return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))
    placed = {}
    for r in asm["parts"]:
        if r.get("mesh") and os.path.exists(r["mesh"]):
            t = trimesh.load(r["mesh"], force="mesh")
            if r.get("pose"):
                t.apply_transform(np.asarray(r["pose"], float))
            try:
                placed[r["name"]] = man(t)
            except Exception:                                    # noqa: BLE001
                pass
    pairs = {tuple(sorted(p[:2])) for p in asm.get("contact_pairs") or []}
    overlaps = []
    for r in report:
        a_ = placed.get(r["part"])
        for nm, b_ in placed.items():
            if a_ is None or nm == r["part"] or tuple(sorted((nm, r["part"]))) in pairs:
                continue
            v = float((a_ ^ b_).volume())
            if v > 0.5:
                overlaps.append(dict(part=r["part"], other=nm, mm3=round(v, 2)))
    summary = dict(assembly=os.path.relpath(asm_out, ROOT), frame=os.path.relpath(fr_out, ROOT), mass_total_g=asm["mass_total_g"],
                   mass_total_g_drawn=asm["mass_total_g_drawn"], swapped=report, kept_drawn=kept, overlaps=overlaps)
    if not a.no_tests:
        res = os.path.join(a.out, "results") if a.out else os.path.join(ROOT, "duet", "results"); os.makedirs(res, exist_ok=True)
        cmds = [["duet/tests/landing.py", fr_out, asm_out, "--out", os.path.join(res, "overseer_duet_topo_landing.json")],
                [os.path.join(HERE, "topo_check.py"), fr_out, asm_out, os.path.join(res, "overseer_duet_topo.json")]]
        summary["tests"] = []
        for cmd in cmds:
            r_ = subprocess.run(["nice", "-n", "15", sys.executable] + cmd, cwd=ROOT, capture_output=True, text=True, env=ENV)
            summary["tests"].append(dict(cmd=" ".join(os.path.relpath(c, ROOT) if os.path.isabs(c) else c for c in cmd),
                                         rc=r_.returncode, tail=(r_.stdout + r_.stderr).strip().splitlines()[-12:]))
    json.dump(summary, open(os.path.join(od, "topo_swap.json"), "w"), indent=1, default=str)
    print(json.dumps({k: v for k, v in summary.items() if k != "tests"}, indent=1, default=str))
    for t in summary.get("tests", []):
        print(t["cmd"], t["rc"]); print("\n".join(t["tail"]))


if __name__ == "__main__":
    main()
