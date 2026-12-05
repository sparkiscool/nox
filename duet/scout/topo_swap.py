"""Put each accepted topology part into the Duet Scout's assembly in pose and rerun the Duet's own mass and check scripts on it.

  python3 duet/scout/topo_swap.py [--pass pass1] [--runs runs/duet_scout_topo] [--all-passing] [--no-tests]

Per part in topo_prep.PART_KEYS: the newest finished, accepted run of that pass (runs/duet_scout_topo/<part>/<pass>/summary.json
"accepted"; --all-passing also takes a gate-passing result that is heavier or weaker than the drawn part, and says so) gives
<part>_drone.stl (the result taken back from the print frame with R^T). The swapped manifest duet/scout/scout_duet_topo.assembly.json
replaces that part's mesh, mass (exact volume x the part's own material density) and CG; the drawn mesh stays on the row as
mesh_drawn (and mass_drawn_g). A y-mirrored twin (topo_prep.TWINS: T6, T4, M5, B6, B5, B4, pods 4 and 3) takes the same file with
its manifest pose, its CG mirrored. Parts with no accepted result keep their drawn mesh (listed under topo_swap.kept_drawn).
The frame model gets the same mass change on each part's node or rigid body (duet/scout/scout_duet_topo.frame.json). Then the
Duet's own scripts: duet/tests/run_struct.py (T1-T5) -> duet/results/scout_duet_topo.json, run_mesh.py (T6-T8, the solid gate and
printability on every printed part) -> scout_duet_topo.mesh.json, clearance.py merged into it; and a pairwise overlap check of
every swapped part against every other part in pose (fit: nothing printed may grow into a neighbour; topo_swap.json "overlaps").
"""
import os, sys, json, copy, argparse, subprocess, shutil
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
import trimesh                                                  # noqa: E402
from duet.scout.topo_prep import PART_KEYS, TWINS, LED_KEYS     # noqa: E402
PART_KEYS = dict(PART_KEYS, **{k: v[0] for k, v in LED_KEYS.items()})       # pass 4: the LED clips (left run, right = its mirror)
TWINS = dict(TWINS, **{v[0].replace("left", "right"): k for k, v in LED_KEYS.items()})
from duet.lib import materials as MATS                          # noqa: E402

ASM = os.path.join(HERE, "scout_duet.assembly.json")
FRAME = os.path.join(HERE, "scout_duet.frame.json")


def pose_of(row):
    return np.asarray(row.get("pose") or np.eye(4), float)


def local_mesh_path(p):
    """the manifest's mesh path, taken to this checkout's duet/scout/meshes when it points into another worktree"""
    if p and not os.path.exists(p) or (p and "/worktrees/" in p and not p.startswith(ROOT)):
        q = os.path.join(HERE, "meshes", os.path.basename(p))
        if os.path.exists(q):
            return q
    return p


WALL2 = False


def revoked(runs):
    """runs/duet_scout_topo/revoked.json: runs once accepted and now not ({"<part>/<run>": reason})"""
    f = os.path.join(runs, "revoked.json")
    return json.load(open(f)).get("runs", {}) if os.path.exists(f) else {}


def pick(part, pas, runs, all_passing, include_smoke=False):
    best = None
    ds = sorted(os.listdir(os.path.join(runs, part))) if os.path.isdir(os.path.join(runs, part)) else []
    if "," in pas:
        ds = [d for q in pas.split(",") for d in ds if d == q]
    for d in ds:
        pl = pas.split(",")                         # one prefix, or a list of exact run names (later ones win: pass2,pass3)
        if (d not in pl if len(pl) > 1 else not d.startswith(pas)) or ("smoke" in d and not include_smoke):
            continue
        sm = os.path.join(runs, part, d, "summary.json")
        if not os.path.exists(sm) or f"{part}/{d}" in revoked(runs):
            continue
        s = json.load(open(sm))
        gate_ok = bool((s.get("gate") or {}).get("gate", {}).get("ok"))
        wt, wd = s.get("worst_topo"), s.get("worst_drawn")
        index_ok = wt is not None and (wt <= wd if wd is not None and wd >= 1.0 else wt < 1.0 or (wd is not None and wt <= wd))
        if all_passing == "gate_index":         # the coordinator's rule (3 Dec): gate PASS on the exact file, index no worse than drawn
            ok = gate_ok and index_ok and (not WALL2 or bool((s.get("gate") or {}).get("wall2", {}).get("ok")))
        else:
            ok = s.get("accepted") or (all_passing and gate_ok)
        if ok and os.path.exists(os.path.join(runs, part, d, f"{part}_drone.stl")):
            best = (os.path.join(runs, part, d), s)
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pass", dest="pas", default="pass1")
    ap.add_argument("--runs", default=os.path.join(ROOT, "runs", "duet_scout_topo"))
    ap.add_argument("--all-passing", action="store_true")
    ap.add_argument("--gate-index", action="store_true", help="accept gate PASS + index no worse than drawn (the 2.0 wall check reported only)")
    ap.add_argument("--wall2", action="store_true", help="with --gate-index: also need the 2.0 wall check (Hard rule: nothing under 2.0)")
    ap.add_argument("--skip", default="", help="part:run pairs never taken (B3:pass2, its struts changed at step 22)")
    ap.add_argument("--no-tests", action="store_true")
    ap.add_argument("--include-smoke", action="store_true", help="test only: take smoke runs too")
    a = ap.parse_args()
    global WALL2
    WALL2 = a.wall2
    asm = json.load(open(ASM)); fr = json.load(open(FRAME))
    out_mesh = os.path.join(HERE, "meshes_topo"); os.makedirs(out_mesh, exist_ok=True)
    rows = {r["name"]: r for r in asm["parts"]}
    for r in asm["parts"]:
        if r.get("mesh"):
            r["mesh"] = local_mesh_path(r["mesh"])
    chosen, kept = {}, []
    for key, name in PART_KEYS.items():
        if key == "B3" and "rear foot B3" in rows:          # step 17: B3 printed with its struts
            name = "rear foot B3"
        skip = {tuple(x.split(":")) for x in a.skip.split(",") if ":" in x}
        pas_k = ",".join(q for q in a.pas.split(",") if (key, q) not in skip) if "," in a.pas else a.pas
        got = pick(key, pas_k, a.runs, "gate_index" if a.gate_index else a.all_passing, a.include_smoke) if pas_k else None
        if got is None:
            kept.append(name); continue
        d, s = got
        # the exact print file (the one the solid gate read PASS on) goes into the assembly with a pose: drone = P @ print.
        # A re-exported drone-pose copy can read FAIL in the voxel gate on a ray-parity streak (3 Dec: B7, 8 voxels, 0.125 mm3)
        Rp = np.asarray(json.load(open(os.path.join(d, "result.json")))["R_drone_to_print"], float)
        dr = trimesh.load(os.path.join(d, f"{key}_drone.stl"), force="mesh")
        zmin = float((dr.vertices @ Rp.T)[:, 2].min())
        P = np.eye(4); P[:3, :3] = Rp.T; P[:3, 3] = Rp.T @ np.array([0.0, 0.0, zmin])
        fn = os.path.join(out_mesh, f"{key}_topo.stl"); shutil.copyfile(os.path.join(d, f"{key}_print.stl"), fn)
        t = trimesh.load(fn, force="mesh")
        chk = t.copy(); chk.apply_transform(P)
        assert np.abs(chk.bounds - dr.bounds).max() < 0.01, f"{key}: print file + pose does not land on the drone-pose file"
        chosen[name] = dict(key=key, run=os.path.relpath(d, ROOT), mesh=fn, vol=float(t.volume), cg=t.center_mass, P=P,
                            accepted=bool(s.get("accepted")), worst_topo=s.get("worst_topo"), worst_drawn=s.get("worst_drawn"))
    node_of = {f"node {n}": n for n in fr["node_names"]}
    node_of.update({f"motor pod {k + 1}": f"P{k}" for k in range(4)})
    node_of["rear foot B3"] = "B3"                  # (its struts' mass taken at B3, DEFAULT)
    node_of.update({"LED clip left 1": "T0", "LED clip left 2": "T0", "LED clip right 1": "T6", "LED clip right 2": "T6"})   # (the frame lumps the LEDs into T0 / T6, DEFAULT)
    body_of = {"core": "core", "head frame": "head", "camera cradle": "head"}
    delta_node, delta_body, report = {}, {}, []
    for r in asm["parts"]:
        nm = r["name"]
        src = nm if nm in chosen else next((PART_KEYS[t] for tw, t in TWINS.items() if tw == nm and PART_KEYS[t] in chosen), None)
        if src is None:
            continue
        c = chosen[src]
        base = np.asarray(r["pose"], float) if r.get("pose") else (np.diag([1.0, -1.0, 1.0, 1.0]) if src != nm else np.eye(4))
        r["pose_drawn"] = r.get("pose")              # (a twin drawn as its own y-mirrored mesh, no pose: the mirror goes in the pose)
        r["pose"] = np.round(base @ c["P"], 9).tolist()
        rho = MATS.rho(r.get("material", "pctg"))
        m_new = round(c["vol"] * rho, 2)
        cg = np.round(c["cg"], 2).tolist()         # the manifest keeps cg in the mesh's own frame (a twin's row repeats its source's); the tools apply pose
        r["mesh_drawn"], r["mass_drawn_g"], r["cg_drawn"] = r.get("mesh"), r.get("mass_g"), r.get("cg")
        r["mesh"], r["mass_g"], r["cg"], r["tag"] = c["mesh"], m_new, cg, "M"
        r["topo"] = dict(run=c["run"], accepted=c["accepted"], worst_topo=c["worst_topo"], worst_drawn=c["worst_drawn"], from_part=src)
        dm = m_new - float(r["mass_drawn_g"] or 0.0)
        report.append(dict(part=nm, mass_drawn_g=r["mass_drawn_g"], mass_topo_g=m_new, delta_g=round(dm, 2), run=c["run"], accepted=c["accepted"]))
        if nm in node_of:
            delta_node[node_of[nm]] = delta_node.get(node_of[nm], 0.0) + dm
        elif nm in body_of:
            delta_body[body_of[nm]] = delta_body.get(body_of[nm], 0.0) + dm
    tot = sum(r.get("mass_g", 0) or 0 for r in asm["parts"])
    asm["mass_total_g_drawn"] = asm.get("mass_total_g"); asm["mass_total_g"] = round(tot, 1)
    asm["topo_swap"] = dict(pass_=a.pas, swapped=report, kept_drawn=kept)
    asm_out = os.path.join(HERE, "scout_duet_topo.assembly.json")
    json.dump(asm, open(asm_out, "w"), indent=1)
    idx = {n: i for i, n in enumerate(fr["node_names"])}
    for n, dm in delta_node.items():
        fr["masses"].append(dict(node=idx[n], mass_g=round(dm, 3), what="topology swap (topo minus drawn)"))
    for b in fr["rigid_bodies"]:
        if b["name"] in delta_body:
            b["mass_g"] = round(b["mass_g"] + delta_body[b["name"]], 2)
    fr_out = os.path.join(HERE, "scout_duet_topo.frame.json")
    json.dump(fr, open(fr_out, "w"), indent=1)
    # fit: every swapped part against every other part in pose (overlap volume)
    import manifold3d as mf
    def man(path, P):
        t = trimesh.load(path, force="mesh"); t.apply_transform(P)
        return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))
    placed = {}
    for r in asm["parts"]:
        if r.get("mesh") and os.path.exists(r["mesh"]):
            try:
                placed[r["name"]] = man(r["mesh"], pose_of(r))
            except Exception:                                    # noqa: BLE001
                pass
    pairs = set(map(tuple, map(sorted, asm.get("contact_pairs") and [p[:2] for p in asm["contact_pairs"]] or [])))
    overlaps = []
    for r in report:
        a_ = placed.get(r["part"])
        if a_ is None:
            continue
        for nm, b_ in placed.items():
            if nm == r["part"] or tuple(sorted((nm, r["part"]))) in pairs:
                continue
            v = float((a_ ^ b_).volume())
            if v > 0.5:
                overlaps.append(dict(part=r["part"], other=nm, mm3=round(v, 2)))
    summary = dict(assembly=os.path.relpath(asm_out, ROOT), frame=os.path.relpath(fr_out, ROOT), mass_total_g=asm["mass_total_g"],
                   mass_total_g_drawn=asm["mass_total_g_drawn"], swapped=report, kept_drawn=kept, overlaps=overlaps)
    if not a.no_tests:
        res = os.path.join(ROOT, "duet", "results")
        cmds = [[sys.executable, "duet/tests/run_struct.py", fr_out, asm_out, "--out", os.path.join(res, "scout_duet_topo.json"), "--no-chart"],
                [sys.executable, "duet/tests/run_mesh.py", asm_out, "--frame", fr_out, "--out", os.path.join(res, "scout_duet_topo.mesh.json")],
                [sys.executable, "duet/tests/clearance.py", asm_out, "--merge", os.path.join(res, "scout_duet_topo.mesh.json")]]
        summary["tests"] = []
        for cmd in cmds:
            r_ = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
            summary["tests"].append(dict(cmd=" ".join(os.path.relpath(c, ROOT) if os.path.isabs(c) else c for c in cmd[1:]),
                                         rc=r_.returncode, tail=(r_.stdout + r_.stderr).strip().splitlines()[-6:]))
    json.dump(summary, open(os.path.join(HERE, "topo_swap.json"), "w"), indent=1, default=str)
    print(json.dumps({k: v for k, v in summary.items() if k != "tests"}, indent=1, default=str))


if __name__ == "__main__":
    main()
