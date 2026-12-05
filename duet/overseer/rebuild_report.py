"""Overseer rebuild (ladder row 28, Spark 4 Dec): the numbers before and after, side by side, from each build's own frame and assembly.

Per build: carbon counts and grams (3.0 x 1.5 and 6 x 4, the assembly's carbon list, C), the structure's grams by group and the
total (C geometry, E densities), CG off the thrust axis, the truss mechanism count (duet/overseer/ground.py), every pod's stiffness
(duet/tests/pod_stiffness.py), sensors' first modes with the pack held (T5), the worst flight case (T3: landing, rough, side) and the
crash speeds (T4 pinned: worst direction, mean, worst corner), all on the frame model (F).

    python3 -m duet.overseer.rebuild_report --build before=<dir> --build after=<dir> [--build spark_head=<dir>] --out <json>
"""
import argparse, json, os, sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import frame as F            # noqa: E402
import impact as IM          # noqa: E402
import pod_stiffness as PS   # noqa: E402
from duet.overseer import ground as GR   # noqa: E402

STRUCT = ("carbon", "cage nodes", "crushers", "pods", "camera")


def one(folder, crash=True):
    fr = os.path.join(folder, "overseer_duet.frame.json"); asm = os.path.join(folder, "overseer_duet.assembly.json")
    d = json.load(open(fr)); a = json.load(open(asm))
    out = dict(folder=os.path.relpath(folder, ROOT) if folder.startswith(ROOT) else folder)
    carbon = a.get("carbon", [])
    small = [c for c in carbon if not c["section"].startswith("tube64")]; tube = [c for c in carbon if c["section"].startswith("tube64")]
    out["carbon"] = {"3mm": dict(count=len(small), cut_mm=round(sum(c["cut_mm"] for c in small), 1), g=round(sum(c["mass_g"] for c in small), 1)),
                     "6x4": dict(count=len(tube), cut_mm=round(sum(c["cut_mm"] for c in tube), 1), g=round(sum(c["mass_g"] for c in tube), 1)),
                     "longest_3mm_cut": max((c["cut_mm"] for c in small), default=0.0),
                     "longest_6x4_cut": max((c["cut_mm"] for c in tube), default=0.0)}
    grp = {}
    for p in a["parts"]:
        grp[p.get("group") or "other"] = grp.get(p.get("group") or "other", 0.0) + float(p.get("mass_g") or 0.0)
    out["mass_by_group_g"] = {k: round(v, 1) for k, v in sorted(grp.items(), key=lambda kv: -kv[1])}
    hm = sum(float(p.get("mass_g") or 0) for p in a["parts"] if p["name"] == "head mount")
    out["structure_g"] = round(sum(grp.get(k, 0.0) for k in STRUCT) + hm, 1)
    out["mass_total_g"] = a.get("mass_total_g")
    cg = np.array(a["cg"], float); ref = np.array(a.get("cg_ref", [0, 0, 0]), float)
    out["cg_off_axis_mm"] = round(float(np.linalg.norm((cg - ref)[:2])), 2)
    G = GR.Ground(fr, asm, ref=None, log=lambda *_: None)
    out["truss"] = G.mechanisms(d)
    model = F.Model(d, layers=True, assembly=asm)
    r5 = F.t5(model)
    out["sensors_hz"] = {s["name"]: s.get("first_mode_hz") for s in r5["sensors"]}
    ps = PS.pods(model)
    out["pods"] = [dict(node=p["node"], first_mode_hz=p.get("first_pod_mode_hz"), lateral_N_per_mm=p["lateral_N_per_mm"],
                        vertical_N_per_mm=p["vertical_N_per_mm"], along_arm_N_per_mm=p.get("along_arm_N_per_mm"),
                        torsion_Nm_per_rad=p["torsion_arm_axis_Nm_per_rad"]) for p in ps["pods"]]
    r3 = F.t3(model, "full")
    fl = [c for c in r3["cases"] if c["kind"] in ("landing", "rough", "side")]
    w = max(fl, key=lambda c: c["util_max"])
    out["flight_worst"] = dict(util=w["util_max"], case=w["name"], member=w.get("worst_member"), check=w.get("worst_check"))
    if crash:
        r4 = IM.t4(model, "pinned")
        out["crash_mps"] = dict(worst=r4["v_survive_min_mps"]["value"], worst_case=r4["v_survive_min_mps"]["case"],
                                worst_fails=r4["v_survive_min_mps"]["failure"].get("where"), mean=r4["v_survive_mean_mps"],
                                corner_worst=(r4.get("corners") or {}).get("v_survive_min_mps"),
                                corner_fails=((r4.get("corners") or {}).get("failure") or {}).get("where"))
    out["tags"] = "carbon C (cut lengths), masses C geometry x E densities, modes / stiffness / crash F (frame model)"
    return out


def md(res):
    names = list(res["builds"])
    L = ["| | " + " | ".join(names) + " |", "|---|" + "---|" * len(names)]
    def row(lab, f):
        L.append(f"| {lab} | " + " | ".join(str(f(res["builds"][n])) for n in names) + " |")
    row("3.0 x 1.5 rods (count, g)", lambda b: f"{b['carbon']['3mm']['count']}, {b['carbon']['3mm']['g']}")
    row("6 x 4 tubes (count, g)", lambda b: f"{b['carbon']['6x4']['count']}, {b['carbon']['6x4']['g']}")
    row("structure g (C x E)", lambda b: b["structure_g"])
    row("total g (C x E)", lambda b: b["mass_total_g"])
    row("CG off axis mm", lambda b: b["cg_off_axis_mm"])
    row("truss mechanisms", lambda b: b["truss"]["mechanisms"])
    for k in ("L2 (head)", "camera left", "camera rear", "FC"):
        row(f"{k} Hz (F)", lambda b, k=k: b["sensors_hz"].get(k))
    for i, lab in ((0, "front pod"), (1, "rear pod")):
        row(f"{lab}: lateral / vertical N/mm, torsion Nm/rad, mode Hz (F)",
            lambda b, i=i: (lambda p: f"{p['lateral_N_per_mm']:.0f} / {p['vertical_N_per_mm']:.0f}, {p['torsion_Nm_per_rad']:.1f}, {p['first_mode_hz']}")(b["pods"][i]))
    row("flight worst util (F)", lambda b: b["flight_worst"]["util"])
    row("crash worst / mean / corner m/s (F)", lambda b: f"{b['crash_mps']['worst']} / {b['crash_mps']['mean']} / {b['crash_mps']['corner_worst']}" if "crash_mps" in b else "")
    return "\n".join(L)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--build", action="append", required=True, help="label=folder")
    ap.add_argument("--out", required=True); ap.add_argument("--no-crash", action="store_true")
    a = ap.parse_args(argv)
    res = dict(builds={})
    for b in a.build:
        lab, folder = b.split("=", 1)
        res["builds"][lab] = one(os.path.abspath(folder), crash=not a.no_crash)
    json.dump(res, open(a.out, "w"), indent=1, default=float)
    open(os.path.splitext(a.out)[0] + ".md", "w").write(md(res) + "\n")
    print(md(res))


if __name__ == "__main__":
    main()
