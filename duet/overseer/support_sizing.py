"""Overseer: every mounted bought part against its support, before and after the rebuild (ladder row 28, Spark 4 Dec: "the camera ...
no weight whatsoever"; "size each support to mass x design accelerations plus the moment arm, and the 100 Hz need for sensors").

Per part: its mass (assembly tag: M mesh / maker figure, E estimate), the load it puts on its support at the frame's design
accelerations (6 g landing, 35 g crash, F = m a), its moment arm (part CG to the centroid of the support's member ends) and that
moment at 35 g; its support (members with an end on the part's node or body, their sections and carbon grams C, the printed mount
grams M x E density); the support's worst member utilisation over every T3 case (frame model F, the print-layer rule on), its
margin (1 / util) and, for a sensor, its first mode with the pack held (T5, >= 100 Hz).

    python3 -m duet.overseer.support_sizing --build before=<dir> --build after=<dir> [--build alt=<dir>] --out <json>
"""
import argparse, json, os, sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import frame as F   # noqa: E402

G = 9.81
# part -> (frame node or body it sits on, the printed parts that hold it, sensor name in T5)
PARTS = [
    ("Unitree L2", ("body", "head"), ("head mount",), "L2 (head)"),
    ("camera left", ("node", "CML"), ("node CML", "node CML+B0"), "camera left"),
    ("camera right", ("node", "CMR"), ("node CMR", "node CMR+B6"), "camera right"),
    ("camera rear", ("node", "CMB"), ("node CMB", "node CMB+RB"), "camera rear"),
    ("motor 1", ("node", "P0"), ("motor pod 1", "motor plate 1"), None),
    ("motor 2", ("node", "P1"), ("motor pod 2", "motor plate 2"), None),
    ("battery Zeee 4S 5200", ("body", "carrier"), ("pack carrier", "pack stop", "pack seat"), None),
    ("core electronics (FC stack, Pi 5, UBEC, buck, RX, switch, flow, wires)", ("body", "core"), ("core",), "FC"),
]
CORE_ELEC = ("Pi 5 + Active Cooler", "Pi 5 standoffs", "FC stack (MicoAir743-Lite on 55A 4-in-1)", "ESC cap", "UBEC 5 V", "buck 12 V",
             "RX XR2", "light switch", "flow MTF-02P", "wires and plugs")


def one(folder):
    d = json.load(open(os.path.join(folder, "overseer_duet.frame.json"))); a = json.load(open(os.path.join(folder, "overseer_duet.assembly.json")))
    nn = d["node_names"]; X = np.array(d["nodes"], float)
    bodies = {b["name"]: [nn[i] for i in b["nodes"]] for b in d["rigid_bodies"]}
    parts = {p["name"]: p for p in a["parts"]}
    carbon = {c["name"]: c for c in a.get("carbon", [])}
    asm = os.path.join(folder, "overseer_duet.assembly.json"); model = F.Model(d, layers=True, assembly=asm)
    r3 = F.t3(model, "full"); mu = r3["member_util"]
    r5 = F.t5(model); sens = {s["name"]: s.get("first_mode_hz") for s in r5["sensors"]}
    out = []
    for name, (kind, ref), mounts, sname in PARTS:
        if name.startswith("core electronics"):
            mass = sum(parts[n]["mass_g"] for n in CORE_ELEC if n in parts); cg = None; tag = "E"
        else:
            if name not in parts:
                continue
            mass = parts[name]["mass_g"]; cg = np.array(parts[name]["cg"], float); tag = parts[name].get("tag", "E")
        at = set(bodies.get(ref, [])) if kind == "body" else {ref}
        mem = [m for m in d["members"] if nn[m["i"]] in at or nn[m["j"]] in at]
        if kind == "body":     # members inside the body (both ends on it) are the body itself, not its support
            mem = [m for m in mem if not (nn[m["i"]] in at and nn[m["j"]] in at)]
        secs = {}
        for m in mem:
            secs[m["section"]] = secs.get(m["section"], 0) + 1
        cg_ = sum(carbon[m["name"]]["mass_g"] for m in mem if m["name"] in carbon)
        pg = sum(parts[p]["mass_g"] for p in mounts if p in parts)
        ends = [X[m["i"]] if nn[m["i"]] in at else X[m["j"]] for m in mem]
        arm = float(np.linalg.norm(cg - np.mean(ends, axis=0))) if (cg is not None and ends) else None
        um = max((max(mu[m["name"]].values()) for m in mem if m["name"] in mu), default=None)
        worst = max(mem, key=lambda m: max(mu.get(m["name"], {"x": 0}).values()))["name"] if mem else None
        row = dict(part=name, mass_g=round(mass, 1), tag=tag, load_6g_N=round(mass * 6 * G / 1000, 1), load_35g_N=round(mass * 35 * G / 1000, 1),
                   arm_mm=round(arm, 1) if arm is not None else None,
                   moment_35g_Nm=round(mass * 35 * G / 1000 * arm / 1000, 2) if arm is not None else None,
                   members=len(mem), sections=secs, member_names=sorted(m["name"] for m in mem),
                   carbon_g=round(cg_, 1), printed_mount_g=round(pg, 1), support_g=round(cg_ + pg, 1),
                   worst_util=um, worst_member=worst, margin=round(1.0 / um, 2) if um else None,
                   first_mode_hz=sens.get(sname) if sname else None)
        out.append(row)
    return out


def md(res):
    L = []
    labs = list(res)
    L.append("| part | mass g | 35 g load N | arm mm | " + " | ".join(f"{l}: members (sections), support g, worst util, margin, Hz" for l in labs) + " |")
    L.append("|---|---|---|---|" + "---|" * len(labs))
    names = [r["part"] for r in res[labs[0]]]
    for n in names:
        r0 = next(r for r in res[labs[0]] if r["part"] == n)
        cells = []
        for l in labs:
            r = next((x for x in res[l] if x["part"] == n), None)
            if r is None:
                cells.append(""); continue
            sec = ", ".join(f"{v} {k}" for k, v in sorted(r["sections"].items()))
            cells.append(f"{r['members']} ({sec}), {r['support_g']} g, {r['worst_util']} ({r['worst_member']}), {r['margin']}"
                         + (f", {r['first_mode_hz']} Hz" if r["first_mode_hz"] else ""))
        L.append(f"| {n} | {r0['mass_g']} {r0['tag']} | {r0['load_35g_N']} | {r0['arm_mm']} | " + " | ".join(cells) + " |")
    return "\n".join(L)


def main(argv=None):
    ap = argparse.ArgumentParser(); ap.add_argument("--build", action="append", required=True); ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    res = {}
    for b in a.build:
        lab, folder = b.split("=", 1); res[lab] = one(os.path.abspath(folder))
    json.dump(dict(builds=res, tags="masses: assembly tags (M maker / mesh, E estimate); grams C (carbon) and M x E (printed); "
                                    "utilisation and modes F (frame model, every T3 case, the print-layer rule on)"),
              open(a.out, "w"), indent=1, default=float)
    open(os.path.splitext(a.out)[0] + ".md", "w").write(md(res) + "\n")
    print(md(res))


if __name__ == "__main__":
    main()
