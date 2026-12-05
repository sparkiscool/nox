"""The TPU2 field's later rounds (duet/overseer/tpu2_field.py combos() reads them from duet/results/tpu2/round2.json).

Round 2 (5 Dec, after the first screen): taller feet win, and two limits trade: the flat landing ends at the velcro pack strap
(it follows the feet's plateau force: about 230 N a foot, F) and the tilted and one-foot landings end at the rim joint B7-B0
(the first foot's force near 1.1 to 1.3 kN, F). So: softer and taller (the flat landing's energy under the plateau), and a
stiff stop low in the column (the one-foot landing's energy under the joint's force). Round 3: the best feet with the best
tops, placement or the soft mount (written by combos3 below once the screen has ranked them).

    python3 duet/overseer/tpu2_rounds.py            # writes round2.json (rounds 2 and 2b)
    python3 duet/overseer/tpu2_rounds.py combos A B  # round 3: feet of A with the tops / placement / mount of each of B ...
"""
import copy, json, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
P = os.path.join(ROOT, "duet", "results", "tpu2", "round2.json")
B0 = dict(kind="column", a=14.0, H=21.0, pattern="honeycomb", layers=[[0.0, 0.15], [5.0, 0.20]])


def B(**k):
    q = copy.deepcopy(B0); q.update(k); return q


ROUND2 = [
    dict(id="R01", family="height", label="crown 29, 5 mm at 15 % over 17 %", feet=B(H=29.0, layers=[[0, 0.15], [5, 0.17]])),
    dict(id="R02", family="height", label="crown 29, 8 mm at 15 % over 18 %", feet=B(H=29.0, layers=[[0, 0.15], [8, 0.18]])),
    dict(id="R03", family="height", label="crown 33, 5 mm at 15 % over 18 %", feet=B(H=33.0, layers=[[0, 0.15], [5, 0.18]])),
    dict(id="R04", family="height", label="crown 33, 5 mm at 15 % over 20 %", feet=B(H=33.0)),
    dict(id="R05", family="footprint", label="crown 29, footprint 12", feet=B(H=29.0, a=12.0)),
    dict(id="R06", family="height", label="crown 25, 5 mm at 15 % over 18 %", feet=B(H=25.0, layers=[[0, 0.15], [5, 0.18]])),
    dict(id="R07", family="height", label="crown 29, 6 mm at 12 % over 17 %", feet=B(H=29.0, layers=[[0, 0.12], [6, 0.17]])),
    dict(id="R08", family="two-step", label="crown 29, 15 / 17 %, stop 30 % under 17 mm",
         feet=B(H=29.0, layers=[[0, 0.15], [5, 0.17]], stop=[17.0, 0.30, 11.0])),
    # 2b: one soft rate down to a stiff stop (the flat landing under the soft plateau, the one-foot landing on the stop)
    dict(id="R09", family="two-step", label="crown 29, 15 %, stop 30 % under 14 mm", feet=B(H=29.0, layers=[[0, 0.15]], stop=[14.0, 0.30, 11.0])),
    dict(id="R10", family="two-step", label="crown 29, 15 %, stop 30 % under 12 mm", feet=B(H=29.0, layers=[[0, 0.15]], stop=[12.0, 0.30, 11.0])),
    dict(id="R11", family="two-step", label="crown 33, 15 %, stop 30 % under 16 mm", feet=B(H=33.0, layers=[[0, 0.15]], stop=[16.0, 0.30, 11.0])),
    dict(id="R12", family="two-step", label="crown 33, 15 %, stop 30 % under 18 mm", feet=B(H=33.0, layers=[[0, 0.15]], stop=[18.0, 0.30, 11.0])),
    dict(id="R13", family="height", label="crown 29, 15 % one rate", feet=B(H=29.0, layers=[[0, 0.15]])),
    dict(id="R14", family="height", label="crown 33, 15 % one rate", feet=B(H=33.0, layers=[[0, 0.15]])),
    dict(id="R15", family="two-step", label="crown 25, 15 %, stop 30 % under 11 mm", feet=B(H=25.0, layers=[[0, 0.15]], stop=[11.0, 0.30, 11.0])),
    dict(id="R16", family="two-step", label="crown 29, 15 %, stop 35 % under 15 mm", feet=B(H=29.0, layers=[[0, 0.15]], stop=[15.0, 0.35, 11.0])),
]


def write(rows):
    old = json.load(open(P)) if os.path.exists(P) else []
    ids = {c["id"] for c in rows}
    new = [c for c in old if c["id"] not in ids] + rows
    json.dump(new, open(P, "w"), indent=1)
    return new


def combos3(feet_id, others, start=1):
    """round 3: the feet of feet_id with each other candidate's tops, placement (drop, feet_tilt) or soft mount"""
    sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
    from duet.overseer import tpu2_field as TF
    f = TF.by_id(feet_id)
    out = []
    for k, oid in enumerate(others):
        o = TF.by_id(oid)
        c = dict(id=f"X{start + k:02d}", family="combo", label=f"{f['label']} + {o['label']}", feet=f.get("feet"))
        for key in ("tops", "drop", "feet_tilt", "iso", "node_dm"):
            if o.get(key) is not None:
                c[key] = o[key]
        out.append(c)
    return out


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[1] == "combos":
        rows = combos3(sys.argv[2], sys.argv[3:])
    else:
        rows = ROUND2
    print(len(write(rows)), "rows in", P)
