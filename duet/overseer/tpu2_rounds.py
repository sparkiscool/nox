"""The TPU2 field's later rounds (duet/overseer/tpu2_field.py combos() reads them from duet/results/tpu2/round2.json).

Round 2 (5 Dec, after the first screen): taller feet win, and two limits trade: the flat landing ends at the velcro pack strap
(it follows the feet's plateau force: about 230 N a foot, F) and the tilted and one-foot landings end at the rim joint B7-B0
(the first foot's force near 1.1 to 1.3 kN, F). So: softer and taller (the flat landing's energy under the plateau), and a
stiff stop low in the column (the one-foot landing's energy under the joint's force). Round 3: the best feet with the best
tops, placement or the soft mount (written by combos3 below once the screen has ranked them).

    python3 duet/overseer/tpu2_rounds.py            # writes round2.json (rounds 2 and 2b)
    python3 duet/overseer/tpu2_rounds.py round3      # round 3: per-node feet
    python3 duet/overseer/tpu2_rounds.py round4      # round 4: stiffer side feet (after the confirm pass)
    python3 duet/overseer/tpu2_rounds.py combos A B  # round 4: feet of A with the tops / placement / mount of each of B ...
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

# round 3 (5 Dec, the top ring bare): per-node feet (feet_at, mirror pairs, one crown height so the rim stays level). On the bare-top
# screen a stop lifts the tilted and flat landings but the side foot's one-foot landing ends on it (B1-CS+ at about 435 N, F),
# and a soft one-rate foot is the reverse (the corner foot XB0 runs past its plateau, B7-B0): so each node gets the one its
# own landing needs
SIDE = ("B1", "B5"); CORNER = ("B0", "B6")
R = {c["id"]: c for c in ROUND2}
ROUND3 = [
    dict(id="X01", family="per node", label="crown 33, stop under 18; sides 15 % one rate", feet=R["R12"]["feet"],
         feet_at={n: R["R14"]["feet"] for n in SIDE}),
    dict(id="X02", family="per node", label="crown 33, stop under 16; sides 15 % one rate", feet=R["R11"]["feet"],
         feet_at={n: R["R14"]["feet"] for n in SIDE}),
    dict(id="X03", family="per node", label="crown 29, stop under 14; sides 15 % one rate", feet=R["R09"]["feet"],
         feet_at={n: R["R13"]["feet"] for n in SIDE}),
    dict(id="X04", family="per node", label="crown 29, stop 35 % under 15; sides 15 % one rate", feet=R["R16"]["feet"],
         feet_at={n: R["R13"]["feet"] for n in SIDE}),
    dict(id="X06", family="per node", label="crown 29, 15 % one rate; front corners stop under 14", feet=R["R13"]["feet"],
         feet_at={n: R["R09"]["feet"] for n in CORNER}),
    dict(id="X07", family="per node", label="crown 33, 15 % one rate; front corners stop under 16", feet=R["R14"]["feet"],
         feet_at={n: R["R11"]["feet"] for n in CORNER}),
]
# 3b: round 3's best (X01: the tilted landing ends when the corner foot XB0 runs through its stop, B7-B0) with a stiffer stop, more
# crown, or a deep stop under the soft side feet
ONE33 = R["R14"]["feet"]
ROUND3 += [
    dict(id="X08", family="per node", label="crown 33, stop 35 % under 18; sides 15 % one rate",
         feet=B(H=33.0, layers=[[0, 0.15]], stop=[18.0, 0.35, 11.0]), feet_at={n: ONE33 for n in SIDE}),
    dict(id="X10", family="per node", label="crown 37, stop 30 % under 20; sides 15 % one rate",
         feet=B(H=37.0, layers=[[0, 0.15]], stop=[20.0, 0.30, 11.0]), feet_at={n: B(H=37.0, layers=[[0, 0.15]]) for n in SIDE}),
    dict(id="X11", family="per node", label="crown 33, stop under 18; sides stop under 26",
         feet=R["R12"]["feet"], feet_at={n: B(H=33.0, layers=[[0, 0.15]], stop=[26.0, 0.30, 11.0]) for n in SIDE}),
]
# 3c: X06 (one soft rate, a stop on the front corners only) leads; its tilted landing ends when XB0 runs through the stop, so
# the stop absorbs more: stiffer, sooner, or on a taller column
ROUND3 += [
    dict(id="X13", family="per node", label="crown 29, 15 % one rate; front corners stop 35 % under 14", feet=R["R13"]["feet"],
         feet_at={n: B(H=29.0, layers=[[0, 0.15]], stop=[14.0, 0.35, 11.0]) for n in CORNER}),
    dict(id="X14", family="per node", label="crown 29, 15 % one rate; front corners stop under 11", feet=R["R13"]["feet"],
         feet_at={n: B(H=29.0, layers=[[0, 0.15]], stop=[11.0, 0.30, 11.0]) for n in CORNER}),
    dict(id="X15", family="per node", label="crown 33, 15 % one rate; front corners stop 35 % under 16", feet=ONE33,
         feet_at={n: B(H=33.0, layers=[[0, 0.15]], stop=[16.0, 0.35, 11.0]) for n in CORNER}),
]

# round 4 (after the confirm pass): every tall foot ends at the side foot's one-foot landing (XB1 at 30 deg): its 15 % column runs
# past its plateau near 17 mm and the side tie's socket in the cage node (B1-CS+) lets go at about 450 N (F). So the side feet get
# a stiffer one rate, its plateau (310 / 375 N, E) under that force: more energy before the knee
ROUND4 = [
    dict(id="Y01", family="per node", label="crown 33, 15 % one rate; front corners stop under 16; sides 20 % one rate",
         feet=ONE33, feet_at=dict({n: R["R11"]["feet"] for n in CORNER}, **{n: B(H=33.0, layers=[[0, 0.20]]) for n in SIDE})),
    dict(id="Y02", family="per node", label="crown 33, 15 % one rate; front corners stop under 16; sides 22 % one rate",
         feet=ONE33, feet_at=dict({n: R["R11"]["feet"] for n in CORNER}, **{n: B(H=33.0, layers=[[0, 0.22]]) for n in SIDE})),
    dict(id="Y03", family="per node", label="crown 29, 5 mm at 15 % over 17 %; sides 20 % one rate", feet=R["R01"]["feet"],
         feet_at={n: B(H=29.0, layers=[[0, 0.20]]) for n in SIDE}),
    dict(id="Y04", family="per node", label="crown 29, 5 mm at 15 % over 17 %; sides 22 % one rate", feet=R["R01"]["feet"],
         feet_at={n: B(H=29.0, layers=[[0, 0.22]]) for n in SIDE}),
]
# 4b: Y01 leads (63.7 cm, F); its 30 deg landings end at the pod arm's socket P1-B2 while the front corner foot sits on its stop
# (about 440 N): a later stop, or the corners as stiff one-rate columns like the sides
ROUND4 += [
    dict(id="Y05", family="per node", label="crown 33, 15 % one rate; front corners stop under 18; sides 20 % one rate",
         feet=ONE33, feet_at=dict({n: R["R12"]["feet"] for n in CORNER}, **{n: B(H=33.0, layers=[[0, 0.20]]) for n in SIDE})),
    dict(id="Y06", family="per node", label="crown 33, 15 % one rate; front corners and sides 20 % one rate",
         feet=ONE33, feet_at={n: B(H=33.0, layers=[[0, 0.20]]) for n in CORNER + SIDE}),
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
        for key in ("tops", "drop", "feet_tilt", "iso", "node_dm", "feet_at"):
            if o.get(key) is not None:
                c[key] = o[key]
        out.append(c)
    return out


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[1] == "combos":
        rows = combos3(sys.argv[2], sys.argv[3:])
    elif len(sys.argv) > 1 and sys.argv[1] == "round3":
        rows = ROUND3
    elif len(sys.argv) > 1 and sys.argv[1] == "round4":
        rows = ROUND4
    else:
        rows = ROUND2
    print(len(write(rows)), "rows in", P)
