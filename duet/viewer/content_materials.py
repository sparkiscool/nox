"""fill the page's "Print materials" block of duet/viewer/content.json (2 Dec).

Spark (relayed from the noxen-duet channel): "Send it to the build" for arms and rod sockets PCTG-CF, cage plain PCTG, motor
mounts PCTG-CF with wide washers, crush domes foaming TPU, covers and fairings foaming PLA away from heat; then "Yes let's see
how light we can get it this way". Values from duet/lib/materials.py (duet/research/print_materials.json); grams per material
from each drone's assembly (mesh volume x the material's density, M x spec); the dome finding from duet/results/dome_foam.json.
"""
import json, os, sys
sys.path.insert(0, "/home/user/nox")
from duet.lib import materials as MATS

ROOT = "/home/user/nox/duet"
P = f"{ROOT}/viewer/content.json"
C = json.load(open(P))
RS = json.load(open(f"{ROOT}/research/print_materials.json"))["sources"]
have = {x.get("id") for x in C.get("sources") or []}
C.setdefault("sources", []).extend(dict(id=f"mat_s{s['n']}", title=s["title"], url=s["url"]) for s in RS if f"mat_s{s['n']}" not in have)
M = MATS.MAT
f0 = lambda v, u="": "not found" if v is None else f"{v:.0f}{u}"
rows = [
    dict(label="PCTG-CF (RANKI Carbon Fiber PCTG)", use="small bolt-on mounts only: motor plates, electronics adapters and stack layers, sensor brackets (the flow clip); Spark's split, 6 Dec; every value est (RANKI publishes none)", rho=f'{M["pctg_cf"]["rho"]:.2f} g/cm3',
         E=f'{f0(M["pctg_cf"]["E"], " MPa")}, {M["pctg_cf"]["E"] / M["pctg"]["E"]:.1f} x PCTG',
         strength=f'{f0(M["pctg_cf"]["strength_xy"])} / {f0(M["pctg_cf"]["strength_z"], " MPa")}', hdt=f0(M["pctg_cf"]["hdt"], " C"),
         sources=["mat_s20", "mat_s21", "mat_s6", "mat_s22"]),
    dict(label="PCTG (3D-Fuel Pro PCTG, translucent black)", use="everything with sockets or nodes or crash loads: the core, every node, the motor pods, the head mount (Spark's split, 6 Dec)", rho=f'{M["pctg"]["rho"]:.2f} g/cm3',
         E=f0(M["pctg"]["E"], " MPa"), strength=f'{f0(M["pctg"]["strength_xy"])} / {f0(M["pctg"]["strength_z"], " MPa")}',
         hdt=f0(M["pctg"]["hdt"], " C"), sources=["mat_s17", "mat_s18", "mat_s19"]),
    dict(label="Foaming TPU", use="crush domes", rho=f'{M["tpu_foam"]["rho_foamed"]:.2f} foamed to {M["tpu_foam"]["rho"]:.2f} unfoamed',
         E="about 65A foamed, 92A unfoamed", strength="not found", hdt="not found", sources=["mat_s5", "mat_s10"]),
    dict(label="Foaming PLA", use="covers and fairings with no load, under 45 C", rho=f'{M["pla_foam"]["rho"]:.2f} g/cm3',
         E=f0(M["pla_foam"]["E"], " MPa"), strength=f'{f0(M["pla_foam"]["strength_xy"])} / {f0(M["pla_foam"]["strength_z"], " MPa")}',
         hdt=f0(M["pla_foam"]["hdt"], " C"), sources=["mat_s7", "mat_s14"]),
    dict(label="TPU 95A", use="feet and skids (unchanged)", rho=f'{M["tpu"]["rho"]:.2f} g/cm3', E=f0(M["tpu"]["E"], " MPa"),
         strength=f'{f0(M["tpu"]["strength_xy"])} / {f0(M["tpu"]["strength_z"], " MPa")}', hdt="not found", sources=["mat_s15"]),
]
COL = {"pctg_cf": "pink", "pctg": "sky", "tpu_foam": "cur", "tpu": "cur", "pla_foam": "mut", "carbon": "ink"}
LAB = {"pctg_cf": "PCTG-CF", "pctg": "PCTG", "tpu_foam": "Foaming TPU", "tpu": "TPU 95A", "pla_foam": "Foaming PLA", "carbon": "Carbon",
       "epoxy": "Epoxy"}


def drone(key, name):
    A = json.load(open(f"{ROOT}/{key}/{key}_duet.assembly.json"))
    g = {}
    for p in A["parts"]:
        m = p.get("material")
        if p.get("role") == "bought" or m in (None, "bought"):
            continue
        m = "carbon" if str(m).startswith("carbon") else m
        g[m] = g.get(m, 0.0) + float(p.get("mass_g") or 0.0)
    order = [k for k in ("pctg_cf", "pctg", "tpu_foam", "tpu", "pla_foam", "carbon", "epoxy") if k in g] + [k for k in g if k not in LAB]
    by = [dict(key=k, label=LAB.get(k, k), grams=round(g[k], 1), color=COL.get(k, "mut")) for k in order]
    printed = sum(v for k, v in g.items() if k not in ("carbon", "epoxy"))
    return dict(name=name, answer=f'{printed:.0f} g printed, {g.get("carbon", 0.0):.0f} g carbon', by_material=by,
                note="Grams from the assembly: each printed part's mesh volume times its material's density.")


D = json.load(open(f"{ROOT}/results/dome_foam.json"))["drones"]
st = D["scout"]["T"]["options"]
C["materials"] = dict(
    lede=("Printed on the A1 mini with a hardened nozzle (PCTG-CF wears a brass one out). The stiff, light-for-its-stiffness PCTG-CF "
          "goes where stiffness matters (arms, motor mounts); plain PCTG stays on the cage nodes, which take the hits and need the "
          "toughness; the foaming materials go where nothing structural depends on them. Every weight, hover, crash and stiffness "
          "number on this page uses these materials: each part's grams are its mesh volume times its material's density, and the "
          "frame model's printed members and sockets take that material's stiffness and strength."),
    rows=rows,
    drones=[drone("scout", "Scout"), drone("overseer", "Overseer")],
    dome=(f"Printed from the foaming TPU spool but not foamed (about 190 C). For the same crush force a foamed dome needs a denser "
          f"core and loses stroke: the Scout's top dome weighs {st[0]['mass_g']:.2f} g unfoamed and {st[-1]['mass_g']:.2f} g fully "
          f"foamed, and its usable crush depth drops from {100 * st[0]['eps_d']:.0f} to {100 * st[-1]['eps_d']:.0f} % (E). No crush "
          f"test of printed foaming TPU exists, so the dome drop test in DROP_TEST.md settles it."),
    notes=[
        "PCTG-CF is stiffer but more brittle (notched impact 4 kJ/m2), so it stays off the parts that take crash hits directly.",
        "The PCTG-CF values are a PETG-CF sheet used as a stand-in: no PCTG-CF maker publishes a stiffness or a layer strength.",
        "Foaming PLA (LW-PLA) is only for covers, and neither drone has a cover yet, so no part uses it today. It softens near 50 C: "
        "a cover would stay off the motors, ESCs and the pack's terminals.",
        "The cores differ on purpose: the Overseer's core holds the arm tubes, so it is PCTG-CF; the Scout's core holds only the cage "
        "ties and the head boom, so it stays PCTG.",
        "Motor mounts get the wide steel washers from the swap and mounts section, so the bolts don't sink into the print.",
    ],
)
json.dump(C, open(P, "w"), indent=1)
print(json.dumps([(d["name"], d["answer"]) for d in C["materials"]["drones"]]))
