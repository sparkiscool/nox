"""The Conquest: which mini RC oil shock carries one armor panel, ranked broadly, lightest that does the job first.

Spark (4 Dec, 9:15 PM): "I think mini ex shocks is the way to go" (mini RC car oil-filled coilover shocks). Each armor panel
rides on one or more of them through a car-style linkage. This file holds the catalog (brand, model, part number, P where the
listing gives it, E otherwise), sizes each shock against our landing and side-hit numbers and ranks them. Sources with URLs:
duet/conquest/armor_mechanism.md, section RC shocks. Nothing here is bought; no prices.

How a shock is rated (E, DEFAULT; the drop models in plate_mount.py and panels.py check the result):
  peak force  = the smaller of oil pressure x bore area (3 MPa with aluminum caps, 2 MPa with plastic) and its rod end (by hole)
  energy      = eta x peak force / 1.5 x (stroke - 1 mm internal limiter), eta 0.80 for a preloaded spring plus an orifice damper
  motion ratio set by the linkage so the shock's stroke fills the panel's travel (35 mm bottom, 25 mm sides)
  damping     = the piston holes that give 60 % of the peak force at the impact speed (orifice law, silicone oil, Cd 0.7)

    python3 duet/conquest/rc_shocks.py          # writes duet/conquest/rc_shocks.json
"""
import json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "rc_shocks.json")
G0 = 9.81
M_DRONE = 2.347            # kg, the Overseer's assembly total (M, duet/overseer/overseer_duet_topo.assembly.json)
H_DROP, V_LAND = 0.30, math.sqrt(2 * G0 * 0.30)
V_SIDE = 1.5               # m/s, free-flight side hit (coordinator's brief)
TRAVEL = dict(bottom=35.0, side=25.0)   # mm at the panel (DEFAULT: bottom from the plate model, sides stroke + 3 past the prop ring)
E_DUTY = dict(bottom=M_DRONE * G0 * (H_DROP + 0.035), side=0.5 * M_DRONE * V_SIDE ** 2)   # J (C): 7.72 and 2.64
ETA, SAFETY, LIMITER = 0.80, 1.5, 1.0
P_ALLOW = dict(alu=3.0, plastic=2.0)   # MPa peak oil pressure (E, DEFAULT; to be checked on a drop rig)
F_END = {2.0: 250.0, 2.5: 350.0, 3.0: 450.0}   # N, nylon rod end by hole size, in tension or bearing (E)
MOUNT_G = 2.0              # g per shock: two M2.5 or M3 ball studs, washers and the printed clevis it sits in (E)
RHO, CD = 970.0, 0.7       # silicone oil density (P, typical), orifice discharge coefficient (E)

# brand, model, part number, scale, eye to eye extended / compressed (mm), stroke (mm), mass per shock with spring (g),
# bore (mm), cap material, rod end hole (mm), springs and oil notes, the source key, and which numbers are P (listed) or E
CATALOG = [
    dict(brand="INJORA", model="40mm Big Bore Oil Shocks (1/24 SCX24, FCX24M)", pn="SCX24-179BR", scale="1/24", ext=40, comp=31, stroke=9.0,
         mass=3.2, bore=7.0, cap="alu", hole=2.0, springs="two rates included, four optional", oil="20 to 30 wt, light fill (P)",
         src="S1", P=["ext", "stroke", "mass", "springs"], E=["comp", "bore", "hole"]),
    dict(brand="INJORA", model="39mm Aluminum Threaded Oil Shocks (1/24 SCX24)", pn="SCX24-131", scale="1/24", ext=39, comp=29, stroke=10.2,
         mass=3.5, bore=6.5, cap="alu", hole=2.0, springs="0.35, 0.4, 0.45 mm wire", oil="little oil (P)",
         src="S2", P=["ext", "stroke", "springs"], E=["comp", "mass", "bore", "hole"]),
    dict(brand="Pro-Line", model="Big Bore Scaler Shocks 34mm (1/24 SCX24)", pn="PRO638700", scale="1/24", ext=34, comp=26, stroke=8.0,
         mass=3.0, bore=7.0, cap="alu", hole=2.0, springs="stiff springs included", oil="silicone",
         src="S5", P=["ext", "comp", "stroke", "springs"], E=["mass", "bore", "hole"]),
    dict(brand="Pro-Line", model="Big Bore Scaler Shocks 50mm (1/24 AX24, SCX24)", pn="PRO639100", scale="1/24", ext=50, comp=35, stroke=15.0,
         mass=4.5, bore=7.0, cap="alu", hole=2.0, springs="stiff springs included", oil="silicone",
         src="S5", P=["ext", "comp", "stroke", "springs"], E=["mass", "bore", "hole"]),
    dict(brand="INJORA", model="53mm Aluminum Threaded Oil Filled Shocks (1/18 TRX-4M)", pn="4M-24", scale="1/18", ext=53, comp=39.5, stroke=13.5,
         mass=6.0, bore=8.0, cap="alu", hole=2.5, springs="0.45 and 0.5 mm wire, 43 mm long", oil="not included",
         src="S3", P=["ext", "stroke", "mass", "springs"], E=["comp", "bore", "hole"]),
    dict(brand="INJORA", model="59mm Long Threaded Oil Filled Shocks (1/18 TRX-4M)", pn="4M-42", scale="1/18", ext=59, comp=42, stroke=17.0,
         mass=6.0, bore=8.0, cap="alu", hole=2.5, springs="0.45 and 0.5 mm wire, 45 mm long", oil="not included",
         src="S4", P=["ext", "comp", "stroke", "mass", "springs"], E=["bore", "hole"]),
    dict(brand="Power Hobby", model="Aluminum 51mm Long Travel Shocks (1/18 TRX-4M)", pn="PHBTRX597", scale="1/18", ext=51, comp=38, stroke=13.0,
         mass=6.0, bore=8.0, cap="alu", hole=2.5, springs="soft and medium sets", oil="not included",
         src="S7", P=["ext", "comp", "stroke", "springs"], E=["mass", "bore", "hole"]),
    dict(brand="Pro-Line", model="Big Bore Scaler Shocks (1/18 TRX-4M)", pn="PRO639200", scale="1/18", ext=52, comp=36, stroke=16.0,
         mass=7.0, bore=9.0, cap="alu", hole=2.5, springs="soft, medium, hard sets", oil="20 wt (P)",
         src="S5 S6", P=["ext", "comp", "stroke", "springs", "hole"], E=["mass", "bore"]),
    dict(brand="Traxxas", model="GTM Shocks, aluminum (TRX-4M)", pn="9764", scale="1/18", ext=50, comp=37, stroke=13.0,
         mass=7.0, bore=8.0, cap="alu", hole=2.5, springs="sold apart: 9757 to 9760", oil="silicone",
         src="S8", P=["springs"], E=["ext", "comp", "stroke", "mass", "bore", "hole"]),
    dict(brand="Losi", model="Mini-T 2.0 Complete Rear Shock Set", pn="LOS213001", scale="1/18", ext=60, comp=45, stroke=15.0,
         mass=6.5, bore=7.5, cap="plastic", hole=2.0, springs="12 mm spring, collar preload", oil="included",
         src="S9", P=["ext", "springs", "hole"], E=["comp", "stroke", "mass", "bore"]),
    dict(brand="Pro-Line", model="Pro-Spec Scaler Shocks 70-75mm (1/10 crawler)", pn="PRO631600", scale="1/10", ext=72.5, comp=56.5, stroke=16.0,
         mass=13.0, bore=10.0, cap="alu", hole=3.0, springs="sold apart", oil="silicone, X-ring seal (P)",
         src="S5", P=["ext", "comp", "stroke"], E=["mass", "bore", "hole"]),
    dict(brand="INJORA", model="DRX Dual-Rate Oil Shocks 80mm (1/10 crawler)", pn="BZ-05BS", scale="1/10", ext=80, comp=62, stroke=18.0,
         mass=15.0, bore=11.0, cap="alu", hole=3.0, springs="dual rate, 0.9 and 1.0 mm wire", oil="not included",
         src="S10", P=["ext", "comp", "stroke", "mass", "springs", "hole"], E=["bore"]),
    dict(brand="INJORA", model="DRX Dual-Rate Oil Shocks 90mm (1/10 crawler)", pn="BZ-05BS", scale="1/10", ext=90, comp=67, stroke=23.0,
         mass=16.0, bore=11.0, cap="alu", hole=3.0, springs="dual rate, 0.9 and 1.0 mm wire", oil="not included",
         src="S10", P=["ext", "comp", "stroke", "mass", "springs", "hole"], E=["bore"]),
    dict(brand="INJORA", model="DRX Dual-Rate Oil Shocks 100mm (1/10 crawler)", pn="BZ-05BS", scale="1/10", ext=100, comp=72, stroke=28.0,
         mass=17.0, bore=11.0, cap="alu", hole=3.0, springs="dual rate, 0.9 and 1.0 mm wire", oil="not included",
         src="S10", P=["ext", "comp", "stroke", "mass", "springs", "hole"], E=["bore"]),
    dict(brand="INJORA", model="DRX Dual-Rate Oil Shocks 110mm (1/10 crawler)", pn="BZ-05BS", scale="1/10", ext=110, comp=77, stroke=33.0,
         mass=18.0, bore=11.0, cap="alu", hole=3.0, springs="dual rate, 0.9 and 1.0 mm wire", oil="not included",
         src="S10", P=["ext", "comp", "stroke", "mass", "springs", "hole"], E=["bore"]),
    dict(brand="INJORA", model="DRX Dual-Rate Oil Shocks 120mm (1/10 crawler)", pn="BZ-05BS", scale="1/10", ext=120, comp=82, stroke=38.0,
         mass=19.0, bore=11.0, cap="alu", hole=3.0, springs="dual rate, 0.9 and 1.0 mm wire", oil="not included",
         src="S10", P=["ext", "comp", "stroke", "mass", "springs", "hole"], E=["bore"]),
    dict(brand="Pro-Line", model="Big Bore Scaler Shocks 90-95mm (1/10 crawler)", pn="PRO634300", scale="1/10", ext=92.5, comp=66.5, stroke=26.0,
         mass=20.0, bore=12.0, cap="alu", hole=3.0, springs="dual rate", oil="silicone, X-ring seal (P)",
         src="S5", P=["ext", "comp", "stroke", "springs"], E=["mass", "bore", "hole"]),
    dict(brand="Team Associated", model="Shock Kit V2, 12x23mm (RC10B6, B7 buggies)", pn="72031", scale="1/10", ext=70, comp=47, stroke=23.0,
         mass=20.0, bore=12.0, cap="alu", hole=3.0, springs="sold apart", oil="silicone, 3 mm TiN shafts (P)",
         src="S11", P=["bore", "springs"], E=["ext", "comp", "stroke", "mass", "hole"]),
    dict(brand="Pro-Line", model="PowerStroke Shocks, front (1/10 Slash, Stampede)", pn="PRO606300", scale="1/10", ext=88, comp=67, stroke=21.0,
         mass=32.0, bore=12.0, cap="alu", hole=3.0, springs="true dual stage", oil="silicone, 3.5 mm shaft (P)",
         src="S5", P=["ext", "comp", "stroke", "springs"], E=["mass", "bore", "hole"]),
    dict(brand="Traxxas", model="GTR Long Shocks, aluminum (1/10 Slash, Rustler)", pn="7461", scale="1/10", ext=105, comp=75, stroke=30.0,
         mass=30.0, bore=13.0, cap="alu", hole=3.0, springs="sold apart", oil="30 wt included (P)",
         src="S12", P=["bore", "oil"], E=["ext", "comp", "stroke", "mass", "hole"]),
]


def rate(s, duty):
    """size one shock for one panel duty: how many it takes, its motion ratio, damping holes, the spring, and grams"""
    A = math.pi / 4 * s["bore"] ** 2                                  # mm2
    F_cap = min(P_ALLOW[s["cap"]] * A, F_END[s["hole"]])                # N peak at the shock
    use = s["stroke"] - LIMITER                                         # mm
    Es = ETA * F_cap / SAFETY * use / 1000.0                            # J at the 1.5 margin
    E = E_DUTY[duty]; T = TRAVEL[duty]
    n = 1
    while n * Es < E:
        n = n + 1 if n == 1 else n + 2                                  # one on the centre line, then mirrored pairs
    mr = use / T
    v_imp = (V_LAND if duty == "bottom" else V_SIDE) * mr               # m/s at the shaft
    F_pk = E / (n * ETA * use / 1000.0)                                 # N at the shock, the 30 cm or 1.5 m/s hit
    Fd = 0.6 * F_pk; dP = Fd / (A * 1e-6)                               # damper share at impact, Pa
    A_h = v_imp * A / (CD * math.sqrt(2 * dP / RHO))                    # mm2 of piston holes
    holes = max(1, round(A_h / (math.pi / 4 * 1.2 ** 2)))               # as 1.2 mm holes
    W = M_DRONE * G0 / n / mr if duty == "bottom" else 0.0              # N at the shock when the drone sits on the panel
    k_s = (0.5 * W / (0.25 * use)) if W else 0.4 * F_pk / use / 1.0    # N/mm: 25 % sag with half the weight in preload; sides 40 %
    notes = []
    if mr < 0.30:
        notes.append("needs a long lever (motion ratio under 0.3)")
    if mr > 1.2:
        notes.append("stroke longer than the panel needs")
    if A_h > 0.35 * A:
        notes.append("piston holes over a third of the bore: damping too weak at this speed")
    grams = n * (s["mass"] + MOUNT_G)
    return dict(n=n, F_cap=round(F_cap), E_shock=round(Es, 2), mr=round(mr, 2), F_peak=round(F_pk), holes=f"{holes} x 1.2 mm",
                hole_mm2=round(A_h, 2), k_spring=round(k_s, 2), preload_N=round(0.5 * W, 1), grams=round(grams, 1),
                works=not notes or notes == ["stroke longer than the panel needs"], notes=notes)


def run(n_sides=4, log=print):
    rows = []
    for s in CATALOG:
        b = rate(s, "bottom"); sd = rate(s, "side")
        total = b["grams"] + n_sides * sd["grams"]
        rows.append(dict(s, bottom=b, side=sd, total_g=round(total, 1), works=b["works"] and sd["works"]))
    rows.sort(key=lambda r: (not r["works"], r["total_g"]))
    for i, r in enumerate(rows):
        log(f"{i + 1:2d} {r['brand']:15s} {r['pn']:10s} {r['scale']:5s} stroke {r['stroke']:4.1f}  {r['mass']:4.1f} g  "
            f"bottom {r['bottom']['n']} x  mr {r['bottom']['mr']:.2f}  {r['bottom']['grams']:5.1f} g | side {r['side']['n']} x  "
            f"{r['side']['grams']:5.1f} g | total {r['total_g']:6.1f} g  works {r['works']}  {'; '.join(r['bottom']['notes'] + r['side']['notes'])}")
    J = dict(numbers=dict(drone_kg=M_DRONE, v_land=round(V_LAND, 2), v_side=V_SIDE, E_bottom_J=round(E_DUTY["bottom"], 2),
                          E_side_J=round(E_DUTY["side"], 2), travel_mm=TRAVEL, eta=ETA, safety=SAFETY, p_allow_MPa=P_ALLOW,
                          n_sides=n_sides), rank=rows)
    json.dump(J, open(OUT, "w"), indent=1)
    return J


if __name__ == "__main__":
    run()
