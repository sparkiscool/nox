"""The Conquest: how to mount one flat armor plate on coil springs, copied from the suspensions that take shock best.

Spark (4 Dec): copy the best shock-absorbing suspensions, size them as light as they can be to our numbers, test them with a
model and rank them on weight, travel, load spread, angled hits and bottoming onto a grommet stop. Research, sources and the
result: duet/conquest/armor_mechanism.md. Tags: P published, M measured, C calculated, E estimate, F frame or model.

The model (F): two rigid bodies in 3-D, the drone (everything but the plate) and the plate, joined by the candidate's links,
joints and coilovers, dropped on flat ground through nine TPU pads under the plate. Explicit time steps, every member a stiff
spring (links, ball joints, a strut's line), every coil its own law with preload on a seat, a grommet stop at the end of its
travel, a crush fuse behind the stop and the rigid core behind that. All candidates are mirror-symmetric about the x-z plane
except the two that cannot be (flagged), carry the same plate and drone, the same travel at the plate and the same light
damper, and are sized from their own peak loads.

    nice -n 15 python3 duet/conquest/plate_mount.py         # writes duet/conquest/plate_mount.json and pics/mount_*.png
"""
import json, math, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
ASM = os.path.join(ROOT, "duet/overseer/overseer_duet_topo.assembly.json")
OUT = os.path.join(HERE, "plate_mount.json")
PICS = os.path.join(HERE, "pics")
G0 = 9.81

# ---------------------------------------------------------------- our numbers
H_DROP = 0.30                     # m, the design drop (Spark), up to 30 deg tilt
V0 = math.sqrt(2 * G0 * H_DROP)   # 2.43 m/s (C)
RESERVE = 1.44                    # x the drop energy with the core untouched (FAR 23 reserve, research [13][14] of offroad_suspension.md)
G_ELEC = 50.0                     # g at the flight controller (DEFAULT, coordinator)
TRAVEL = 0.035                    # m, plate travel at its centre for every candidate (DEFAULT, same for all so they compare)
PLATE = 0.200                     # m, the plate is 200 x 200 (E: the bottom piece's flat landing face)
PLATE_G = 50.0                    # g, plate in the dynamics (E), its own sizing below
CG_UP = 0.100                     # m, drone CG above the plate's top face (E, the Overseer's CG 53 mm under the props, plate under the pack)
K_PAD = 1.5e5                     # N/m per pad: TPU foot 300 N/mm in series with the plate's local 300 N/mm (E)
C_PAD = 40.0                      # N s/m per pad (E, TPU loss)
MU_G = 0.5                        # ground friction (E)
K_LINK = 2.0e6                    # N/m: a carbon link with printed ball ends, along its length (E; armor_split.K_ARM)
K_BALL = 2.0e6                    # N/m: a pinned or ball joint, each axis (E)
K_LINE = 1.0e6                    # N/m: a strut or leg sideways in its bushing (E)
K_KEY = 200.0                     # N m/rad: a keyed strut against turning (E)
K_TOP = 2.0e6                     # N/m: the seat a preloaded coil rests on (E; armor_split.K_TOP)
K_RIGID = 2.0e7                   # N/m: past the fuse, the rigid core (E)
GROM = dict(k1=6.0e4, xl=0.0042)  # one grommet stack at a coil end: 60 N/mm first rate, closes at 4.2 mm (C, Gent from Shore 60A, below)
FUSE_L = 0.003                    # m of crush in the printed fuse behind the stop (E; research crush fuse 1.8 to 2.4 mm)
DAMP = 0.20                       # the light damper: 0.20 x the coil's full force at 2.4 m/s of stroke (E, same for all)
DT = 1.25e-5
T_END = 0.09

# carbon and printed parts (M from the frame model's sections, E otherwise)
ROD3_G = 0.0084823                # g/mm, 3 mm rod (M: frame.json rod3)
TUBE6_G = 0.0251327               # g/mm, 6 x 4 tube (M: frame.json tube64)
E_CF = 120e3                      # MPa, pultruded carbon (E)
I_ROD3 = math.pi * 3.0 ** 4 / 64  # mm4 (C)
I_TUBE6 = math.pi * (6.0 ** 4 - 4.0 ** 4) / 64
SOCK3 = 916.0                     # N, a 3 mm rod's printed socket 13.5 deep (E: pi 3 13.5 6 MPa x 1.2)
SOCK6 = 2443.0                    # N, a 6 mm tube's socket 18 deep (E, same rule)
M3_ALLOW = 0.6 * 4.8              # N m, a 3 mm rod in bending (E: 0.6 x the 4.8 N m failure moment)
M6_ALLOW = 0.6 * 1810.0 * (math.pi * (6.0 ** 4 - 4.0 ** 4) / (32 * 6.0)) / 1000   # N m, 6 x 4 tube at 0.6 x 1810 MPa (C)
BALL_G, BALL_N = 1.0, 600.0       # g and N: an M3 ball link and stud (E)
PIV_MPA = 20.0                    # MPa: a printed PETG knuckle on a 3 mm pin (E; armor_split.SIG_PIV)
SAFETY = 1.5                      # on the 30 cm loads; the 43.2 cm reserve at 1.0 (DEFAULT)
SIG_PLATE = 300.0                 # MPa, carbon plate allowable (E, half a quasi-isotropic sheet's strength)


def _gent_E(shore_a):
    """Young's modulus (MPa) from Shore A (Gent 1958, E): the same formula as duet/tests/armor_split.gent_E"""
    return 0.0981 * (56 + 7.62336 * shore_a) / (0.137505 * (254 - 2.54 * shore_a))


def grommet_stack():
    """two Shore 60A rubber grommets in series at the coil's end, 10 x 4 x 3.5 mm each (E): first rate and closing travel"""
    OD, ID, t = 10.0, 4.0, 3.5
    E = _gent_E(60.0); A = math.pi / 4 * (OD ** 2 - ID ** 2); S = A / (math.pi * (OD + ID) * t)
    k1 = E * (1 + 2 * S * S) * A / t * 1e3 / 2
    return dict(k1=k1, xl=2 * 0.6 * t * 1e-3)


GROM = grommet_stack()


# ---------------------------------------------------------------- the drone (everything but the plate)
def drone_body():
    """mass and inertia of the Overseer from its assembly (M where weighed, E otherwise), mirrored: x fore, y left, z up"""
    A = json.load(open(ASM))
    pts = [(p["mass_g"], np.array(p["cg"], float)) for p in A["parts"]]
    M = sum(m for m, _ in pts)
    cg = sum(m * c for m, c in pts) / M
    I = np.zeros((3, 3))
    for m, c in pts:
        r = (c - cg) / 1000.0
        I += m / 1000.0 * (r @ r * np.eye(3) - np.outer(r, r))
    I = np.diag(np.diag(I))                          # mirror plane: drop the y products (the assembly lists a few mirror copies at +y)
    fc = np.array([0.0, 0.0, -20.9])                 # flight controller (assembly: FC MicoAir743-Lite)
    return dict(M=M / 1000.0, I=I, cg=cg, fc_from_cg=(fc - np.array([cg[0], 0.0, cg[2]])) / 1000.0)


# ---------------------------------------------------------------- candidates
# plate frame, mm: origin at the plate's top centre, x fore, y left, z up. The drone's underside is above. A joint on the plate
# side sits on a post; a pivot on the drone side sits at the height that makes its arm level at mid travel (z + travel / 2).
T = TRAVEL * 1000.0
H2 = T / 2


def V(apex, piv_dx, half_w, dz=H2):
    """an A-arm: two links from one apex on the plate to two drone pivots at +-half_w (its axis along y)"""
    x, y, z = apex
    return [("link", (x, y, z), (x + piv_dx, sgn * half_w, z + dz)) for sgn in (1, -1)]


def PAIR(x, half_w, z, piv_dx, dz=H2, splay=0.0):
    """two links at +-half_w, from the plate to drone pivots piv_dx ahead (or behind); splay moves the pivots in toward y = 0"""
    return [("link", (x, sgn * half_w, z), (x + piv_dx, sgn * (half_w - splay), z + dz)) for sgn in (1, -1)]


def HINGE(x, half_w, z):
    """a pivot axis along y on the drone, carried by two joints at +-half_w"""
    return [("ball", (x, sgn * half_w, z), (x, sgn * half_w, z)) for sgn in (1, -1)]


def COIL(p, top_dz, mr=1.0, law="single", rise=0.0, tag="coil"):
    x, y, z = p
    return [("coil", (x, y, z), (x, y, z + top_dz), dict(mr=mr, law=law, rise=rise, tag=tag))]


CANDS = {
    "TT": dict(name="Trophy Truck long A-arms", short="long A-arms",
               copy="Trophy Truck: long unequal A-arms, coilover on the lower arm, two-stage spring, bump stop (P [1][2][3])",
               members=V((0, 0, 20), 150, 45) + V((0, 0, 60), 110, 35) + PAIR(0, 70, 20, 150) + COIL((0, 0, 20), 70, 0.65, "two"),
               plate_pts=[(0, 0), (0, 70), (0, -70)], upright=40.0, arms=[("lower A-arm", 150, 0.65), ("upper A-arm", 110, None)]),
    "4L": dict(name="4-link, coilovers at the corners", short="4-link",
               copy="Off-road 4-link: two lower links, triangulated uppers, a coilover with a two-stage spring and bump stop at each side (P [4][5][6])",
               members=PAIR(-50, 75, 20, 160) + PAIR(-50, 15, 60, 115, splay=-45) + COIL((0, 75, 20), 70, 1.0, "two")
               + COIL((0, -75, 20), 70, 1.0, "two"),
               plate_pts=[(-50, 75), (-50, -75), (-50, 15), (-50, -15), (0, 75), (0, -75)], upright=40.0, arms=[]),
    "RM": dict(name="Rally MacPherson strut", short="rally strut",
               copy="Rally MacPherson: long-travel strut, progressive spring and hydraulic bump stop, one lower A-arm (P [7][8])",
               members=[("line", (0, 0, 0), (0, 0, 95), dict(dir=(0, 0, 1)))] + [("key", (0, 0, 0), (0, 0, 95))]
               + V((0, 0, 20), 120, 45) + COIL((0, 0, 0), 95, 1.0, "two"),
               plate_pts=[(0, 0)], upright=0.0, arms=[("lower A-arm", 120, None)], strut=95.0),
    "PR": dict(name="Pushrod and rocker on A-arms", short="pushrod rocker",
               copy="F1 and FSAE: double A-arms, a pushrod to a rocker, the coil inboard; the rocker sets a rising motion ratio (P [9][10])",
               members=V((0, 0, 20), 115, 40) + V((0, 0, 60), 90, 30) + PAIR(0, 70, 20, 115)
               + COIL((0, 0, 20), 70, 0.85, "single", rise=0.45, tag="pushrod"),
               plate_pts=[(0, 0), (0, 70), (0, -70)], upright=40.0, arms=[("lower A-arm", 115, None), ("upper A-arm", 90, None)],
               rocker=True),
    "MX": dict(name="Motocross swingarm with linkage", short="MX swingarm",
               copy="Motocross: a swingarm and a progressive linkage to one shock, 300 mm travel from about 130 mm of shock (P [11][12])",
               members=HINGE(170, 40, 20 + H2) + COIL((0, 0, 20), 70, 0.45, "single", rise=0.8, tag="linkage"),
               plate_pts=[(0, 60), (0, -60), (-60, 0)], upright=0.0, arms=[("swingarm", 170, None)], swing=170.0, rocker=True),
    "TL": dict(name="Trailing link, direct coil", short="trailing link",
               copy="Aircraft trailing-link gear: one arm and a direct coilover, smoother than a straight strut (P [13])",
               members=HINGE(170, 40, 20 + H2) + COIL((0, 0, 20), 70, 1.0, "single"),
               plate_pts=[(0, 60), (0, -60), (-60, 0)], upright=0.0, arms=[("trailing arm", 170, None)], swing=170.0),
    "MF": dict(name="Motorcycle fork, twin legs", short="twin fork legs",
               copy="Motorcycle fork or Morgan sliding pillar: two telescopic legs, progressive springs, hydraulic bottoming cone (P [14][15])",
               members=[("line", (0, s * 70, 0), (0, s * 70, 75), dict(dir=(0, 0, 1))) for s in (1, -1)]
               + [("line", (0, s * 70, 0), (0, s * 70, 105), dict(dir=(0, 0, 1))) for s in (1, -1)]
               + COIL((0, 70, 0), 75, 1.0, "two") + COIL((0, -70, 0), 75, 1.0, "two"),
               plate_pts=[(0, 70), (0, -70)], upright=0.0, arms=[], legs=105.0),
    "ST": dict(name="Semi-trailing arm", short="semi-trailing",
               copy="Semi-trailing arm: one arm on a skewed pivot; a pair on one plate would bind, so one arm, not mirror-symmetric (P [16])",
               members=[("ball", (150, 40, 20 + H2), (150, 40, 20 + H2)), ("ball", (115, -55, 20 + H2), (115, -55, 20 + H2))]
               + COIL((0, 0, 20), 70, 1.0, "single"),
               plate_pts=[(0, 60), (0, -60)], upright=0.0, arms=[("arm", 150, None)], swing=150.0, asym=True),
}
ORDER = ["TT", "4L", "RM", "PR", "MX", "TL", "MF", "ST"]

# sources for the candidates' "copy" lines (numbers in brackets), listed in armor_mechanism.md


# ---------------------------------------------------------------- laws
def law_params(kind, Fs, s, mr):
    """coil law at the coil (N, m): preload F0, rate k1, second-stage rate k2 from dc. Fs is the force the coil must reach at
    the end of its travel s. single: preloaded linear at half the end force (offroad research: preload raises eta to (1 + p) / 2).
    two: a preloaded soft coil nearly flat to 80 % of travel, then a short stiff inner coil to 3 x (the two-step rule)"""
    if kind == "single":
        F0 = 0.5 * Fs
        return dict(F0=F0, k1=(Fs - F0) / s, k2=0.0, dc=s)
    F1 = Fs / 3.0; F0 = 0.6 * F1; k1 = (F1 - F0) / (0.8 * s)
    k2 = (Fs - F1 - k1 * 0.2 * s) / (0.2 * s)
    return dict(F0=F0, k1=k1, k2=k2, dc=0.8 * s)


def unit_energy(kind, rise, n=400):
    """energy to 85 % of the plate travel for an end force of 1 N at the plate (static, with the rise of a rocker or linkage)"""
    s = 1.0; P = law_params(kind, 1.0, s, 1.0); u = np.linspace(0, 0.85 * s, n)
    F = (P["F0"] + P["k1"] * u + P["k2"] * np.maximum(0, u - P["dc"])) * (1 + rise * u / s) / (1 + rise)
    return float(np.trapezoid(F, u))


# ---------------------------------------------------------------- the 3-D two-body drop
def rot(ax, ang):
    ax = np.asarray(ax, float); ax = ax / np.linalg.norm(ax)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def expm_batch(w, dt):
    """rotation matrices exp([w] dt) for a batch of angular velocities (B, 3)"""
    th = np.linalg.norm(w, axis=1) * dt
    a = np.where((th > 1e-12)[:, None], w * dt / np.maximum(th, 1e-12)[:, None], 0.0)
    K = np.zeros((len(w), 3, 3))
    K[:, 0, 1], K[:, 0, 2], K[:, 1, 0], K[:, 1, 2], K[:, 2, 0], K[:, 2, 1] = -a[:, 2], a[:, 1], a[:, 2], -a[:, 0], -a[:, 1], a[:, 0]
    s, c = np.sin(th)[:, None, None], np.cos(th)[:, None, None]
    return np.eye(3)[None] + s * K + (1 - c) * K @ K


def build(cand, tune, case, body):
    """one simulation instance: members in each body's frame, the coil laws, the initial pose and velocity"""
    C = CANDS[cand]; mm = 1e-3
    plate_m = (PLATE_G + 0.5 * C.get("moving_g", 20.0)) / 1000.0
    plate_cg = np.array([0.0, 0.0, -1.0]) * mm
    core_cg = np.array([0.0, 0.0, CG_UP])
    Mc = body["M"] - plate_m
    Ic = body["I"] * (Mc / body["M"])
    a = PLATE / 2; Ip = np.diag([plate_m * a * a / 3, plate_m * a * a / 3, plate_m * 2 * a * a / 3])
    mem = []
    n_coil = sum(1 for m in C["members"] if m[0] == "coil")
    for m in C["members"]:
        kind, pp, pc = m[0], np.array(m[1], float) * mm, np.array(m[2], float) * mm
        d = dict(kind=kind, ap=pp - plate_cg, ac=pc - core_cg, L0=float(np.linalg.norm(pc - pp)))
        if kind == "line":
            d["dir"] = np.array(m[3]["dir"], float)
        if kind == "coil":
            o = m[3]; mr = o["mr"]; s_coil = TRAVEL * mr
            Fs_plate = tune["Fs"] / n_coil                       # this coil's share of the end force at the plate
            Fs_coil = Fs_plate / mr / (1 + o["rise"])                # the rocker's rise brings it back to Fs_plate at full travel
            P = law_params(o["law"], Fs_coil, s_coil, mr)
            P.update(mr=mr, s=s_coil, rise=o["rise"], c2=DAMP * Fs_plate / V0 ** 2, Ffuse=tune["fuse"] * Fs_coil)
            d.update(P)
        mem.append(d)
    th = math.radians(case["tilt"])
    R0 = rot(case.get("axis", (0, 1, 0)), th) if th else np.eye(3)
    pads = np.array([(x, y, -0.002) for x in (-a, 0, a) for y in (-a, 0, a)])
    zmin = min((R0 @ p)[2] for p in pads)
    xp = np.array([0.0, 0.0, -zmin + 1e-5])                      # plate frame origin in the world, lowest pad just touching
    return dict(mem=mem, Mc=Mc, Ic=Ic, mp=plate_m, Ip=Ip, R0=R0, x_plate_origin=xp, plate_cg=plate_cg, core_cg=core_cg, pads=pads,
                v=np.array([case.get("drift", 0.0), 0.0, -case["v"]]), fc=body["fc_from_cg"])


def simulate(insts, t_end=T_END, dt=DT, record_pose=False):
    """vectorised explicit drop of every instance; members padded to the longest list"""
    B = len(insts); Mx = max(len(s["mem"]) for s in insts)
    KIND = {"link": 1, "ball": 2, "coil": 3, "line": 4, "key": 5}
    typ = np.zeros((B, Mx), int); ap = np.zeros((B, Mx, 3)); ac = np.zeros((B, Mx, 3)); L0 = np.zeros((B, Mx)); dirp = np.zeros((B, Mx, 3))
    cp = {k: np.zeros((B, Mx)) for k in ("F0", "k1", "k2", "dc", "mr", "s", "rise", "c2", "Ffuse")}
    for b, s in enumerate(insts):
        for j, m in enumerate(s["mem"]):
            typ[b, j] = KIND[m["kind"]]; ap[b, j] = m["ap"]; ac[b, j] = m["ac"]; L0[b, j] = m["L0"]
            if m["kind"] == "line":
                dirp[b, j] = m["dir"]
            if m["kind"] == "coil":
                for k in cp:
                    cp[k][b, j] = m[k]
    cp["mr"] = np.where(cp["mr"] > 0, cp["mr"], 1.0); cp["s"] = np.where(cp["s"] > 0, cp["s"], 1.0)
    Mc = np.array([s["Mc"] for s in insts]); mp = np.array([s["mp"] for s in insts])
    Ic = np.array([s["Ic"] for s in insts]); Ip = np.array([s["Ip"] for s in insts])
    Ici, Ipi = np.linalg.inv(Ic), np.linalg.inv(Ip)
    pads = np.array([s["pads"] for s in insts]) - np.array([s["plate_cg"] for s in insts])[:, None, :]
    R0 = np.array([s["R0"] for s in insts])
    Rp = R0.copy(); Rc = R0.copy()
    xo = np.array([s["x_plate_origin"] for s in insts])
    xp = xo + np.einsum("bij,bj->bi", R0, np.array([s["plate_cg"] for s in insts]))
    xc = xo + np.einsum("bij,bj->bi", R0, np.array([s["core_cg"] for s in insts]))
    vp = np.array([s["v"] for s in insts]); vc = vp.copy(); wp = np.zeros((B, 3)); wc = np.zeros((B, 3))
    fc = np.array([s["fc"] for s in insts])
    g = np.array([0.0, 0.0, -G0])
    u_fuse = np.zeros((B, Mx)); xg_fu = cp["Ffuse"] / (GROM["k1"] + cp["Ffuse"] / GROM["xl"])
    out = dict(gmax=np.zeros(B), dmax=np.zeros((B, Mx)), fmax=np.zeros((B, Mx)), fmin=np.zeros((B, Mx)), touch=np.zeros(B, bool),
               stop=np.zeros(B, bool), fuse=np.zeros(B), padF=np.zeros((B, 9)), J=np.zeros(B), corner_rise=np.zeros(B),
               core_pts=np.zeros((B, Mx)), wmax=np.zeros(B))
    is_link, is_ball, is_coil, is_line, is_key = (typ == 1), (typ == 2), (typ == 3), (typ == 4), (typ == 5)
    corners_p = np.array([[x, y, 0.0] for x in (-PLATE / 2, PLATE / 2) for y in (-PLATE / 2, PLATE / 2)])
    pose = None; best_d = -1.0
    nst = int(t_end / dt)
    ac_c = ac; ap_c = ap
    vc_prev = vc.copy(); wc_prev = wc.copy()
    for it in range(nst):
        pc = xc[:, None, :] + np.einsum("bij,bmj->bmi", Rc, ac_c)
        rp_w = np.einsum("bij,bmj->bmi", Rp, ap_c)
        pp = xp[:, None, :] + rp_w
        vpc = vc[:, None, :] + np.cross(wc[:, None, :], pc - xc[:, None, :])
        vpp = vp[:, None, :] + np.cross(wp[:, None, :], rp_w)
        dv = vpc - vpp
        dvec = pc - pp
        L = np.linalg.norm(dvec, axis=2) + 1e-12
        u = dvec / L[..., None]
        Ldot = np.einsum("bmi,bmi->bm", dv, u)
        Fp = np.zeros((B, Mx, 3)); app_pt = pp.copy()
        # links: axial spring both ways
        f = np.where(is_link, K_LINK * (L - L0) + 200.0 * Ldot, 0.0)
        Fp += f[..., None] * u
        # ball joints: each axis
        Fp += np.where(is_ball[..., None], K_BALL * dvec + 120.0 * dv, 0.0)
        # coilovers: compression d at the plate, the law at the coil (d x mr), its force back at the plate (x mr)
        d = np.where(is_coil, L0 - L, 0.0); dc_ = d * cp["mr"]; ddot = -Ldot
        spring = cp["F0"] + cp["k1"] * dc_ + cp["k2"] * np.maximum(0, dc_ - cp["dc"]) - K_TOP * np.maximum(0, cp["F0"] / K_TOP - dc_)
        spring = spring * (1 + cp["rise"] * np.clip(d / TRAVEL, 0, 1.2))       # a rocker or linkage: rising motion ratio
        x = dc_ - cp["s"] - u_fuse
        xg = np.clip(x, 0, 0.9 * GROM["xl"])
        Fg = np.where(x > 0, GROM["k1"] * xg / (1 - xg / GROM["xl"]) + K_RIGID * np.maximum(0, x - 0.9 * GROM["xl"]), 0.0)
        crush = is_coil & (Fg > cp["Ffuse"]) & (u_fuse < FUSE_L) & (x > 0)
        u_fuse = np.where(crush, np.minimum(FUSE_L, dc_ - cp["s"] - xg_fu), u_fuse)
        x = dc_ - cp["s"] - u_fuse; xg = np.clip(x, 0, 0.9 * GROM["xl"])
        Fg = np.where(x > 0, GROM["k1"] * xg / (1 - xg / GROM["xl"]) + K_RIGID * np.maximum(0, x - 0.9 * GROM["xl"]), 0.0)
        Fg = np.where(crush, np.minimum(Fg, cp["Ffuse"]), Fg)
        touched = is_coil & (u_fuse >= FUSE_L - 1e-9) & (x > 0.9 * GROM["xl"])
        fcoil = np.where(is_coil, (spring + Fg) * cp["mr"] + cp["c2"] * ddot * np.abs(ddot), 0.0)
        Fp += -fcoil[..., None] * u
        # strut or leg in its bushing: the drone's point must lie on the plate's line
        dw = np.einsum("bij,bmj->bmi", Rp, dirp)
        off = dvec - np.einsum("bmi,bmi->bm", dvec, dw)[..., None] * dw
        voff = dv - np.einsum("bmi,bmi->bm", dv, dw)[..., None] * dw
        Fline = np.where(is_line[..., None], K_LINE * off + 300.0 * voff, 0.0)
        Fp += Fline
        app_pt = np.where(is_line[..., None], pp + np.einsum("bmi,bmi->bm", dvec, dw)[..., None] * dw, app_pt)
        # torques
        Fc = -Fp
        tp = np.cross(app_pt - xp[:, None, :], Fp).sum(1)
        tc = np.cross(pc - xc[:, None, :], Fc).sum(1)
        if is_key.any():
            Rrel = np.einsum("bji,bjk->bik", Rc, Rp)
            yaw = 0.5 * (Rrel[:, 1, 0] - Rrel[:, 0, 1])
            kk = is_key.any(1) * (K_KEY * yaw + 0.5 * (wp - wc) @ np.array([0, 0, 1.0]))
            zc = Rc[:, :, 2]
            tp -= kk[:, None] * zc; tc += kk[:, None] * zc
        # ground pads
        rq = np.einsum("bij,bkj->bki", Rp, pads)
        q = xp[:, None, :] + rq
        vq = vp[:, None, :] + np.cross(wp[:, None, :], rq)
        pen = -q[..., 2]
        Fn = np.where(pen > 0, np.maximum(0.0, K_PAD * pen - C_PAD * vq[..., 2]), 0.0)
        vt = vq[..., :2]; vtn = np.linalg.norm(vt, axis=2) + 1e-9
        Ft = -np.minimum(MU_G * Fn, (mp[:, None] / 9.0) * vtn / dt)[..., None] * vt / vtn[..., None]   # Coulomb, clamped to stop a pad in one step
        Fpad = np.concatenate([Ft, Fn[..., None]], axis=2)
        Fp_tot = Fp.sum(1) + Fpad.sum(1); tp += np.cross(rq, Fpad).sum(1)
        Fc_tot = Fc.sum(1)
        # integrate
        ac_lin = Fc_tot / Mc[:, None] + g
        vc = vc + ac_lin * dt; xc = xc + vc * dt
        vp = vp + (Fp_tot / mp[:, None] + g) * dt; xp = xp + vp * dt
        for (R, w, Ib, Ibi, tq, which) in ((Rc, wc, Ic, Ici, tc, 0), (Rp, wp, Ip, Ipi, tp, 1)):
            Iw = np.einsum("bij,bjk,blk->bil", R, Ib, R); Iwi = np.einsum("bij,bjk,blk->bil", R, Ibi, R)
            wd = np.einsum("bij,bj->bi", Iwi, tq - np.cross(w, np.einsum("bij,bj->bi", Iw, w)))
            if which == 0:
                alpha_c = wd; wc = wc + wd * dt; Rc = np.einsum("bij,bjk->bik", expm_batch(wc, dt), Rc)
            else:
                wp = wp + wd * dt; Rp = np.einsum("bij,bjk->bik", expm_batch(wp, dt), Rp)
        # records
        rfc = np.einsum("bij,bj->bi", Rc, fc)
        a_fc = ac_lin - g + np.cross(alpha_c, rfc) + np.cross(wc, np.cross(wc, rfc))
        out["gmax"] = np.maximum(out["gmax"], np.linalg.norm(a_fc, axis=1) / G0)
        fm = np.where(is_link, f, np.where(is_coil, fcoil, np.linalg.norm(Fp, axis=2)))
        out["fmax"] = np.maximum(out["fmax"], fm)
        out["fmin"] = np.minimum(out["fmin"], fm)
        out["dmax"] = np.maximum(out["dmax"], d)
        out["touch"] |= touched.any(1)
        out["stop"] |= (is_coil & (x > 0)).any(1)
        out["fuse"] = np.maximum(out["fuse"], u_fuse.max(1))
        out["padF"] = np.maximum(out["padF"], Fn)
        out["J"] += Fn.sum(1) * dt
        out["wmax"] = np.maximum(out["wmax"], np.linalg.norm(wp - wc, axis=1))
        # how far the plate's corners rise toward the drone, in the drone's frame
        cw = xp[:, None, :] + np.einsum("bij,bkj->bki", Rp, corners_p - np.array([s["plate_cg"] for s in insts])[:, None, :])
        cc = np.einsum("bji,bkj->bki", Rc, cw - xc[:, None, :])
        rest_z = (corners_p[:, 2] - np.array([s["core_cg"] for s in insts])[:, 2:3])
        out["corner_rise"] = np.maximum(out["corner_rise"], (cc[..., 2] - rest_z).max(1))
        if record_pose:
            dd = d.max(1)
            if pose is None:
                pose = dict(Rrel=np.einsum("bji,bjk->bik", Rc, Rp), xrel=np.einsum("bji,bj->bi", Rc, xp - xc), dmax=dd.copy())
            upd = dd > pose["dmax"]
            if upd.any():
                pose["Rrel"][upd] = np.einsum("bji,bjk->bik", Rc[upd], Rp[upd])
                pose["xrel"][upd] = np.einsum("bji,bj->bi", Rc[upd], (xp - xc)[upd])
                pose["dmax"][upd] = dd[upd]
    v_up = out["J"] / (Mc + mp) - V0_of(insts) - G0 * t_end
    out["bounce"] = np.where(v_up > 0, v_up ** 2 / (2 * G0), 0.0)
    out["pose"] = pose
    return out


def V0_of(insts):
    return np.array([-s["v"][2] for s in insts])


# ---------------------------------------------------------------- cases: 30 cm, flat to 30 deg, every edge and corner
def cases():
    v = V0; vr = math.sqrt(2 * G0 * H_DROP * RESERVE)
    c = [dict(name="flat", tilt=0, v=v)]
    for tilt in (15, 30):
        c += [dict(name=f"nose {tilt}", tilt=tilt, axis=(0, 1, 0), v=v), dict(name=f"tail {tilt}", tilt=tilt, axis=(0, -1, 0), v=v),
              dict(name=f"side {tilt}", tilt=tilt, axis=(1, 0, 0), v=v)]
    c += [dict(name="corner 30", tilt=30, axis=(1, 1, 0), v=v), dict(name="corner 30 aft", tilt=30, axis=(-1, 1, 0), v=v),
          dict(name="nose 30 drift fwd", tilt=30, axis=(0, 1, 0), v=v, drift=0.5),
          dict(name="nose 30 drift back", tilt=30, axis=(0, 1, 0), v=v, drift=-0.5)]
    res = [dict(name="reserve flat", tilt=0, v=vr, reserve=True), dict(name="reserve corner 30", tilt=30, axis=(1, 1, 0), v=vr, reserve=True),
           dict(name="reserve tail 30", tilt=30, axis=(0, -1, 0), v=vr, reserve=True)]
    return c, res


# ---------------------------------------------------------------- coil springs (music wire, shot peened and preset)
WIRE = [0.5, 0.55, 0.6, 0.65, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.8, 2.0, 2.2, 2.5, 2.8, 3.0]   # mm, common stock (E)
MW = dict(A=2211.0, m=0.145, G=79300.0, rho=7.85e-3)            # music wire A228: Sut = A / d^m (Shigley table 10-4, P), G (P), g/mm3


def coil_design(F0, k, travel, f_res, id_min=3.6, od_max=16.0, life_target=1e4, mat=MW, f5=0.42):
    """lightest round-wire compression coil: preload F0 (N), rate k (N/mm), working travel (mm) past the preload, reserve force
    f_res (N, at the stop with the fuse crushed) that must not set it. Stress with Wahl, fatigue on Goodman from the repeated
    strength (f5 x Sut at 1e5, 0.03 Sut a decade, peened: springs.md, P), Ssu 0.67 Sut, static 0.65 Sut set removed (P)"""
    best = None
    for d in WIRE:
        Sut = mat["A"] / d ** mat["m"]; Ssu = 0.67 * Sut
        for C_ in np.arange(4.0, 14.01, 0.25):
            D = C_ * d
            if D - d < id_min or D + d > od_max:
                continue
            Kw = (4 * C_ - 1) / (4 * C_ - 4) + 0.615 / C_
            tau = lambda F: Kw * 8 * F * D / (math.pi * d ** 3)
            Na = mat["G"] * d ** 4 / (8 * D ** 3 * k) if k > 0 else 99
            if Na < 3 or Na > 40:
                continue
            Fmax = F0 + k * travel
            if tau(f_res) > 0.65 * Sut:
                continue
            ta, tmin = (tau(Fmax) - tau(F0)) / 2, tau(F0)
            Sr = 2 * ta * Ssu / max(Ssu - tmin, 1e-6)
            life = 1e5 * 10 ** ((f5 - Sr / Sut) / 0.03) if Sr > 0 else 1e9
            mass = mat["rho"] * math.pi * d * d / 4 * math.pi * D * (Na + 2)
            Ls = (Na + 2) * d; d0 = F0 / k if k > 0 else 0.0
            Lf = Ls + (d0 + (f_res - F0) / k) / 0.85 if k > 0 else Ls
            r = dict(d=d, D=round(D, 2), OD=round(D + d, 2), ID=round(D - d, 2), Na=round(Na, 2), k=k, F0=F0, Fmax=Fmax, mass=mass,
                     life=min(life, 1e9), tau_ratio=tau(Fmax) / Sut, Ls=round(Ls, 1), Lf=round(Lf, 1), preload_mm=round(d0, 1),
                     surge_hz=0.5 * math.sqrt(k * 1000 / (mass / 1000)) if mass > 0 else 0)
            ok = life >= life_target
            key = (not ok, mass if ok else -life)
            if best is None or key < best[0]:
                best = (key, r)
    return best[1] if best else None


# ---------------------------------------------------------------- sizing: every part from its own peak load, lightest section
def size_link(F_t, F_c, L_mm):
    """a 2-force link: 3 mm rod if its socket and buckling hold, else a 6 mm tube; ball links at both ends"""
    Pcr3 = math.pi ** 2 * E_CF * I_ROD3 / L_mm ** 2; Pcr6 = math.pi ** 2 * E_CF * I_TUBE6 / L_mm ** 2
    need_t, need_c = SAFETY * F_t, SAFETY * F_c
    if need_t <= min(SOCK3, BALL_N) and need_c <= min(SOCK3, BALL_N, Pcr3 / 1.0):
        return "3 mm rod", L_mm * ROD3_G + 2 * BALL_G, True
    ok = need_t <= SOCK6 and need_c <= min(SOCK6, Pcr6)
    return "6 mm tube", L_mm * TUBE6_G + 2 * (BALL_G + 0.8), ok


def knuckle_g(F):
    """a printed knuckle pair on a 3 mm pin carrying F at 20 MPa bearing (E): 0.12 g per mm of width plus 0.8 g"""
    w = max(6.0, SAFETY * F / (3.0 * PIV_MPA))
    return 0.8 + 0.12 * w, w


def bracket_g(z_mm, top):
    """a printed and carbon drop bracket from the drone's underside down to a pivot at z (E)"""
    drop = max(0.0, top - z_mm)
    return 0.8 + drop * TUBE6_G * 1.6


def tubes_for(M_Nm):
    """6 mm tubes side by side to carry a bending moment (E)"""
    return max(1, math.ceil(SAFETY * M_Nm / M6_ALLOW))


def plate_mass(Mp_Nm):
    """carbon sheet plate thickness from its worst bending moment over a 100 mm effective width (E), at least 1.0 mm"""
    t = max(1.0, math.sqrt(6 * SAFETY * Mp_Nm * 1000 / (100.0 * SIG_PLATE)))
    return 1.55e-3 * 200 * 200 * t, t


# ---------------------------------------------------------------- run
def run(log=print):
    t0 = time.time()
    body = drone_body()
    base, res = cases()
    E_land = body["M"] * G0 * (H_DROP + TRAVEL)                           # J the mount must take (C), about 7.5 J
    results = {}
    insts, keys = [], []
    for cand in ORDER:
        C = CANDS[cand]
        coils = [m for m in C["members"] if m[0] == "coil"]
        kind, rise = coils[0][3]["law"], coils[0][3]["rise"]
        Fs0 = E_land / (TRAVEL * unit_energy(kind, rise))                # end force at the plate for the flat drop at 85 % (C)
        for f in (0.8, 1.0, 1.25):
            Fs = Fs0 * f
            tune = dict(Fs=Fs, fuse=1.0)          # the fuse lets go when the stop adds 1.0 x the coil's full force (E)
            for c in base + res:
                insts.append(build(cand, tune, c, body)); keys.append((cand, f, c["name"]))
    log(f"{len(insts)} drops, {len(ORDER)} candidates")
    out = simulate(insts)
    # per candidate: the tuning with the lowest worst core g among those with nothing touched at 30 cm
    for cand in ORDER:
        C = CANDS[cand]; best = None
        for f in (0.8, 1.0, 1.25):
            idx = [i for i, k in enumerate(keys) if k[0] == cand and k[1] == f]
            b30 = [i for i in idx if "reserve" not in keys[i][2]]
            br = [i for i in idx if "reserve" in keys[i][2]]
            g30 = max(out["gmax"][i] for i in b30); touch30 = any(out["touch"][i] for i in b30)
            score = (touch30, g30)
            if best is None or score < best[0]:
                best = (score, f, idx, b30, br)
        _, f, idx, b30, br = best
        results[cand] = dict(f=f, idx=idx, b30=b30, br=br)
    # second pass with the pose recorded at full travel (flat case) for the pictures
    pose_runs = [build(c, dict(Fs=results[c]["f"] * E_land / (TRAVEL * unit_energy(
        [m for m in CANDS[c]["members"] if m[0] == "coil"][0][3]["law"], [m for m in CANDS[c]["members"] if m[0] == "coil"][0][3]["rise"])),
        fuse=1e3), dict(name="full travel", tilt=0, v=math.sqrt(2 * G0 * 0.6)), body) for c in ORDER]
    po = simulate(pose_runs, record_pose=True)
    rows = {}
    for n, cand in enumerate(ORDER):
        C = CANDS[cand]; R = results[cand]; b30, br = R["b30"], R["br"]
        inst = insts[b30[0]]; mem = inst["mem"]
        names = [keys[i][2] for i in b30]
        g = {keys[i][2]: round(float(out["gmax"][i]), 1) for i in b30 + br}
        # peak member loads over the 30 cm cases and over the reserve
        F30 = np.max([out["fmax"][i] for i in b30], axis=0); Fm30 = np.min([out["fmin"][i] for i in b30], axis=0)
        Fr = np.max([out["fmax"][i] for i in br], axis=0)
        dmax30 = np.max([out["dmax"][i] for i in b30], axis=0)
        parts, mass, ok_all, fails = [], 0.0, True, []
        n_coil = 0
        for j, m in enumerate(mem):
            k = m["kind"]; Lmm = m["L0"] * 1000
            pz = (m["ac"][2] + inst["core_cg"][2]) * 1000
            if k == "link":
                sec, gm, ok = size_link(max(F30[j], 0), max(-Fm30[j], 0), Lmm)
                gm += bracket_g(pz, 60.0)
                parts.append((f"link {sec}", gm)); mass += gm
                if not ok:
                    ok_all = False; fails.append("a link over a 6 mm tube")
            elif k == "ball":
                gk, w = knuckle_g(F30[j]); gk += bracket_g(pz, 60.0)
                parts.append((f"pivot {w:.0f} mm knuckles", gk)); mass += gk
            elif k == "line":
                pass
            elif k == "coil":
                n_coil += 1
        # coils: design each from its law and peak force
        coil_rows = []
        for j, m in enumerate(mem):
            if m["kind"] != "coil":
                continue
            mr = m["mr"]; s = m["s"] * 1000
            fres = max(Fr[j], F30[j]) / mr
            if m["k2"] > 0:     # two-stage: outer preloaded soft coil plus a short stiff inner coil nested inside it
                outer = coil_design(m["F0"], m["k1"] / 1000, s + GROM["xl"] * 1000 + FUSE_L * 1000, m["F0"] + m["k1"] * (s / 1000 + 0.007), id_min=8.4, od_max=18.0)
                inner = coil_design(0.0, m["k2"] / 1000, 0.2 * s + 0.5, m["k2"] * (0.2 * s / 1000 + 0.007) + 1.0, id_min=3.6, od_max=7.6)
                cl = [x for x in (outer, inner) if x]
                if len(cl) < 2:
                    ok_all = False; fails.append("no coil fits")
                coil_rows.append(dict(outer=outer, inner=inner))
                mass += sum(x["mass"] for x in cl)
                parts.append(("coil, two-stage", sum(x["mass"] for x in cl)))
            else:
                one = coil_design(m["F0"], m["k1"] / 1000, s + GROM["xl"] * 1000 + FUSE_L * 1000, fres, id_min=3.6, od_max=18.0)
                if one is None:
                    ok_all = False; fails.append("no coil fits")
                    coil_rows.append(dict(single=None))
                else:
                    coil_rows.append(dict(single=one)); mass += one["mass"]; parts.append(("coil", one["mass"]))
            # coilover body: a 3 mm rod guide through the coil, two ball ends, seats, the grommet stack and the fuse (E)
            body_g = (2.2 * s + 20) * ROD3_G + 2 * BALL_G + 1.2 + 0.6 + 0.5
            parts.append(("coilover body, stop, fuse", body_g)); mass += body_g
        # structure that carries bending: uprights, A-arms with a coil on them, struts, legs, swingarms, rockers
        Fplate = max(float(np.max(out["padF"][i].sum())) for i in b30)
        if C.get("upright"):
            Mup = 0.5 * Fplate * C["upright"] / 1000 * 0.5
            n_t = tubes_for(Mup); gm = n_t * C["upright"] * TUBE6_G + 2.5
            parts.append((f"upright post, {n_t} x 6 mm", gm)); mass += gm
        for (an, La, mr_) in C.get("arms", []):
            if an in ("swingarm", "trailing arm", "arm"):
                # the arm carries the plate's moment about the coil: worst pad force times its distance from the coil (C)
                Marm = 0.5 * Fplate * 0.10
                n_t = tubes_for(Marm); gm = 2 * n_t * La * TUBE6_G + 3.0
                parts.append((f"{an}, 2 x {n_t} x 6 mm", gm)); mass += gm
            elif mr_:
                Fc = max(F30[j] for j, m in enumerate(mem) if m["kind"] == "coil")
                Marm = Fc * La * (1 - mr_) / 1000 * mr_
                n_t = tubes_for(Marm); gm = 2 * n_t * La * 1.05 * TUBE6_G + 2.0 - 2 * (La * ROD3_G + 2 * BALL_G)
                parts.append((f"{an} as tubes, {n_t} x 6 mm", gm)); mass += gm
        if C.get("strut"):
            Mst = max(F30[j] for j, m in enumerate(mem) if m["kind"] == "line") * C["strut"] / 1000
            n_t = tubes_for(Mst); gm = n_t * (C["strut"] + 30) * TUBE6_G + 4.0
            parts.append((f"strut, {n_t} x 6 mm, two bushings", gm)); mass += gm
            if n_t > 3:
                ok_all = False; fails.append("strut bending")
        if C.get("legs"):
            Ml = max(F30[j] for j, m in enumerate(mem) if m["kind"] == "line") * 0.075
            n_t = tubes_for(Ml); gm = 2 * (n_t * (C["legs"] + 30) * TUBE6_G + 4.0)
            parts.append((f"two legs, {n_t} x 6 mm each, bushings", gm)); mass += gm
            if n_t > 3:
                ok_all = False; fails.append("leg bending")
        if C.get("rocker"):
            Fc = max(F30[j] for j, m in enumerate(mem) if m["kind"] == "coil")
            gk, w = knuckle_g(2 * Fc)
            gm = 3.0 + gk + (70 * ROD3_G + 2 * BALL_G)
            parts.append(("rocker and rod", gm)); mass += gm
        # load spread: plate span from each pad to the nearest plate attachment, the plate's worst moment and its grams
        pts = np.array(C["plate_pts"], float)
        Mp = 0.0
        for i in b30:
            for kpad, (x, y) in enumerate([(x, y) for x in (-100, 0, 100) for y in (-100, 0, 100)]):
                dist = float(np.min(np.hypot(pts[:, 0] - x, pts[:, 1] - y)))
                Mp = max(Mp, out["padF"][i][kpad] * dist / 1000)
        pg, pt = plate_mass(Mp)
        span = float(max(np.min(np.hypot(pts[:, 0] - x, pts[:, 1] - y)) for x in (-100, 100) for y in (-100, 100)))
        # drone-side spread: how many points carry the hit, and the largest share
        core_F = [F30[j] for j, m in enumerate(mem) if m["kind"] in ("link", "ball", "coil", "line")]
        share = max(core_F) / max(Fplate, 1)
        n_core = len(set(tuple(np.round((m["ac"] + inst["core_cg"]) * 1000, 0)) for m in mem if m["kind"] != "key"))
        # angled hits
        g_flat = g["flat"]; g30 = max(g[k] for k in names); worst = max(names, key=lambda k: g[k])
        used = {keys[i][2]: round(float(np.max(out["dmax"][i]) / TRAVEL), 2) for i in b30}
        touch30 = any(out["touch"][i] for i in b30)
        touch_res = any(out["touch"][i] for i in br)
        stop_res = all(out["stop"][i] for i in br)
        fuse_mm = round(1000 * max(out["fuse"][i] for i in br), 2)
        rise = round(1000 * max(out["corner_rise"][i] for i in b30), 1)
        bounce = round(100 * max(out["bounce"][i] for i in b30), 1)
        works = ok_all and not touch30 and g30 <= G_ELEC and not C.get("asym") and not touch_res
        why = list(fails)
        if touch30:
            why.append("rigid core touches at 30 cm")
        if g30 > G_ELEC:
            why.append(f"over the electronics limit ({worst})")
        if C.get("asym"):
            why.append("not mirror-symmetric")
        if touch_res:
            why.append("rigid core touches at the reserve drop")
        rows[cand] = dict(
            name=C["name"], short=C["short"], copy=C["copy"], works=works, why=why,
            mount_g=round(mass, 1), plate_g=round(pg, 1), plate_t_mm=round(pt, 2), total_g=round(mass + pg, 1),
            parts=[(p, round(gm, 1)) for p, gm in parts],
            travel_mm=T, travel_used_flat=used["flat"], travel_used_worst=max(used.values()), corner_rise_mm=rise,
            g_flat=g_flat, g_worst=g30, worst_case=worst, g_by_case=g, angled_ratio=round(g30 / g_flat, 2),
            plate_moment_Nm=round(Mp, 2), plate_span_mm=round(span, 0), drone_points=n_core, largest_share=round(share, 2),
            reserve_on_stop=bool(stop_res), reserve_fuse_mm=fuse_mm, reserve_touch=bool(touch_res), bounce_cm=bounce,
            coils=coil_rows, tune=R["f"], pose=dict(Rrel=po["pose"]["Rrel"][n].tolist(), xrel=po["pose"]["xrel"][n].tolist(),
                                                     dmax=float(po["pose"]["dmax"][n])),
        )
        log(f"{cand:3s} works={works!s:5s} mount {mass:6.1f} g plate {pg:5.1f} g  g flat {g_flat:5.1f} worst {g30:5.1f} ({worst})"
            f"  used {used['flat']:.2f}/{max(used.values()):.2f}  Mp {Mp:5.2f} N m  res stop {stop_res} fuse {fuse_mm} touch {touch_res}"
            f"  bounce {bounce} cm  {'; '.join(why)}")
    # rank: works first, then the lightest mount plus the plate it needs, then the gentlest worst hit
    rank = sorted(ORDER, key=lambda c: (not rows[c]["works"], rows[c]["total_g"], rows[c]["g_worst"]))
    J = dict(title="The Conquest: one armor plate on coil springs, copied from the best suspensions (5 Dec)",
             numbers=dict(drone_kg=round(body["M"], 3), drop_m=H_DROP, v_ms=round(V0, 2), energy_J=round(E_land, 2),
                          travel_mm=T, reserve=RESERVE, g_limit=G_ELEC, plate_mm=PLATE * 1000),
             rank=rank, rows=rows, grommet=GROM, seconds=round(time.time() - t0, 1))
    json.dump(J, open(OUT, "w"), indent=1, default=float)
    log("rank: " + " > ".join(rank) + f"  ({time.time() - t0:.0f} s)")
    return J


if __name__ == "__main__":
    run()
