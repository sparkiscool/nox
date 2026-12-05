"""The Conquest core's frame model: the V2 Overseer (duet/overseer/overseer_duet.frame.json and .assembly.json, read only) with
the cage, its nodes, rods, feet and tops taken off, and the members a layout adds. Every candidate of the core's comparison
(duet/conquest/core/compare.py) and the final core (duet/conquest/core/design.py) are checked here with the repo's frame solver
(duet/tests/frame.py: beams with socket ends, rigid bodies, the print-layer rule).

Cases (Spark's requirement for the Conquest core, 5 Dec; numbers E unless tagged):
  flight    the core held; every carried mass 4 g against the thrust and 2 g lateral (8 lateral directions), each motor 13 N
            along its axis and 0.25 N m of reaction torque (E, X2216 / 1045 near full thrust), index <= 0.5
  landing   one landing plate's peak through the armor's bottomed springs, 711 N (E, duet/research/offroad_suspension.md: the
            TPU two-step at 15 mm, 30 deg corner-first), at a landing hard point, tilted 0 / 15 / 30 deg out; the drone as a
            rigid body takes it (inertia relief: a = F / m, alpha = I^-1 (r x F)), so every member carries its masses' share;
            plus the flat landing, 29.2 g on every mass (same source). Index <= 0.5
  hit       the armor into a wall at 1.5 m/s: 711 N (E, the same spring's peak, conservative: the research's side section reads
            9.6 g, about 200 N) level at a side, front or rear hard point, inertia relief, index <= 1.0
  handling  50 N on any member at its middle or on any outer node, 6 directions, the core held, index <= 1.0 (DEFAULT, the
            crash class; 0.5 reported beside it)
  modes     each motor pod (a rigid pod: print, plate, motor, prop) first mode clear of the props' 1P band: above 185 Hz
            (DEFAULT: 1.1 x the full-thrust 1P of 168 Hz, duet/tests/propulsion.py, E); the L2, the three cameras and the FC
            >= 100 Hz; the core held (frame.t5, base body core)
Index = the frame model's worst utilisation (Euler, socket pull-out / side / moment with the print-layer rule, tube stress).
"""
import copy, json, math, os
import numpy as np

from duet.tests import frame as FR

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
V2F = os.path.join(ROOT, "duet/overseer/overseer_duet.frame.json")
V2A = os.path.join(ROOT, "duet/overseer/overseer_duet.assembly.json")
G = 9.81e-3                                   # N per g of mass per g
F_PLATE = 711.0                               # N, E (offroad_suspension.md)
FLAT_G = 29.2                                 # g, E (same: the TPU two-step's flat landing)
THRUST_N, YAW_NM = 13.0, 0.25                 # N, N m (E)
BAND_HZ = 185.0                               # pods above this (DEFAULT)
SENS_HZ = 100.0
LIM = dict(flight=0.5, landing=0.5, hit=1.0, handling=1.0)

# sockets by section (V2's, frame json): depth, bore, wall
SOCK = {"tube64L": (27.0, 6.2, 3.0), "tube64tL": (18.0, 6.2, 3.0), "tube64t": (12.0, 6.2, 2.0), "tube64": (24.0, 6.2, 3.1),
        "rod3L": (22.5, 3.2, 3.0), "rod3dL": (13.5, 3.2, 3.0), "rod3": (15.0, 3.2, 2.0), "rod3d": (9.0, 3.2, 2.0)}
EPOXY_G = 0.08                                # per socket (E, duet/lib/design.py)


def _pctg_bar(w, h, t=None):
    """a printed PCTG section w (lateral) x h (vertical), solid or a box of wall t: E, A, I (min), J, g/mm"""
    from duet.lib import materials as MATS
    E = MATS.MAT["pctg"]["E"]; S = MATS.MAT["pctg"]["strength_xy"]; rho = MATS.rho("pctg")
    if t is None:
        A = w * h; Iy = w * h ** 3 / 12; Iz = h * w ** 3 / 12
    else:
        A = w * h - (w - 2 * t) * (h - 2 * t)
        Iy = (w * h ** 3 - (w - 2 * t) * (h - 2 * t) ** 3) / 12; Iz = (h * w ** 3 - (h - 2 * t) * (w - 2 * t) ** 3) / 12
    I = min(Iy, Iz); J = 4 * A ** 2 / (2 * (w + h) / max(t or min(w, h) / 2, 1e-9)) if t else w * h * (w * w + h * h) / 12 * 0.6
    return dict(E=E, G=E / 2.7, A=A, I=I, J=J, g_per_mm=A * rho, d_out=float(max(w, h)), d_in=0.0, material="pctg",
                strength_MPa=S, printed=True, w=w, h=h, Iy=Iy, Iz=Iz)


class Core:
    """nodes, members, bodies and lumped masses of a Conquest core layout"""

    def __init__(self):
        f = json.load(open(V2F)); a = json.load(open(V2A))
        self.v2f, self.v2a = f, a
        names, kinds = f["node_names"], f["node_kinds"]
        keep = {n for n, k in zip(names, kinds) if k in ("core", "pod", "head", "pack")} | {"CML", "CMR", "CMB"}
        self.nodes = {n: np.array(p, float) for n, p, k in zip(names, f["nodes"], kinds) if n in keep}
        self.kind = {n: k for n, k in zip(names, kinds) if n in keep}
        self.sections = copy.deepcopy(f["sections"])
        self.members = []                      # dict(a, b, section, role, name)
        for m in f["members"]:
            a_, b_ = names[m["i"]], names[m["j"]]
            if a_ in keep and b_ in keep:
                self.members.append(dict(a=a_, b=b_, section=m["section"], role=m["role"], name=m["name"]))
        self.dropped = [m["name"] for m in f["members"] if not (names[m["i"]] in keep and names[m["j"]] in keep)]
        self.body_of = {}
        for rb in f["rigid_bodies"]:
            for i in rb["nodes"]:
                self.body_of[names[i]] = rb["name"]
        # parts by group (C/M/E as the V2 assembly tags them)
        P = {p["name"]: p for p in a["parts"]}
        self.parts = P

        def S(names_):
            ms = [P[n] for n in names_ if n in P]
            m = sum(p["mass_g"] for p in ms)
            return m, (np.sum([p["mass_g"] * np.array(p["cg"]) for p in ms], 0) / m if m else np.zeros(3))
        core_names = [p["name"] for p in a["parts"] if p["group"] == "core"] + ["fasteners core (E)"]
        self.core_parts = core_names
        self.bodies = {}
        m, c = S(core_names); self.bodies["core"] = dict(mass=m, cg=c, I=None)
        hn = [p["name"] for p in a["parts"] if p["group"] == "head"]
        m, c = S(hn); self.bodies["head"] = dict(mass=m, cg=c, I=None)
        kn = [p["name"] for p in a["parts"] if p["group"] == "carrier"]
        m, c = S(kn); self.bodies["carrier"] = dict(mass=m, cg=c, I=None)
        m, c = S(["battery Zeee 4S 5200", "XT60W-F plug (pack's own)"]); self.bodies["pack"] = dict(mass=m, cg=c, I=None)
        for k in range(4):
            nm = [f"motor {k + 1}", [x for x in P if x.startswith(f"prop {k + 1} ")][0], f"motor pod {k + 1}", f"motor plate {k + 1}",
                  f"fasteners at P{k} (E)"]
            ms = [P[n] for n in nm]
            # the motor plate's cg is written in its own frame (pose): the plate sits under the motor at z -38.5
            cgs = [np.array(P[n]["cg"]) if not n.startswith("motor plate") else np.array([P[f"motor {k + 1}"]["cg"][0], P[f"motor {k + 1}"]["cg"][1], -38.5]) for n in nm]
            m_ = sum(p["mass_g"] for p in ms); c_ = np.sum([p["mass_g"] * q for p, q in zip(ms, cgs)], 0) / m_
            self.bodies[f"pod{k + 1}"] = dict(mass=m_, cg=c_, I=None, nodes=[f"P{k}"])
            self.body_of[f"P{k}"] = f"pod{k + 1}"
        self.cam_mass = {}
        for n, cam in (("CML", "camera left"), ("CMR", "camera right"), ("CMB", "camera rear")):
            node_g = P[f"node {n}"]["mass_g"] if n != "CMR" else P["node CML"]["mass_g"]
            self.cam_mass[n] = P[cam]["mass_g"] + P[f"fasteners at {n} (E)"]["mass_g"] + node_g
        self.extra_masses = []                 # (name, mass, at): lights and anything without a node
        self.hard = []                         # hard points: dict(name, node, at, dir, kind)

    # -------------------------------------------------------------------------------------------------------------- editing
    def node(self, n, p, body=None, kind="core"):
        self.nodes[n] = np.asarray(p, float); self.kind[n] = kind
        if body:
            self.body_of[n] = body

    def member(self, a, b, section, role="arm", name=None):
        nm = name or f"{a}-{b}"
        self.members = [m for m in self.members if m["name"] != nm]
        self.members.append(dict(a=a, b=b, section=section, role=role, name=nm))

    def drop(self, *names):
        s = set(names)
        self.members = [m for m in self.members if m["name"] not in s and f"{m['b']}-{m['a']}" not in s]

    def section(self, key, sec):
        self.sections[key] = sec

    def mirror_y(self, n):
        return n[:-1] + ("-" if n[-1] == "+" else "+") if n[-1] in "+-" else {"CML": "CMR", "CMR": "CML"}.get(n, n)

    def shift_pack(self, dx):
        """the pack, its carrier and the rear camera move along x together (the balance knob, as V2's XP)"""
        for n in list(self.nodes):
            if self.body_of.get(n) in ("carrier", "pack") or n in ("CMB",) or self.kind.get(n) == "pack":
                self.nodes[n] = self.nodes[n] + np.array([dx, 0, 0])
        for b in ("carrier", "pack"):
            self.bodies[b]["cg"] = self.bodies[b]["cg"] + np.array([dx, 0, 0])
        self.pack_dx = getattr(self, "pack_dx", 0.0) + dx

    # -------------------------------------------------------------------------------------------------------------- mass
    def member_mass(self, m):
        s = self.sections[m["section"]]
        L = float(np.linalg.norm(self.nodes[m["a"]] - self.nodes[m["b"]]))
        if s.get("printed"):
            return s["g_per_mm"] * L
        d = SOCK.get(m["section"], (12.0, 0, 0))[0]
        return s["g_per_mm"] * max(L - 2 * 6.0, 0.0) + 2 * EPOXY_G + 0.0 * d   # cut to the socket bottoms (about 6 short a side, E)

    def items(self):
        """every mass: (name, g, at)"""
        out = []
        for b, v in self.bodies.items():
            out.append((f"body {b}", v["mass"], v["cg"]))
        for n, g in self.cam_mass.items():
            out.append((f"camera node {n}", g, self.nodes[n]))
        for m in self.members:
            out.append((f"member {m['name']}", self.member_mass(m), 0.5 * (self.nodes[m["a"]] + self.nodes[m["b"]])))
        out += [(n, g, np.asarray(p, float)) for n, g, p in self.extra_masses]
        return out

    def mass_cg(self):
        it = self.items()
        m = sum(g for _, g, _ in it)
        return m, np.sum([g * p for _, g, p in it], 0) / m

    def balance(self):
        """move the pack along x until the CG sits on the thrust axis (x)"""
        for _ in range(4):
            m, cg = self.mass_cg()
            mov = self.bodies["pack"]["mass"] + self.bodies["carrier"]["mass"] + self.cam_mass["CMB"]
            self.shift_pack(-cg[0] * m / mov)
        return self.mass_cg()

    # -------------------------------------------------------------------------------------------------------------- frame
    def frame(self, split=False):
        """the frame JSON (duet/SPEC.md 2). split: each member in two at its middle (handling loads at mid span; sockets only
        at the real ends)"""
        names = list(self.nodes)
        X = [self.nodes[n] for n in names]
        mem = []; mid = {}
        idx = {n: i for i, n in enumerate(names)}

        def sock(n, sec):
            if self.sections[sec].get("printed") or sec not in SOCK:
                return None
            d, b, w = SOCK[sec]
            return dict(depth_mm=d, bore_mm=b, wall_mm=w, printed_body=self.body_of.get(n, n), material="pctg", bearing_MPa=40.0)
        for m in self.members:
            if split:
                c = 0.5 * (self.nodes[m["a"]] + self.nodes[m["b"]]); k = len(X); X.append(c); names.append(f"mid {m['name']}")
                idx[names[-1]] = k; mid[m["name"]] = k
                mem.append(dict(i=idx[m["a"]], j=k, section=m["section"], role=m["role"], name=m["name"] + " a",
                                socket_i=sock(m["a"], m["section"]), socket_j=None))
                mem.append(dict(i=k, j=idx[m["b"]], section=m["section"], role=m["role"], name=m["name"] + " b",
                                socket_i=None, socket_j=sock(m["b"], m["section"])))
            else:
                mem.append(dict(i=idx[m["a"]], j=idx[m["b"]], section=m["section"], role=m["role"], name=m["name"],
                                socket_i=sock(m["a"], m["section"]), socket_j=sock(m["b"], m["section"])))
        # member masses at their ends (bodies take theirs into the body mass)
        lump = {}; badd = {b: [0.0, np.zeros(3)] for b in self.bodies}
        for m in self.members:
            g = self.member_mass(m)
            for e in (m["a"], m["b"]):
                b = self.body_of.get(e)
                if b:
                    badd[b][0] += g / 2; badd[b][1] += g / 2 * self.nodes[e]
                else:
                    lump[e] = lump.get(e, 0.0) + g / 2
        for n, g in self.cam_mass.items():
            lump[n] = lump.get(n, 0.0) + g
        bodies = []
        for b, v in self.bodies.items():
            nodes = [n for n in self.nodes if self.body_of.get(n) == b]
            if b == "pack":
                nodes = [n for n in self.nodes if self.kind.get(n) == "pack"]
            if not nodes:
                continue
            m_ = v["mass"] + badd[b][0]
            cg = (v["mass"] * v["cg"] + badd[b][1]) / m_
            I = v.get("I") or self._inertia(b, m_)
            bodies.append(dict(name=b, mass_g=m_, cg=cg.tolist(), I_gmm2=list(map(float, I)), nodes=[idx[n] for n in nodes]))
        masses = [dict(node=idx[n], mass_g=g, what="lump") for n, g in lump.items() if n in idx and not self.body_of.get(n)]
        for nm_, g, p in self.extra_masses:     # nearest node takes it (lights: a few g)
            j = min(range(len(self.nodes)), key=lambda i: np.linalg.norm(X[i] - p))
            masses.append(dict(node=j, mass_g=g, what=nm_))
        springs = []
        for s in self.v2f["springs"]:
            if s["role"] == "seat":
                s = dict(s); s["i"] = idx["SEAT"]; s["j"] = idx["PACK"]; springs.append(s)
        sens = [dict(name="FC", body="core", min_hz=SENS_HZ), dict(name="L2 (head)", body="head", min_hz=SENS_HZ)]
        sens += [dict(name=f"camera {n}", node=idx[n], min_hz=SENS_HZ) for n in ("CML", "CMR", "CMB") if n in idx]
        out = dict(name="conquest_core", nodes=[np.round(x, 3).tolist() for x in X], node_names=names,
                   node_kinds=[self.kind.get(n, "mid") for n in names], sections=self.sections, members=mem, springs=springs,
                   rigid_bodies=bodies, masses=masses, contact_nodes=[], capacities=dict(socket_shear_MPa=10.0, socket_bearing_MPa=40.0, node_MPa=40.0),
                   landing_nodes=[], protected=[], sensors=sens,
                   pods=[dict(name=f"motor {k + 1}", body=f"pod{k + 1}", axis=[0, 0, 1]) for k in range(4)],
                   note="Conquest core: the V2 Overseer without its cage (duet/conquest/core)")
        return out, mid

    def _inertia(self, b, m):
        """a body's inertia (g mm2): the V2 value where V2 has the body, else the pod as motor + pod print boxes (E)"""
        for rb in self.v2f["rigid_bodies"]:
            if rb["name"] == b and rb.get("I_gmm2"):
                return [x * m / rb["mass_g"] for x in rb["I_gmm2"]]
        # pod: motor bell r 14, prop 10 g on r 127 (spinning: its in-plane inertia, E), pod print 60 x 60 x 35
        Ip = 10.0 * 127 ** 2 / 12; Im = 81.0 * (14 ** 2 / 2 + 26 ** 2 / 12)
        return [Ip / 2 + Im + 25 * (60 ** 2 + 35 ** 2) / 12 + m * 15 ** 2, Ip / 2 + Im + 25 * (60 ** 2 + 35 ** 2) / 12 + m * 15 ** 2, Ip + 81 * 14 ** 2]


PRINT_DIRS = {"core": dict(build_dir=[0, 0, 1], material="pctg"), "carrier": dict(build_dir=[0, 0, 1], material="pctg"),
              "head": dict(build_dir=[-0.966, 0, 0.259], material="pctg"), "CML": dict(build_dir=[0, 1, 0], material="pctg"),
              "CMR": dict(build_dir=[0, -1, 0], material="pctg"), "CMB": dict(build_dir=[-1, 0, 0], material="pctg")}
for _k in range(4):
    PRINT_DIRS[f"pod{_k + 1}"] = dict(build_dir=[0, 0, 1], material="pctg")
    PRINT_DIRS[f"P{_k}"] = PRINT_DIRS[f"pod{_k + 1}"]


# ------------------------------------------------------------------------------------------------------------------ cases
def model_of(core, split=False):
    data, mid = core.frame(split)
    M = FR.Model(data, layers=True, print_dirs=PRINT_DIRS)
    return M, data, mid


def _held(M):
    b = M.body_by_name["core"]["master"]
    return [(b, np.eye(3)[i]) for i in range(3)] + [(b, np.eye(3)[i], "r") for i in range(3)]


def _mass_points(M):
    """every mass point: (master or node index, mass g, position, inertia or None)"""
    pts = []
    for b in M.bodies:
        pts.append((b["master"], b["mass"], M.X[b["master"]], b["I"]))
    for i in np.where(M.mass > 0)[0]:
        if i not in [b["master"] for b in M.bodies]:
            pts.append((int(i), float(M.mass[i]), M.X[i], None))
    return pts


def relief_loads(M, F, at):
    """inertia relief for a force F (N) at point `at`: the rigid drone's a and alpha, each mass's d'Alembert load; returns the
    load vector (core's own share left on the held core)"""
    pts = _mass_points(M)
    m = sum(p[1] for p in pts); cg = np.sum([p[1] * p[2] for p in pts], 0) / m
    I = np.zeros((3, 3))
    for _, g, x, Ib in pts:
        r = x - cg; I += g * (r @ r * np.eye(3) - np.outer(r, r))
        if Ib is not None:
            I += np.diag(Ib)
    a = np.asarray(F, float) / m                        # N / g -> 1e3 m/s2 ... units cancel below (forces back in N)
    alpha = np.linalg.solve(I, np.cross(np.asarray(at, float) - cg, F))   # (N mm) / (g mm2)
    Fv = np.zeros(6 * M.n)
    for i, g, x, Ib in pts:
        acc = a + np.cross(alpha, x - cg)
        Fv[6 * i:6 * i + 3] += -g * acc
        if Ib is not None:
            Fv[6 * i + 3:6 * i + 6] += -np.asarray(Ib) * alpha
    return Fv, dict(a_g=float(np.linalg.norm(a) / G), cg=cg.tolist())


def point_load(M, Fv, node, at, F):
    """the plate's force F at `at` on node (a body's node: onto its master with its moment); a core node adds nothing (the held
    core takes it straight)"""
    i = M.node_names.index(node)
    i = M.slave.get(i, i)
    if M.node_names[i] == "body:core":
        return Fv
    Fv[6 * i:6 * i + 3] += F
    Fv[6 * i + 3:6 * i + 6] += np.cross(np.asarray(at, float) - M.X[i], F)
    return Fv


def accel_loads(M, gvec):
    """every mass pushed by gvec (in g, a vector)"""
    Fv = np.zeros(6 * M.n)
    for i, g, x, Ib in _mass_points(M):
        Fv[6 * i:6 * i + 3] += g * G * np.asarray(gvec, float)
    return Fv


def pod_index(M, k):
    return M.body_by_name[f"pod{k + 1}"]["master"]


def solve(M, Fv, K=None):
    if K is None:
        K, F0 = M.assemble()
    else:
        F0 = None
    u, R = M.solve(Fv, _held(M), K, F0)
    f = M.member_forces(u)
    U = FR.member_utils(M, f)
    return u, f, U


def worst(M, U, names=None):
    k, q = np.unravel_index(int(np.argmax(U)), U.shape)
    return float(U[k, q]), M.members[k]["name"], FR.UTIL_NAMES[q]


def lateral_dirs():
    return [np.array([math.cos(t), math.sin(t), 0.0]) for t in np.radians(np.arange(0, 360, 45))]


def run(core, hard=None, detail=False):
    """every case on a layout; returns dict of worst indices, modes and mass"""
    M, data, _ = model_of(core)
    K, _ = M.assemble()
    res = dict(cases={})
    allU = {}

    def rec(kind, name, U):
        w, mn, mode = worst(M, U)
        r = res["cases"].setdefault(kind, dict(worst=0.0))
        if w >= r["worst"]:
            r.update(worst=round(w, 3), member=mn, check=mode, case=name)
        allU.setdefault(kind, np.zeros_like(U)); allU[kind] = np.maximum(allU[kind], U)
    # flight
    for d in lateral_dirs():
        Fv = accel_loads(M, np.array([0, 0, -4.0]) + 2.0 * d)
        for k in range(4):
            i = pod_index(M, k); sgn = 1 if k in (0, 2) else -1
            Fv[6 * i + 2] += THRUST_N; Fv[6 * i + 5] += sgn * YAW_NM * 1e3
        u, f, U = solve(M, Fv, K); rec("flight", f"4 g + 2 g lateral ({d[0]:+.2f} {d[1]:+.2f})", U)
    # landing: 711 N at each landing hard point, tilted 0, 15, 30 deg outward (and both sides of outward)
    hard = hard if hard is not None else core.hard
    for h in hard:
        p = np.asarray(h["at"], float)
        if h["kind"] == "landing":
            out = np.array([p[0], p[1], 0.0]); out = out / max(np.linalg.norm(out), 1e-9)
            for t in (0, 15, 30):
                for side in (out, np.array([-out[1], out[0], 0]), -np.array([-out[1], out[0], 0])):
                    Fd = np.array([0, 0, 1.0]) * math.cos(math.radians(t)) - side * math.sin(math.radians(t))
                    Fv, info = relief_loads(M, F_PLATE * Fd, p)
                    Fv += accel_loads(M, [0, 0, -1.0]); point_load(M, Fv, h["node"], p, F_PLATE * Fd)
                    u, f, U = solve(M, Fv, K); rec("landing", f"{h['name']} 711 N at {t} deg", U)
        elif h["kind"] in ("side", "front", "rear", "hit"):
            n = np.asarray(h["dir"], float); n = -n / np.linalg.norm(n)   # the wall pushes in, against the point's outward dir
            n[2] = 0.0
            if np.linalg.norm(n) < 1e-6:
                continue
            n = n / np.linalg.norm(n)
            for t in (-30, 0, 30):
                c, s = math.cos(math.radians(t)), math.sin(math.radians(t))
                Fd = np.array([c * n[0] - s * n[1], s * n[0] + c * n[1], 0.0])
                Fv, info = relief_loads(M, F_PLATE * Fd, p); point_load(M, Fv, h["node"], p, F_PLATE * Fd)
                u, f, U = solve(M, Fv, K); rec("hit", f"{h['name']} 711 N level, {t:+d} deg", U)
    Fv = accel_loads(M, [0, 0, -(FLAT_G + 1.0)])
    u, f, U = solve(M, Fv, K); rec("landing", "flat 29.2 g", U)
    # handling
    Ms, ds, mid = model_of(core, split=True)
    Ks, _ = Ms.assemble()
    pts = list(mid.values()) + [Ms.node_names.index(n) for n in core.nodes if not core.body_of.get(n) or core.body_of[n].startswith("pod")]
    hw = 0.0; hm = ""; rhs = []; lab = []
    for i in pts:
        if Ms.node_names[i] in core.nodes and core.body_of.get(Ms.node_names[i], "").startswith("pod"):
            i = pod_index(Ms, int(Ms.node_names[i][1]))
        for d in np.vstack([np.eye(3), -np.eye(3)]):
            Fv = np.zeros(6 * Ms.n); Fv[6 * i:6 * i + 3] = 50.0 * d
            rhs.append(Fv); lab.append(Ms.node_names[i])
    sols = Ms.solve(rhs[0], _held(Ms), Ks, None, rhs_list=rhs)
    for (u, R), nm_ in zip(sols, lab):
        f = Ms.member_forces(u); U = FR.member_utils(Ms, f)
        w, mn, mode = worst(Ms, U)
        if w > hw:
            hw, hm = w, f"{mn} ({mode}), 50 N at {nm_}"
    res["cases"]["handling"] = dict(worst=round(hw, 3), where=hm)
    # modes
    t5 = FR.t5(M, base_body="core")
    res["pods_hz"] = [p.get("first_mode_hz") for p in t5["pods"]]
    res["sensors_hz"] = {s["name"]: s.get("first_mode_hz") for s in t5["sensors"]}
    m, cg = core.mass_cg()
    res["mass_g"] = round(m, 1); res["cg"] = np.round(cg, 2).tolist()
    ok = all(res["cases"][k]["worst"] <= LIM[k] for k in res["cases"]) and min(res["pods_hz"]) >= BAND_HZ and \
        all((v or 0) >= SENS_HZ for v in res["sensors_hz"].values())
    res["pass"] = bool(ok)
    if detail:
        res["_M"], res["_U"] = M, allU
    return res
