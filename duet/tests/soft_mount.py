"""Soft core mount (REDO item 3, Spark 4 Dec: "how should we do that soft core mount we need to have good crash ratings").

The Elios 2 and 3 hang a fixed carbon cage on thermoplastic elastomer suspensions (duet/research/cage_and_crash.md rule 27,
sources 17, 18); both V2 frames here have every cage-to-core joint rigid and epoxied. This module puts isolators into a V2 frame
model and scores them on the landing model v2 (duet/LANDING_MODEL.md), on wall hits and on the modes. Every number it returns
is F (frame model); the isolator data it is given are tagged where they are defined (soft_mount_field.py).

What an isolator is here
  A 6-dof spring between two coincident nodes at a member's core-side end (or under a foot): the member's socket moves into
  the isolator's inner sleeve (a new node, the sleeve's mass on it), the isolator ties that node to the core-side node it came
  from. Local axes: a along the member (cage to core), b, c across it. Each translational axis is frame.py's Law (odd,
  piecewise linear): k up to the preload (a rigid seat below it when the type is preloaded), k_after to the travel, then a
  rigid stop (frame.K_STOP). Rotations: k_rot (the bushing's conical stiffness), linear. Damping: a viscous dashpot per axis,
  c = 2 zeta sqrt(k m_share) (the elastomer's loss factor eta = 2 zeta at the mount's own frequency, E), only on the isolators;
  the frame keeps its own Rayleigh damping from the RIGID frame's first mode (so adding an isolator does not change the damping
  of the members).
  Placements: any members crossing from the cage to the core side (the core-side set per drone: the core, head, carrier and
  pack bodies and the motor pods, so no isolator ever sits between a motor and the flight controller), the feet (between a
  floor node and its bumper), or the pack seat.

Scoring
  landing: duet/tests/landing_model.py's dynamic solve (Dyn) with the isolators (DynIso), the v2 capacities (CAP_V2), the
           governing cases at the rigid frame's failure height (screen), then the height (dyn_adaptive), then run_v2 (finalists).
  crash:   the drone moving horizontally (or up) at v into a rigid wall, thrust balancing gravity (no body force), friction 0.6,
           the same contact and bumper laws. Peak utilisation on CAP_V2 (one hit: no structural damage) and on CAP_V2 x knock
           0.7 (repeated hits, LANDING_MODEL.md's knock-down for 1e2 to 1e3 hits: no damage over 100 hits).
  modes:   frame.t5 on the model with the isolators at their first segment (a preloaded type is rigid in flight), plus the
           isolation modes (the free-free modes whose strain energy is mostly in the isolators).
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, math, copy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import frame as F                    # noqa: E402
import landing_model as LM           # noqa: E402

FRAMES = {"scout": ("duet/scout/scout_duet.frame.json", "duet/scout/scout_duet.assembly.json"),
          "overseer": ("duet/overseer/overseer_duet_topo.frame.json", "duet/overseer/overseer_duet_topo.assembly.json")}
# the stiff side: the bodies (core, head, carrier, pack) and the motor pods. The motors' thrust reaches the flight controller
# through the arms without crossing an isolator; the head (Scout camera, Overseer L2) stays with the core
PODS = {"scout": ["P0", "P1", "P2", "P3"], "overseer": ["P0", "P1", "P2", "P3"]}
# the governing landing cases on the V2 frames (duet/LANDING_MODEL.md, confirmed): name prefix, rigid failure height (cm, F)
GOVERN = {"scout": [("tilt20 az180", 23.1), ("one foot UB3 tilt 30", 23.1 / 0.764 ** 2 if False else 39.6)],
          "overseer": [("tilt20 az135", 17.2), ("one foot XB2 tilt 30", 20.2), ("corner hit 35 g on XB7", 28.5)]}
# wall hits: name, direction of motion in drone axes (mirror symmetry: -y is +y)
WALLS = [("front", (1, 0, 0)), ("front 45", (1, 1, 0)), ("side", (0, 1, 0)), ("rear 45", (-1, 1, 0)), ("rear", (-1, 0, 0)),
         ("top", (0, 0, 1))]
KNOCK_100 = 0.7          # LANDING_MODEL.md: the repeat-landing knock-down for 1e2 to 1e3 hits (E, J. Compos. Sci. 5(3):76)


# a drone key "scout+j" / "overseer+j" is that V2 frame with the joint study's pick on (duet/joints/STUDY.md, 4 Dec: the
# coordinator, run the soft forms on top of it): duet/joints/frames.py apply_pick, nothing else changed
JPICK = {"scout+j": "scout_brace", "overseer+j": "overseer_through"}


def base(drone):
    return drone.split("+")[0]


def load_data(drone):
    d = json.load(open(os.path.join(ROOT, FRAMES[base(drone)][0])))
    if drone in JPICK:
        if ROOT not in sys.path:
            sys.path.insert(0, ROOT)
        from duet.joints import frames as JF
        d = JF.apply_pick(base(drone), d, JPICK[drone])
    return d


def model_of(data, drone):
    """frame.Model with the assembly's prop discs on the model (sm_props: centre, axis, r, half thickness, its pod node)"""
    M = F.Model(data, layers=True, assembly=os.path.join(ROOT, FRAMES[base(drone)][1]))
    asm = json.load(open(os.path.join(ROOT, FRAMES[base(drone)][1])))
    nn = data["node_names"]; pods = [nn.index(p) for p in PODS[base(drone)]]
    props = []
    for p in asm.get("props") or []:
        c = np.asarray(p["centre"], float)
        ref = min(pods, key=lambda q: float(np.linalg.norm((np.asarray(data["nodes"][q], float) - c)[:2])))
        props.append((p["centre"], p.get("axis", [0, 0, 1]), float(p["r_mm"]), float(p.get("half_t_mm", 0.0)), ref))
    M.sm_props = props
    return M


def side_nodes(data, drone):
    """indices of the stiff (core) side: every rigid body's nodes, the bodies' masters are added by frame.Model, the pods"""
    nn = data["node_names"]; s = set()
    for b in data.get("rigid_bodies") or []:
        s.update(int(i) for i in b["nodes"])
    for p in PODS[base(drone)]:
        s.add(nn.index(p))
    # a node tied only to the stiff side (Scout PACK sits on SEAT through the seat spring) is on it too
    for sp in data.get("springs") or []:
        if sp.get("role") == "seat":
            s.update([int(sp["i"]), int(sp["j"])])
    return s


def crossing(data, drone):
    """[(member index, end 'i' or 'j' on the stiff side)] for every member from the cage to the stiff side"""
    s = side_nodes(data, drone); out = []
    for k, m in enumerate(data["members"]):
        a, b = int(m["i"]) in s, int(m["j"]) in s
        if a != b:
            out.append((k, "i" if a else "j"))
    return out


def crossing_group(data, group):
    """member names crossing the boundary of a node-name group"""
    nn = data["node_names"]; s = {nn.index(g) for g in group}
    return [m["name"] for m in data["members"] if (int(m["i"]) in s) != (int(m["j"]) in s)]


def side_mass(data, drone):
    s = side_nodes(data, drone); mm = 0.0
    for m in data["masses"]:
        if int(m["node"]) in s:
            mm += m["mass_g"]
    mm += sum(b["mass_g"] for b in data["rigid_bodies"])
    tot = sum(m["mass_g"] for m in data["masses"]) + sum(b["mass_g"] for b in data["rigid_bodies"])
    return mm, tot


# ------------------------------------------------------------------------------------------------- isolator insertion
def iso_spring_fields(p, axis):
    """frame.py non-iso spring fields from an isolator spec p (dict): k_ax, k_lat (N/mm), k_rot (N mm/rad), stroke_ax,
    stroke_lat (mm, travel to the hard stop), preload (N: rigid below it, 0 = linear from zero), k2_ax / k2_lat (N/mm past
    the first stage when p['stage'] gives the first stage's force; a progressive spring)"""
    f = dict(isotropic=False, axis=[float(x) for x in axis], k_rot=float(p.get("k_rot", 0.0)))
    if p.get("zeta") is not None:
        f["zeta"] = float(p["zeta"])
    pre = float(p.get("preload", 0.0) or 0.0)
    if pre > 0:          # rigid seat below the preload, then the soft rate to the stop
        f.update(k_axial=F.K_RIGID_ISO, preload_N=pre, k_after=float(p["k_ax"]), stroke_mm=float(p["stroke_ax"]) + pre / F.K_RIGID_ISO,
                 k_lateral=F.K_RIGID_ISO, preload_lateral_N=pre, k_after_lateral=float(p["k_lat"]),
                 stroke_lateral_mm=float(p["stroke_lat"]) + pre / F.K_RIGID_ISO)
    elif p.get("stage"):  # two-stage: k up to the stage force, then k2 to the stop
        st = float(p["stage"])
        f.update(k_axial=float(p["k_ax"]), preload_N=st, k_after=float(p["k2_ax"]), stroke_mm=float(p["stroke_ax"]),
                 k_lateral=float(p["k_lat"]), preload_lateral_N=st * float(p["k_lat"]) / float(p["k_ax"]),
                 k_after_lateral=float(p["k2_lat"]), stroke_lateral_mm=float(p["stroke_lat"]))
    else:
        f.update(k_axial=float(p["k_ax"]), k_lateral=float(p["k_lat"]), stroke_mm=float(p["stroke_ax"]),
                 stroke_lateral_mm=float(p["stroke_lat"]))
    if p.get("k_stop"):      # a softer end stop (a printed bottoming pad on a leg, N/mm) in place of frame.K_STOP
        f["k_stop"] = float(p["k_stop"])
    return f


def group_mass(data, idx):
    """mass (g) of the nodes idx and the rigid bodies all of whose nodes are in idx"""
    mm = sum(m["mass_g"] for m in data["masses"] if int(m["node"]) in idx)
    mm += sum(b["mass_g"] for b in data.get("rigid_bodies") or [] if all(int(i) in idx for i in b["nodes"]))
    return mm


def with_isolators(data, drone, members=(), feet=(), pack=None, p=None, p_feet=None, tag="iso", group=None):
    """a new frame dict with an isolator (spec p) at the stiff-side end of each named member, a series isolator (p_feet) under
    each named foot (floor node name: between the node and its bumper), and the pack seat replaced by p (pack: spec or None).
    Each isolator: a new node at the joint carrying p['mass_g'] (the sleeve and the elastomer, g), a spring with role
    'isolator'; the stiff-side part's own mass change (the housing) goes on the stiff-side node: p['housing_g']."""
    d = copy.deepcopy(data); nn = d["node_names"]; kinds = d.get("node_kinds")
    X = [list(map(float, x)) for x in d["nodes"]]
    s = side_nodes(data, drone) if group is None else {nn.index(g) for g in group}
    names = set(members)
    tot = sum(m["mass_g"] for m in data["masses"]) + sum(b["mass_g"] for b in data.get("rigid_bodies") or [])
    m_in = group_mass(data, s); m_red = m_in * (tot - m_in) / tot      # the relative mode's reduced mass (g)
    n_mem = max(len(names), 1)
    springs = d.setdefault("springs", [])
    iso = []

    def new_node(at, name):
        X.append(list(map(float, at))); nn.append(name)
        if kinds is not None:
            kinds.append("iso")
        return len(X) - 1

    def add_mass(node, g, what):
        if g:
            d["masses"].append(dict(node=int(node), mass_g=float(g), what=what))

    spec = p
    for k, m in enumerate(d["members"]):
        if m.get("name") not in names:
            continue
        i, j = int(m["i"]), int(m["j"])
        if (i in s) == (j in s):
            raise ValueError(f"{m['name']} does not cross from the cage to the stiff side")
        e = "i" if i in s else "j"
        p = spec(m, e) if callable(spec) else spec          # a spec per joint (the 3 mm rod and the 6 mm tube sizes)
        core = i if e == "i" else j; cage = j if e == "i" else i
        q = new_node(X[core], f"{nn[core]}~{m['name']}")
        m[e] = q
        sk = m.get(f"socket_{e}")
        if sk:
            sk = dict(sk); sk.setdefault("printed_body", nn[core]); m[f"socket_{e}"] = sk
        ax = np.asarray(X[core]) - np.asarray(X[cage]); ax = ax / np.linalg.norm(ax)
        sp = dict(i=q, j=core, role="isolator", name=f"isolator {m['name']} at {nn[core]}", m_share=m_red / n_mem,
                  **iso_spring_fields(p, ax))
        springs.append(sp); iso.append(len(springs) - 1)
        add_mass(q, p.get("mass_g", 0.0), f"isolator sleeve {m['name']}")
        add_mass(core, p.get("housing_g", 0.0), f"isolator housing {m['name']}")
    for fn in feet:
        node = nn.index(fn)
        bs = [sp for sp in springs if sp.get("role") == "bumper" and int(sp["i"]) == node]
        if not bs:
            raise ValueError(f"no bumper on {fn}")
        q = new_node(X[node], f"{fn}~foot")
        for sp in bs:
            sp["i"] = q
        ax = np.asarray(bs[0].get("axis") or [0, 0, -1.0], float)
        # the foot's own axis: from the node to its crown (down and out); the iso axis points from the crown side into the node
        crown = np.asarray(X[int(bs[0]["j"])]) - np.asarray(X[node])
        if np.linalg.norm(crown) > 1e-6:
            ax = crown / np.linalg.norm(crown)
        sp = dict(i=q, j=node, role="isolator", name=f"foot isolator {fn}", m_share=tot / max(len(feet), 1),
                  **iso_spring_fields(p_feet, -ax))
        springs.append(sp); iso.append(len(springs) - 1)
        add_mass(q, p_feet.get("mass_g", 0.0), f"foot isolator {fn}")
        # the foot stands taller by its travel: the crown moves out along its axis (the bumper's own law is unchanged)
        ci = d["contact_nodes"].index(int(bs[0]["j"])) if int(bs[0]["j"]) in d["contact_nodes"] else None
        lift = float(p_feet.get("lift_mm", p_feet["stroke_ax"]))
        jn = int(bs[0]["j"]); X[jn] = list(np.asarray(X[jn]) + lift * (-np.asarray(iso_spring_fields(p_feet, -ax)["axis"])))
        X[q] = list(np.asarray(X[q]))
        if ci is not None and d.get("contact_reach"):
            pass
    if pack is not None:
        for sp in springs:
            if sp.get("role") == "seat":
                pi, pj = int(sp["i"]), int(sp["j"])
                ax = [0.0, 0.0, 1.0]
                keep = dict(name=sp.get("name") or sp.get("note"), capacity_N=sp.get("capacity_N"))
                mp = next((b["mass_g"] for b in data["rigid_bodies"] if b["name"] == "pack"), 200.0)
                sp.clear(); sp.update(i=pi, j=pj, role="isolator", m_share=mp * (tot - mp) / tot, **iso_spring_fields(pack, ax))
                sp["name"] = "pack isolator (was " + str(keep["name"])[:60] + ")"
                if keep["capacity_N"]:
                    sp["capacity_N"] = keep["capacity_N"]
                iso.append(springs.index(sp))
                add_mass(pj, pack.get("mass_g", 0.0), "pack isolator")
    d["nodes"] = X
    d["name"] = data.get("name", drone) + f" + {tag}"
    d["isolators"] = iso
    return d


# ------------------------------------------------------------------------------------------------- the dynamic solve
_W1 = {}
_DYN0 = LM.Dyn                       # the module's own solve, kept before install() swaps LM.Dyn


def rigid_w1(drone):
    """the RIGID V2 frame's first elastic mode (rad/ms), so the members' Rayleigh damping is the same with an isolator"""
    if drone not in _W1:
        M0 = model_of(load_data(drone), drone)
        _W1[drone] = _DYN0(M0, dt=0.05).w1
    return _W1[drone]


class DynIso(LM.Dyn):
    """landing_model.Dyn plus non-isotropic isolator springs (role 'isolator') with their own dashpots; the members' damping
    from the rigid frame's first mode (w1_ref); optional body force off (a wall hit with thrust holding the weight)"""

    def __init__(self, model, w1_ref, zeta_iso=0.2, m_share=None, gravity=True, **kw):
        self._w1_ref = w1_ref
        self.full = model
        self.iso_idx = [k for k, s in enumerate(model.springs) if s["role"] == "isolator"]
        self.oth_idx = [k for k, s in enumerate(model.springs) if s["role"] != "isolator"]
        proxy = copy.copy(model); proxy.springs = [model.springs[k] for k in self.oth_idx]
        super().__init__(proxy, **kw)
        self.gravity = gravity
        T = model.T
        sp = [model.springs[k] for k in self.iso_idx]
        self.isp = sp; ni = len(sp)
        self.IB = np.array([s["B"] @ T[np.r_[model.idx(s["i"]), model.idx(s["j"])], :] for s in sp]) if ni else np.zeros((0, 6, self.nr))
        self.IR = np.array([s["R"] for s in sp]) if ni else np.zeros((0, 3, 3))
        self.Ikr = np.array([s["kr"] for s in sp]) if ni else np.zeros(0)
        # per isolator and axis: the law's segments (d0, f0, k), padded
        S = max((len(l.segs) for s in sp for l in s["laws"]), default=1)
        self.Id0 = np.full((ni, 3, S), np.inf); self.If0 = np.zeros((ni, 3, S)); self.Ik = np.zeros((ni, 3, S))
        for q, s in enumerate(sp):
            for a, law in enumerate(s["laws"]):
                ks = s["data"].get("k_stop")
                for t, (d0, f0, kk) in enumerate(law.segs):
                    if ks and kk >= F.K_STOP * 0.99:
                        kk = float(ks)
                    self.Id0[q, a, t], self.If0[q, a, t], self.Ik[q, a, t] = d0, f0, kk
        # dashpots on the soft rate (the segment past a preload, else the first)
        if ni:
            soft = np.array([[l.segs[1][2] if (l.segs[0][2] >= F.K_RIGID_ISO * 0.99 and len(l.segs) > 1) else l.segs[0][2]
                              for l in s["laws"]] for s in sp])
            ms = np.array([float(m_share.get(s["name"], 50.0)) if isinstance(m_share, dict) else float(m_share or 50.0) for s in sp])
            zi = np.array([float(s["data"].get("zeta", zeta_iso)) for s in sp])
            self.Ic = 2.0 * zi[:, None] * np.sqrt(soft * ms[:, None])          # N / (mm/ms): k N/mm, m g
            for q in range(ni):
                Dc = np.zeros((6, 6)); Dc[:3, :3] = self.IR[q].T @ np.diag(self.Ic[q]) @ self.IR[q]
                self.C = self.C + self.IB[q].T @ Dc @ self.IB[q]
        else:
            self.Ic = np.zeros((0, 3))
        # the weak-dof penalty again with the isolators in (a body held only by an isolator is not tied to the ground)
        K0 = self.Kmem + self._spring_K(np.zeros((len(self.sp), 3)), None)
        if ni:
            _, Di, _, _ = self._iso(np.zeros(self.nr))
            BD = np.einsum("sab,sbi->sai", Di, self.IB)
            K0 = K0 + self.IB.reshape(-1, self.nr).T @ BD.reshape(-1, self.nr)
        dd = np.diag(K0).copy(); mx = dd.max(); rot = (np.arange(self.nr) % 6) >= 3
        weak = np.where((rot & (dd < 1e-9 * mx)) | (dd < 1e-15 * mx))[0]
        self.Kpen = np.zeros(self.nr); self.Kpen[weak] = 1e-6 * mx

    def _first_mode(self):
        return self._w1_ref

    def _iso(self, u):
        """(fi (ni, 6) forces on [du, dtheta] at the isolators, Di (ni, 6, 6) tangents, seg state, local deflections)"""
        ni = len(self.isp)
        if ni == 0:
            return np.zeros((0, 6)), np.zeros((0, 6, 6)), (), np.zeros((0, 3))
        sd = np.einsum("sai,i->sa", self.IB, u)
        dl = np.einsum("sab,sb->sa", self.IR, sd[:, :3])                     # local deflections (ni, 3)
        a = np.abs(dl)
        tol = 1e-6 * np.maximum(1.0, self.Id0)
        seg = np.maximum(0, (a[..., None] >= self.Id0 - tol).sum(-1) - 1)
        q = np.arange(ni)[:, None]; ax = np.arange(3)[None, :]
        d0, f0, kk = self.Id0[q, ax, seg], self.If0[q, ax, seg], self.Ik[q, ax, seg]
        fl = np.sign(dl) * (f0 + kk * (a - d0))
        fg = np.einsum("sba,sb->sa", self.IR, fl)                            # R^T f
        fi = np.concatenate([fg, self.Ikr[:, None] * sd[:, 3:]], 1)
        Di = np.zeros((ni, 6, 6))
        Di[:, :3, :3] = np.einsum("sba,sb,sbc->sac", self.IR, kk, self.IR)
        Di[:, 3:, 3:] = self.Ikr[:, None, None] * np.eye(3)[None]
        return fi, Di, tuple(seg.reshape(-1).tolist()), dl

    def internal(self, u, vv, rmax, n_g, s0):
        fint, f, sd, Fc, pen, fn_, state = super().internal(u, vv, rmax, n_g, s0)
        if len(self.isp):
            fi, _, seg, dl = self._iso(u)
            fint = fint + np.einsum("sai,sa->i", self.IB, fi)
            self._iso_last = (fi, dl)
            state = state + (seg,)
        return fint, f, sd, Fc, pen, fn_, state

    def tangent(self, u, vv, rmax, state, n_g, a1):
        K = super().tangent(u, vv, rmax, state, n_g, a1)
        if len(self.isp):
            _, Di, _, _ = self._iso(u)
            BD = np.einsum("sab,sbi->sai", Di, self.IB)
            K += self.IB.reshape(-1, self.nr).T @ BD.reshape(-1, self.nr)
        return K

    def run(self, d_world, v0, t_end=None, rec_every=4, d_motion=None, max_steps=8000, debug=None):
        """Dyn.run with the isolators recorded and the body force optional; hist['sd'] in the FULL model's spring order"""
        m = self.m; nr = self.nr
        dw = np.asarray(d_world, float); dw /= np.linalg.norm(dw)
        dm = dw if d_motion is None else np.asarray(d_motion, float) / np.linalg.norm(d_motion)
        n_g = -dw
        s0 = float(np.max(self.Xc @ dw))
        vel = np.zeros(nr)
        for i, c in m.col.items():
            vel[c:c + 3] = v0 * dm
        fext = m.T.T @ m.load_vector(1.0, dw) if self.gravity else np.zeros(nr)
        u = np.zeros(nr); acc = np.linalg.solve(self.M + 1e-12 * np.eye(nr), fext)
        rmax = np.zeros(len(self.sp))
        if t_end is None:
            hspan = float(np.max(self.Xc @ dw) - np.min(m.contact_X[[m.contact_nodes.index(i) for i in m.landing_nodes]] @ dw)) \
                if (m.landing_nodes and self.gravity) else 0.0
            t_end = min(150.0, max(30.0, 25.0 + 2.5 * hspan / max(v0, 0.3)))
            if not self.gravity:
                t_end = 45.0
        self.anchor = [None] * len(self.Xc)
        hist = dict(t=[], f=[], sd=[], Fn=[], ke=[], buck=[], pen=[], Fb=[], fi=[], dl=[], clr=[], ucore=[])
        # cage first: per protected part the clearance left between it and the nearest cage points (mm, frame.clearance_check's
        # map: the cage's approach toward the part from its node or body), and the core's travel against the cage
        PA = [(pm["A"] @ self.full.T, pm["gap"]) if pm is not None else None for pm in self.full.prot_maps]
        core_c = self.full.col.get(self.full.body_by_name["core"]["master"]) if "core" in self.full.body_by_name else None
        # the obstacle plane (s0) against each prop disc's leading point and the head's nodes: the clearance the cage keeps
        # ahead of them through the hit (cage first, with the isolators' travel), mm
        Xf = np.asarray(self.full.X, float); PR = []
        for (c, a, r, ht, ref) in getattr(self.full, "sm_props", []) or []:
            c, a = np.asarray(c, float), np.asarray(a, float); w = dw - (a @ dw) * a; nw = np.linalg.norm(w)
            E = c + (r * w / nw if nw > 1e-9 else 0.0) + ht * np.sign(a @ dw) * a
            PR.append((ref, E))
        HN = [int(i) for i in (self.full.body_by_name["head"]["nodes"] if "head" in self.full.body_by_name else [])]
        hist["pgap"] = []; hist["hgap"] = []; hist["vcg"] = []
        # the centre of mass's speed along the floor normal (mm/ms = m/s, + toward the floor): the rebound
        rt = np.zeros(nr)
        for i, c in m.col.items():
            rt[c:c + 3] = dw
        Mrt = self.M @ rt; mrt = float(rt @ Mrt)
        diverged = False
        bump = [q for q, s in enumerate(self.sp) if s["role"] == "bumper"]
        ke0 = 0.5 * vel @ self.M @ vel
        self._cache = {}; self._stats = dict(n_iter=0, n_fact=0, unconverged=0, substeps=0)
        steps = min(int(math.ceil(t_end / self.dt)), max_steps)
        t = 0.0; nsf = len(self.full.springs)
        for it in range(steps):
            u, vel, acc, out = self._advance(u, vel, acc, self.dt, rmax, n_g, s0, fext, 0)
            t += self.dt
            f, sd, pen, fn = out
            if not np.all(np.isfinite(u)) or float(np.max(np.abs(u))) > 400.0:     # the solve ran away: stop and say so
                diverged = True
                break
            if it % rec_every == 0:
                sdf = np.zeros((nsf, 6))
                if len(self.oth_idx):
                    sdf[self.oth_idx] = sd
                if len(self.isp):
                    sdf[self.iso_idx] = np.einsum("sai,i->sa", self.IB, u)
                    fi, _, _, dl = self._iso(u)
                    hist["fi"].append(np.linalg.norm(fi[:, :3], axis=1).astype(np.float32)); hist["dl"].append(dl.astype(np.float32))
                hist["clr"].append([float(np.min(g - A @ u)) if A is not None else np.nan for A, g in
                                    ((x if x is not None else (None, None)) for x in PA)])
                hist["ucore"].append(u[core_c:core_c + 3].astype(np.float32) if core_c is not None else np.zeros(3, np.float32))
                if PR or HN:
                    ufl = (self.full.T @ u).reshape(-1, 6)
                    hist["pgap"].append(min((s0 - (E @ dw + (ufl[q, :3] + np.cross(ufl[q, 3:], E - Xf[q])) @ dw) for q, E in PR),
                                            default=np.nan))
                    hist["hgap"].append(float(s0 - max(((Xf[q] + ufl[q, :3]) @ dw for q in HN), default=-np.inf)))
                hist["t"].append(t); hist["f"].append(f.astype(np.float32)); hist["sd"].append(sdf.astype(np.float32))
                hist["Fn"].append(float(np.sum(fn)))
                hist["ke"].append(float(0.5 * vel @ self.M @ vel))
                hist["vcg"].append(float(Mrt @ vel) / mrt)
                ul = np.einsum("kai,i->ka", self.G, u)
                hist["buck"].append(self._buck_sigma(ul, f).astype(np.float32))
                hist["pen"].append(float(np.max(pen)))
                hist["Fb"].append(float(np.sum(np.abs(self.springs(sd.astype(float), rmax)[3][bump]))) if bump else 0.0)
        out = {k: np.array(v) for k, v in hist.items()}
        out.update(ke0=ke0, n_iter=self._stats["n_iter"], n_fact=self._stats["n_fact"], unconverged=self._stats["unconverged"],
                   t_end=t_end, steps=steps, substeps=self._stats["substeps"], diverged=diverged)
        return out


def m_shares(model, drone):
    return {s["name"]: float(s["data"].get("m_share", 50.0)) for s in model.springs if s["role"] == "isolator"}


def _m_shares_old(model, drone):
    """the mass each isolator carries (g): the stiff side's mass over the member isolators, the drone over 8 feet, the pack"""
    d = model.data
    sm, tot = side_mass(d, drone)
    n_mem = sum(1 for s in model.springs if s["role"] == "isolator" and not s["name"].startswith(("foot", "pack")))
    out = {}
    for s in model.springs:
        if s["role"] != "isolator":
            continue
        if s["name"].startswith("foot"):
            out[s["name"]] = tot / max(len(model.landing_nodes), 1)
        elif s["name"].startswith("pack"):
            out[s["name"]] = next((b["mass"] for b in model.bodies if b["name"] == "pack"), 200.0)
        else:
            out[s["name"]] = sm / max(n_mem, 1)
    return out


def make_dyn(model, drone, gravity=True, **kw):
    return DynIso(model, rigid_w1(drone), m_share=m_shares(model, drone), gravity=gravity, dt=kw.pop("dt", 0.05), **kw)


_DYN_PEAK0 = LM.dyn_peak
_THR = {}


def through_checks(model, caps):
    """the joint study's through-bore checks (a rod glued through a node: the net pull over the bore against the bore's glue,
    duet/joints/study.py Probe) for this model and capacity set; [] when no member carries a through mark"""
    key = (id(model), round(float(caps.cs["knock"]), 4))
    if key not in _THR:
        if not any(m.get("through") for m in model.data["members"]):
            _THR[key] = []
        else:
            if ROOT not in sys.path:
                sys.path.insert(0, ROOT)
            from duet.joints import study as ST
            _THR[key] = ST.Probe(model, dict(name="soft mount", caps={"knock": float(caps.cs["knock"])})).through
    return _THR[key]


def dyn_peak_thr(model, hist, caps):
    """landing_model.dyn_peak plus the through-bore glue (landing_model alone does not see a rod through a node)"""
    r = _DYN_PEAK0(model, hist, caps)
    th = through_checks(model, caps)
    if not th:
        return r
    raw = LM.raw_loads(model, hist["f"])
    for t in th:
        net = np.abs(sum(raw["N"][:, k] * s for k, e, s in t["ends"])) / t["cap"]
        q = int(np.argmax(net))
        if net[q] > r[0]:
            r = (float(net[q]), "through-bore glue", t["name"], float(hist["t"][q]))
    return r


def install(drone):
    """landing_model.Dyn -> DynIso for run_v2, dyn_adaptive and confirm_pass (they build Dyn by its module name), and
    landing_model.dyn_peak -> the same plus the through-bore glue"""
    def factory(model, **kw):
        kw.setdefault("dt", 0.05)
        return make_dyn(model, drone, **kw)
    LM.Dyn = factory
    LM.dyn_peak = dyn_peak_thr


def rebound(model, drone, h_cm=30.0, case=None, t_end=None):
    """a flat drop from h_cm held long enough to see the bounce: the centre of mass's speed back off the floor (restitution
    e = v_up / v_in) and the height it bounces to (e^2 h), F. case: the flat case (default)"""
    case = case or next(c for c in LM.case_set(model) if c["name"].startswith("flat"))
    D = make_dyn(model, drone)
    v = math.sqrt(2.0 * LM.G * h_cm / 100.0)
    H = D.run(case["d"], v, t_end=t_end or (110.0 if base(drone) == "scout" else 140.0))
    vc = np.asarray(H["vcg"], float); t = np.asarray(H["t"], float)
    k0 = int(np.argmax(vc < 0.5 * v)) if np.any(vc < 0.5 * v) else len(vc) - 1     # after the first touch has slowed it
    up = float(max(0.0, -np.min(vc[k0:]))) if len(vc) else 0.0
    e = up / v
    tl = float(t[k0 + int(np.argmin(vc[k0:]))]) if len(vc) else 0.0
    return dict(h_cm=h_cm, v_in=round(v, 3), v_up=round(up, 3), e=round(e, 3), bounce_cm=round(e * e * h_cm, 2),
                t_peak_up_ms=round(tl, 1), t_end_ms=H["t_end"], diverged=bool(H.get("diverged")), tag="F")


def iso_peaks(model, H):
    """per isolator: peak force (N), peak local travel (mm) and whether it reached its stop"""
    out = []
    iso = [s for s in model.springs if s["role"] == "isolator"]
    if not len(H.get("fi", [])):
        return out
    fi = np.asarray(H["fi"]); dl = np.abs(np.asarray(H["dl"]))
    for q, s in enumerate(iso):
        stops = [l.stop_d if l.stop_f is not None else np.inf for l in s["laws"]]
        tr = dl[:, q, :].max(0)
        out.append(dict(name=s["name"], F_N=round(float(fi[:, q].max()), 1), travel_mm=[round(float(x), 2) for x in tr],
                        stop=bool(any(tr[a] >= stops[a] - 1e-3 for a in range(3)))))
    return out


# ------------------------------------------------------------------------------------------------- drops and hits
def case_key(name):
    """a case's name without what moves with the geometry (the touching nodes of a tilt, a corner's exact direction)"""
    return name.split(" on ")[0] if name.startswith(("tilt", "flat")) else name.split(" alone")[0]


def cases_by_name(model, names):
    cs = LM.case_set(model)
    out = []
    for nm in names:
        hit = [c for c in cs if case_key(c["name"]) == case_key(nm)] or [c for c in cs if c["name"].startswith(nm)]
        if not hit:
            raise KeyError(nm)
        out.append(hit[0])
    return out


def drop(model, drone, case, h_cm, caps_list, D=None):
    D = D or make_dyn(model, drone)
    v = math.sqrt(2.0 * LM.G * h_cm / 100.0)
    H = D.run(case["d"], v)
    return [LM.dyn_peak(model, H, c) for c in caps_list], H, D


def wall_hit(model, drone, direction, v, caps_list, D=None):
    """the drone moving along direction at v (m/s) into a rigid wall normal to it, no body force"""
    D = D or make_dyn(model, drone, gravity=False)
    d = np.asarray(direction, float); d /= np.linalg.norm(d)
    H = D.run(d, v)
    return [LM.dyn_peak(model, H, c) for c in caps_list], H, D


def caps_pair(model):
    """(one hit: CAP_V2, 100 hits: CAP_V2 x knock 0.7)"""
    return LM.Caps(model, LM.capset(**LM.CAP_V2)), LM.Caps(model, LM.capset(**dict(LM.CAP_V2, knock=KNOCK_100)))


def v_at_one(vs, us):
    """the speed at which a peak utilisation reaches 1 from a few (v, util) points: linear in v, through the origin below,
    extrapolated above; (v, flag)"""
    vs = np.asarray(vs, float); us = np.asarray(us, float)
    o = np.argsort(vs); vs, us = vs[o], us[o]
    if us[0] >= 1.0:
        return float(vs[0] / us[0]), "<"
    for q in range(1, len(vs)):
        if us[q] >= 1.0:
            t = (1.0 - us[q - 1]) / max(us[q] - us[q - 1], 1e-12)
            return float(vs[q - 1] + t * (vs[q] - vs[q - 1])), ""
    if len(vs) == 1:
        return float(vs[0] / max(us[0], 1e-6)), ">"
    k = (us[-1] - us[-2]) / max(vs[-1] - vs[-2], 1e-12)
    return (float(vs[-1] + (1.0 - us[-1]) / k) if k > 1e-9 else float("inf")), ">"


# ------------------------------------------------------------------------------------------------- modes
def iso_modes(model, n=12):
    """free-free elastic modes (Hz) with each mode's share of strain energy in the isolators"""
    f, V, Mr, keep = F.modes(model, n + 6)
    K, _ = model.assemble(); Kr = model.T.T @ K @ model.T
    Kiso = np.zeros((6 * model.n, 6 * model.n))
    for s in model.springs:
        if s["role"] != "isolator":
            continue
        D, _ = F.spring_D(s, None)
        ix = np.r_[model.idx(s["i"]), model.idx(s["j"])]
        Kiso[np.ix_(ix, ix)] += s["B"].T @ D @ s["B"]
    Ki = model.T.T @ Kiso @ model.T
    out = []
    for q in range(6, min(len(f), n + 6)):
        v = V[:, q]; e_all = float(v @ Kr @ v); e_iso = float(v @ Ki @ v)
        out.append(dict(hz=round(float(f[q]), 1), iso_energy=round(e_iso / max(e_all, 1e-30), 3)))
    return out
