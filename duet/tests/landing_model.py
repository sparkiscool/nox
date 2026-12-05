"""Landing model v2: the machinery behind duet/LANDING_MODEL.md (REDO item 1, 4 Dec). Every number it returns is F (frame model).

Three model forms, one capacity layer:

  qs      the current model (duet/tests/impact.py run_case): every mass loaded along the fall by m g lambda, the case's
          supports held, events (Euler plateau, spring segments, lift-off) exact in lambda; the drone's whole kinetic energy
          m v^2 / 2 goes into the frame; survivable height from the energy stored at the first failure.
  qs_meff the same path, but a one-node landing (one foot first, a corner hit) only puts the drone's effective mass at that
          point into the first contact: m_eff = 1 / (1/m + (r x n) . I^-1 (r x n)) (rigid-body impact, Stronge 2000), the
          rest of the energy goes to the turn about the foot. Faces (flat, tilts) keep m.
  dyn     a time-step solve of the whole frame model (lumped masses, implicit Newmark), the drone falling at v onto a
          rigid floor normal to the world's vertical: penalty contact at every contact point (the dome crowns) with
          Coulomb friction, the bumper laws with crush hysteresis (unloading returns 1 - eta of the energy), Euler plateaus
          (nonlinear elastic), stiffness-proportional damping zeta at the first elastic mode. No supports are assumed:
          the drone turns about the foot on its own inertia. The height at which a joint first fails is found from a
          ladder of drop heights (peak utilisation against sqrt(h), interpolated to 1).

Capacity layer (each a "capacity set", evaluated on a recorded load path, so every failure value costs no new solve):
  tau        socket glue shear, MPa (pull-out pi d L tau)
  bearing    printed socket bearing, MPa (side sigma_b d L, end moment sigma_b d L^2 / 6), scaled per material as the
             model (materials.py)
  r_pctg / r_cf  layer strength ratios (Z over XY) for PCTG and PCTG-CF bodies; layer_rule tsai_hill (the model's), max
             (max stress: k = min(1, r / c)) or off
  rate       strength rate factor on printed bearing, bars and glue (impact against the quasi-static values)
  knock      a repeat-landing knock-down on every printed and glue capacity (fatigue at 1e2 to 1e3 hits)
  bond_cap_d pull-out bond length capped at this many rod diameters (shear lag), None = the whole depth
  rods       none (the current: carbon never fails); bend (|N|/A + M c/I over the section's strength); buckled (bend plus
             a buckled rod's bending from its shortening, impact.py); euler (bend, buckled, and Euler itself as failure);
             crush (bend, buckled, plus the tube wall at the socket mouth: line load V/L + 6 M/L^2 over the ring's capacity)
  rod_strength  {section material: MPa} overrides for bend
The spring capacity (the Overseer pack's strap) and the node-only rule's "no prop clearance" are kept in every set.
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, math, copy, json
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import frame as F                    # noqa: E402
import impact as IM                  # noqa: E402

G = 9.81
G_MM = 9.81e-3                       # mm / ms^2 (units: mm, g, N, ms; N = g mm / ms^2)

# --------------------------------------------------------------------------------------------------------- capacity sets
CAP0 = dict(tau=10.0, bearing=40.0, r_pctg=None, r_cf=None, layer_rule="tsai_hill", rate=1.0, knock=1.0, bond_cap_d=None,
            rods="none", rod_strength=None, crush_c=0.1)
R_PCTG_MODEL, R_CF_MODEL = 21.0 / 35.9, 38.0 / 59.0
# the pick (duet/LANDING_MODEL.md, DEFAULT 4 Dec): glue 6 MPa (J-B Weld Original 7.2 MPa lap shear on steel, P, in a
# printed socket, rule 26's 4 to 8, E), every printed and glue capacity x 1.2 at impact (PETG m < 0.1, Vidakis 2020, P;
# epoxy joints 1.5 to 2.2 x, Brugo 2023, P: 1.2 the low end, E), bearing 40 and the layer rule as today, rods surviving
CAP_V2 = dict(CAP0, tau=6.0, rate=1.2)
# tube wall at the socket mouth (crush): hoop tensile strength of the wall, MPa (E from the makers' CLT values,
# duet/research/carbon_tubes.md: pultruded T700 hoop tensile 9.2 ksi = 63 MPa; roll-wrapped 0/90 hoop tensile 43.5 ksi = 300 MPa)
HOOP_MPA = {"carbon tube": 63.0, "roll": 300.0}


def capset(**kw):
    c = dict(CAP0); c.update(kw); return c


class Caps:
    """the arrays one capacity set needs on one model"""

    def __init__(self, model, cs):
        self.cs = cs; m = model; nm = len(m.members)
        tau0, b0 = m.cap["socket_shear_MPa"], m.cap["socket_bearing_MPa"]
        f_pl = cs["rate"] * cs["knock"]
        self.pull = m.v_cap_pull * (cs["tau"] / tau0) * f_pl
        if cs.get("bond_cap_d"):
            for k, mm in enumerate(m.members):
                for e in range(2):
                    sk = mm["sock"][e]
                    if sk:
                        L = min(float(sk["depth_mm"]), cs["bond_cap_d"] * mm["dout"])
                        self.pull[k, e] = math.pi * mm["dout"] * L * cs["tau"] * f_pl
        self.side = m.v_cap_side * (cs["bearing"] / b0) * f_pl
        self.mom = m.v_cap_mom * (cs["bearing"] / b0) * f_pl
        r = m.layer_r.copy(); rb = m.bar_r.copy()
        for arr in (r, rb):
            if cs.get("r_pctg") is not None:
                arr[np.abs(arr - R_PCTG_MODEL) < 2e-3] = cs["r_pctg"]
            if cs.get("r_cf") is not None:
                arr[np.abs(arr - R_CF_MODEL) < 2e-3] = cs["r_cf"]
        self.r, self.rb = r, rb
        self.layers = m.layers_on and cs["layer_rule"] != "off"
        mat = [str(mm["material"]).lower() for mm in m.members]
        self.carbon = np.array(["carbon" in x for x in mat])
        self.printed = np.array([x in F.PRINTED_SECTIONS for x in mat])
        st = m.v_str.copy()
        st[self.printed] *= f_pl
        if cs.get("rod_strength"):
            for k, x in enumerate(mat):
                if self.carbon[k]:
                    sec = m.members[k]["section"]
                    for key, val in cs["rod_strength"].items():
                        if key == sec or key == x:
                            st[k] = val
        self.str = st
        self.kbar = self._kbar(model) if self.layers else np.ones(nm)
        # crush: the ring's line-load capacity at each socket end (N/mm); solid rods and printed bars: none
        q = np.full((nm, 2), np.inf)
        if cs["rods"] == "crush":
            for k, mm in enumerate(m.members):
                if not self.carbon[k] or mm["din"] <= 0:
                    continue
                t = 0.5 * (mm["dout"] - mm["din"]); Rm = 0.25 * (mm["dout"] + mm["din"])
                hoop = HOOP_MPA["roll"] if mm["dout"] >= 5.0 else HOOP_MPA["carbon tube"]
                for e in range(2):
                    if mm["sock"][e]:
                        q[k, e] = hoop * t * t / (6.0 * cs["crush_c"] * Rm)
        self.qcrush = q
        self.depth = np.array([[float((mm["sock"][e] or {}).get("depth_mm") or np.nan) for e in range(2)] for mm in m.members])

    def _kbar(self, m):
        c = np.abs(np.einsum("ki,ki->k", m.v_R[:, 0], m.bar_b))
        return kfac(c, self.rb, self.cs["layer_rule"])


def kfac(c, r, rule):
    if rule == "off":
        return np.ones_like(np.asarray(c, float) * np.asarray(r, float))
    if rule == "max":
        c = np.clip(np.asarray(c, float), 0.0, 1.0)
        return np.minimum(1.0, np.asarray(r, float) / np.maximum(c, 1e-9))
    return F.layer_factor(c, r)


def raw_loads(model, f):
    """the load quantities every capacity set is checked on, from member end forces f (S, nm, 12) (S samples)"""
    f = np.asarray(f, float)
    if f.ndim == 2:
        f = f[None]
    N = f[..., 6]
    V = np.stack([np.hypot(f[..., 1], f[..., 2]), np.hypot(f[..., 7], f[..., 8])], -1)
    Mm = np.stack([np.hypot(f[..., 4], f[..., 5]), np.hypot(f[..., 10], f[..., 11])], -1)
    z = np.zeros_like(N)
    Vl = np.stack([np.stack([z, f[..., 1], f[..., 2]], -1), np.stack([z, f[..., 7], f[..., 8]], -1)], -2)   # (S, nm, 2, 3)
    Ml = np.stack([np.stack([z, f[..., 4], f[..., 5]], -1), np.stack([z, f[..., 10], f[..., 11]], -1)], -2)
    R = model.v_R                                                    # (nm, 3, 3) rows: local axes in global
    Vg = np.einsum("kij,skei->skej", R, Vl); Mg = np.einsum("kij,skei->skej", R, Ml)

    def unit(X):
        n = np.linalg.norm(X, axis=-1, keepdims=True)
        return np.where(n > 1e-12, X / np.maximum(n, 1e-30), 0.0)
    A = model.layer_a[None]; B = model.layer_b[None]
    v = unit(Vg); h = np.cross(A, v); mh = unit(Mg); w = np.cross(A, mh)
    dot = lambda X: np.abs(np.einsum("skei,skei->ske", X, np.broadcast_to(B, X.shape)))   # noqa: E731
    ca = np.broadcast_to(np.abs(np.einsum("kei,kei->ke", model.layer_a, model.layer_b))[None], V.shape)
    cs_ = np.maximum(dot(v), dot(h)); cm = np.maximum(ca, np.maximum(dot(mh), dot(w)))
    return dict(N=N, V=V, M=Mm, ca=ca, cs=cs_, cm=cm)


CHECKS = ["pullout_i", "pullout_j", "side_i", "side_j", "moment_i", "moment_j", "stress", "rod stress", "euler",
          "crush_i", "crush_j", "buckled rod stress"]


def utils(model, caps, raw, buck_sig=None):
    """(S, nm, 12) utilisations in CHECKS order; buck_sig (S, nm) a buckled rod's stress (MPa, nan where not buckled)"""
    cs = caps.cs; N, V, M = raw["N"], raw["V"], raw["M"]
    S, nm = N.shape
    U = np.zeros((S, nm, len(CHECKS)))
    pull = np.maximum(0.0, N)[..., None] / caps.pull
    side = V / caps.side; mom = M / caps.mom
    if caps.layers:
        r = caps.r[None]
        pull = pull / kfac(raw["ca"], r, cs["layer_rule"])
        side = side / kfac(raw["cs"], r, cs["layer_rule"])
        mom = mom / kfac(raw["cm"], r, cs["layer_rule"])
    U[..., 0:2] = pull; U[..., 2:4] = side; U[..., 4:6] = mom
    sig = np.abs(N) / model.v_A + np.maximum(M[..., 0], M[..., 1]) / model.v_Z
    st = sig / caps.str
    U[..., 6] = np.where(caps.printed, st / caps.kbar, 0.0)
    rods = cs["rods"]
    if rods != "none":
        U[..., 7] = np.where(caps.carbon, st, 0.0)
        if rods in ("euler",):
            U[..., 8] = np.where(caps.carbon, np.maximum(0.0, -N) / model.v_Pcr, 0.0)
        if rods == "crush":
            q = V / caps.depth + 6.0 * M / caps.depth ** 2
            U[..., 9:11] = np.where(np.isfinite(caps.qcrush), np.nan_to_num(q / caps.qcrush), 0.0)
        if buck_sig is not None and rods in ("buckled", "euler", "crush"):
            U[..., 11] = np.where(caps.carbon & np.isfinite(buck_sig), np.nan_to_num(buck_sig / caps.str), 0.0)
    return U


def worst(model, U):
    """per sample (util, check, member)"""
    S = U.shape[0]
    flat = U.reshape(S, -1); k = np.argmax(flat, 1)
    out = []
    for s in range(S):
        mi, q = divmod(int(k[s]), U.shape[2])
        out.append((float(flat[s, k[s]]), CHECKS[q], model.members[mi]["name"]))
    return out


def spring_util(model, sdefl):
    """the spring capacity check (max over springs with a capacity) for (S, ns, 6) deflections"""
    best = np.zeros(len(sdefl)); where = [""] * len(sdefl)
    for si, s in enumerate(model.springs):
        if not s["cap"]:
            continue
        for q in range(len(sdefl)):
            dl = F.spring_local(s, sdefl[q, si])
            fm = float(np.linalg.norm([s["laws"][a].force(dl[a]) for a in range(len(s["laws"]))]))
            if fm / s["cap"] > best[q]:
                best[q] = fm / s["cap"]; where[q] = s["name"]
    return best, where


# ------------------------------------------------------------------------------------------------------- quasi-static path
W_STOP_V = 8.0          # m/s: a path is followed until the stored energy reaches this drop speed (326 cm)


def qs_path(model, case, k_factor="pinned", max_events=500):
    """impact.run_case's event path with no failure check: [segment], each (lam0, lam1, W0, uFF, st, buckled)"""
    model._Fref = model.load_vector(1.0, case["d"])
    pcr = np.array([m["Pcr"] if k_factor == "pinned" else m["Pcr_chart"] for m in model.members])
    r = F.solve_case(model, dict(case, g=1.0))
    touch = list(r["touch"]); buckled, sst = {}, None
    lam, W = 0.0, 0.0; W_stop = 0.5 * model.total_mass * W_STOP_V ** 2
    segs = []; end = "event limit"
    for _ in range(max_events):
        cons = F.case_constraints(model, case, touch)
        try:
            st = IM._affine_states(model, cons, buckled, sst)
            uFF = float(model._Fref @ st["uF"].reshape(-1))
            if uFF <= 0:
                raise RuntimeError("no stiffness")
        except (RuntimeError, np.linalg.LinAlgError):
            end = "mechanism"; break
        lam_e, kind, idx = IM._next_events(model, st, lam, buckled, sst, [model.contact_nodes[i] for i in touch], cons, case, pcr)
        W_e = W + uFF * (lam_e ** 2 - lam ** 2) / 2.0
        segs.append(dict(l0=lam, l1=lam_e, W0=W, uFF=uFF, f0=st["f0"], fF=st["fF"], s0=st["s0"], sF=st["sF"],
                         u0=st["u0"], uF=st["uF"], buckled=dict(buckled)))
        W, lam = W_e, lam_e
        if W >= W_stop:
            end = "energy"; break
        if kind is None:
            end = "lambda max"; break
        if kind == "buckle":
            buckled[idx] = float(pcr[idx])
        elif kind == "spring":
            u = st["u0"] + lam * st["uF"] + 1e-9 * st["uF"] * max(1.0, lam)
            sst = F.spring_states(model, u if np.any(st["uF"]) else st["u0"])
        elif kind == "liftoff":
            touch.remove(model.contact_nodes.index(idx))
    return dict(segs=segs, end=end, name=case["name"], case=case)


def buckled_sigma(model, seg, lams):
    """(S, nm) a buckled rod's stress (MPa) at each lambda (impact.py's half-sine amplitude), nan where not buckled"""
    out = np.full((len(lams), len(model.members)), np.nan)
    for k, P in seg["buckled"].items():
        m = model.members[k]
        for q, lam in enumerate(lams):
            u = seg["u0"] + lam * seg["uF"]; ul = F.local_u(m, u)
            short = max(0.0, -(ul[6] - ul[0]) - P / (m["E"] * m["A"] / m["L"]))
            delta = (2.0 / math.pi) * math.sqrt(m["L"] * short)
            out[q, k] = P / m["A"] + P * delta * m["c"] / m["I"]
    return out


def _seg_utils(model, caps, seg, lams):
    f = seg["f0"][None] + np.asarray(lams)[:, None, None] * seg["fF"][None]
    raw = raw_loads(model, f)
    bs = buckled_sigma(model, seg, lams) if (caps.cs["rods"] in ("buckled", "euler", "crush") and seg["buckled"]) else None
    U = utils(model, caps, raw, bs)
    w = worst(model, U)
    sd = seg["s0"][None] + np.asarray(lams)[:, None, None] * seg["sF"][None]
    su, sw = spring_util(model, sd)
    out = []
    for q in range(len(lams)):
        out.append(w[q] if w[q][0] >= su[q] else (float(su[q]), "spring capacity", sw[q]))
    return out


def qs_first_failure(model, path, caps, n=24):
    """the first failure along a recorded path for one capacity set: dict(v, h_cm, check, where, lam)"""
    for seg in path["segs"]:
        l0, l1 = seg["l0"], seg["l1"]
        if l1 >= IM.LAMBDA_MAX - 1:
            l1 = l0 + max(50.0, 4 * (l1 - l0) if np.isfinite(l1) else 50.0)
            l1 = min(l1, IM.LAMBDA_MAX)
        grid = np.linspace(l0, l1, n + 1)[1:]
        ws = _seg_utils(model, caps, seg, grid)
        hit = next((q for q, w in enumerate(ws) if w[0] >= 1.0), None)
        if hit is None:
            continue
        lo = grid[hit - 1] if hit > 0 else l0; hi = grid[hit]
        for _ in range(36):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if _seg_utils(model, caps, seg, [mid])[0][0] < 1.0 else (lo, mid)
        w = _seg_utils(model, caps, seg, [hi])[0]
        W = seg["W0"] + seg["uFF"] * (hi ** 2 - l0 ** 2) / 2.0
        v = math.sqrt(2.0 * W / model.total_mass)
        return dict(v=v, h_cm=100 * v * v / (2 * G), check=w[1], where=w[2], lam=hi, W=W)
    seg = path["segs"][-1] if path["segs"] else None
    W = (seg["W0"] + seg["uFF"] * (seg["l1"] ** 2 - seg["l0"] ** 2) / 2.0) if seg else 0.0
    v = math.sqrt(2.0 * max(W, 0.0) / model.total_mass)
    return dict(v=v, h_cm=100 * v * v / (2 * G), check="none to " + path["end"], where="", lam=None, W=W, open=True)


def qs_first_failure_multi(model, path, caps_list, n=16, n_bisect=26):
    """qs_first_failure for many capacity sets on one path: the path's load quantities (and the spring check) computed once
    on a grid of n samples a segment, each set then scanned for its first sample at or over 1 and bisected in that segment"""
    segs = path["segs"]
    if not segs:
        return [qs_first_failure(model, path, c) for c in caps_list]
    grids = []
    for seg in segs:
        l0, l1 = seg["l0"], seg["l1"]
        if l1 >= IM.LAMBDA_MAX - 1:
            l1 = l0 + max(50.0, 4 * (l1 - l0) if np.isfinite(l1) else 50.0)
            l1 = min(l1, IM.LAMBDA_MAX)
        grids.append(np.linspace(l0, l1, n + 1)[1:])
    fs = np.concatenate([seg["f0"][None] + g[:, None, None] * seg["fF"][None] for seg, g in zip(segs, grids)])
    sid = np.repeat(np.arange(len(segs)), n)
    raw = raw_loads(model, fs); del fs
    if any(s["cap"] for s in model.springs):
        sd = np.concatenate([seg["s0"][None] + g[:, None, None] * seg["sF"][None] for seg, g in zip(segs, grids)])
        su, _ = spring_util(model, sd)
    else:
        su = np.zeros(len(sid))
    need_b = any(c.cs["rods"] in ("buckled", "euler", "crush") for c in caps_list)
    bs = None
    if need_b:
        bs = np.full((len(sid), len(model.members)), np.nan)
        for q, (seg, g) in enumerate(zip(segs, grids)):
            if seg["buckled"]:
                bs[q * n:(q + 1) * n] = buckled_sigma(model, seg, g)
    out = []
    for caps in caps_list:
        U = utils(model, caps, raw, bs)
        um = np.maximum(U.reshape(len(sid), -1).max(1), su)
        hit = np.where(um >= 1.0)[0]
        if len(hit) == 0:
            seg = segs[-1]
            W = seg["W0"] + seg["uFF"] * (seg["l1"] ** 2 - seg["l0"] ** 2) / 2.0
            v = math.sqrt(2.0 * max(W, 0.0) / model.total_mass)
            out.append(dict(v=v, h_cm=100 * v * v / (2 * G), check="none to " + path["end"], where="", lam=None, W=W, open=True))
            continue
        k = int(hit[0]); q = int(sid[k]); seg = segs[q]; g = grids[q]; j = k - q * n
        lo = g[j - 1] if j > 0 else seg["l0"]; hi = g[j]
        for _ in range(n_bisect):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if _seg_utils(model, caps, seg, [mid])[0][0] < 1.0 else (lo, mid)
        w = _seg_utils(model, caps, seg, [hi])[0]
        W = seg["W0"] + seg["uFF"] * (hi ** 2 - seg["l0"] ** 2) / 2.0
        v = math.sqrt(2.0 * W / model.total_mass)
        out.append(dict(v=v, h_cm=100 * v * v / (2 * G), check=w[1], where=w[2], lam=hi, W=W))
    return out


# --------------------------------------------------------------------------------------------- rigid-body effective mass
def inertia_cg(model):
    """the drone's mass (g), CG and inertia tensor about the CG (g mm^2) from its lumped masses and bodies"""
    m = model.total_mass; cg = model.cg; I = np.zeros((3, 3))
    pts = [(model.mass[i], model.X[i], None) for i in range(model.n) if model.mass[i] > 0]
    pts += [(b["mass"], model.X[b["master"]], b["I"]) for b in model.bodies]
    for mi, x, Ib in pts:
        r = x - cg; I += mi * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
        I += np.diag(Ib) if Ib is not None else mi * model.r0 ** 2 * np.eye(3)
    return m, cg, I


def m_eff(model, point, n):
    m, cg, I = inertia_cg(model)
    r = np.asarray(point, float) - cg; n = np.asarray(n, float) / np.linalg.norm(n)
    rn = np.cross(r, n)
    return 1.0 / (1.0 / m + rn @ np.linalg.solve(I, rn))


# -------------------------------------------------------------------------------------------------------------- cases
def case_set(model, tilt=20.0, foot_tilt=30.0, corners=True, flat=True):
    """the landing cases: flat, eight tilts at `tilt` (faces), the one-node corners (35 g dir, as landing.py) and one foot
    first at `foot_tilt` toward each landing node (landing_s.one_foot: robust past 30 deg)"""
    import landing_s as LS
    out = []
    if flat:
        out.append(dict(LS.case_for(model, [0, 0, -1.0], "flat"), kind_l="flat"))
    if tilt:
        t = math.radians(tilt)
        for a in range(0, 360, 45):
            d = [math.sin(t) * math.cos(math.radians(a)), math.sin(t) * math.sin(math.radians(a)), -math.cos(t)]
            out.append(dict(LS.case_for(model, d, f"tilt{tilt:.0f} az{a}"), kind_l=f"tilt{tilt:.0f}"))
    if corners:
        lands = set(model.landing_nodes)
        for c in F.build_cases(model, "full"):
            if c["kind"] != "corner" or model.contact_nodes[c["touch"][0]] not in lands or c["d"][2] > -0.3:
                continue
            out.append(dict(c, g=1.0, kind_l="corner"))
    if foot_tilt:
        for c in LS.one_foot(model, foot_tilt):
            out.append(dict(c, kind_l=f"one foot {foot_tilt:.0f}"))
    return out


def one_node_point(model, case):
    """a one-node case's contact point and normal (for m_eff), or None for a face"""
    if case.get("kind") == "corner" and len(case.get("touch", [])) == 1:
        return model.contact_X[case["touch"][0]], np.asarray(case["n"], float)
    return None


# ------------------------------------------------------------------------------------------------------ dynamic solve
class Dyn:
    """implicit Newmark on the frame model in its reduced coordinates (frame.Model.T): members linear with an Euler plateau
    (pinned ends, |N| capped at Pcr in compression, nonlinear elastic), springs on their laws (bumpers with crush
    hysteresis), penalty floor contact with Coulomb friction at every contact point, Rayleigh damping on the members' and
    the seats' stiffness (zeta at the first elastic mode)"""

    def __init__(self, model, zeta=0.05, mu=0.6, eta=0.5, k_n=2.0e4, friction="coulomb", v_slip=0.01, dt=0.025, gamma=0.55,
                 plateau=True):
        """friction: coulomb (a tangential penalty spring k_t from where the point touched, its anchor slid after each step so
        |F_t| <= mu F_n: the return mapping one step behind), stick (mu huge) or free (mu 0). The normal contact is a
        penalty k_n with a critical damper on the point's own mass (the crown does not bounce off by itself)"""
        self.m = model; self.zeta, self.eta = zeta, eta
        self.mu = {"free": 0.0, "stick": 1e3}.get(friction, mu); self.v_slip = v_slip
        self.k_n = k_n; self.k_t = 0.0 if self.mu == 0 else 0.5 * k_n
        self.dt = dt; self.gamma = gamma; self.beta = 0.25 * (gamma + 0.5) ** 2
        self.plateau = plateau
        T = model.T; nr = model.nr; self.nr = nr
        Gs, KL = [], []
        for mm in model.members:
            ix = np.r_[model.idx(mm["i"]), model.idx(mm["j"])]
            Gs.append(mm["T"] @ T[ix, :]); KL.append(mm["kl"])
        self.G = np.array(Gs); self.KL = np.array(KL)                        # (nm, 12, nr), (nm, 12, 12)
        GK = np.einsum("kab,kbi->kai", self.KL, self.G)                       # local forces per unit reduced u
        self.GK = GK
        nm = len(model.members)
        self.Kmem = self.G.reshape(nm * 12, nr).T @ GK.reshape(nm * 12, nr)
        self.Kmem = 0.5 * (self.Kmem + self.Kmem.T)
        self.EAL = np.array([mm["kl"][0, 0] for mm in model.members])
        self.gax = self.G[:, 6, :] - self.G[:, 0, :]                         # elongation per unit reduced u (local x)
        self.Pcr = np.array([mm["Pcr"] for mm in model.members])
        self.carbon = np.array(["carbon" in str(mm["material"]).lower() for mm in model.members])
        # springs
        self.Br = np.array([s["B"] @ T[np.r_[model.idx(s["i"]), model.idx(s["j"])], :] for s in model.springs]) \
            if model.springs else np.zeros((0, 6, nr))
        self.sp = model.springs
        for s in self.sp:
            if not s["iso"]:
                raise NotImplementedError("dyn: a non-isotropic spring (only iso springs are on the V2 frames)")
        self._spring_tables()
        # weak dofs (frame.reduce's penalty)
        K0 = self.Kmem + self._spring_K(np.zeros((len(self.sp), 3)), None)
        d = np.diag(K0).copy(); mx = d.max()
        rot = (np.arange(nr) % 6) >= 3
        weak = np.where((rot & (d < 1e-9 * mx)) | (d < 1e-15 * mx))[0]
        self.Kpen = np.zeros(nr); self.Kpen[weak] = 1e-6 * mx
        self.M = model.mass_matrix()
        # contacts: each point's translation map (3 x nr), with its crown offset
        P = []
        reach = model.contact_X - model.X[model.contact_nodes]
        for c, r in zip(model.contact_nodes, reach):
            A = np.zeros((3, 6)); A[:, :3] = np.eye(3); A[:, 3:] = -F.skew(r)
            P.append(A @ T[6 * c:6 * c + 6, :])
        self.P = np.array(P); self.Xc = model.contact_X.copy()
        mc = np.array([max(float(model.mass[c]), 1.0) for c in model.contact_nodes])
        self.c_n = 2.0 * np.sqrt(k_n * mc)                                   # N / (mm/ms): critical on the crown's mass
        # damping: C = b (K_mem + the non-bumper springs' first stiffness: the pack's straps, seats), b from zeta at the
        # first elastic mode; the bumpers damp by their crush hysteresis instead
        self.w1 = self._first_mode()
        self.bK = 2.0 * zeta / self.w1 if zeta > 0 else 0.0
        seat = np.array([s["role"] != "bumper" for s in self.sp], bool)
        Kseat = self._spring_K(np.zeros((len(self.sp), 3)), None, only=seat) if seat.any() else 0.0
        self.C = self.bK * (self.Kmem + Kseat)

    def _first_mode(self):
        import scipy.linalg as SL
        K = self.Kmem + np.diag(self.Kpen) + self._spring_K(np.zeros((len(self.sp), 3)), None)
        w2 = SL.eigh(K, self.M, eigvals_only=True)
        w = np.sort(np.sqrt(np.maximum(w2, 0.0)))
        return float(w[6]) if len(w) > 6 else 1.0                           # rad/ms: the first past the six rigid-body modes

    # ---- springs (iso bumpers / seat), vectorised: force and tangent from the relative translations and the crush maxima
    def _spring_tables(self):
        ns = len(self.sp); S = max(len(sp["laws"][0].segs) for sp in self.sp) if ns else 1
        d0 = np.full((ns, S), np.inf); f0 = np.zeros((ns, S)); k = np.zeros((ns, S)); E0 = np.zeros((ns, S))
        for q, sp in enumerate(self.sp):
            segs = sp["laws"][0].segs; e = 0.0
            for i, (a, fa, kk) in enumerate(segs):
                d0[q, i], f0[q, i], k[q, i], E0[q, i] = a, fa, kk, e
                if i + 1 < len(segs):
                    b = segs[i + 1][0]; e += fa * (b - a) + 0.5 * kk * (b - a) ** 2
        self.T_d0, self.T_f0, self.T_k, self.T_E0 = d0, f0, k, E0
        self.T_nseg = np.array([len(sp["laws"][0].segs) for sp in self.sp])
        self.T_stop = np.array([sp["laws"][0].stop_f is not None for sp in self.sp])
        self.T_bump = np.array([sp["role"] == "bumper" for sp in self.sp])
        self.T_kr = np.array([sp["kr"] for sp in self.sp]); self.T_k0 = k[:, 0].copy()

    def _seg(self, r):
        tol = 1e-6 * np.maximum(1.0, self.T_d0)
        return np.maximum(0, (r[:, None] >= self.T_d0 - tol).sum(1) - 1)

    def _law_load(self, r):
        i = self._seg(r); q = np.arange(len(r))
        a, fa, kk, e = self.T_d0[q, i], self.T_f0[q, i], self.T_k[q, i], self.T_E0[q, i]
        dr = r - a
        return fa + kk * dr, kk, e + fa * dr + 0.5 * kk * dr * dr, i

    def springs(self, sd, rmax):
        """(fs (ns, 6) spring force vectors on [du, dtheta], D (ns, 6, 6) tangents, state tuple)"""
        ns = len(self.sp)
        d = sd[:, :3]; r = np.linalg.norm(d, axis=1)
        f, k, _, i = self._law_load(r)
        br = np.zeros(ns, int)
        hy = self.T_bump & (self.eta > 0) & (r < rmax - 1e-9)
        if hy.any():
            Fm, _, Em, _ = self._law_load(rmax)
            span = np.minimum(2.0 * (1.0 - self.eta) * Em / np.maximum(Fm, 1e-9), rmax)
            rp = rmax - span; ku = Fm / np.maximum(span, 1e-12)
            off = hy & (r <= rp); un = hy & (r > rp)
            f = np.where(off, 0.0, np.where(un, ku * (r - rp), f)); k = np.where(off, 0.0, np.where(un, ku, k))
            br = np.where(off, 2, np.where(un, 1, 0))
        e = np.where(r[:, None] > 1e-12, d / np.maximum(r, 1e-30)[:, None], 0.0)
        kp = np.where(r > 1e-9, f / np.maximum(r, 1e-30), k)
        P = np.einsum("si,sj->sij", e, e); I3 = np.eye(3)[None]
        D = np.zeros((ns, 6, 6))
        small = r < 1e-12
        D[:, :3, :3] = np.where(small[:, None, None], self.T_k0[:, None, None] * I3, k[:, None, None] * P + kp[:, None, None] * (I3 - P))
        D[:, 3:, 3:] = self.T_kr[:, None, None] * I3
        fs = np.concatenate([f[:, None] * e, self.T_kr[:, None] * sd[:, 3:]], 1)
        stop = self.T_stop & (i == self.T_nseg - 1)
        return fs, D, (tuple(stop.tolist()), tuple(br.tolist())), f

    def _spring_K(self, D3, rmax, only=None):
        ns = len(self.sp)
        if ns == 0:
            return np.zeros((self.nr, self.nr))
        sd = np.zeros((ns, 6)); sd[:, :3] = D3
        _, Ds, _, _ = self.springs(sd, np.zeros(ns) if rmax is None else rmax)
        if only is not None:
            Ds = Ds * np.asarray(only, float)[:, None, None]
        BD = np.einsum("sab,sbi->sai", Ds, self.Br)
        return self.Br.reshape(ns * 6, self.nr).T @ BD.reshape(ns * 6, self.nr)

    # ---- the internal force and its state
    def internal(self, u, vv, rmax, n_g, s0):
        ul = np.einsum("kai,i->ka", self.G, u)                               # (nm, 12) local end displacements
        f = np.einsum("kab,kb->ka", self.KL, ul)
        Nel = f[:, 6]
        buck = (Nel < -self.Pcr) if self.plateau else np.zeros(len(Nel), bool)
        if buck.any():
            dN = (-self.Pcr - Nel) * buck                                    # bring N up to -Pcr: an axial pair
            f[:, 0] -= dN; f[:, 6] += dN
        fint = np.einsum("kai,ka->i", self.G, f)
        sd = np.einsum("sai,i->sa", self.Br, u) if len(self.sp) else np.zeros((0, 6))
        sig = ()
        if len(self.sp):
            fs, _, sig, _ = self.springs(sd, rmax)
            fint += np.einsum("sai,sa->i", self.Br, fs)
        x = self.Xc + np.einsum("cai,i->ca", self.P, u)
        pen = -(x @ n_g) - s0                                                # > 0: into the floor (n_g points out of it)
        act = np.where(pen > 0)[0]
        Fc = np.zeros((len(x), 3)); fn_ = np.zeros(len(x))
        if len(act):
            xv = np.einsum("cai,i->ca", self.P[act], vv)
            pdot = -(xv @ n_g)
            fn = np.maximum(0.0, self.k_n * pen[act] + self.c_n[act] * pdot)
            xt = x[act] - np.outer(x[act] @ n_g, n_g)
            anc = np.array([self.anchor[c] if self.anchor[c] is not None else xt[q] for q, c in enumerate(act)])
            ft = -self.k_t * (xt - anc)                                     # trial tangential force, capped at mu Fn
            fm = np.linalg.norm(ft, axis=1); cap = self.mu * fn
            sc = np.where(fm > cap, cap / np.maximum(fm, 1e-12), 1.0)
            self._slip = dict(zip(act.tolist(), sc.tolist()))
            Fc[act] = fn[:, None] * n_g[None] + sc[:, None] * ft
            fn_[act] = fn
            fint -= np.einsum("cai,ca->i", self.P[act], Fc[act])
        fint += self.Kpen * u
        state = (tuple(np.where(buck)[0].tolist()), sig, tuple(act.tolist()))
        return fint, f, sd, Fc, pen, fn_, state

    def tangent(self, u, vv, rmax, state, n_g, a1):
        """the step's tangent less the inertia: K_t + a1 (contact dampers and friction's velocity terms)"""
        K = self.Kmem.copy()
        for k in state[0]:
            K -= (self.EAL[k] * (1 - 1e-6)) * np.outer(self.gax[k], self.gax[k])
        sd = np.einsum("sai,i->sa", self.Br, u) if len(self.sp) else np.zeros((0, 6))
        if len(self.sp):
            _, Ds, _, _ = self.springs(sd, rmax)
            BD = np.einsum("sab,sbi->sai", Ds, self.Br)
            K += self.Br.reshape(-1, self.nr).T @ BD.reshape(-1, self.nr)
        nn = np.outer(n_g, n_g)
        sl = getattr(self, "_slip", {})
        for c in state[2]:
            Dc = self.k_n * nn + self.k_t * sl.get(c, 1.0) * (np.eye(3) - nn)
            K += self.P[c].T @ (Dc + a1 * self.c_n[c] * nn) @ self.P[c]
        K[np.diag_indices(self.nr)] += self.Kpen
        return K

    def run(self, d_world, v0, t_end=None, rec_every=4, d_motion=None, max_steps=8000, debug=None):
        """the drone moving at v0 (m/s = mm/ms) along d_motion (default d_world) meets a floor normal to d_world (the
        world's down in drone axes), gravity along d_world; returns the recorded history"""
        import scipy.linalg as SL
        m = self.m; nr = self.nr
        dw = np.asarray(d_world, float); dw /= np.linalg.norm(dw)
        dm = dw if d_motion is None else np.asarray(d_motion, float) / np.linalg.norm(d_motion)
        n_g = -dw                                                             # the floor's normal, out of it
        s0 = float(np.max(self.Xc @ dw))                                      # the floor through the first point
        # rigid translation in reduced coordinates
        tr = np.zeros(nr)
        for i, c in m.col.items():
            tr[c:c + 3] = 1.0
        vel = np.zeros(nr)
        for i, c in m.col.items():
            vel[c:c + 3] = v0 * dm
        fext = m.T.T @ m.load_vector(1.0, dw)                                 # 1 g along d_world (N)
        u = np.zeros(nr); acc = np.linalg.solve(self.M + 1e-12 * np.eye(nr), fext)
        rmax = np.zeros(len(self.sp))
        if t_end is None:
            hspan = float(np.max(self.Xc @ dw) - np.min(m.contact_X[[m.contact_nodes.index(i) for i in m.landing_nodes]] @ dw)) \
                if m.landing_nodes else 0.0
            t_end = min(150.0, max(30.0, 25.0 + 2.5 * hspan / max(v0, 0.3)))
        self.anchor = [None] * len(self.Xc)
        hist = dict(t=[], f=[], sd=[], Fn=[], ke=[], buck=[], pen=[], Fb=[])
        bump = [q for q, s in enumerate(self.sp) if s["role"] == "bumper"]
        ke0 = 0.5 * vel @ self.M @ vel
        self._cache = {}; self._stats = dict(n_iter=0, n_fact=0, unconverged=0, substeps=0)
        steps = min(int(math.ceil(t_end / self.dt)), max_steps)
        t = 0.0
        for it in range(steps):
            u, vel, acc, out = self._advance(u, vel, acc, self.dt, rmax, n_g, s0, fext, 0)
            t += self.dt
            f, sd, pen, fn = out
            if it % rec_every == 0:
                hist["t"].append(t); hist["f"].append(f.astype(np.float32)); hist["sd"].append(sd.astype(np.float32))
                hist["Fn"].append(float(np.sum(fn)))
                hist["ke"].append(float(0.5 * vel @ self.M @ vel))
                ul = np.einsum("kai,i->ka", self.G, u)
                hist["buck"].append(self._buck_sigma(ul, f).astype(np.float32))
                hist["pen"].append(float(np.max(pen)))
                hist["Fb"].append(float(np.sum(np.abs(self.springs(sd.astype(float), rmax)[3][bump]))))
        n_iter, n_fact, unconv = self._stats["n_iter"], self._stats["n_fact"], self._stats["unconverged"]
        out = {k: np.array(v) for k, v in hist.items()}
        out.update(ke0=ke0, n_iter=n_iter, n_fact=n_fact, unconverged=unconv, t_end=t_end, steps=steps,
                   substeps=self._stats["substeps"])
        return out

    def _advance(self, u, vel, acc, dt, rmax, n_g, s0, fext, depth):
        """one step of dt (Newton on the step's tangent, refactored when the state changes); a step that does not converge
        or cycles is split in two (down to dt / 16); then the history variables (crush maxima, friction anchors)"""
        res = self._try(u, vel, acc, dt, rmax, n_g, s0, fext)
        if res is None and depth < 4:
            self._stats["substeps"] += 1
            u1, v1, a1_, _ = self._advance(u, vel, acc, 0.5 * dt, rmax, n_g, s0, fext, depth + 1)
            return self._advance(u1, v1, a1_, 0.5 * dt, rmax, n_g, s0, fext, depth + 1)
        if res is None:
            self._stats["unconverged"] += 1
            res = self._try(u, vel, acc, dt, rmax, n_g, s0, fext, force=True)
        u1, v1, aa = res
        fint, f, sd, Fc, pen, fn, state = self.internal(u1, v1, rmax, n_g, s0)
        for q in range(len(self.sp)):
            rmax[q] = max(rmax[q], float(np.linalg.norm(sd[q, :3])))
        x = self.Xc + np.einsum("cai,i->ca", self.P, u1)
        for c in range(len(x)):
            if pen[c] <= 0:
                self.anchor[c] = None; continue
            xt = x[c] - (x[c] @ n_g) * n_g
            if self.anchor[c] is None:
                self.anchor[c] = xt; continue
            d_ = xt - self.anchor[c]; ft = self.k_t * np.linalg.norm(d_)
            if ft > self.mu * fn[c] and ft > 1e-12:
                self.anchor[c] = xt - d_ * (self.mu * fn[c] / ft)
        return u1, v1, aa, (f, sd, pen, fn)

    def _try(self, u, vel, acc, dt, rmax, n_g, s0, fext, force=False):
        import scipy.linalg as SL
        b, g = self.beta, self.gamma
        a0, a1 = 1.0 / (b * dt * dt), g / (b * dt)
        C = self._cache.setdefault(dt, dict(Meff=a0 * self.M + a1 * self.C, lu=None, st=None, age=0))
        ut = u + dt * vel + dt * dt * (0.5 - b) * acc
        vt = vel + (1 - g) * dt * acc
        u1 = u + dt * vel + 0.5 * dt * dt * acc
        seen = []
        for nt in range(14):
            aa = a0 * (u1 - ut); vv = vt + g * dt * aa
            fint, f, sd, Fc, pen, fn, state = self.internal(u1, vv, rmax, n_g, s0)
            R = self.M @ aa + self.C @ vv + fint - fext
            if C["lu"] is None or C["age"] > 25 or state != C["st"]:
                if not force and state in seen[:-1]:
                    return None                                            # cycling between states
                J = C["Meff"] + self.tangent(u1, vv, rmax, state, n_g, a1)
                C["lu"] = SL.lu_factor(J); C["st"] = state; C["age"] = 0; self._stats["n_fact"] += 1
            seen.append(state)
            du = SL.lu_solve(C["lu"], R)
            u1 = u1 - du; self._stats["n_iter"] += 1
            if not np.all(np.isfinite(du)):
                return None
            if np.max(np.abs(du)) < 1e-6:
                C["age"] += 1
                aa = a0 * (u1 - ut); vv = vt + g * dt * aa
                return u1, vv, aa
        if force:
            aa = a0 * (u1 - ut); vv = vt + g * dt * aa
            return u1, vv, aa
        return None

    def _buck_sigma(self, ul, f):
        """per member a buckled rod's stress (MPa) at the plateau (impact.py's half-sine), nan where not on it"""
        out = np.full(len(self.m.members), np.nan)
        N = f[:, 6]
        on = N <= -self.Pcr * (1 - 1e-9)
        for k in np.where(on & self.carbon)[0]:
            mm = self.m.members[k]; P = self.Pcr[k]
            short = max(0.0, -(ul[k, 6] - ul[k, 0]) - P / self.EAL[k])
            delta = (2.0 / math.pi) * math.sqrt(mm["L"] * short)
            out[k] = P / mm["A"] + P * delta * mm["c"] / mm["I"]
        return out


def dyn_peak(model, hist, caps):
    """the peak utilisation over a dynamic history for one capacity set: (util, check, where, t)"""
    raw = raw_loads(model, hist["f"])
    U = utils(model, caps, raw, hist["buck"])
    S = U.shape[0]
    flat = U.reshape(S, -1); k = np.argmax(flat, 1); um = flat[np.arange(S), k]
    su, sw = spring_util(model, hist["sd"].astype(float)) if any(s["cap"] for s in model.springs) else (np.zeros(S), [""] * S)
    best = np.maximum(um, su); q = int(np.argmax(best))
    if su[q] > um[q]:
        return float(su[q]), "spring capacity", sw[q], float(hist["t"][q])
    mi, c = divmod(int(k[q]), U.shape[2])
    return float(um[q]), CHECKS[c], model.members[mi]["name"], float(hist["t"][q])


def ladder_height(hs, us):
    """the drop height (cm) at which the peak utilisation reaches 1, from a ladder of heights hs and peak utils us
    (interpolated linearly against the impact speed sqrt(h)); (h, flag) flag '<' below the ladder, '>' above"""
    v = np.sqrt(np.asarray(hs, float)); us = np.asarray(us, float)
    if us[0] >= 1.0:
        h = (v[0] / us[0]) ** 2                                              # util ~ v through the origin
        return float(h), "<"
    for q in range(1, len(v)):
        if us[q] >= 1.0:
            t = (1.0 - us[q - 1]) / max(us[q] - us[q - 1], 1e-12)
            return float((v[q - 1] + t * (v[q] - v[q - 1])) ** 2), ""
    k = (us[-1] - us[-2]) / max(v[-1] - v[-2], 1e-12)
    vv = v[-1] + (1.0 - us[-1]) / k if k > 1e-9 else np.inf
    return float(min(vv * vv, 1e4)), ">"


# ---------------------------------------------------------------------------------------------------- helpers for the field
def scale_bumpers(model, s):
    """the bumper laws' forces times s (an impact-rate factor against the built 1.5: s = rate / 1.5); the seat after the
    last point (the dome bottomed) keeps its rigid stop. In place; returns the model"""
    for sp in model.springs:
        if sp["role"] != "bumper":
            continue
        for law in sp["laws"]:
            law.segs = [(d0, f0 * s, k if k >= F.K_STOP else k * s) for (d0, f0, k) in law.segs]
            if getattr(law, "stop_f", None) is not None:
                law.stop_f = law.stop_f * s
    return model


def dyn_case(model, case, h_cm, caps_list, dyn=None, **kw):
    """one drop of the case at h_cm: [(util, check, where, t) per capacity set], the run's stats"""
    D = dyn or Dyn(model, **kw)
    v = math.sqrt(2.0 * G * h_cm / 100.0)
    H = D.run(case["d"], v)
    out = [dyn_peak(model, H, c) for c in caps_list]
    st = {k: H[k] for k in ("n_iter", "n_fact", "unconverged", "t_end", "steps", "substeps")}
    st["ke_end"] = float(H["ke"][-1] / H["ke0"]); st["Fn_max"] = float(H["Fn"].max())
    # the force through the feet into the frame (Fn also holds the dome crowns' own contact ringing, a few grams each on the
    # stiff floor, which the bumper laws keep from the frame); as a deceleration of the whole drone, g
    st["Fb_max"] = float(np.max(H["Fb"]))
    st["decel_g"] = float(np.max(H["Fb"]) / (model.total_mass * G_MM))
    return out, st


def dyn_adaptive(model, case, caps, h0, tol=0.04, n_max=3, **kw):
    """the height at which this case's peak utilisation reaches 1 for one capacity set, by secant in sqrt(h) from h0
    (util ~ impact speed): (h_cm, runs [(h, util, check, where)])"""
    runs = []
    h = h0
    for q in range(n_max):
        [(u, chk, wh, _)], _ = dyn_case(model, case, h, [caps], **kw)
        runs.append((h, u, chk, wh))
        if abs(u - 1.0) < tol:
            break
        if len(runs) == 1:
            hn = h / max(u, 1e-3) ** 2
        else:
            (ha, ua), (hb, ub) = [(r[0], r[1]) for r in runs[-2:]]
            va, vb = math.sqrt(ha), math.sqrt(hb)
            vn = vb + (1.0 - ub) * (vb - va) / (ub - ua) if abs(ub - ua) > 1e-6 else vb / max(ub, 1e-3)
            hn = max(vn, 0.1) ** 2
        h = float(np.clip(hn, 0.35 * h, 2.8 * h))
    # the estimate from the two runs that bracket or are nearest 1
    pts = sorted(runs, key=lambda r: r[0])
    hs = [r[0] for r in pts]; us = [max(r[1], 1e-6) for r in pts]
    if len(pts) == 1:
        return pts[0][0] / us[0] ** 2, runs
    return ladder_height(hs, us)[0], runs


# ---------------------------------------------------------------------------------------------------- the picked model (v2)
def confirm_pass(model, caps, cases, hw, done, D=None, n_more=3, thresh=0.95, n_max=4, log=print):
    """the screen's height is a guess, and the order of the cases changes with height (a dome bottoms out, a slap grows), so
    every case is dropped again at the found worst height hw; any case not yet solved that reaches thresh there is solved too
    (the n_more highest). Returns (per-case [(name, u, check, where)], the added solved cases as run_v2 'cases' dicts). F"""
    D = D or Dyn(model, dt=0.05)
    us = []
    for c in cases:
        [(u, chk, wh, _)], _ = dyn_case(model, c, hw, [caps], dyn=D)
        us.append((c, round(u, 3), chk, wh[:60]))
    log(f"  confirm at {hw:.1f} cm: " + ", ".join(f"{c['name'][:22]} {u:.2f}" for c, u, _, _ in sorted(us, key=lambda x: -x[1])[:5]))
    more = [x for x in sorted(us, key=lambda x: -x[1]) if x[0]["name"] not in done and x[1] >= thresh][:n_more]
    added = []
    for c, u, _, _ in more:
        h0 = float(np.clip(hw / max(u, 0.05) ** 2, 4.0, 200.0))
        h, runs = dyn_adaptive(model, c, caps, h0, n_max=n_max, dt=0.05)
        last = min(runs, key=lambda r: abs(r[1] - 1.0))
        added.append(dict(case=c["name"], kind=c.get("kind_l"), h_cm=round(h, 1), check=last[2], where=last[3][:60],
                          runs=[(round(a, 1), round(b, 3), cc, w[:40]) for a, b, cc, w in runs], from_confirm=True))
        log(f"  dyn (confirm) {c['name'][:44]:44s} {h:6.1f} cm  {last[2]} {last[3][:30]} F")
    return [(c["name"], u, chk, wh) for c, u, chk, wh in us], added


def run_v2(model, dyn=True, caps_kw=None, log=print, n_top=3, n_max=4, confirm=True):
    """the landing model picked in duet/LANDING_MODEL.md (DEFAULT 4 Dec): a QS pass over the whole case set (flat, eight
    20 deg tilts, the one-node corners, one foot first at 30 deg) on the CAP_V2 capacities; then every case dropped once in
    the dynamic solve (Dyn: zeta 0.05, mu 0.6, crush returns 50 %, concrete) from one screen height (0.3 x the QS worst,
    8 to 40 cm), because the QS order does not find the slap (the tilt that slaps the head down is not the QS worst tilt);
    then the n_top cases with the highest peak utilisation solved to the height where it reaches 1 (secant in sqrt(h));
    then (confirm) every case dropped again at that worst height, and any unsolved case that reaches 0.95 there solved too,
    because the order of the cases changes with height. The drone's height is the lowest of those. Every number F."""
    kw = dict(CAP_V2, **(caps_kw or {}))
    caps = Caps(model, capset(**kw))
    rows = []
    for c in case_set(model):
        r = qs_first_failure(model, qs_path(model, c), caps)
        rows.append(dict(case=c["name"], kind=c.get("kind_l"), h_qs=round(r["h_cm"], 1), check=r["check"],
                         where=r["where"][:60], c=c))
    rows.sort(key=lambda x: x["h_qs"])
    wq = rows[0]
    log(f"  QS pass (v2 capacities): worst {wq['h_qs']} cm, {wq['case']} ({wq['check']} {wq['where'][:30]}) F")
    if dyn:
        hs = float(np.clip(0.3 * wq["h_qs"], 8.0, 40.0))
        D = Dyn(model, dt=0.05)
        for x in rows:
            [(u, chk, wh, _)], _ = dyn_case(model, x["c"], hs, [caps], dyn=D)
            x.update(u_screen=round(u, 3), screen_check=chk, screen_where=wh[:60])
        log(f"  dynamic screen at {hs:.1f} cm: " + ", ".join(f"{x['case'][:22]} {x['u_screen']:.2f}" for x in
                                                             sorted(rows, key=lambda x: -x["u_screen"])[:5]))
        pick = sorted(rows, key=lambda x: -x["u_screen"])[:n_top]
    else:
        pick = []
        for kind, n in (("flat", 1), ("tilt20", 2), ("one foot 30", 2), ("corner", 1)):
            pick += [x for x in rows if x["kind"] == kind][:n]
    out = []
    for x in pick:
        d = dict(case=x["case"], kind=x["kind"], h_qs=x["h_qs"], qs_check=x["check"], qs_where=x["where"])
        if dyn:
            h0 = float(np.clip(hs / max(x["u_screen"], 0.05) ** 2, 4.0, 200.0))
            h, runs = dyn_adaptive(model, x["c"], caps, h0, n_max=n_max, dt=0.05)
            last = min(runs, key=lambda r: abs(r[1] - 1.0))
            d.update(h_cm=round(h, 1), check=last[2], where=last[3][:60],
                     runs=[(round(a, 1), round(b, 3), cc, w[:40]) for a, b, cc, w in runs])
            log(f"  dyn {x['case'][:44]:44s} {h:6.1f} cm  {last[2]} {last[3][:30]}  (QS {x['h_qs']}) F")
        out.append(d)
    conf = None
    if dyn and confirm:
        hw = min(d["h_cm"] for d in out)
        conf, added = confirm_pass(model, caps, [x["c"] for x in rows], hw, {d["case"] for d in out}, D=D, n_max=n_max, log=log)
        for d in added:
            d["h_qs"] = next(x["h_qs"] for x in rows if x["case"] == d["case"])
        out += added
    key = "h_cm" if dyn else "h_qs"
    w = min(out, key=lambda d: d[key])

    def mn(k):
        return min((d[key] for d in out if d["kind"] == k), default=None)
    summary = dict(model="v2 dyn" if dyn else "v2 QS pass", worst_cm=w[key], worst_case=w["case"],
                   worst_fail=f"{w.get('check') or w.get('qs_check')}: {w.get('where') or w.get('qs_where')}",   # confirm rows carry no qs_*
                   flat_cm=mn("flat"), tilt20_min_cm=mn("tilt20"), corner_min_cm=mn("corner"),
                   one_foot30_min_cm=mn("one foot 30"), qs_screen_worst_cm=wq["h_qs"], qs_screen_case=wq["case"], tag="F")
    return dict(mass_g=round(float(model.total_mass), 1), caps=kw, summary=summary, cases=out,
                screen=[{k: v for k, v in x.items() if k != "c"} for x in rows], confirm=conf)
