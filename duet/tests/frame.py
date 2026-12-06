"""Duet frame solver: a 3D beam frame for the SPEC frame-model JSON (duet/SPEC.md section 2), and test T3 (static crash and
landing cases) and T5 (stiffness and vibration).

Elements
  member   12-DOF Euler-Bernoulli beam (round section: one I, J and G from the section, else J = 2I, G = E / 2.6 as the repo),
           rigid joints, or pinned ends (member "pinned": true | [bool_i, bool_j]: the end's bending released by static
           condensation; a member pinned at both ends also loses torsion at its i end, so it is a pure bar).
  spring   6-DOF spring between two nodes acting at their midpoint through rigid offsets (moment-consistent), local axes
           a (spring "axis", else i -> j, else +z), b, c. Translational law per local axis, odd in the deflection:
           axial: k_axial up to |f| = preload_N, then k_after (default k_axial) until |d| = stroke_mm, then a rigid stop
           (K_STOP); preload_N 0 = plain linear k_axial (a stroke still stops it). Lateral: k_lateral, with
           preload_lateral_N / k_after_lateral / stroke_lateral_mm the same way when given. Rotations: k_rot, linear.
  rigid    "rigid_bodies": a master node is added at the body's CG with its mass and inertia (I_gmm2 [Ixx, Iyy, Izz]; null =
  body     the repo's lumped convention m r0^2 on each axis, r0 = "rot_r_mm" (default 5)); the listed nodes are slaved to it
           (u_s = u_m + theta_m x r, theta_s = theta_m) by a transformation, so the body is exactly rigid.
  masses   lumped at nodes, each with the repo's small rotary inertia m r0^2 (tools/scout_cage_loads.py modes).

Static cases (T3), exactly tools/cage_loads.py / tools/scout_cage_loads.py:
  crash 35 g in 14 directions (6 axes, 8 diagonals): the drone moving along d settles on the face of the hull of its
  contact nodes that the ray from the CG along d leaves through; that face's nodes held along the face normal, 3-2-1 across
  it (cage_loads.supports); every mass pushes along d at 35 g; a contact node the surface would have to pull lifts off (one at
  a time, the most-pulled first, never below 3); directions landing on the same face are one case. Corner hits (the
  Scout's node_hits): 35 g on each hull node alone along CG -> node, held there in 3 directions, two far nodes stop the spin.
  Landing 6 g flat on the landing nodes; rough landing 6 g rolled / pitched 20 deg (4 cases, scout_cage_loads.rough_dirs);
  side landing 6 g on +-y (Scout v5's side_landing).
  case_set "repo_overseer": crash + flat landing (tools/cage_loads.py); "repo_scout": crash + corner hits + flat + rough +
  side (tools/scout_v5_shape.py frame_check); "full" (default, the Duet comparison): all of them.
Per case: member axial N (tension +), end shears and moments; Euler pinned-end buckling ratio = compression / (pi^2 E I / L^2)
node to node; socket pull-out (tension) / side / end moment against pi d L tau, sigma_b d L, sigma_b d L^2 / 6 (d the rod's
OD, L the socket depth; tau capacities.socket_shear_MPa 10, sigma_b socket_bearing_MPa 40: tools/scout_cage_loads.py);
rod / tube stress |N| / A + M c / I against the section's strength_MPa; cage deflection = the largest contact-node motion less
the smallest (scout_cage_loads); protected clearance consumed = the largest approach of a cage point (members sampled with
Hermite cubics) toward a protected part (a disc or a point on its node or body) over its initial gap; springs: force, travel,
stop force against capacities.decoupler_N (or the spring's capacity_N).
Modes (T5): free-free generalized eigenproblem with the lumped masses (as tools/scout_cage_loads.modes); per motor pod and
sensor: 1 N static deflection with the base body held and the first base-held mode in which it carries >= 25 % of the
kinetic energy (else its SDOF estimate sqrt(k / m)); the core body's first free-free mode with >= 25 % of the energy.
Units: mm, g, N, MPa, s. Masses in g with K in N/mm: omega^2 = eig * 1e3 (rad/s)^2... see modes().

Print layers (Model(layers=True), the default; Spark 3 Dec: printed plastic is weaker between layers than along them, "lets
make sure we account for that"): every printed body has a build direction b (its layer normal, drone axes) from its print
orientation (duet/tests/layers.py: the one the build records, else largest flat face down that fits the A1 mini). A printed
part's strength in a direction s at c = |s . b| is the quadratic split of the load into the part crossing the layers and the
part along them (Tsai-Hill for a transversely isotropic print): k(c) = sigma(s) / strength_xy = 1 / sqrt(c^2 / r^2 + 1 - c^2),
r = strength_z / strength_xy of the body's material (duet/lib/materials.py: PCTG 25.7 / 44 = 0.58, PCTG-CF the same, est; was 38 / 59 = 0.64).
Each socket capacity is scaled by k in the direction its printed wall is pulled (bearing_MPa already scales with strength_xy
in materials.py, so its across-layer value scales by the same ratio):
  pull-out   the collar carries the pull along the socket axis a: k(|a . b|) (on the epoxy bond too, conservative where the
             bond and not the wall governs);
  side       the side push v splits the collar across it (h = a x v) and stretches its ring along v: k(max(|v . b|, |h . b|));
  moment     the collar bends with tension along a, its bearing couple pushes along w = a x M and splits along M:
             k(max(|a . b|, |M . b|, |w . b|)).
A printed bar's stress (a merged node group's bar) is scaled by k(|axis . b|). Compression and the epoxy, carbon and spring
checks are unchanged. Model(layers=False), a body without a known orientation, or a material without strength_z keep k = 1
(the old in-plane numbers, reported beside the layer ones in T3 as worst_in_plane). T5 has no strength check and the frame
model holds printed bodies rigid, so the rule does not change it. Orientations come from `print_dirs` ({body or node name:
{"build_dir": [x, y, z], "material"}}), the frame data's own "print_dirs", or layers.print_dirs(assembly, frame) when the
model is given its assembly manifest (run_struct.py passes it); with none of these the rule is off (the baseline validation
and the synthetic tests build models without them, so they keep their old numbers).
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")          # small dense solves: threaded BLAS is ~100x slower here

import json, math
import numpy as np

G_ACC = 9.81e-3                     # N per g of mass per g of acceleration
K_STOP = 1.0e6                      # N/mm: a rigid stop / a rigid seat
K_RIGID_ISO = 1.0e5                 # N/mm: an isotropic seat below its preload (coordinator, 2 Dec)
K_ROT_RIGID = 1.0e8                 # N mm/rad: an isotropic seat's rotations
DEFAULT_CAP = dict(socket_shear_MPa=10.0, socket_bearing_MPa=40.0, node_MPa=40.0, decoupler_N=None)
CRASH_G, LAND_G, ROUGH_G, ROUGH_DEG = 35.0, 6.0, 6.0, 20.0
RES_TOL = 1e-6   # the solve's relative residual past which the model counts as a mechanism (after the equilibrated retry)
PRINTED_SECTIONS = ("pctg", "pctg_cf", "petg", "pla", "pla_foam", "tpu", "asa", "abs", "pa", "nylon")
LAYER_RULE = ("k(c) = 1 / sqrt(c^2 / r^2 + 1 - c^2), c = |s . b| (s the direction the printed wall is pulled, b the build "
              "direction), r = strength_z / strength_xy (materials.py); socket capacities x k: pull-out s = socket axis a; side "
              "s = the worse of v and a x v; moment s = the worst of a, M and a x M; printed bars x k(|axis . b|)")


def strength_ratio(material):
    """strength_z / strength_xy of a printed material (duet/lib/materials.py), None if unknown"""
    if not material:
        return None
    try:
        import sys
        root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        if root not in sys.path:
            sys.path.insert(0, root)
        from duet.lib import materials as MATS
    except Exception:                                                # noqa: BLE001
        return None
    m = MATS.MAT.get(str(material).strip().lower())
    if not m or not m.get("strength_xy") or not m.get("strength_z"):
        return None
    return float(m["strength_z"]) / float(m["strength_xy"])


def layer_factor(c, r):
    """strength at cosine c to the layer normal over strength_xy (module doc, print layers); r = strength_z / strength_xy"""
    c2 = np.clip(np.asarray(c, float), 0.0, 1.0) ** 2
    return 1.0 / np.sqrt(c2 / np.asarray(r, float) ** 2 + (1.0 - c2))


# ----------------------------------------------------------------------------------------------------------------- geometry
def crash_dirs():
    out = []
    for ax in range(3):
        for s in (1, -1):
            d = np.zeros(3); d[ax] = s; out.append(d)
    for sx in (1, -1):
        for sy in (1, -1):
            for sz in (1, -1):
                out.append(np.array([sx, sy, sz]) / np.sqrt(3))
    return out


def rough_dirs(deg=ROUGH_DEG):
    t = np.radians(deg)
    return [np.array([0, s * np.sin(t), -np.cos(t)]) for s in (1, -1)] + [np.array([s * np.sin(t), 0, -np.cos(t)]) for s in (1, -1)]


def contact(N, d, cg, tol=1.0):
    """tools/cage_loads.contact: the hull face the CG ray along d leaves through -> (indices into N, outward unit normal)"""
    from scipy.spatial import ConvexHull
    hull = ConvexHull(N); best = None
    for eq in hull.equations:
        n_, off = eq[:3], eq[3]; nd = n_ @ d
        if nd <= 1e-9:
            continue
        t = -(n_ @ cg + off) / nd
        if best is None or t < best[0] - 1e-9:
            best = (t, n_, off)
    t, n_, off = best
    touch = [int(i) for i in np.argsort(-(N @ n_)) if abs(N[i] @ n_ + off) < tol]
    assert len(touch) >= 3, touch
    return touch, n_ / np.linalg.norm(n_)


def supports(N, touch, d):
    """tools/cage_loads.supports: 3-2-1, every touching node held along d (N indexed by the touch ids)"""
    cons = [(i, np.asarray(d, float)) for i in touch]
    a, b = touch[0], touch[1]
    e = N[b] - N[a]; e = e - (e @ d) * d; e /= np.linalg.norm(e); f = np.cross(d, e)
    cons += [(a, e), (a, f), (b, f)]
    return cons


def single_supports(N, i0, far, d0):
    """tools/scout_cage_loads corner hit: one node held in 3 directions, two far nodes stop the spin"""
    j1, j2 = far
    e = np.cross(d0, [0, 0, 1.0]) if abs(d0[2]) < 0.9 else np.cross(d0, [1.0, 0, 0]); e /= np.linalg.norm(e); f = np.cross(d0, e)
    a1 = np.cross(d0, N[j1] - N[i0]); a1 /= np.linalg.norm(a1); a2 = np.cross(d0, N[j2] - N[i0]); a2 /= np.linalg.norm(a2)
    a3 = np.cross(a1, d0)
    return [(i0, d0), (i0, e), (i0, f), (j1, a1), (j2, a2), (j1, a3)]


def frame_axes(x):
    """the repo's member axes (tools/cage_loads.rotation): rows x, y, z"""
    x = x / np.linalg.norm(x)
    ref = np.array([0, 0, 1.0]) if abs(x[2]) < 0.9 else np.array([0, 1.0, 0])
    y = np.cross(ref, x); y /= np.linalg.norm(y); z = np.cross(x, y)
    return np.vstack([x, y, z])


def skew(r):
    return np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])


# ------------------------------------------------------------------------------------------------------------- the elements
def beam_k(E, A, I, J, Gm, L):
    """12 x 12 local stiffness, dofs ux uy uz rx ry rz at i then j (tools/cage_loads.beam_k)"""
    k = np.zeros((12, 12)); a = E * A / L; t = Gm * J / L
    b1, b2, b3, b4 = 12 * E * I / L ** 3, 6 * E * I / L ** 2, 4 * E * I / L, 2 * E * I / L
    k[0, 0] = k[6, 6] = a; k[0, 6] = k[6, 0] = -a
    k[3, 3] = k[9, 9] = t; k[3, 9] = k[9, 3] = -t
    for u, r, s in ((1, 5, 1.0), (2, 4, -1.0)):
        k[u, u] = k[u + 6, u + 6] = b1; k[u, u + 6] = k[u + 6, u] = -b1
        k[r, r] = k[r + 6, r + 6] = b3; k[r, r + 6] = k[r + 6, r] = b4
        k[u, r] = k[r, u] = s * b2; k[u, r + 6] = k[r + 6, u] = s * b2
        k[u + 6, r] = k[r, u + 6] = -s * b2; k[u + 6, r + 6] = k[r + 6, u + 6] = -s * b2
    return k


def condense(k, rel):
    """static condensation of the released local dofs (rows / cols zero after)"""
    if not rel:
        return k
    rel = sorted(rel); keep = [i for i in range(12) if i not in rel]
    kk, kr, rr = k[np.ix_(keep, keep)], k[np.ix_(keep, rel)], k[np.ix_(rel, rel)]
    out = np.zeros((12, 12)); out[np.ix_(keep, keep)] = kk - kr @ np.linalg.solve(rr, kr.T)
    return out

def end_k_theta(sock, pinned):
    """an end's bending spring (N mm / rad): None = rigid, 0 = pin (coordinator 2 Dec: TPU-sleeved soft sockets)"""
    if pinned:
        return 0.0
    if sock and sock.get("k_theta_Nmm_per_rad") is not None:
        return float(sock["k_theta_Nmm_per_rad"])
    return None


def k_factor_braced(EI_L, kth):
    """effective length factor of a braced member with rotational end springs: G = (EI / L) / k_theta per end (rigid: 0,
    pin: inf), the alignment chart's closed form (French 1975): K = (3 Ga Gb + 1.4 (Ga + Gb) + 0.64) / (3 Ga Gb + 2 (Ga + Gb) + 1.28);
    0.5 fixed-fixed, 1.0 pinned-pinned"""
    G = [0.0 if k is None else (1e12 if k <= 0 else EI_L / k) for k in kth]
    a, b = G
    if a > 1e11 and b > 1e11:
        return 1.0
    if a > 1e11 or b > 1e11:                                      # one end pinned: the limit of the formula
        g = b if a > 1e11 else a
        return (3 * g + 1.4) / (3 * g + 2.0)
    return (3 * a * b + 1.4 * (a + b) + 0.64) / (3 * a * b + 2 * (a + b) + 1.28)


def semi_rigid_k(kb, kth, tfree, kax, a_beam):
    """the 12 x 12 local stiffness of a beam with end springs: bending springs kth[e] (None rigid, 0 pin) about local y and z,
    torsion released where tfree[e] (only at i if both), series axial springs kax[e] (None rigid). The beam's end rotations
    become internal dofs tied to the node's by the springs and are condensed out. Returns (k, recovery, released): recovery
    (list of (local node dof, (n_int x 12) map)) gives the beam's own end rotation from the node dofs, so the joint's
    rotation is node - beam."""
    k = kb.copy()
    ka = [x for x in kax if x]
    if ka:                                                         # series axial springs: a_eff = 1 / (1 / a + sum 1 / k)
        a_eff = 1.0 / (1.0 / a_beam + sum(1.0 / float(x) for x in ka))
        for (p, q), s in (((0, 0), 1), ((6, 6), 1), ((0, 6), -1), ((6, 0), -1)):
            k[p, q] = s * a_eff
    springs = []                                                   # (local node dof, spring k)
    if tfree[0] or tfree[1]:
        springs.append((3 if tfree[0] else 9, 0.0))
    for e, base in ((0, 0), (1, 6)):
        if kth[e] is not None:
            springs += [(base + 4, kth[e]), (base + 5, kth[e])]
    if not springs:
        return k, [], []
    n_int = len(springs); nt = 12 + n_int
    Kf = np.zeros((nt, nt)); Kf[:12, :12] = k
    for c, (d, ks) in enumerate(springs):                          # move the beam's coupling on dof d to the internal dof 12 + c
        q = 12 + c
        Kf[q, :] = Kf[d, :]; Kf[:, q] = Kf[:, d]; Kf[q, q] = k[d, d]
        Kf[d, :] = 0.0; Kf[:, d] = 0.0
    for c, (d, ks) in enumerate(springs):
        q = 12 + c
        Kf[d, q] = Kf[q, d] = 0.0
    for c, (d, ks) in enumerate(springs):                          # node dof <-> internal dof spring
        q = 12 + c
        Kf[d, d] += ks; Kf[q, q] += ks; Kf[d, q] -= ks; Kf[q, d] -= ks
    ii = list(range(12, nt)); ee = list(range(12))
    Kii = Kf[np.ix_(ii, ii)] + np.eye(n_int) * 1e-9 * max(1.0, np.abs(Kf).max())
    Kie = Kf[np.ix_(ii, ee)]
    rec = -np.linalg.solve(Kii, Kie)
    kc = Kf[np.ix_(ee, ee)] + Kf[np.ix_(ee, ii)] @ rec
    released = [d for d, ks in springs if ks == 0.0]
    return 0.5 * (kc + kc.T), [(d, rec[c]) for c, (d, ks) in enumerate(springs)], released


class Law:
    """an odd piecewise-linear force-deflection law for one translational spring axis.
    segments: list of (d0, f0, k) for d >= d0 (d >= 0 side), ascending; f(d) = f0 + k (d - d0) in that segment"""

    def __init__(self, k0, preload=0.0, k1=None, stroke=None):
        segs = []
        if preload and preload > 0:
            d1 = preload / k0; segs.append((0.0, 0.0, k0)); k1 = k0 if k1 is None else k1
            segs.append((d1, preload, k1)); last = (d1, preload, k1)
        else:
            k1 = k0; segs.append((0.0, 0.0, k0)); last = segs[0]
        self.stop_f = None
        if stroke is not None and stroke > 0:
            ds = max(stroke, last[0]); fs = last[1] + last[2] * (ds - last[0])
            segs.append((ds, fs, K_STOP)); self.stop_d, self.stop_f = ds, fs
        self.segs = segs

    def seg_of(self, d):
        """the segment of |d|; a deflection within 1e-6 (relative) below a segment start counts in it: the solve's precision
        next to a stop (K_STOP) is ~1e-7 mm, and a state iteration must not flip on that noise"""
        a = abs(d); s = 0
        for i, (d0, f0, k) in enumerate(self.segs):
            if a >= d0 - 1e-6 * max(1.0, d0):
                s = i
        return s

    def tangent(self, s, sign):
        """(k, offset) with f = k d + offset in segment s on the side sign"""
        d0, f0, k = self.segs[s]
        return k, sign * (f0 - k * d0)

    def force(self, d):
        s = self.seg_of(d); k, off = self.tangent(s, 1.0 if d >= 0 else -1.0)
        return k * d + off

    def bounds(self, s):
        """deflection range |d| of segment s"""
        lo = self.segs[s][0]; hi = self.segs[s + 1][0] if s + 1 < len(self.segs) else np.inf
        return lo, hi



class CurveLaw(Law):
    """a law from points [(d, f), ...] ascending from (0, 0); the last point is the stop (the gyroid crush domes)"""

    def __init__(self, pts):
        pts = [(float(a), float(b)) for a, b in pts]
        if pts[0] != (0.0, 0.0):
            pts = [(0.0, 0.0)] + pts
        segs = []
        for (d0, f0), (d1, f1) in zip(pts[:-1], pts[1:]):
            segs.append((d0, f0, (f1 - f0) / (d1 - d0)))
        ds, fs = pts[-1]
        segs.append((ds, fs, K_STOP)); self.stop_d, self.stop_f = ds, fs
        self.segs = segs


def spring_D(s, st):
    """a spring's 6 x 6 global stiffness on [du, dtheta] at its midpoint and its offset force for state st"""
    D = np.zeros((6, 6)); off = np.zeros(6)
    if s["iso"]:
        law = s["laws"][0]
        seg, n, kp = st if st is not None else (0, (0.0, 0.0, 1.0), law.segs[0][2])
        n = np.asarray(n, float); k, o = law.tangent(seg, 1.0)
        P = np.outer(n, n); D[:3, :3] = k * P + kp * (np.eye(3) - P); off[:3] = o * n
        D[3:, 3:] = np.eye(3) * s["kr"]
        return D, off
    st = st or [(0, 1.0)] * 3
    Dl = np.zeros(6); ol = np.zeros(6)
    for a in range(3):
        seg, sign = st[a]; k, o = s["laws"][a].tangent(seg, sign); Dl[a] = k; ol[a] = o
    Dl[3:] = s["kr"]
    Rb = np.zeros((6, 6)); Rb[:3, :3] = s["R"]; Rb[3:, 3:] = s["R"]
    return Rb.T @ np.diag(Dl) @ Rb, Rb.T @ ol


def spring_local(s, d):
    """translational deflection in the spring's own axes (iso: [|d|, 0, 0])"""
    if s["iso"]:
        return np.array([np.linalg.norm(d[:3]), 0.0, 0.0])
    return s["R"] @ d[:3]


# ------------------------------------------------------------------------------------------------------------- the model
class Model:
    def __init__(self, data, layers=True, print_dirs=None, assembly=None):
        """layers: the print-layer rule (module doc); print_dirs / assembly: where the build directions come from"""
        if isinstance(data, str):
            data = json.load(open(data))
        self.data = data
        self.name = data.get("name", "frame")
        self.r0 = float(data.get("rot_r_mm", 5.0))
        X = [np.asarray(p, float) for p in data["nodes"]]
        self.n_nodes = len(X)
        self.node_names = list(data.get("node_names") or [str(i) for i in range(len(X))])
        self.sections = data["sections"]
        self.cap = dict(DEFAULT_CAP); self.cap.update(data.get("capacities") or {})
        # rigid bodies: a master node per body at its CG
        self.bodies = []
        slave = {}
        for b in data.get("rigid_bodies") or []:
            m = len(X); X.append(np.asarray(b["cg"], float))
            I = b.get("I_gmm2")
            I = [b["mass_g"] * self.r0 ** 2] * 3 if I is None else list(I)
            self.bodies.append(dict(name=b["name"], master=m, mass=float(b["mass_g"]), I=np.asarray(I, float),
                                    nodes=[int(i) for i in b["nodes"]]))
            self.node_names.append(f"body:{b['name']}")
            for i in b["nodes"]:
                assert int(i) not in slave, f"node {i} slaved to two bodies"
                slave[int(i)] = m
        self.X = np.array(X); self.n = len(self.X); self.slave = slave
        self.body_by_name = {b["name"]: b for b in self.bodies}
        # lumped masses
        self.mass = np.zeros(self.n)
        for m in data.get("masses") or []:
            self.mass[int(m["node"])] += float(m["mass_g"])
        self.total_mass = float(self.mass.sum() + sum(b["mass"] for b in self.bodies))
        # members
        self.members = []
        for k, m in enumerate(data["members"]):
            sec = self.sections[m["section"]]
            i, j = int(m["i"]), int(m["j"])
            L = float(np.linalg.norm(self.X[j] - self.X[i])); R = frame_axes(self.X[j] - self.X[i])
            E, A, I = float(sec["E"]), float(sec["A"]), float(sec["I"])
            J = float(sec.get("J") or 2 * I); Gm = float(sec.get("G") or E / 2.6)
            pin = m.get("pinned", False); pin = [bool(pin), bool(pin)] if not isinstance(pin, (list, tuple)) else [bool(x) for x in pin]
            socks = [m.get("socket_i"), m.get("socket_j")]
            kth = [end_k_theta(socks[e], pin[e]) for e in range(2)]
            tfree = [bool((socks[e] or {}).get("torsion_free")) or pin[e] for e in range(2)]
            kax = [(socks[e] or {}).get("axial_k_N_per_mm") for e in range(2)]
            kl, rcov, rel = semi_rigid_k(beam_k(E, A, I, J, Gm, L), kth, tfree, kax, E * A / L)
            Kf = k_factor_braced(E * I / L, kth)
            T = np.zeros((12, 12))
            for b in range(4):
                T[3 * b:3 * b + 3, 3 * b:3 * b + 3] = R
            dout = float(sec.get("d_out") or 2 * math.sqrt(A / math.pi))
            din = float(sec.get("d_in") or 0.0)
            c = dout / 2
            self.members.append(dict(k=k, i=i, j=j, name=m.get("name", f"m{k}"), role=m.get("role", "cage"), section=m["section"],
                                     L=L, R=R, T=T, kl=kl, rel=rel, E=E, A=A, I=I, c=c, dout=dout, din=din,
                                     Pcr=math.pi ** 2 * E * I / L ** 2, K_chart=Kf, Pcr_chart=math.pi ** 2 * E * I / (Kf * L) ** 2,
                                     k_theta=kth, rcov=rcov,
                                     strength=float(sec.get("strength_MPa") or 1000.0),
                                     sock=[m.get("socket_i"), m.get("socket_j")], material=sec.get("material", "carbon")))
        # springs
        self.springs = []; self.springs_raw = list(data.get("springs") or [])
        for k, s in enumerate(data.get("springs") or []):
            i, j = int(s["i"]), int(s["j"]); xi, xj = self.X[i], self.X[j]
            iso = bool(s.get("isotropic", False))
            ax = s.get("axis")
            if ax is None:
                ax = xj - xi if np.linalg.norm(xj - xi) > 1e-6 else np.array([0, 0, 1.0])
            ax = np.asarray(ax, float); ax = ax / np.linalg.norm(ax)
            ref = np.array([0, 0, 1.0]) if abs(ax[2]) < 0.9 else np.array([0, 1.0, 0])
            b_ = np.cross(ref, ax); b_ /= np.linalg.norm(b_); c_ = np.cross(ax, b_); R = np.vstack([ax, b_, c_])
            mid = 0.5 * (xi + xj)
            B = np.zeros((6, 12))                                  # [du at mid (3), dtheta (3)] global = B [ui ti uj tj]
            B[0:3, 0:3] = -np.eye(3); B[0:3, 3:6] = skew(mid - xi)
            B[0:3, 6:9] = np.eye(3); B[0:3, 9:12] = -skew(mid - xj)
            B[3:6, 3:6] = -np.eye(3); B[3:6, 9:12] = np.eye(3)
            if iso:                                                # 3-DOF translational, any direction (the pack's crash seat)
                k0 = float(s.get("k_rigid", K_RIGID_ISO))
                laws = [CurveLaw(s["curve"]) if s.get("curve") else Law(k0, s.get("preload_N", 0.0) or 0.0, s.get("k_after"), s.get("stroke_mm"))]
                kr = float(s.get("k_rot", K_ROT_RIGID))
            else:
                ka = float(s.get("k_axial", 0.0)); kl_ = float(s.get("k_lateral", ka)); kr = float(s.get("k_rot", 0.0))
                laws = [Law(ka, s.get("preload_N", 0.0) or 0.0, s.get("k_after"), s.get("stroke_mm")),
                        Law(kl_, s.get("preload_lateral_N", 0.0) or 0.0, s.get("k_after_lateral"), s.get("stroke_lateral_mm")),
                        Law(kl_, s.get("preload_lateral_N", 0.0) or 0.0, s.get("k_after_lateral"), s.get("stroke_lateral_mm"))]
            cap = s.get("capacity_N", self.cap.get("decoupler_N"))
            self.springs.append(dict(k=k, i=i, j=j, name=s.get("name") or s.get("note") or f"spring {k}", role=s.get("role", "spring"),
                                     B=B, R=R, iso=iso, laws=laws, kr=kr, cap=cap, data=s))
        # the reduced dof map
        self._build_T()
        self.contact_nodes = [int(i) for i in data.get("contact_nodes") or []]
        # where each contact node's outer surface sits (a crush dome's crown, mm offsets in contact_nodes order): the touching
        # face of a crash is found on these points, the loads still go in at the nodes. No offsets: the node centres (as before)
        reach = data.get("contact_reach")
        self.contact_X = self.X[self.contact_nodes] + (np.asarray(reach, float) if reach else 0.0)
        self.landing_nodes = [int(i) for i in data.get("landing_nodes") or []]
        self.protected = data.get("protected") or []
        self.sensors = data.get("sensors") or []
        self.pods = data.get("pods") or []
        self.cg = (self.X.T @ self.mass + sum(b["mass"] * self.X[b["master"]] for b in self.bodies)) / self.total_mass
        self._precompute()
        self._setup_layers(layers, print_dirs, assembly)

    def _setup_layers(self, layers, print_dirs, assembly):
        """per member end its socket axis a (into the rod), the build direction b of the printed body holding the socket and
        the body's strength ratio r = strength_z / strength_xy; per printed-bar member the same for its bar (k = 1 where unknown)"""
        nm = len(self.members)
        self.v_R = np.array([m["R"] for m in self.members]) if nm else np.zeros((0, 3, 3))
        self.layer_a = np.zeros((nm, 2, 3)); self.layer_b = np.zeros((nm, 2, 3)); self.layer_r = np.ones((nm, 2))
        self.layer_body = [[None, None] for _ in range(nm)]
        self.bar_b = np.zeros((nm, 3)); self.bar_r = np.ones(nm)
        for k, m in enumerate(self.members):
            self.layer_a[k, 0] = m["R"][0]; self.layer_a[k, 1] = -m["R"][0]
        self.layers_on = False; self.print_dirs = None
        if not layers:
            self.layer_note = "off (Model(layers=False)): every socket at its in-plane capacity"; return
        src = "given"
        if print_dirs is None and self.data.get("print_dirs"):
            print_dirs, src = self.data["print_dirs"], "the frame data's print_dirs"
        if print_dirs is None and assembly:
            try:
                import layers as LY                                # duet/tests/layers.py (trimesh, the assembly's meshes)
                print_dirs, src = LY.print_dirs(assembly, self.data), f"layers.print_dirs({os.path.basename(assembly)})"
            except Exception as e:                                 # noqa: BLE001  (no meshes, no trimesh: the rule is off, said so)
                self.layer_note = f"off: print orientations failed ({type(e).__name__}: {str(e)[:160]}): every socket in-plane"; return
        if not print_dirs:
            self.layer_note = "off: no print orientations (pass print_dirs or the assembly): every socket at its in-plane capacity"; return
        self.print_dirs = print_dirs
        missing = set(); unknown_mat = set()

        def lookup(key):
            pd = print_dirs.get(key)
            if not pd or pd.get("build_dir") is None:
                missing.add(key); return None, 1.0, None
            b = np.asarray(pd["build_dir"], float); b = b / np.linalg.norm(b)
            r = strength_ratio(pd.get("material"))
            if r is None:
                unknown_mat.add(str(pd.get("material"))); r = 1.0
            return b, r, pd.get("part") or key
        for k, m in enumerate(self.members):
            for e, node in ((0, self.data["members"][k]["i"]), (1, self.data["members"][k]["j"])):
                sk = m["sock"][e]
                if not sk:
                    continue
                key = sk.get("printed_body") or self.node_names[int(node)]
                b, r, part = lookup(key)
                if b is not None:
                    self.layer_b[k, e] = b; self.layer_r[k, e] = r; self.layer_body[k][e] = part
            if str(m["material"]).lower() in PRINTED_SECTIONS:     # a printed bar: its group's print (either end's node)
                for node in (self.data["members"][k]["i"], self.data["members"][k]["j"]):
                    b, r, part = lookup(self.node_names[int(node)])
                    if b is not None:
                        self.bar_b[k] = b; self.bar_r[k] = r; break
        self.k_pull = layer_factor(np.abs(np.einsum("kei,kei->ke", self.layer_a, self.layer_b)), self.layer_r)
        self.k_bar = layer_factor(np.abs(np.einsum("ki,ki->k", self.v_R[:, 0] if nm else np.zeros((0, 3)), self.bar_b)), self.bar_r)
        self.layers_on = True
        self.layer_note = (f"on ({src}); bodies without an orientation (in-plane): {sorted(missing)}" if missing else f"on ({src})") + \
                          (f"; materials without strength_z (in-plane): {sorted(unknown_mat)}" if unknown_mat else "")


    def _precompute(self):
        """vector data for the checks: member capacities, the cage sampling map H (u -> displacement of sample points along
        every cage member, Hermite cubics on the beam side of any end springs) and each protected part's approach map"""
        nm = len(self.members); inf = np.inf
        self.v_Pcr = np.array([m["Pcr"] for m in self.members]); self.v_A = np.array([m["A"] for m in self.members])
        self.v_Z = np.array([m["I"] / m["c"] for m in self.members]); self.v_str = np.array([m["strength"] for m in self.members])
        tau, sb = self.cap["socket_shear_MPa"], self.cap["socket_bearing_MPa"]
        cp = np.full((nm, 2), inf); cs = np.full((nm, 2), inf); cm = np.full((nm, 2), inf)
        for k, m in enumerate(self.members):
            for e in range(2):
                sk = m["sock"][e]
                if sk:
                    L = float(sk["depth_mm"]); d = m["dout"]
                    b = float(sk.get("bearing_MPa") or sb)          # the socket's own print material (materials.py), else the frame's
                    cp[k, e] = math.pi * d * L * tau; cs[k, e] = b * d * L; cm[k, e] = b * d * L * L / 6.0
        self.v_cap_pull, self.v_cap_side, self.v_cap_mom = cp, cs, cm
        rows, P = [], []
        nd = 6 * self.n
        for m in self.members:
            if m["role"] != "cage":
                continue
            xi, xj = self.X[m["i"]], self.X[m["j"]]; R = m["R"]; L = m["L"]
            Bm = np.eye(12)
            for d, r in m["rcov"]:
                Bm[d] = r
            G = np.zeros((12, nd)); G[:6, 6 * m["i"]:6 * m["i"] + 6] = np.eye(6); G[6:, 6 * m["j"]:6 * m["j"] + 6] = np.eye(6)
            G = Bm @ m["T"] @ G
            for s in np.linspace(0, 1, 5):
                h1, h2, h3, h4 = 1 - 3 * s * s + 2 * s ** 3, L * (s - 2 * s * s + s ** 3), 3 * s * s - 2 * s ** 3, L * (-s * s + s ** 3)
                Ns = np.zeros((3, 12))
                Ns[0, 0], Ns[0, 6] = 1 - s, s
                if m["rel"]:
                    Ns[1, 1], Ns[1, 7], Ns[2, 2], Ns[2, 8] = 1 - s, s, 1 - s, s
                else:
                    Ns[1, 1], Ns[1, 5], Ns[1, 7], Ns[1, 11] = h1, h2, h3, h4
                    Ns[2, 2], Ns[2, 4], Ns[2, 8], Ns[2, 10] = h1, -h2, h3, -h4
                rows.append(R.T @ Ns @ G); P.append(xi + s * (xj - xi))
        self.H = np.vstack(rows) if rows else np.zeros((0, nd)); self.H_pts = np.array(P) if P else np.zeros((0, 3))
        self.prot_maps = []
        for p in self.protected:
            if len(self.H_pts) == 0:
                self.prot_maps.append(None); continue
            ref, closest = protected_geom(self, p)
            Q = np.array([closest(x) for x in self.H_pts]); vec = Q - self.H_pts; dist = np.linalg.norm(vec, axis=1)
            nrm = vec / np.maximum(dist, 1e-9)[:, None]
            cl = float(p.get("clearance_mm", 10.0))
            gap = dist if p.get("disc") else dist - (dist.min() - cl)
            band = np.where(gap <= max(3.0 * cl, gap.min() + 1e-6))[0]
            A = np.zeros((len(band), nd))
            for r_, b in enumerate(band):
                Hb = self.H[3 * b:3 * b + 3]
                Up = np.zeros((3, nd)); Up[:, 6 * ref:6 * ref + 3] = np.eye(3); Up[:, 6 * ref + 3:6 * ref + 6] = -skew(Q[b] - self.X[ref])
                A[r_] = nrm[b] @ (Hb - Up)
            self.prot_maps.append(dict(A=A, gap=np.maximum(gap[band], 1e-3)))

    # ---- dof bookkeeping
    def _build_T(self):
        n = self.n; free = [i for i in range(n) if i not in self.slave]
        col = {}
        for i in free:
            col[i] = len(col) * 6
        self.nr = 6 * len(free); self.col = col
        T = np.zeros((6 * n, self.nr))
        for i in range(n):
            if i in self.slave:
                m = self.slave[i]; c = col[m]; r = self.X[i] - self.X[m]
                T[6 * i:6 * i + 3, c:c + 3] = np.eye(3); T[6 * i:6 * i + 3, c + 3:c + 6] = -skew(r)
                T[6 * i + 3:6 * i + 6, c + 3:c + 6] = np.eye(3)
            else:
                c = col[i]; T[6 * i:6 * i + 6, c:c + 6] = np.eye(6)
        self.T = T

    def idx(self, i):
        return np.r_[6 * i:6 * i + 6]

    # ---- assembly
    def assemble(self, buckled=None, spring_state=None):
        """K (full dofs) and the offset force vector (internal forces at zero displacement: plateaus, preloads)"""
        nd = 6 * self.n; K = np.zeros((nd, nd)); F0 = np.zeros(nd)
        buckled = buckled or {}
        for m in self.members:
            kl = m["kl"]
            if m["k"] in buckled:
                kl = kl.copy(); a = kl[0, 0]
                kl[0, 0] -= a * (1 - 1e-6); kl[6, 6] -= a * (1 - 1e-6); kl[0, 6] += a * (1 - 1e-6); kl[6, 0] += a * (1 - 1e-6)
                P = buckled[m["k"]]                                # the plateau compression (N, > 0)
                f = np.zeros(12); f[0] = P; f[6] = -P                # end forces of a member at N = -P
                ix = np.r_[self.idx(m["i"]), self.idx(m["j"])]; F0[ix] += m["T"].T @ f
            kg = m["T"].T @ kl @ m["T"]; ix = np.r_[self.idx(m["i"]), self.idx(m["j"])]
            K[np.ix_(ix, ix)] += kg
        for s in self.springs:
            D, off = spring_D(s, (spring_state or {}).get(s["k"]))
            ix = np.r_[self.idx(s["i"]), self.idx(s["j"])]
            K[np.ix_(ix, ix)] += s["B"].T @ D @ s["B"]; F0[ix] += s["B"].T @ off
        return K, F0

    def reduce(self, K):
        Kr = self.T.T @ K @ self.T
        d = np.diag(Kr).copy(); mx = d.max()
        rot = (np.arange(len(d)) % 6) >= 3                        # rotations of pin-jointed nodes: no stiffness, no load. A
        weak = np.where((rot & (d < 1e-9 * mx)) | (d < 1e-15 * mx))[0]   # translation only when it truly has none: a soft spring
        # (the step-25 domes start at 0.57 N/mm) is not a free rotation, and the penalty would tie its node to the ground
        Kr[weak, weak] += 1e-6 * mx
        return Kr

    def mass_matrix(self):
        nd = 6 * self.n; M = np.zeros(nd)
        for i in range(self.n):
            m = max(self.mass[i], 1e-3); M[6 * i:6 * i + 3] = m; M[6 * i + 3:6 * i + 6] = m * self.r0 ** 2
        Mf = np.diag(M)
        for b in self.bodies:
            i = b["master"]; Mf[6 * i:6 * i + 3, 6 * i:6 * i + 3] = np.eye(3) * max(b["mass"], 1e-3)
            Mf[6 * i + 3:6 * i + 6, 6 * i + 3:6 * i + 6] = np.diag(b["I"])
        for i in self.slave:                                        # a slaved node keeps its own lumped mass (rotary part too)
            pass
        return self.T.T @ Mf @ self.T

    def load_vector(self, accel_g, d):
        """the inertial load of every mass pushing along d at accel_g (full dofs)"""
        F = np.zeros(6 * self.n); d = np.asarray(d, float)
        for i in range(self.n):
            if self.mass[i]:
                F[6 * i:6 * i + 3] += self.mass[i] * G_ACC * accel_g * d
        for b in self.bodies:
            F[6 * b["master"]:6 * b["master"] + 3] += b["mass"] * G_ACC * accel_g * d
        return F

    # ---- linear solve with point constraints
    def solve(self, F, cons, K=None, F0=None, rhs_list=None):
        """K u = F - F0 with constraints [(node, unit dir)] (translations held). Returns u (full, (n, 6)), reactions per
        constraint (the surface's force on the node along the constraint direction, cage_loads sign)."""
        if K is None:
            K, F0 = self.assemble()
        Kr = self.reduce(K); nr = self.nr; m_ = len(cons)
        C = np.zeros((m_, 6 * self.n))
        for r, c in enumerate(cons):
            i, d = c[0], c[1]; o = 3 if len(c) > 2 and c[2] == "r" else 0      # (node, dir) holds a translation, (node, dir, "r") a rotation
            C[r, 6 * i + o:6 * i + o + 3] = d
        Cr = C @ self.T
        KKT = np.zeros((nr + m_, nr + m_)); KKT[:nr, :nr] = Kr; KKT[:nr, nr:] = Cr.T; KKT[nr:, :nr] = Cr
        Fs = [F] if rhs_list is None else rhs_list
        rhs = np.zeros((nr + m_, len(Fs)))
        for c, f in enumerate(Fs):
            rhs[:nr, c] = self.T.T @ (f - (F0 if F0 is not None else 0.0))
        sol = np.linalg.solve(KKT, rhs)
        res = np.linalg.norm(KKT @ sol - rhs) / max(np.linalg.norm(rhs), 1e-9)
        if res > RES_TOL and np.all(np.isfinite(sol)):   # a soft bumper plateau (0.5 N/mm beside 1e9 joints) only: the same system
            dk = np.abs(np.diag(Kr)); s = np.ones(nr + m_)                    # equilibrated (Jacobi scaling, constraint rows to unit
            s[:nr] = 1.0 / np.sqrt(np.maximum(dk, 1e-12 * max(dk.max(), 1e-30)))   # norm), then iterative refinement
            rn = np.linalg.norm(Cr * s[:nr], axis=1); s[nr:] = 1.0 / np.maximum(rn, 1e-30)
            A_ = KKT * s[:, None] * s[None, :]
            sol = s[:, None] * np.linalg.solve(A_, s[:, None] * rhs)
            for _ in range(3):
                res = np.linalg.norm(KKT @ sol - rhs) / max(np.linalg.norm(rhs), 1e-9)
                if res <= RES_TOL or not np.all(np.isfinite(sol)):
                    break
                sol = sol + s[:, None] * np.linalg.solve(A_, s[:, None] * (rhs - KKT @ sol))
            res = np.linalg.norm(KKT @ sol - rhs) / max(np.linalg.norm(rhs), 1e-9)
        if res > RES_TOL or not np.all(np.isfinite(sol)):
            raise RuntimeError(f"frame solve residual {res:.2e}: a mechanism or an ill-conditioned model")
        out = []
        for c in range(len(Fs)):
            u = self.T @ sol[:nr, c]; lam = sol[nr:, c]
            out.append((u.reshape(self.n, 6), -lam))
        return out[0] if rhs_list is None else out

    # ---- member and spring results
    def member_forces(self, u, buckled=None):
        """per member: N (tension +), end shear and moment magnitudes and vectors (tools/cage_loads.Frame.solve)"""
        uf = u.reshape(-1); out = []
        for m in self.members:
            ix = np.r_[self.idx(m["i"]), self.idx(m["j"])]
            kl = m["kl"]
            f = kl @ (m["T"] @ uf[ix])
            if buckled and m["k"] in buckled:
                ua = (m["T"] @ uf[ix]); a = kl[0, 0] * 1e-6
                f[0] = buckled[m["k"]] + a * (ua[0] - ua[6]); f[6] = -f[0]
            out.append(f)
        return np.array(out)

    def spring_defl(self, u):
        """per spring: the relative motion at its midpoint, global [du (3), dtheta (3)]"""
        uf = u.reshape(-1); out = []
        for s in self.springs:
            ix = np.r_[self.idx(s["i"]), self.idx(s["j"])]; out.append(s["B"] @ uf[ix])
        return np.array(out).reshape(-1, 6)


# -------------------------------------------------------------------------------------------------------------- checks
def end_checks(model, f):
    """per member arrays: N, |V_i|, |V_j|, |M_i|, |M_j|, euler ratio, socket utilisations, stress utilisation"""
    N = f[:, 6]; Vi = np.hypot(f[:, 1], f[:, 2]); Vj = np.hypot(f[:, 7], f[:, 8])
    Mi = np.hypot(f[:, 4], f[:, 5]); Mj = np.hypot(f[:, 10], f[:, 11])
    return N, Vi, Vj, Mi, Mj


def end_vectors(model, f):
    """per member end the shear and the bending moment as global vectors (n_members, 2, 3) each (torsion left out)"""
    z = np.zeros(len(f))
    V = np.stack([np.stack([z, f[:, 1], f[:, 2]], 1), np.stack([z, f[:, 7], f[:, 8]], 1)], 1)
    M = np.stack([np.stack([z, f[:, 4], f[:, 5]], 1), np.stack([z, f[:, 10], f[:, 11]], 1)], 1)
    R = model.v_R                                                  # rows: the member's local axes in global
    return np.einsum("kij,kei->kej", R, V), np.einsum("kij,kei->kej", R, M)


def layer_ks(model, f, B=None, Rr=None):
    """per member end the print-layer factors (pull, side, moment), each (n_members, 2); B (n, 2, 3) / Rr (n, 2) override the
    model's build directions and strength ratios (layers.py tries other orientations with them)"""
    B = model.layer_b if B is None else B; Rr = model.layer_r if Rr is None else Rr
    A = model.layer_a
    Vg, Mg = end_vectors(model, f)

    def unit(X):
        n = np.linalg.norm(X, axis=-1, keepdims=True)
        return np.where(n > 1e-12, X / np.maximum(n, 1e-30), 0.0)
    v = unit(Vg); h = np.cross(A, v); mh = unit(Mg); w = np.cross(A, mh)
    dot = lambda X: np.abs(np.einsum("kei,kei->ke", X, B))
    ca = dot(A)
    kp = layer_factor(ca, Rr)
    ks = layer_factor(np.maximum(dot(v), dot(h)), Rr)
    km = layer_factor(np.maximum(ca, np.maximum(dot(mh), dot(w))), Rr)
    return kp, ks, km


def socket_utils(model, f, layers=None, B=None, Rr=None):
    """per member end the socket utilisations (pull, side, moment), each (n_members, 2), with the print-layer rule when
    layers (default: the model's own setting)"""
    N, Vi, Vj, Mi, Mj = end_checks(model, f)
    pull = np.maximum(0.0, N)[:, None] / model.v_cap_pull
    side = np.stack([Vi, Vj], 1) / model.v_cap_side
    mom = np.stack([Mi, Mj], 1) / model.v_cap_mom
    use = model.layers_on if layers is None else (layers and model.layers_on)
    if use or B is not None:
        kp, ks, km = layer_ks(model, f, B, Rr)
        pull, side, mom = pull / kp, side / ks, mom / km
    return pull, side, mom


def member_utils(model, f, layers=None):
    """utilisation arrays (n_members, 8): euler, pull_i, pull_j, side_i, side_j, mom_i, mom_j, stress; layers: the print-layer
    rule (default: the model's own setting; False = the in-plane numbers)"""
    N, Vi, Vj, Mi, Mj = end_checks(model, f)
    U = np.zeros((len(model.members), 8))
    U[:, 0] = np.maximum(0.0, -N) / model.v_Pcr
    pull, side, mom = socket_utils(model, f, layers)
    U[:, 1:3] = pull; U[:, 3:5] = side; U[:, 5:7] = mom
    U[:, 7] = (np.abs(N) / model.v_A + np.maximum(Mi, Mj) / model.v_Z) / model.v_str
    if model.layers_on and (layers is None or layers):
        U[:, 7] /= model.k_bar
    return U


UTIL_NAMES = ["euler", "pullout_i", "pullout_j", "side_i", "side_j", "moment_i", "moment_j", "stress"]


def local_u(m, u):
    uf = u.reshape(-1, 6); return m["T"] @ np.r_[uf[m["i"]], uf[m["j"]]]


def beam_side_local(m, u):
    """the member's local end dofs on the beam's side of its end springs (= the node's where the joint is rigid)"""
    ue = local_u(m, u); ub = ue.copy()
    for d, r in m["rcov"]:
        ub[d] = r @ ue
    return ub


def joint_rotations(m, u):
    """(i, j) bending rotation taken by each end's spring (rad): |node - beam| about local y and z"""
    if not m["rcov"]:
        return 0.0, 0.0
    ue = local_u(m, u); ub = beam_side_local(m, u); d = ue - ub
    return float(np.hypot(d[4], d[5])), float(np.hypot(d[10], d[11]))


def hermite_points(model, u, roles=("cage",), n=5):
    """sample points along members of the given roles: (positions (k, 3), displacements (k, 3))"""
    P, D = [], []
    for m in model.members:
        if roles and m["role"] not in roles:
            continue
        xi, xj = model.X[m["i"]], model.X[m["j"]]; R = m["R"]; L = m["L"]
        ul = beam_side_local(m, u)
        li, ri, lj, rj = ul[0:3], ul[3:6], ul[6:9], ul[9:12]
        for s in np.linspace(0, 1, n):
            h1, h2, h3, h4 = 1 - 3 * s * s + 2 * s ** 3, L * (s - 2 * s * s + s ** 3), 3 * s * s - 2 * s ** 3, L * (-s * s + s ** 3)
            loc = np.array([(1 - s) * li[0] + s * lj[0],
                            h1 * li[1] + h2 * ri[2] + h3 * lj[1] + h4 * rj[2],
                            h1 * li[2] - h2 * ri[1] + h3 * lj[2] - h4 * rj[1]])
            if m["rel"]:                                          # a pinned end: chord (no end rotation coupling)
                loc[1:] = (1 - s) * li[1:] + s * lj[1:]
            P.append(xi + s * (xj - xi)); D.append(R.T @ loc)
    return np.array(P), np.array(D)


def protected_geom(model, p):
    """(reference point index (node or body master), function giving the closest point and outward normal for a point)"""
    if "body" in p:
        ref = model.body_by_name[p["body"]]["master"]
    else:
        ref = int(p["node"])
    disc = p.get("disc")
    if disc:
        c = np.asarray(disc["centre"], float); ax = np.asarray(disc.get("axis", [0, 0, 1.0]), float); ax /= np.linalg.norm(ax)
        r = float(disc["r_mm"]); h = float(disc.get("half_h_mm", 0.0))

        def closest(x):
            v = x - c; z = float(v @ ax); rad = v - z * ax; rn = np.linalg.norm(rad)
            q = c + (rad / rn * min(rn, r) if rn > 1e-9 else 0) + np.clip(z, -h, h) * ax
            return q
    else:
        c = np.asarray(p.get("point", model.X[ref]), float)

        def closest(x):
            return c
    return ref, closest


def clearance_check(model, u, Ppts=None, Dpts=None):
    """per protected part: (approach mm of the cage toward it, utilisation = the largest approach / initial gap over the cage
    points within 3 clearances of it); the gap of a point part is measured so the nearest cage point sits at clearance_mm"""
    uf = np.asarray(u).reshape(-1); out = []
    for pm in model.prot_maps:
        if pm is None:
            out.append((0.0, 0.0)); continue
        appr = pm["A"] @ uf
        out.append((float(max(appr.max(), 0.0)), float(max((appr / pm["gap"]).max(), 0.0))))
    return out


# ------------------------------------------------------------------------------------------------------------ cases
def build_cases(model, case_set="full"):
    N = model.contact_X; cg = model.cg; cases = []; seen = {}
    for d in crash_dirs():
        touch, nrm = contact(N, d, cg); key = tuple(sorted(touch))
        if key in seen:
            continue
        seen[key] = True
        cases.append(dict(kind="crash", name=f"crash 35 g dir ({d[0]:+.2f} {d[1]:+.2f} {d[2]:+.2f}) on "
                          + "-".join(model.node_names[model.contact_nodes[i]] for i in touch), d=d, n=nrm, g=CRASH_G, touch=touch))
    if model.landing_nodes:
        kk = [model.contact_nodes.index(i) for i in model.landing_nodes]
        cases.append(dict(kind="landing", name="landing 6 g flat", d=np.array([0, 0, -1.0]), n=np.array([0, 0, -1.0]), g=LAND_G, touch=kk))
    if case_set in ("full", "repo_scout"):
        for d in rough_dirs():
            touch, nrm = contact(N, d, cg)
            cases.append(dict(kind="rough", name=f"rough landing 6 g dir ({d[0]:+.2f} {d[1]:+.2f} {d[2]:+.2f}) on "
                              + "-".join(model.node_names[model.contact_nodes[i]] for i in touch), d=d, n=nrm, g=ROUGH_G, touch=touch))
        for d in (np.array([0, 1.0, 0]), np.array([0, -1.0, 0])):
            touch, nrm = contact(N, d, cg)
            cases.append(dict(kind="side", name=f"side landing 6 g dir ({d[0]:+.2f} {d[1]:+.2f} {d[2]:+.2f}) on "
                              + "-".join(model.node_names[model.contact_nodes[i]] for i in touch), d=d, n=nrm, g=LAND_G, touch=touch))
    if case_set in ("full", "repo_scout"):
        from scipy.spatial import ConvexHull
        for i in sorted(set(ConvexHull(N).vertices.tolist())):
            d = N[i] - cg; d /= np.linalg.norm(d)
            far = sorted(range(len(N)), key=lambda j: -np.linalg.norm(np.cross(N[j] - N[i], d)))[:2]
            cases.append(dict(kind="corner", name=f"corner hit 35 g on {model.node_names[model.contact_nodes[i]]} alone, dir ({d[0]:+.2f} {d[1]:+.2f} {d[2]:+.2f})",
                              d=d, n=d, g=CRASH_G, touch=[i], single=far))
    return cases


def case_constraints(model, c, touch):
    N = model.contact_X
    if c.get("supports"):                  # a case's own supports [(contact index, direction)] (v2land.one_foot: the ground's normal)
        cons = [(i, np.asarray(v, float)) for i, v in c["supports"]]
    elif c.get("single"):
        cons = single_supports(N, touch[0], c["single"], c["n"])
    else:
        cons = supports(N, touch, c["n"])
    return [(model.contact_nodes[i], d) for i, d in cons]


def normal_reactions(model, c, cons, R):
    reac = {}
    for (i, d), r in zip(cons, R):
        if abs(float(d @ c["n"])) > 0.999:
            reac[i] = float(r)
    if c.get("single"):
        reac = {cons[0][0]: float(R[0])}
    return reac


def solve_case(model, c, K=None, F0=None, state=None):
    """one static case with lift-off (tools/cage_loads.run); returns dict with u, member forces, reactions, touch"""
    if K is None:
        K, F0 = model.assemble()
    F = model.load_vector(c["g"], c["d"])
    touch = list(c["touch"])
    while True:
        cons = case_constraints(model, c, touch)
        u, R = model.solve(F, cons, K, F0)
        reac = normal_reactions(model, c, cons, R)
        lift = max(reac, key=reac.get)
        if reac[lift] <= 0.0 or len(touch) <= 3:
            break
        touch.remove(model.contact_nodes.index(lift))
    want = -model.total_mass * G_ACC * c["g"] * float(c["d"] @ c["n"]); got = sum(reac.values())
    ok = abs(got - want) <= 0.01 * abs(want) and max(reac.values()) <= 0.02 * abs(want)
    return dict(u=u, cons=cons, reac=reac, touch=touch, ok=ok, F=F)


def spring_states(model, u):
    """per spring its state from the deflection: non-iso [(segment, sign)] x 3; iso (segment, direction, secant k across)"""
    D = model.spring_defl(u); st = {}
    for s, d in zip(model.springs, D):
        if s["iso"]:
            law = s["laws"][0]; r = float(np.linalg.norm(d[:3]))
            if r < 1e-12:
                st[s["k"]] = (0, (0.0, 0.0, 1.0), law.segs[0][2]); continue
            seg = law.seg_of(r); n = tuple(np.round(d[:3] / r, 6)); kp = law.force(r) / r
            st[s["k"]] = (seg, n, kp)
        else:
            dl = s["R"] @ d[:3]
            st[s["k"]] = [(s["laws"][a].seg_of(dl[a]), 1.0 if dl[a] >= 0 else -1.0) for a in range(3)]
    return st


def _same_state(a, b):
    if a is None or b is None:
        return False
    for k in a:
        x, y = a[k], b.get(k)
        if isinstance(x, tuple):
            if y is None or x[0] != y[0] or np.linalg.norm(np.subtract(x[1], y[1])) > 1e-4 or abs(x[2] - y[2]) > 1e-4 * max(abs(x[2]), 1.0):
                return False
        elif x != y:
            return False
    return True


def _stiffer(a, b):
    """per spring the higher segment of two states (a 2-cycle across a segment boundary: the answer lies on the stiffer side)"""
    out = {}
    for k in a:
        x, y = a[k], b.get(k) if b else None
        if y is None:
            out[k] = x
        elif isinstance(x, tuple):
            out[k] = x if x[0] >= y[0] else (y[0], x[1], y[2])
        else:
            out[k] = [xa if xa[0] >= ya[0] else ya for xa, ya in zip(x, y)]
    return out


def solve_nonlinear(model, c, max_it=40):
    """the case with the springs' piecewise laws: iterate the segment states to a consistent set (Newton on the laws: the iso
    tangent k n n' + F(r)/r (I - n n')); a 2-cycle across a boundary takes the stiffer segment. r["spring_converged"]"""
    if not any(len(l.segs) > 1 for s in model.springs for l in s["laws"]):
        r = solve_case(model, c); r["spring_state"] = None; r["spring_converged"] = True
        return r
    r, st, conv = iterate_springs(model, lambda K, F0: solve_case(model, c, K, F0), max_it)
    if not conv:                                   # the full load at once from no state can wander between segments (a law
        for n in (8, 32):                          # with a near-flat start or a plateau, the Scout's step-25 domes): load in
            st_, ok = None, True                   # steps, each seeded with the last step's state (the static path)
            for lam in np.linspace(1.0 / n, 1.0, n):
                c_ = dict(c, g=c["g"] * float(lam))
                r_, st_, ok = iterate_springs(model, lambda K, F0: solve_case(model, c_, K, F0), max_it, st_)
                if not ok:
                    break
            if ok:
                r, st, conv = r_, st_, True
                r["load_steps"] = n
                break
    r["spring_state"] = st; r["spring_converged"] = conv
    return r


def iterate_springs(model, solve, max_it=40, st0=None):
    """the spring-state iteration for any linear solve(K, F0) -> dict with "u": (result, state, converged); st0 a starting
    state (load stepping)"""
    st, prev, conv = st0, None, False
    for _ in range(max_it):
        K, F0 = model.assemble(spring_state=st)
        r = solve(K, F0)
        new = spring_states(model, r["u"])
        if _same_state(new, st):
            conv = True; break
        if prev is not None and _same_state(new, prev):              # flipping between two states
            new = _stiffer(new, st)
            if _same_state(new, st):
                conv = True; break
        prev, st = st, new
    return r, st, conv


def spring_results(model, u, state=None):
    """per spring: force, travel, past its preload, on its stop and the stop's share. With the state the solve used, the force
    is that linearisation's (the one in equilibrium); without it, the law at the deflection (the same when they agree)."""
    D = model.spring_defl(u); out = []
    for s, d in zip(model.springs, D):
        dl = spring_local(s, d)
        if state is not None and state.get(s["k"]) is not None:
            Dm, off = spring_D(s, state[s["k"]]); fg = Dm[:3, :3] @ d[:3] + off[:3]
            f = np.array([np.linalg.norm(fg), 0.0, 0.0]) if s["iso"] else s["R"] @ fg
        else:
            f = np.array([s["laws"][a].force(dl[a]) for a in range(len(s["laws"]))])
        fm = float(np.linalg.norm(f))
        at_stop = [l.stop_f is not None and l.seg_of(dl[a]) == len(l.segs) - 1 for a, l in enumerate(s["laws"])]
        on_stop = any(at_stop)
        stop_N = 0.0
        for a, l in enumerate(s["laws"]):
            if at_stop[a]:
                stop_N = max(stop_N, abs(f[a]) - l.stop_f)
        slid = any(len(l.segs) > 1 and l.segs[1][2] != K_STOP and abs(dl[a]) > l.segs[1][0] + 1e-9 for a, l in enumerate(s["laws"]))
        cap = s["cap"]
        out.append(dict(name=s["name"], role=s["role"], force_N=fm, axial_N=float(f[0]), travel_mm=float(np.linalg.norm(d[:3])),
                        axial_mm=float(dl[0]), past_preload=bool(slid), on_stop=bool(on_stop), stop_force_N=float(stop_N),
                        util=(fm / cap if cap else 0.0)))
    return out


def _spring_summary(res):
    """per spring over the cases: the largest travel and force, how many cases put it on its stop, the stop's largest share"""
    out = {}
    for r_ in res:
        for s_ in r_["springs"]:
            o = out.setdefault(s_["name"], dict(role=s_["role"], travel_max_mm=0.0, force_max_N=0.0, cases_on_stop=0, stop_force_max_N=0.0,
                                                case_travel_max="", cases_past_preload=0))
            if s_["travel_mm"] > o["travel_max_mm"]:
                o["travel_max_mm"] = s_["travel_mm"]; o["case_travel_max"] = r_["name"]
            o["force_max_N"] = max(o["force_max_N"], s_["force_N"]); o["stop_force_max_N"] = max(o["stop_force_max_N"], s_["stop_force_N"])
            o["cases_on_stop"] += int(s_["on_stop"]); o["cases_past_preload"] += int(s_["past_preload"])
    return out


def hull_nodes(model):
    """the frame's hull nodes: the contact nodes, a bumper node replaced by the frame node its cap spring sits on"""
    bump = {}
    for s in getattr(model, "springs_raw", None) or []:
        if s.get("role") == "bumper":
            bump[int(s["j"])] = int(s["i"])
    return sorted({bump.get(int(i), int(i)) for i in model.contact_nodes})


def hull_deformation(model, u):
    """largest hull-node displacement left after the best-fit rigid-body motion (translation t, small rotation w) is removed:
    the cage's own deformation, the same measure for any support or contact compliance (Duet 2 Dec)"""
    ids = hull_nodes(model)
    X = np.asarray(model.X)[ids]; U = np.asarray(u)[ids, :3]
    c = X.mean(0); R = X - c
    A = np.zeros((3 * len(ids), 6)); b = U.reshape(-1)
    for k, r_ in enumerate(R):
        A[3 * k:3 * k + 3, :3] = np.eye(3)
        A[3 * k:3 * k + 3, 3:] = -np.array([[0, -r_[2], r_[1]], [r_[2], 0, -r_[0]], [-r_[1], r_[0], 0]])   # w x r
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    res_ = (b - A @ sol).reshape(-1, 3)
    return float(np.linalg.norm(res_, axis=1).max())


def t3(model, case_set="full", log=None, keep=False):
    """test T3: every case; per case worst utilisations; overall worst (lower is better). With the print-layer rule on, the
    socket checks are the layer ones and worst_in_plane keeps the old in-plane numbers beside them. keep: out["_raw"] holds
    each case's solution (case, u, member forces, spring state) for layers.py"""
    cases = build_cases(model, case_set)
    res = []; nm = len(model.members); raw = []
    worst = np.zeros((nm, 8)); worst_case = [[""] * 8 for _ in range(nm)]
    worst0 = np.zeros((nm, 8)); worst0_case = [[""] * 8 for _ in range(nm)]
    per_member = {m["name"]: dict(N_max=0.0, N_min=0.0, side=0.0, moment=0.0, case_N="", case_side="", case_moment="",
                                  side_i=0.0, side_j=0.0, moment_i=0.0, moment_j=0.0) for m in model.members}
    for c in cases:
        r = solve_nonlinear(model, c)
        f = model.member_forces(r["u"]); U = member_utils(model, f)
        U0 = member_utils(model, f, layers=False) if model.layers_on else U
        if keep:
            raw.append(dict(case=c, u=r["u"], f=f, spring_state=r.get("spring_state")))
        for k, q in zip(*np.where(U0 > worst0)):
            worst0_case[k][q] = c["name"]
        worst0 = np.maximum(worst0, U0)
        N, Vi, Vj, Mi, Mj = end_checks(model, f)
        for k, m in enumerate(model.members):
            pm = per_member[m["name"]]
            if N[k] > pm["N_max"]:
                pm["N_max"] = float(N[k])
            if N[k] < pm["N_min"]:
                pm["N_min"] = float(N[k])
            if abs(N[k]) >= max(pm["N_max"], -pm["N_min"]) - 1e-9:
                pm["case_N"] = c["name"]
            for key, v in (("side_i", Vi[k]), ("side_j", Vj[k]), ("moment_i", Mi[k]), ("moment_j", Mj[k])):
                if v > pm[key]:
                    pm[key] = float(v)
            if max(Vi[k], Vj[k]) > pm["side"]:
                pm["side"] = float(max(Vi[k], Vj[k])); pm["case_side"] = c["name"]
            if max(Mi[k], Mj[k]) > pm["moment"]:
                pm["moment"] = float(max(Mi[k], Mj[k])); pm["case_moment"] = c["name"]
        upd = U > worst
        for k, q in zip(*np.where(upd)):
            worst_case[k][q] = c["name"]
        worst = np.maximum(worst, U)
        ux = r["u"][:, :3]; disp = np.linalg.norm(ux[model.contact_nodes], axis=1)
        deform = hull_deformation(model, r["u"])
        cl = clearance_check(model, r["u"])
        sp = spring_results(model, r["u"], r.get("spring_state"))
        um = U.max(0)
        res.append(dict(name=c["name"], kind=c["kind"], g=c["g"], d=np.round(c["d"], 4).tolist(),
                        touch=[model.node_names[model.contact_nodes[i]] for i in r["touch"]],
                        reactions={model.node_names[i]: round(v, 1) for i, v in r["reac"].items()}, reactions_ok=bool(r["ok"]),
                        deflection_mm=round(float(disp.max() - disp.min()), 3),
                        deformation_mm=round(deform, 3),
                        worst_node=model.node_names[model.contact_nodes[int(np.argmax(disp))]],
                        max_node_disp_mm=round(float(np.linalg.norm(ux[:model.n_nodes], axis=1).max()), 3),
                        member_max_abs_N=round(float(np.abs(N).max()), 1),
                        member_max_N_name=model.members[int(np.argmax(np.abs(N)))]["name"],
                        util={UTIL_NAMES[q]: round(float(um[q]), 3) for q in range(8)},
                        util_max=round(float(um.max()), 3),
                        worst_member=model.members[int(np.argmax(U.max(1)))]["name"] if len(U) else None,
                        worst_check=UTIL_NAMES[int(np.argmax(um))],
                        util_in_plane={UTIL_NAMES[q]: round(float(U0.max(0)[q]), 3) for q in range(1, 8)},
                        clearance=[dict(name=p["name"], approach_mm=round(a, 3), util=round(x, 3)) for p, (a, x) in zip(model.protected, cl)],
                        springs=[{k: (round(v, 3) if isinstance(v, float) else v) for k, v in s.items()} for s in sp],
                        springs_converged=bool(r.get("spring_converged", True))))
        if log:
            log(f"  {res[-1]['util_max']:6.3f} {res[-1]['deflection_mm']:6.2f} mm  {c['name']}")
    # summary
    summ = {}
    for q, nmq in enumerate(UTIL_NAMES):
        k = int(np.argmax(worst[:, q])); summ[nmq] = dict(value=round(float(worst[k, q]), 3), member=model.members[k]["name"], case=worst_case[k][q])
    pull = max(("pullout_i", "pullout_j"), key=lambda a: summ[a]["value"]); side = max(("side_i", "side_j"), key=lambda a: summ[a]["value"])
    mom = max(("moment_i", "moment_j"), key=lambda a: summ[a]["value"])
    clw = max(((c_["util"], c_["approach_mm"], c_["name"], r_["name"]) for r_ in res for c_ in r_["clearance"]), default=(0, 0, "", ""))
    spw = max(((s_["util"], s_["force_N"], s_["name"], r_["name"]) for r_ in res for s_ in r_["springs"]), default=(0, 0, "", ""))
    head = dict(euler=summ["euler"], socket_pullout=summ[pull], socket_side=summ[side], socket_moment=summ[mom], stress=summ["stress"],
                clearance=dict(value=round(clw[0], 3), approach_mm=round(clw[1], 3), part=clw[2], case=clw[3]),
                spring=dict(value=round(spw[0], 3), force_N=round(spw[1], 1), spring=spw[2], case=spw[3]))
    allu = {k: v["value"] for k, v in head.items()}
    s0 = {}
    for q, nmq in enumerate(UTIL_NAMES):
        k = int(np.argmax(worst0[:, q])); s0[nmq] = dict(value=round(float(worst0[k, q]), 3), member=model.members[k]["name"], case=worst0_case[k][q])
    in_plane = dict(socket_pullout=s0[max(("pullout_i", "pullout_j"), key=lambda a: s0[a]["value"])],
                    socket_side=s0[max(("side_i", "side_j"), key=lambda a: s0[a]["value"])],
                    socket_moment=s0[max(("moment_i", "moment_j"), key=lambda a: s0[a]["value"])], stress=s0["stress"])
    wk = max(allu, key=allu.get)
    defl = max(res, key=lambda r_: r_["deflection_mm"])
    dfm = max(res, key=lambda r_: r_["deformation_mm"])
    out = dict(case_set=case_set, n_cases=len(res), mass_g=round(model.total_mass, 1), cg=np.round(model.cg, 2).tolist(),
               worst_util=dict(value=allu[wk], check=wk, detail=head[wk]), worst=head,
               layer_rule=dict(on=bool(model.layers_on), note=model.layer_note, rule=LAYER_RULE),
               worst_in_plane=in_plane,
               deflection_max_mm=dict(value=defl["deflection_mm"], case=defl["name"], node=defl["worst_node"]),
               deformation_max_mm=dict(value=dfm["deformation_mm"], case=dfm["name"],
                                       note="largest hull-node motion after the best-fit rigid motion is taken out (frame strain only)"),
               bad_reactions=[r_["name"] for r_ in res if not r_["reactions_ok"]],
               springs_not_converged=[r_["name"] for r_ in res if not r_["springs_converged"]],
               springs=_spring_summary(res),
               cases=res, members=per_member,
               member_util={m["name"]: {UTIL_NAMES[q]: round(float(worst[k, q]), 3) for q in range(8)} for k, m in enumerate(model.members)})
    if keep:
        out["_raw"] = raw
    return out


# ------------------------------------------------------------------------------------------------------------- modes (T5)
def _eig(K, M, k):
    from scipy.linalg import eigh
    w, V = eigh(K, M)
    return w, V


def modes(model, k=6):
    """free-free: first k elastic frequencies (Hz) and the shapes (reduced dofs)"""
    K, _ = model.assemble(); Kr = model.T.T @ K @ model.T; Mr = model.mass_matrix()
    d = np.diag(Kr); keep = np.where(d > 1e-9 * d.max())[0]
    Kr, Mr = Kr[np.ix_(keep, keep)], Mr[np.ix_(keep, keep)]
    w, V = _eig(Kr, Mr, k)
    f = np.sqrt(np.clip(w, 0, None)) * 1000.0 / (2 * np.pi)          # K N/mm, M g: sqrt(N/mm/g) = 1e3 rad/s
    Vf = np.zeros((model.nr, V.shape[1])); Vf[keep] = V
    return f, Vf, Mr, keep


def ke_fraction(model, Vr, Mr, keep, dofs_red):
    """kinetic energy fraction of the reduced dofs dofs_red in each mode"""
    pos = {d: i for i, d in enumerate(keep)}; sel = [pos[d] for d in dofs_red if d in pos]
    V = Vr[keep]; tot = np.einsum("ij,ij->j", V, Mr @ V)
    Ms = Mr[np.ix_(sel, sel)]; Vs = V[sel]
    part = np.einsum("ij,ij->j", Vs, Ms @ Vs)
    return part / np.maximum(tot, 1e-30)


def body_dofs(model, ref):
    c = model.col.get(ref)
    if c is None:                                                    # a slaved node: its body's master
        c = model.col[model.slave[ref]]
    return list(range(c, c + 6))


def t5(model, base_body=None, frac=0.25, n_modes=12):
    """test T5: free-free modes, pods and sensors (base held), the core body's mode"""
    f, V, Mr, keep = modes(model, n_modes + 6)
    el = [float(x) for x in f[6:6 + n_modes]]
    out = dict(free_free_hz=[round(x, 1) for x in el], first_elastic_hz=round(el[0], 1) if el else None)
    # base: the named body, else the heaviest body
    if base_body is None and model.bodies:
        base_body = max(model.bodies, key=lambda b: b["mass"])["name"]
    out["base_body"] = base_body
    if base_body:
        b = model.body_by_name[base_body]; bd = body_dofs(model, b["master"])
        fr = ke_fraction(model, V, Mr, keep, bd)
        el_fr = fr[6:]
        idx = [i for i in range(len(el_fr)) if el_fr[i] >= frac]
        out["core_mode"] = dict(hz=round(float(f[6 + idx[0]]), 1) if idx else None, ke_fraction=round(float(el_fr[idx[0]]), 3) if idx else None,
                                note=f"first free-free elastic mode with >= {frac:.0%} of its kinetic energy in body {base_body}")
        # base held
        K, _ = model.assemble(); Kr = model.T.T @ K @ model.T; Mrr = model.mass_matrix()
        d = np.diag(Kr); free = [i for i in np.where(d > 1e-9 * d.max())[0] if i not in bd]
        Kf, Mf = Kr[np.ix_(free, free)], Mrr[np.ix_(free, free)]
        from scipy.linalg import eigh
        w, Vh = eigh(Kf, Mf); fh = np.sqrt(np.clip(w, 0, None)) * 1000.0 / (2 * np.pi)
        pos = {dd: i for i, dd in enumerate(free)}
        tot = np.einsum("ij,ij->j", Vh, Mf @ Vh)
        out["held_hz"] = [round(float(x), 1) for x in fh[:n_modes]]

        def item(ref, mass_g, F_dir=None):
            dofs = [pos[x] for x in body_dofs(model, ref) if x in pos]
            if not dofs:
                return dict(note="rigid with the base")
            part = np.einsum("ij,ij->j", Vh[dofs], Mf[np.ix_(dofs, dofs)] @ Vh[dofs]) / np.maximum(tot, 1e-30)
            hit = [i for i in range(len(fh)) if part[i] >= frac]
            res = dict(first_mode_hz=round(float(fh[hit[0]]), 1) if hit else None, ke_fraction=round(float(part[hit[0]]), 3) if hit else None)
            # static: 1 N at the item, base held
            defl = {}
            for nmd, dvec in (("x", [1, 0, 0]), ("y", [0, 1, 0]), ("z", [0, 0, 1])):
                Ff = np.zeros(6 * model.n); Ff[6 * ref:6 * ref + 3] = dvec; Fr = model.T.T @ Ff
                ur = np.zeros(model.nr); ur[free] = np.linalg.solve(Kf + 1e-12 * np.eye(len(free)), Fr[free])
                uu = (model.T @ ur).reshape(model.n, 6)
                defl[nmd] = float(np.asarray(dvec) @ uu[ref, :3])
            res["defl_per_N_mm"] = {k_: round(v, 5) for k_, v in defl.items()}
            kmin = 1.0 / max(defl.values()); res["sdof_hz"] = round(math.sqrt(kmin / max(mass_g, 1e-3)) * 1000 / (2 * math.pi), 1)
            if res["first_mode_hz"] is None:
                res["first_mode_hz"] = res["sdof_hz"]; res["note"] = "no held mode carries the item: SDOF estimate"
            return res
        pods = []
        for p in model.pods:
            ref = int(p["node"]) if "node" in p else model.body_by_name[p["body"]]["master"]
            r = item(ref, model.mass[ref] if "node" in p else model.body_by_name[p["body"]]["mass"])
            r.update(name=p["name"]); ax = np.asarray(p.get("axis", [0, 0, 1.0]), float)
            if "defl_per_N_mm" in r:
                r["thrust_defl_mm_per_N"] = round(abs(r["defl_per_N_mm"]["z"]), 5) if ax[2] > 0.9 else None
            pods.append(r)
        out["pods"] = pods
        sens = []
        for s in model.sensors:
            if s.get("first_mode_hz_external") is not None:                  # a mount the frame model holds rigid, its mode from another model
                fx = float(s["first_mode_hz_external"])
                sens.append(dict(name=s["name"], first_mode_hz=fx, min_hz=s.get("min_hz", 100), **{"pass": bool(fx >= s.get("min_hz", 100))},
                                 source=s.get("external_source"), note="the frame model holds this mount rigid; its first mode from the source's own model"))
                continue
            if "body" in s and s["body"] == base_body:
                fc = out["core_mode"]["hz"]
                sens.append(dict(name=s["name"], note="on the base body (rigid with it): its mode is the core mode",
                                 first_mode_hz=fc, min_hz=s.get("min_hz", 100), **{"pass": bool(fc is not None and fc >= s.get("min_hz", 100))})); continue
            ref = int(s["node"]) if "node" in s else model.body_by_name[s["body"]]["master"]
            mg = model.mass[ref] if "node" in s else model.body_by_name[s["body"]]["mass"]
            r = item(ref, mg); r.update(name=s["name"], min_hz=s.get("min_hz", 100))
            r["pass"] = bool(r.get("first_mode_hz") and r["first_mode_hz"] >= r["min_hz"]); sens.append(r)
        out["sensors"] = sens
    return out
