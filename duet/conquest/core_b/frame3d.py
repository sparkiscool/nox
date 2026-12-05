"""A small 3D frame model for the Conquest core's structure comparison (Euler-Bernoulli beams, lumped masses, inertia relief,
free-free modes). Units N, mm, tonne (so K / M is s^-2). Every result is F (frame model).

Checks (each an index, 1.0 = at the limit):
  carbon     axial + bending stress against the section's strength (duet/lib/design.py SECTIONS), Euler buckling in compression
  socket     each carbon end in a printed part: pull pi d L tau (tau 10 MPa), side sigma_b d L, moment sigma_b d L^2 / 6
             (sigma_b 40 MPa: duet/tests/frame.py's capacities), x 0.7 for the print layers (E, a flat stand-in for frame.py's rule)
  printed    a printed member (duct skin ring, vanes): axial + bending stress against PCTG's XY strength 35.9 MPa
"""
import math
import numpy as np
import scipy.linalg as sl

TAU, SIG_B, LAYER = 10.0, 40.0, 0.7
E_PCTG, S_PCTG, RHO_PCTG = 1722.0, 35.9, 1.21e-3
RHO_CF = 1.55e-3


def circ(d_out, d_in, E=120e3, strength=600.0, depth=24.0, name=""):
    ro, ri = d_out / 2, d_in / 2
    A = math.pi * (ro ** 2 - ri ** 2); I = math.pi / 4 * (ro ** 4 - ri ** 4)
    return dict(name=name, E=E, G=E / 2.6, A=A, Iy=I, Iz=I, J=2 * I, c=ro, strength=strength, depth=depth, d=d_out,
                g_per_mm=A * RHO_CF, carbon=True)


def rect(w, h, name="", hollow=None):
    """a printed PCTG section: w along the member's local y, h along its local z"""
    A = w * h; Iy = w * h ** 3 / 12; Iz = h * w ** 3 / 12
    return dict(name=name, E=E_PCTG, G=E_PCTG / 2.7, A=A, Iy=Iy, Iz=Iz, J=0.3 * min(w, h) ** 3 * max(w, h), c=max(w, h) / 2,
                cy=w / 2, cz=h / 2, strength=S_PCTG, g_per_mm=A * RHO_PCTG, carbon=False)


TUBE64 = circ(6.0, 4.0, strength=600.0, depth=24.0, name="tube64")
ROD3 = circ(3.0, 0.0, strength=1000.0, depth=15.0, name="rod3")
TUBE86 = circ(8.0, 6.0, strength=600.0, depth=28.0, name="tube86")
TUBE108 = circ(10.0, 8.0, strength=600.0, depth=32.0, name="tube108")
STIFF = dict(rect(20, 20, "printed block"), g_per_mm=0.0)        # printed pods and nodes: stiff links, mass lumped elsewhere


class Frame:
    def __init__(self):
        self.X, self.names, self.mass, self.rot = [], [], [], []
        self.el = []        # (i, j, section, up, ends_socketed (bool, bool), label)

    def node(self, name, x, m=0.0, r=10.0):
        self.names.append(name); self.X.append(np.asarray(x, float)); self.mass.append(float(m)); self.rot.append(float(r))
        return len(self.X) - 1

    def idx(self, name):
        return self.names.index(name)

    def add_mass(self, name, m):
        self.mass[self.idx(name)] += m

    def member(self, a, b, sec, label="", sock=(True, True), up=None):
        i = a if isinstance(a, int) else self.idx(a); j = b if isinstance(b, int) else self.idx(b)
        self.el.append(dict(i=i, j=j, sec=sec, label=label, sock=sock, up=up))

    # ------------------------------------------------------------------ matrices
    def _T(self, e):
        xi, xj = self.X[e["i"]], self.X[e["j"]]
        ex = xj - xi; L = np.linalg.norm(ex); ex = ex / L
        up = np.asarray(e["up"], float) if e["up"] is not None else np.array([0, 0, 1.0])
        if abs(ex @ up) > 0.95:
            up = np.array([1.0, 0, 0]) if abs(ex[0]) < 0.9 else np.array([0, 1.0, 0])
        ey = np.cross(up, ex); ey /= np.linalg.norm(ey); ez = np.cross(ex, ey)
        return np.vstack([ex, ey, ez]), L

    def _kl(self, s, L):
        E, G, A, Iy, Iz, J = s["E"], s["G"], s["A"], s["Iy"], s["Iz"], s["J"]
        k = np.zeros((12, 12))
        k[0, 0] = k[6, 6] = E * A / L; k[0, 6] = k[6, 0] = -E * A / L
        k[3, 3] = k[9, 9] = G * J / L; k[3, 9] = k[9, 3] = -G * J / L
        for (v, t, I, sg) in ((1, 5, Iz, 1), (2, 4, Iy, -1)):
            a, b, c2, d2 = 12 * E * I / L ** 3, 6 * E * I / L ** 2, 4 * E * I / L, 2 * E * I / L
            vi, ti, vj, tj = v, t, v + 6, t + 6
            k[vi, vi] = k[vj, vj] = a; k[vi, vj] = k[vj, vi] = -a
            k[vi, ti] = k[ti, vi] = sg * b; k[vi, tj] = k[tj, vi] = sg * b
            k[vj, ti] = k[ti, vj] = -sg * b; k[vj, tj] = k[tj, vj] = -sg * b
            k[ti, ti] = k[tj, tj] = c2; k[ti, tj] = k[tj, ti] = d2
        return k

    def assemble(self):
        n = len(self.X); K = np.zeros((6 * n, 6 * n))
        self._cache = []
        for e in self.el:
            T3, L = self._T(e); T = np.kron(np.eye(4), T3)
            kl = self._kl(e["sec"], L)
            K_e = T.T @ kl @ T
            dof = np.r_[6 * e["i"]:6 * e["i"] + 6, 6 * e["j"]:6 * e["j"] + 6]
            K[np.ix_(dof, dof)] += K_e
            self._cache.append((T, kl, L, dof))
        self.K = K
        return K

    def masses_t(self):
        """lumped masses in tonnes (members' own mass to their ends)"""
        m = np.array(self.mass, float).copy()
        for e in self.el:
            L = np.linalg.norm(self.X[e["j"]] - self.X[e["i"]]); mm = e["sec"]["g_per_mm"] * L
            m[e["i"]] += mm / 2; m[e["j"]] += mm / 2
        return m * 1e-6

    def member_mass_g(self, carbon_only=False):
        out = 0.0
        for e in self.el:
            if carbon_only and not e["sec"].get("carbon"):
                continue
            out += e["sec"]["g_per_mm"] * np.linalg.norm(self.X[e["j"]] - self.X[e["i"]])
        return out

    # ------------------------------------------------------------------ static with inertia relief
    def solve(self, F_ext, cases_label=""):
        """F_ext {node: force vector (N)}: the drone as a free rigid body takes it (a = F / m, alpha = I^-1 M), every lumped mass
        carries its share; then the self-equilibrated loads go on the frame held at node 0 (the centre collar)"""
        n = len(self.X); m = self.masses_t() * 1e3          # kg
        X = np.array(self.X) * 1e-3                         # m
        Mt = m.sum(); cg = (m[:, None] * X).sum(0) / Mt
        Ftot = np.zeros(3); Mom = np.zeros(3)
        for k, f in F_ext.items():
            f = np.asarray(f, float); Ftot += f[:3]; Mom += np.cross(X[k] - cg, f[:3])
            if len(f) == 6:
                Mom += f[3:] * 1e-3                         # N mm to N m
        r = X - cg
        I = sum(mi * (ri @ ri * np.eye(3) - np.outer(ri, ri)) for mi, ri in zip(m, r)) + np.eye(3) * 1e-9
        a0 = Ftot / Mt; al = np.linalg.solve(I, Mom)
        F = np.zeros(6 * n)
        for k, f in F_ext.items():
            f = np.asarray(f, float); F[6 * k:6 * k + len(f)] += f
        for i in range(n):
            acc = a0 + np.cross(al, r[i])
            F[6 * i:6 * i + 3] -= m[i] * acc
            F[6 * i + 3:6 * i + 6] -= 0.4 * m[i] * (self.rot[i] * 1e-3) ** 2 * al * 1e3
        return self._static(F, fixed=[0])

    def solve_held(self, F_ext, held):
        n = len(self.X); F = np.zeros(6 * n)
        for k, f in F_ext.items():
            F[6 * k:6 * k + 3] += f
        return self._static(F, fixed=held)

    def _static(self, F, fixed):
        n = len(self.X); K = self.K
        fix = np.zeros(6 * n, bool)
        for k in fixed:
            fix[6 * k:6 * k + 6] = True
        free = ~fix
        u = np.zeros(6 * n)
        key = tuple(fixed)
        if getattr(self, "_lu_key", None) != key:
            Kf = K[np.ix_(free, free)] + np.eye(free.sum()) * 1e-9
            self._lu = sl.cho_factor(Kf); self._lu_key = key
        u[free] = sl.cho_solve(self._lu, F[free])
        return u

    def forces(self, u):
        out = []
        for (T, kl, L, dof) in self._cache:
            out.append(kl @ (T @ u[dof]))
        return out

    # ------------------------------------------------------------------ checks
    def utils(self, u):
        rows = []
        for e, f, (T, kl, L, dof) in zip(self.el, self.forces(u), self._cache):
            s = e["sec"]
            N = -f[0]                                         # + tension (end i force along -x)
            My = max(abs(f[4]), abs(f[10])); Mz = max(abs(f[5]), abs(f[11]))
            V = max(math.hypot(f[1], f[2]), math.hypot(f[7], f[8]))
            if s.get("carbon"):
                M = math.hypot(My, Mz)
                sig = abs(N) / s["A"] + M * s["c"] / s["Iy"]
                u_s = sig / s["strength"]
                u_b = (max(0.0, -N) / (math.pi ** 2 * s["E"] * s["Iy"] / L ** 2)) if N < 0 else 0.0
                us = 0.0
                if any(e["sock"]):
                    d, Ld = s["d"], s["depth"]
                    pull = math.pi * d * Ld * TAU * LAYER; side = SIG_B * d * Ld * LAYER; mom = SIG_B * d * Ld ** 2 / 6 * LAYER
                    us = max(max(0.0, N) / pull, V / side, M / mom)
                rows.append(dict(label=e["label"], stress=u_s, buckle=u_b, socket=us, util=max(u_s, u_b, us),
                                 check=["stress", "buckle", "socket"][int(np.argmax([u_s, u_b, us]))]))
            else:
                sig = abs(N) / s["A"] + My * s.get("cz", s["c"]) / s["Iy"] + Mz * s.get("cy", s["c"]) / s["Iz"]
                rows.append(dict(label=e["label"], stress=sig / s["strength"], buckle=0.0, socket=0.0,
                                 util=sig / s["strength"], check="printed"))
        return rows

    # ------------------------------------------------------------------ modes
    def modes(self, nm=24):
        n = len(self.X); m = self.masses_t()
        Md = np.zeros(6 * n)
        for i in range(n):
            Md[6 * i:6 * i + 3] = max(m[i], 1e-10)
            Md[6 * i + 3:6 * i + 6] = max(m[i] * self.rot[i] ** 2 * 0.4, 1e-9)
        w2, V = sl.eigh(self.K + np.eye(6 * n) * 1e-6, np.diag(Md), subset_by_index=[0, min(nm, 6 * n) - 1])
        f = np.sqrt(np.clip(w2, 0, None)) / (2 * math.pi)
        return f, V, Md

    def mode_of(self, nodes, f, V, Md, share=0.1):
        """the lowest elastic mode in which these nodes carry at least this share of the kinetic energy"""
        idx = []
        for k in nodes:
            idx += list(range(6 * k, 6 * k + 3))
        for q in range(len(f)):
            if f[q] < 1.0:
                continue
            ke = Md * V[:, q] ** 2
            if ke[idx].sum() / ke.sum() >= share:
                return float(f[q])
        return float("nan")
