"""Connectivity by virtual temperature, in place of tie load cases.

Every drawn body (pad, boss, socket skin) must reach one hub body through material. Solid conducts heat (k 1), void
nearly insulates (k ks), each source body makes one unit of heat spread over its cells, and the hub's nodes are held at
T = 0. A body joined to the hub through a solid path drains its heat; a loose one, or one hanging on a neck, heats up by
about 1 / ks more. The measure is the p-mean over the source bodies of each body's mean temperature, divided by its value
with the whole design solid (T0), so the limit is scale free.

This is the structural-connectivity use of the virtual temperature method (Liu et al. 2015, Li, Wang, Wang & Chen 2016,
the review Cool, Aage & Sigmund 2025). cavity.py uses the same machinery the other way round (void
conducts) for sealed voids.

One scalar dof per node, one right-hand side for all bodies together: far cheaper than the 6 load cases (3 forces + 3
moments, 3 dofs per node) the tie formulation adds per body.
"""
import numpy as np
import scipy.sparse as sp

from topo.fem import Grid
from topo.cavity import heat_ke


class Connect:
    def __init__(self, shape, h, active, bodies, hub, ks=1e-3, pk=3.0, p=8.0, log=print):
        """active: cells in the model (nel bool). bodies: list of nel bool masks (the source bodies). hub: nel bool mask
        (held at T = 0)."""
        self.shape, self.h, self.ks, self.pk, self.p = tuple(shape), float(h), float(ks), float(pk), float(p)
        g = Grid(shape)
        en = g.enodes()
        self.cells = np.flatnonzero(active)
        fixed = np.ones(g.nn, bool)
        fixed[en[self.cells].ravel()] = False                  # nodes of no active cell: not in the system
        fixed[en[np.flatnonzero(hub)].ravel()] = True          # the hub is the sink
        free = ~fixed
        self.nfree = int(free.sum())
        num = -np.ones(g.nn, np.int64)
        num[free] = np.arange(self.nfree)
        e = num[en[self.cells]]                                # (nc, 8), -1 = held
        self.e = e
        KE = heat_ke() * self.h
        self.KE = KE
        I = np.repeat(e, 8, axis=1).ravel()
        J = np.tile(e, (1, 8)).ravel()
        keep = (I >= 0) & (J >= 0)
        self._I, self._J, self._keep = I[keep].astype(np.int32), J[keep].astype(np.int32), keep
        self._kev = np.tile(KE.ravel(), len(self.cells))[keep]
        pos = -np.ones(len(active), np.int64)
        pos[self.cells] = np.arange(len(self.cells))
        self.body_idx = [pos[np.flatnonzero(b & active)] for b in bodies]
        self.body_idx = [b[b >= 0] for b in self.body_idx if (b >= 0).sum() > 0]
        src = np.zeros(len(self.cells))
        for b in self.body_idx:
            src[b] += 1.0 / len(b)                             # one unit of heat per body
        F = np.zeros(self.nfree)
        m = e >= 0
        np.add.at(F, e[m], np.repeat(src[:, None] / 8.0, 8, 1)[m])
        self.F = F
        self.T0 = None
        self.T0 = self.measure(np.ones(len(active)))[0]
        log(f"connect: {len(self.body_idx)} drawn bodies must join the hub through material; {len(self.cells):,} cells, "
            f"{self.nfree:,} free nodes, T0 {self.T0:.4g}")

    def _solve(self, rho_c):
        from topo.fem import _Factor
        k = self.ks + (1.0 - self.ks) * np.clip(rho_c, 0.0, 1.0) ** self.pk
        vals = np.repeat(k, 64)[self._keep] * self._kev
        K = sp.csr_matrix((vals, (self._I, self._J)), shape=(self.nfree, self.nfree))
        K.sum_duplicates()
        fac = _Factor(K, log=lambda *_: None)
        T = fac.solve(self.F[:, None])[:, 0]
        return k, T, fac

    def _cellT(self, T):
        Tn = np.where(self.e >= 0, T[np.maximum(self.e, 0)], 0.0)
        return Tn, Tn.mean(1)

    def measure(self, rho, need_grad=False):
        """(ratio, d ratio / d rho (nel) or None) on the density rho (nel)"""
        rho_c = np.clip(rho[self.cells], 0.0, 1.0)
        k, T, fac = self._solve(rho_c)
        Tn, Te = self._cellT(T)
        Tb = np.array([max(Te[b].mean(), 0.0) for b in self.body_idx])
        p, N = self.p, len(Tb)
        s = float((Tb ** p).sum() / N)
        g = s ** (1.0 / p)
        ref = self.T0 if self.T0 else 1.0
        self.last_bodies = Tb / ref
        if not need_grad:
            fac.free()
            return g / ref, None
        dTe = np.zeros(len(self.cells))
        if g > 0:
            for b, t in zip(self.body_idx, Tb):
                dTe[b] += g ** (1.0 - p) * t ** (p - 1.0) / N / len(b)
        R = np.zeros(self.nfree)
        m = self.e >= 0
        np.add.at(R, self.e[m], np.repeat(dTe[:, None] / 8.0, 8, 1)[m])
        lam = fac.solve(R[:, None])[:, 0]
        fac.free()
        Ln, _ = self._cellT(lam)
        dk = (1.0 - self.ks) * self.pk * np.maximum(rho_c, 1e-12) ** (self.pk - 1.0)
        dK = dk * np.einsum("ea,ab,eb->e", Ln, self.KE, Tn)
        d = np.zeros(len(rho))
        d[self.cells] = -dK / ref
        return g / ref, d
