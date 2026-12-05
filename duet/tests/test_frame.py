"""Synthetic checks of duet/tests/frame.py, impact.py and propulsion.py against closed forms.
Run: python3 duet/tests/test_frame.py   (or pytest duet/tests/test_frame.py)
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, math
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frame as F          # noqa: E402
import impact as IM        # noqa: E402
import propulsion as PR    # noqa: E402

E, D = 120e3, 3.0
A, I = math.pi * D ** 2 / 4, math.pi * D ** 4 / 64
ROD = dict(E=E, A=A, I=I, J=2 * I, G=E / 2.6, g_per_mm=0.0, d_out=D, d_in=0.0, material="carbon", strength_MPa=1000.0)
SOCK = dict(depth_mm=10.0, bore_mm=3.2, wall_mm=2.5)
X, Y, Z = np.eye(3)


def close(a, b, rel=1e-3, what=""):
    assert abs(a - b) <= rel * max(abs(b), 1e-12), f"{what}: {a} vs {b} (rel {rel})"


def fix_all(i):
    return [(i, e) for e in np.eye(3)] + [(i, e, "r") for e in np.eye(3)]


def iterate(model, Fv, cons, it=40):
    """frame.iterate_springs (the T3 spring-state iteration) on a hand-made load"""
    r, sst, conv = F.iterate_springs(model, lambda K, F0: dict(u=model.solve(Fv, cons, K, F0)[0]), it)
    assert conv, "spring states did not converge"
    return r["u"], sst


# ---------------------------------------------------------------------------------------------------- cantilever
def cantilever(L=100.0, sock=None):
    return F.Model(dict(nodes=[[0, 0, 0], [L, 0, 0]], sections=dict(rod=ROD),
                        members=[dict(i=0, j=1, section="rod", name="c", socket_i=sock, socket_j=None)],
                        masses=[dict(node=1, mass_g=1.0)]))


def test_cantilever():
    L, P = 100.0, 2.0
    m = cantilever(L)
    Fv = np.zeros(6 * m.n); Fv[6 * 1 + 2] = -P
    u, R = m.solve(Fv, fix_all(0))
    close(-u[1, 2], P * L ** 3 / (3 * E * I), 1e-6, "tip deflection")
    close(abs(u[1, 4]), P * L ** 2 / (2 * E * I), 1e-6, "tip rotation")
    f = m.member_forces(u)
    close(np.hypot(f[0, 4], f[0, 5]), P * L, 1e-6, "root moment")
    close(np.hypot(f[0, 1], f[0, 2]), P, 1e-6, "root shear")


def test_soft_end_cantilever():
    """a rotational spring k at the root: tip = P L^3 / 3EI + P L^2 / k, the spring carries M = P L"""
    L, P, k = 100.0, 2.0, 5.0e4                                     # N mm / rad
    m = cantilever(L, dict(SOCK, k_theta_Nmm_per_rad=k))
    Fv = np.zeros(6 * m.n); Fv[6 * 1 + 2] = -P
    u, R = m.solve(Fv, fix_all(0))
    close(-u[1, 2], P * L ** 3 / (3 * E * I) + P * L ** 2 / k, 1e-6, "soft tip deflection")
    f = m.member_forces(u)
    close(np.hypot(f[0, 4], f[0, 5]), P * L, 1e-6, "spring moment")
    ri, rj = F.joint_rotations(m.members[0], u)
    close(abs(ri), P * L / k, 1e-4, "end rotation in the spring")
    U = F.member_utils(m, f)
    cap = 40.0 * D * SOCK["depth_mm"] ** 2 / 6                     # sigma_b d L^2 / 6
    close(U[0, F.UTIL_NAMES.index("moment_i")], P * L / cap, 1e-6, "socket moment utilisation")
    # pinned root (k 0): a mechanism without a support, so hold the tip as a propped beam: root moment 0
    m0 = cantilever(L, dict(SOCK, k_theta_Nmm_per_rad=0.0))
    Fv = np.zeros(6 * m0.n); Fv[6 * 1 + 2] = -P
    u0, _ = m0.solve(Fv, [(0, e) for e in np.eye(3)] + [(0, X, "r")] + [(1, Z)])
    assert abs(np.hypot(*m0.member_forces(u0)[0, 4:6])) < 1e-6, "pinned end carries no moment"


def test_k_factor():
    EI_L = E * I / 100.0
    close(F.k_factor_braced(EI_L, [None, None]), 0.5, 1e-3, "rigid-rigid K")
    close(F.k_factor_braced(EI_L, [0.0, 0.0]), 1.0, 1e-3, "pinned-pinned K")
    ks = [F.k_factor_braced(EI_L, [k, k]) for k in (1e1, 1e3, 1e5, 1e7)]
    assert all(0.5 - 1e-6 <= k <= 1.0 + 1e-6 for k in ks) and all(a >= b for a, b in zip(ks, ks[1:])), ks


# ---------------------------------------------------------------------------------------------------- pinned truss
def test_pinned_truss():
    """two pinned bars to an apex: N = -P / (2 sin a) in each"""
    a, h, P = 80.0, 60.0, 30.0
    m = F.Model(dict(nodes=[[-a, 0, 0], [a, 0, 0], [0, 0, h]], sections=dict(rod=ROD),
                     members=[dict(i=0, j=2, section="rod", name="L", socket_i=SOCK, socket_j=SOCK, pinned=True),
                              dict(i=1, j=2, section="rod", name="R", socket_i=SOCK, socket_j=SOCK, pinned=True)],
                     masses=[dict(node=2, mass_g=1.0)]))
    Fv = np.zeros(6 * m.n); Fv[6 * 2 + 2] = -P
    cons = [(0, e) for e in np.eye(3)] + [(1, e) for e in np.eye(3)] + [(2, Y)] + [(0, X, "r"), (1, X, "r")]
    u, R = m.solve(Fv, cons)
    f = m.member_forces(u); sa = h / math.hypot(a, h)
    for k in range(2):
        close(f[k, 6], -P / (2 * sa), 1e-6, "truss axial")
        assert abs(np.hypot(*f[k, 4:6])) < 1e-6 and abs(np.hypot(*f[k, 10:12])) < 1e-6, "pinned bars carry no moment"


# ---------------------------------------------------------------------------------------------------- buckling (T4 plateau)
def tripod(h=60.0, r=40.0, top_g=200.0):
    nodes = [[r * math.cos(t), r * math.sin(t), 0.0] for t in (0, 2 * math.pi / 3, 4 * math.pi / 3)] + [[0, 0, h]]
    mem = [dict(i=a, j=b, section="rod", name=f"b{a}{b}", socket_i=None, socket_j=None) for a, b in ((0, 1), (1, 2), (2, 0))]
    mem += [dict(i=a, j=3, section="rod", name=f"leg{a}", socket_i=None, socket_j=None) for a in range(3)]
    return F.Model(dict(nodes=nodes, sections=dict(rod=ROD), members=mem, masses=[dict(node=3, mass_g=top_g)] + [dict(node=i, mass_g=1.0) for i in range(3)],
                        contact_nodes=[0, 1, 2, 3])), h, r, top_g


def test_buckling_column():
    m, h, r, g = tripod()
    k = next(x for x in m.members if x["name"] == "leg0")
    close(k["Pcr"], math.pi ** 2 * E * I / k["L"] ** 2, 1e-9, "Euler load")
    # a plateau member keeps its force while it shortens: a column beside a linear spring, loaded past Pcr
    L, ks = 120.0, 50.0
    c = F.Model(dict(nodes=[[0, 0, 0], [0, 0, L]], sections=dict(rod=ROD),
                     members=[dict(i=0, j=1, section="rod", name="col", socket_i=None, socket_j=None)],
                     springs=[dict(i=0, j=1, role="decoupler", k_axial=ks, k_lateral=ks, k_rot=0.0)], masses=[dict(node=1, mass_g=1.0)]))
    col = c.members[0]; Q = 1.5 * col["Pcr"]; buck = {0: col["Pcr"]}
    K, F0 = c.assemble(buckled=buck)
    Fv = np.zeros(6 * c.n); Fv[6 + 2] = -Q
    u, _ = c.solve(Fv, fix_all(0) + [(1, X), (1, Y)], K, F0)
    f = c.member_forces(u, buck); dz = -u[1, 2]
    close(dz, (Q - col["Pcr"]) / (ks + 1e-6 * E * A / L), 1e-6, "spring takes the load past the plateau")
    close(-f[0, 6], col["Pcr"], 1e-3, "plateau force")
    # T4 on the tripod dropped on its base: the legs buckle together at lambda = 3 Pcr cos(t) / (m g)
    d = -Z
    touch, nrm = F.contact(m.X[m.contact_nodes], d, m.cg)
    assert sorted(touch) == [0, 1, 2], touch
    case = dict(kind="crash", name="drop", d=d, n=nrm, g=1.0, touch=touch)
    res = IM.run_case(m, case)
    Lleg = math.hypot(h, r); ct = h / Lleg
    lam_b = 3 * k["Pcr"] * ct / (m.mass[3] * F.G_ACC)
    first = next(e for e in res["events"] if e["what"].startswith("buckled leg"))
    close(first["lam"], lam_b, 2e-3, "first buckle load factor")


# ---------------------------------------------------------------------------------------------------- springs
def two_node_spring(**kw):
    return F.Model(dict(nodes=[[0, 0, 0], [10, 0, 0]], sections=dict(rod=ROD), members=[],
                        springs=[dict(i=0, j=1, role="decoupler", **kw)], masses=[dict(node=1, mass_g=10.0)]))


def test_preloaded_spring():
    k0, P0, k1, s = 1e5, 10.0, 2.0, 5.0
    m = two_node_spring(k_axial=k0, k_lateral=k0, preload_N=P0, k_after=k1, stroke_mm=s)
    cons = fix_all(0) + [(1, e, "r") for e in np.eye(3)]
    for Fx, want in ((5.0, 5.0 / k0), (16.0, P0 / k0 + (16.0 - P0) / k1), (40.0, s + (40.0 - (P0 + k1 * (s - P0 / k0))) / F.K_STOP)):
        Fv = np.zeros(6 * m.n); Fv[6 + 0] = Fx
        u, _ = iterate(m, Fv, cons)
        close(u[1, 0], want, 1e-6, f"spring travel at {Fx} N")
    sp = F.spring_results(m, u)[0]
    assert sp["on_stop"], sp


def test_isotropic_seat():
    """iso seat, the two nodes coincident: rigid below the preload, k_after past it, the stop at the stroke, any direction"""
    P0, k1, s = 10.0, 2.0, 5.0
    m = F.Model(dict(nodes=[[0, 0, 0], [0, 0, 0]], sections=dict(rod=ROD), members=[],
                     springs=[dict(i=0, j=1, role="seat", isotropic=True, preload_N=P0, k_after=k1, stroke_mm=s)],
                     masses=[dict(node=1, mass_g=35.0)]))
    cons = fix_all(0)
    n = np.array([1.0, 1.0, -0.5]); n /= np.linalg.norm(n)
    for Fm, want in ((5.0, 5.0 / F.K_RIGID_ISO), (16.0, P0 / F.K_RIGID_ISO + 6.0 / k1), (60.0, None)):
        Fv = np.zeros(6 * m.n); Fv[6:9] = Fm * n
        u, sst = iterate(m, Fv, cons)
        t = np.linalg.norm(u[1, :3]); assert np.allclose(u[1, :3] / t, n, atol=1e-6), "travel along the load"
        if want is not None:
            close(t, want, 1e-5, f"iso travel at {Fm} N")
        else:
            assert s <= t < s + 1e-3, t
            sp = F.spring_results(m, u)[0]
            assert sp["on_stop"], sp


def test_seat_on_its_stop():
    """a load just past the stop force (the 2-cycle across the stop boundary): converges on the stop, force = the load"""
    P0, k1, s = 22.19, 6.0, 7.0
    m = F.Model(dict(nodes=[[0, 0, 0], [0, 0, 0]], sections=dict(rod=ROD), members=[],
                     springs=[dict(i=0, j=1, role="seat", isotropic=True, preload_N=P0, k_after=k1, stroke_mm=s, k_rot=1e9)],
                     masses=[dict(node=1, mass_g=188.54)]))
    fs = m.springs[0]["laws"][0].stop_f
    n = np.array([-0.842095, -0.279608, -0.46119]); n /= np.linalg.norm(n)
    Fv = np.zeros(6 * m.n); Fv[6:9] = (fs + 0.548) * n
    u, sst = iterate(m, Fv, fix_all(0))
    sp = F.spring_results(m, u, sst)[0]
    assert sp["on_stop"] and abs(sp["force_N"] - (fs + 0.548)) < 1e-3 and abs(sp["travel_mm"] - s) < 1e-4, sp
    close(sp["stop_force_N"], 0.548, 1e-2, "the stop's share")


def test_decoupled_body():
    """the pack's own peak at v: m v^2 / 2 into preload P0 + k1 x up to the stroke"""
    P0, k1, s, mg = 10.0, 2.0, 5.0, 100.0
    m = F.Model(dict(nodes=[[0, 0, 0], [0, 0, 0]], sections=dict(rod=ROD), members=[],
                     springs=[dict(i=0, j=1, role="seat", isotropic=True, preload_N=P0, k_after=k1, stroke_mm=s)],
                     rigid_bodies=[dict(name="pack", mass_g=mg, cg=[0, 0, 0], I_gmm2=None, nodes=[1])], masses=[]))
    r = IM.decoupled_bodies(m, -Z, 1.0, 100.0)["pack"]
    x = (-P0 + math.sqrt(P0 ** 2 + 2 * k1 * 0.5 * mg)) / k1
    close(r["travel_mm"], x, 2e-3, "seat travel"); close(r["seat_force_N"], P0 + k1 * x, 2e-3, "seat force")
    close(r["decel_g"], (P0 + k1 * x) / (mg * F.G_ACC), 3e-3, "pack decel")
    assert not r["bottomed"]
    r2 = IM.decoupled_bodies(m, -Z, 2.0, 100.0)["pack"]
    assert r2["bottomed"] and abs(r2["residual_energy_Nmm"] - (0.5 * mg * 4.0 - (P0 * s + 0.5 * k1 * s * s))) < 0.5, r2


# ---------------------------------------------------------------------------------------------------- propulsion
def test_propulsion_research_tables():
    """T2 reproduces propulsion_and_parts.md 1.1 / 1.2 hover tables (E) within 3 %"""
    sc = dict(propulsion=dict(motor="EMAX ECO II 2004", kv=3000, prop="Gemfan SL5125", cells=4, pack_mAh=1500))
    for auw, W, Aa, mins, thr in ((550, 116, 7.8, 9.2, 0.26), (850, 214, 14.5, 5.0, 0.32)):
        r = PR.t2(sc, auw)
        close(r["hover_power_W"]["value"], W, 0.03, f"Scout {auw} g W"); close(r["hover_current_A"]["value"], Aa, 0.03, f"Scout {auw} g A")
        close(r["hover_time_min"]["value"], mins, 0.03, f"Scout {auw} g min"); close(r["hover_throttle"]["value"], thr, 0.05, f"Scout {auw} g throttle")
    close(PR.t2(sc, 1000)["max_auw_g_TW2"]["value"], 1870, 0.01, "Scout 3000 KV max AUW at T/W 2")
    ov = dict(propulsion=dict(motor="SunnySky X2216 880", kv=880, prop="1045", cells=4, pack_Wh=76.96))
    for auw, W, Aa, mins in ((2000, 329, 22, 11.2), (3000, 570, 39, 6.5)):
        r = PR.t2(ov, auw)
        close(r["hover_power_W"]["value"], W, 0.03, f"Overseer {auw} g W"); close(r["hover_current_A"]["value"], Aa, 0.04, f"Overseer {auw} g A")
        close(r["hover_time_min"]["value"], mins, 0.03, f"Overseer {auw} g min")
    close(PR.t2(ov, 2000)["max_auw_g_TW2"]["value"], 2700, 0.02, "Overseer max AUW at T/W 2")


if __name__ == "__main__":
    tests = [(k, v) for k, v in sorted(globals().items()) if k.startswith("test_") and callable(v)]
    bad = 0
    for k, f in tests:
        try:
            f(); print(f"PASS {k}")
        except Exception as e:                                     # noqa: BLE001
            bad += 1; print(f"FAIL {k}: {type(e).__name__}: {e}")
    print(f"{len(tests) - bad}/{len(tests)} passed")
    sys.exit(1 if bad else 0)
