"""Rod and node check of the Conquest left side bumper's shell (5 Dec): a 3-D beam frame model of the carbon shell and its
printed PCTG nodes, loaded at the instant of peak contact force in each hit, for the 14 scored hits, the 30 cm side fall, and
a sweep with the post straight in at the middle of every 3 mm rod. Checks: carbon bending (with axial), the socket's bearing on
the rod, the printed neck at the rod's end, and the epoxy bond. Where one fails it fixes that place only (a deeper, thicker
socket, or the rod to a 6 x 4 tube), reruns the hits on the changed shell, and says what each fix costs. The fixes go to
rods.json; bumper.py reads them (shell_fixes) and draws the nodes and rods with them.

Model (tags: P published, M measured, C calculated, E estimate, F model):
  every rod runs node centre to node centre in five zones: inside the hub sphere (rigid), the printed neck between the hub
  and the rod's end (solid PCTG of the socket's outer diameter), the socket (carbon and the PCTG tube together), the bare
  rod (8 mm elements), and the same in reverse. Euler-Bernoulli beams, 6 DOF a point, small deflection (F).
  The hits: bumper.py's impact model with the contact made flexible: each shell sample meets the post through the shell's own
  give at that point (the frame model's local compliance, inertia relief), shared by the samples of one rod in contact at
  once, in series with the contact itself. The rigid shell of the design runs would put the whole shell's inertia against a
  point and overstate the first spike (F).
  Loads per hit at its peak contact: the contact forces on the samples, the shock and bar forces at their nodes, and the
  shell's inertia, a and alpha from those loads on every gram of rod and node (inertia relief, d'Alembert). Soft springs on
  the nodes take what is left (reported).

    nice -n 15 python3 duet/conquest/side_bumper/rods.py      # after bumper.py: reads bumper.json, writes rods.json, a picture
"""
import json, math, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bumper as B

OUTR = os.path.join(HERE, "rods.json")
E_CF, G_CF = 120000.0, 46154.0        # MPa, carbon (M: duet/overseer/overseer_duet_topo.frame.json sections)
SEC_CF = {3.0: dict(A=5.301, I=3.728, J=7.455), 6.0: dict(A=15.708, I=51.051, J=102.102)}   # 3 x 1.5 rod3, 6 x 4 tube64 (M, same file)
M_BREAK = {3.0: 4.8 * 3.728 / 3.976, 6.0: 10.0}   # N m: 3 mm pultruded rod about 4.8 (scaled to the 1.5 bore), 6 x 4 tube about 10 (E from P, duet/LANDING_MODEL.md)
SAFETY = 1.5                          # on carbon bending (E, as rc_shocks.SAFETY)
E_PC, G_PC = 1722.0, 638.0            # MPa PCTG (duet/lib/materials.py)
S_XY, S_Z = 35.9, 21.0                # MPa PCTG along and across the layers (duet/lib/materials.py)
S_NECK = S_XY                         # DEFAULT: each node prints with the shell's tangent plane on the bed, so its sockets lie in the
                                      # layers and their necks bend along them (the shock boss points up); across layers it is S_Z
BEAR = 40.0                           # MPa, a printed socket's bearing on its rod: side sigma d L, moment sigma d L^2 / 6 (duet/LANDING_MODEL.md)
GLUE = 4.0                            # MPa epoxy shear in the socket, design value (E, duet/LANDING_MODEL.md research rule 26)
STEP = 8.0                            # mm, bare rod elements
SOCK_MAX = {3.0: (18.0, 3.5), 6.0: (20.0, 3.5)}   # socket depth and wall the fixes go up to (E: the node stays printable)


def section(kind, d, wall, bore):
    """(EA, EI, GJ) of a zone"""
    od = bore + 2 * wall
    cf = SEC_CF[d]
    if kind == "neck":
        I = math.pi * od ** 4 / 64
        return E_PC * math.pi * od ** 2 / 4, E_PC * I, G_PC * 2 * I
    tube_I = math.pi * (od ** 4 - bore ** 4) / 64; tube_A = math.pi * (od ** 2 - bore ** 2) / 4
    EA, EI, GJ = E_CF * cf["A"], E_CF * cf["I"], G_CF * cf["J"]
    if kind == "bare":
        return EA, EI, GJ
    EA, EI, GJ = EA + E_PC * tube_A, EI + E_PC * tube_I, GJ + G_PC * 2 * tube_I
    if kind == "rigid":
        return EA * 1e3, EI * 1e3, GJ * 1e3
    return EA, EI, GJ


def kloc(L, EA, EI, GJ):
    k = np.zeros((12, 12))
    a, t = EA / L, GJ / L
    b1, b2, b3, b4 = 12 * EI / L ** 3, 6 * EI / L ** 2, 4 * EI / L, 2 * EI / L
    k[0, 0] = k[6, 6] = a; k[0, 6] = k[6, 0] = -a
    k[3, 3] = k[9, 9] = t; k[3, 9] = k[9, 3] = -t
    for i, j, v in [(1, 1, b1), (1, 5, b2), (1, 7, -b1), (1, 11, b2), (5, 5, b3), (5, 7, -b2), (5, 11, b4), (7, 7, b1), (7, 11, -b2), (11, 11, b3)]:
        k[i, j] = k[j, i] = v
    for i, j, v in [(2, 2, b1), (2, 4, -b2), (2, 8, -b1), (2, 10, -b2), (4, 4, b3), (4, 8, b2), (4, 10, b4), (8, 8, b1), (8, 10, b2), (10, 10, b3)]:
        k[i, j] = k[j, i] = v
    return k


def frame_of(e1):
    t = np.array([0, 0, 1.0]) if abs(e1[2]) < 0.9 else np.array([1.0, 0, 0])
    e2 = np.cross(t, e1); e2 /= np.linalg.norm(e2); e3 = np.cross(e1, e2)
    return np.array([e1, e2, e3])


def sock_of(m, end, fix):
    """the socket at one end of member m: (s0, depth, bore, wall), with any fix applied"""
    s0, dep, bore = B.SOCK[m["d"]]
    f = fix.get((m["i"], end))
    return (s0, f[0], bore, f[1]) if f else (s0, dep, bore, 2.0)


class Frame:
    """the shell as a beam frame: points, elements, lumped masses, stiffness factorised once"""

    def __init__(self, nodes, mem, fix, node_g):
        from scipy.sparse import coo_matrix
        from scipy.sparse.linalg import splu
        keys = list(nodes); self.nid = nid = {k: i for i, k in enumerate(keys)}
        P = [nodes[k] for k in keys]; E = []; along = []
        for mi, m in enumerate(mem):
            m["i"] = mi
            p, q = m["p"], m["q"]; L = m["L"]; u = (q - p) / L
            sa, sb = sock_of(m, 0, fix), sock_of(m, 1, fix)
            ha = math.sqrt(max(B.HUB_R ** 2 - (sa[2] / 2 + sa[3]) ** 2, 1.0)); hb = math.sqrt(max(B.HUB_R ** 2 - (sb[2] / 2 + sb[3]) ** 2, 1.0))
            zones = [(ha, "rigid", 0), (sa[0], "neck", 0), (sa[0] + sa[1], "sock", 0)]
            s_b0, s_b1 = sa[0] + sa[1], L - (sb[0] + sb[1])
            n = max(2, int(math.ceil((s_b1 - s_b0) / STEP)))
            zones += [(s_b0 + (s_b1 - s_b0) * j / n, "bare", -1) for j in range(1, n + 1)]
            zones += [(L - sb[0], "sock", 1), (L - hb, "neck", 1), (L, "rigid", 1)]
            pts = [(0.0, nid[m["a"]])]
            for s, kind, end in zones:
                if s >= L - 1e-9:
                    idx = nid[m["b"]]
                else:
                    P.append(p + u * s); idx = len(P) - 1
                E.append((pts[-1][1], idx, kind, mi, end))
                pts.append((s, idx))
            along.append(pts)
        self.P, self.E, self.along, self.mem, self.fix = np.array(P), E, along, mem, fix
        n = len(P) * 6
        rows, cols, vals, self.els = [], [], [], []
        for (a, b, kind, mi, end) in E:
            m = mem[mi]
            bore, wall = sock_of(m, max(end, 0), fix)[2:]
            EA, EI, GJ = section(kind, m["d"], wall, bore)
            v = self.P[b] - self.P[a]; L = np.linalg.norm(v)
            T = np.kron(np.eye(4), frame_of(v / L)); kl = kloc(L, EA, EI, GJ)
            dof = np.r_[a * 6:a * 6 + 6, b * 6:b * 6 + 6]
            rows.append(np.repeat(dof, 12)); cols.append(np.tile(dof, 12)); vals.append((T.T @ kl @ T).ravel())
            self.els.append((kl @ T, dof))
        for i in nid.values():                            # soft springs on the shell nodes: they take the residual, nothing else
            for d_ in range(6):
                rows.append([i * 6 + d_]); cols.append([i * 6 + d_]); vals.append([1e-2 if d_ < 3 else 10.0])
        K = coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n)).tocsc()
        self.lu = splu(K)
        mp = np.zeros(len(P))                             # lumped grams: rods over their cut length, nodes at their centres
        for mi, m in enumerate(mem):
            gpm = m["g"] / max(m["cut"], 1e-9); s0a, s0b = B.SOCK[m["d"]][0], m["L"] - B.SOCK[m["d"]][0]
            for (s1, i1), (s2, i2) in zip(along[mi][:-1], along[mi][1:]):
                lo, hi = max(s1, s0a), min(s2, s0b)
                if hi > lo:
                    mp[i1] += 0.5 * gpm * (hi - lo); mp[i2] += 0.5 * gpm * (hi - lo)
        for k_, i in nid.items():
            mp[i] += node_g[k_]
        self.mp = mp / 1000.0                             # kg
        self.M = self.mp.sum(); self.cg = (self.mp[:, None] * self.P).sum(0) / self.M
        r = (self.P - self.cg) / 1000.0
        self.I = sum(m_ * (r_ @ r_ * np.eye(3) - np.outer(r_, r_)) for m_, r_ in zip(self.mp, r)) + np.eye(3) * 1e-9
        self.r = r

    def where(self, mi, s):
        pts = self.along[mi]
        for (s1, i1), (s2, i2) in zip(pts[:-1], pts[1:]):
            if s1 - 1e-9 <= s <= s2 + 1e-9:
                return i1, i2, (0.0 if s2 - s1 < 1e-9 else (s - s1) / (s2 - s1))
        return pts[-1][1], pts[-1][1], 0.0

    def relief(self, Fp):
        """add the shell's rigid-body inertia that balances the applied loads (N, N mm at the points); returns a (m/s2), alpha"""
        F = Fp[:, :3].sum(0)
        Mo = (np.cross(self.r, Fp[:, :3])).sum(0) + Fp[:, 3:].sum(0) / 1000.0
        a = F / self.M; al = np.linalg.solve(self.I, Mo)
        Fp[:, :3] -= self.mp[:, None] * (a[None, :] + np.cross(al[None, :], self.r))
        return a, al

    def solve(self, Fp):
        U = self.lu.solve(Fp.ravel())
        out = []
        for (kT, dof), (a, b, kind, mi, end) in zip(self.els, self.E):
            f = kT @ U[dof]
            out.append(dict(kind=kind, mi=mi, end=end, N=float(f[6]), V=float(max(np.hypot(f[1], f[2]), np.hypot(f[7], f[8]))),
                            M=float(max(np.hypot(f[4], f[5]), np.hypot(f[10], f[11]))) / 1000.0))
        return U, out

    def local_k(self, smap, normals):
        """the shell's own stiffness at each sample along its surface normal, N/mm (unit force there, inertia relief)"""
        mi_all, s_all = smap
        cols = []
        for mi, s, n in zip(mi_all, s_all, normals):
            Fp = np.zeros((len(self.P), 6)); i1, i2, w = self.where(mi, s)
            Fp[i1, :3] += (1 - w) * n; Fp[i2, :3] += w * n
            self.relief(Fp); cols.append(Fp.ravel())
        U = self.lu.solve(np.array(cols).T)
        k = np.zeros(len(mi_all))
        for j, (mi, s, n) in enumerate(zip(mi_all, s_all, normals)):
            i1, i2, w = self.where(mi, s)
            u = (1 - w) * U[i1 * 6:i1 * 6 + 3, j] + w * U[i2 * 6:i2 * 6 + 3, j]
            k[j] = 1.0 / max(float(u @ n), 1e-6)
        return k


def sample_map(mem, step=8.0):
    """member, distance along it and surface normal of every shell sample (the order bumper.shell_samples makes them)"""
    mi, s, nr = [], [], []
    for i, m in enumerate(mem):
        n = max(2, int(m["L"] / step) + 1)
        xa, xb = B.XF[m["a"][0]], B.XF[m["b"][0]]; ta, tb = B.THETA[m["a"][1]], B.THETA[m["b"][1]]
        for u in np.linspace(0, 1, n):
            mi.append(i); s.append(u * m["L"]); nr.append(B.surface_normal(xa + u * (xb - xa), ta + u * (tb - ta)))
    return (np.array(mi), np.array(s)), np.array(nr)


def checks(fr, el):
    """per member: carbon bending use (x SAFETY over break, plus axial over Euler), socket bearing use, neck use, glue use"""
    mem, fix = fr.mem, fr.fix
    R = {}
    for e in el:
        m = mem[e["mi"]]; r = R.setdefault(e["mi"], dict(rod=0.0, sock=0.0, neck=0.0, glue=0.0, M_rod=0.0, M_mouth=0.0, end={}))
        if e["kind"] == "bare":
            Lb = max(m["L"] - sum(sock_of(m, 0, fix)[:2]) - sum(sock_of(m, 1, fix)[:2]), 1.0)
            u = e["M"] * SAFETY / M_BREAK[m["d"]] + max(0.0, -e["N"]) / (math.pi ** 2 * E_CF * SEC_CF[m["d"]]["I"] / Lb ** 2)
            if u > r["rod"]:
                r["rod"] = u; r["M_rod"] = e["M"]
        elif e["kind"] == "sock":
            s0, dep, bore, wall = sock_of(m, e["end"], fix); d = m["d"]
            sig = 6 * e["M"] * 1000 / (d * dep ** 2) + e["V"] / (d * dep)
            if sig / BEAR > r["sock"]:
                r["sock"] = sig / BEAR; r["M_mouth"] = e["M"]; r["end"]["sock"] = e["end"]
            g = abs(e["N"]) / (math.pi * d * dep) / GLUE
            if g > r["glue"]:
                r["glue"] = g; r["end"]["glue"] = e["end"]
        elif e["kind"] == "neck":
            s0, dep, bore, wall = sock_of(m, e["end"], fix)
            od = bore + 2 * wall; I = math.pi * od ** 4 / 64; A = math.pi * od ** 2 / 4
            sig = e["M"] * 1000 * od / 2 / I + abs(e["N"]) / A
            if sig / S_NECK > r["neck"]:
                r["neck"] = sig / S_NECK; r["end"]["neck"] = e["end"]
    return R


KEYS = ("rod", "sock", "neck", "glue")


def member_name(m):
    return f"{m['role']} {m['a'][0]},{m['a'][1]} to {m['b'][0]},{m['b'][1]}"


def run_cases(nodes, mem, fix, node_g, pl, k, c, CS, log=print):
    """the hits with the flexible contact and the snapshot on; the frame solved for each at its peak contact"""
    Msh, cg, Ish = B.shell_mass(nodes, mem, node_g)
    shell = dict(m=Msh, cg=cg, I=Ish); shell["samples"], shell["sample_d"] = B.shell_samples(mem)
    core = B.core_model(Msh / 1000.0)
    F0 = B.preloads(pl, cg, k)
    fr = Frame(nodes, mem, fix, node_g)
    smap, normals = sample_map(mem)
    kl = fr.local_k(smap, normals)
    cases = [dict(cs, src="hit") for cs in CS] + [dict(CS[0], name="30 cm fall onto the side, straight in", src="fall")]
    for mi, m in enumerate(mem):
        if m["role"] == "stringer" or (m["p"][0] + m["q"][0]) / 2 < -1e-6:
            continue                                     # the rear half is the front half's mirror
        xm = (B.XF[m["a"][0]] + B.XF[m["b"][0]]) / 2; th = (B.THETA[m["a"][1]] + B.THETA[m["b"][1]]) / 2
        n = B.surface_normal(xm, th)
        cases.append(dict(name=f"post at mid {member_name(m)}", short="sweep", x=xm, th=th, alpha=0.0, p=(m["p"] + m["q"]) / 2, n=n,
                          d=-n, pic=False, check=False, src="sweep"))
    insts = []
    for cs in cases:
        s = B.make_inst(pl, k, c, F0, cs, shell, core, v=B.V_FALL if cs["src"] == "fall" else B.V_HIT)
        ix = s["sample_idx"]
        s["sample_kl"] = kl[ix] * 1000.0
        s["sample_grp"] = (smap[0][ix][:, None] == smap[0][ix][None, :]).astype(float)
        insts.append(s)
    parts = [B.impact(insts[a_:a_ + 42], snap=True) for a_ in range(0, len(insts), 42)]
    o = {k_: np.concatenate([p_[k_] for p_ in parts]) for k_ in parts[0]}
    J = B.judge(o, insts)
    rows, worst = [], {}
    for b, (cs, s, j) in enumerate(zip(cases, insts, J)):
        Fp = np.zeros((len(fr.P), 6))
        for kk, si in enumerate(s["sample_idx"]):
            f = o["S_Fc"][b, kk]
            if np.any(f):
                i1, i2, w = fr.where(smap[0][si], smap[1][si]); Fp[i1, :3] += (1 - w) * f; Fp[i2, :3] += w * f
        for jl, l in enumerate(pl):
            Fp[fr.nid[l["node"]], :3] += o["S_Fl"][b, jl]
        ext = float(np.linalg.norm(Fp[:, :3].sum(0)))
        a, al = fr.relief(Fp)
        U, el = fr.solve(Fp)
        R = checks(fr, el)
        top = {key: max(R.items(), key=lambda kv: kv[1][key]) for key in KEYS}
        rows.append(dict(case=cs["name"], src=cs["src"], contact_N=j["contact"], g=j["g"], ok=j["ok"], use=j["use"],
                         local_mm=round(float(o["pen"][b]) * 1000, 1), shell_a_g=round(float(np.linalg.norm(a)) / 9.81, 1),
                         sim_a_g=round(float(np.linalg.norm(o["S_a"][b])) / 9.81, 1), net_N=round(ext, 1),
                         **{f"{key}_use": round(v[1][key], 2) for key, v in top.items()},
                         **{f"{key}_member": member_name(mem[v[0]]) for key, v in top.items()},
                         M_rod_Nm=round(top["rod"][1]["M_rod"], 2), M_mouth_Nm=round(top["sock"][1]["M_mouth"], 2)))
        for mi, r in R.items():
            w = worst.setdefault(mi, dict(rod=0.0, sock=0.0, neck=0.0, glue=0.0, case={}, end={}))
            for key in KEYS:
                if r[key] > w[key]:
                    w[key] = r[key]; w["case"][key] = cs["name"]
                    if key in r["end"]:
                        w["end"][key] = r["end"][key]
    return rows, worst, shell, kl


def mirror_of(mem, mi):
    """the member's front to back mirror (x -> -x), which shares its fix"""
    m = mem[mi]; nf = len(B.XF) - 1
    a, b = (nf - m["a"][0], m["a"][1]), (nf - m["b"][0], m["b"][1])
    for j, n in enumerate(mem):
        if {n["a"], n["b"]} == {a, b}:
            return j
    return mi


def mirror_end(mem, mi, mj, end):
    nf = len(B.XF) - 1
    key = mem[mi]["a"] if end == 0 else mem[mi]["b"]
    return 0 if mem[mj]["a"] == (nf - key[0], key[1]) else 1


def sock_g(d, s0, dep, bore, wall, dep2, wall2):
    """grams a socket gains going from (dep, wall) to (dep2, wall2) (C, PETG density as bumper.py)"""
    v = math.pi / 4 * ((bore + 2 * wall2) ** 2 * (s0 + dep2) - (bore + 2 * wall) ** 2 * (s0 + dep)) - math.pi / 4 * bore ** 2 * (dep2 - dep)
    return v * B.PETG


def load_pick(src):
    J = json.load(open(src))
    nodes, mem = B.shell_geometry()
    node_g = {tuple(int(x) for x in k_.split(",")): v for k_, v in J["shell"]["node_g"].items()}
    lay = J["pick"]["layout"]
    o_in = dict(spec=tuple(lay["inner"]["spec"]), i=lay["inner"]["i"], th=lay["inner"]["th"], push_in=True)
    o_out = dict(spec=tuple(lay["outer"]["spec"]), i=lay["outer"]["i"], th=lay["outer"]["th"], push_in=False)
    pl = B.wrap(o_in, o_out, nodes); B.fit_shocks(pl)
    if J["pick"].get("bars"):
        pl = B.add_bars(pl, "inner", J["pick"]["bars"]["kb"])
    for l, lj in zip(pl, J["pick"]["legs"]):
        assert l["name"] == lj["name"] and np.allclose(B.r3(l["a"]), lj["a"], atol=0.05), (l["name"], lj["name"])
    return J, nodes, mem, node_g, pl


def picture(nodes, mem, d0, worst0, worst, fix, out, sub):
    """the shell seen from outside the left side, each member coloured by its worst use over every case: before the fixes and
    after them; 6 x 4 tubes drawn thicker, deepened sockets as rings"""
    import trimesh
    from PIL import Image, ImageDraw, ImageFont
    sys.path.insert(0, os.path.dirname(HERE))
    import render3d as R3
    f17 = ImageFont.truetype(R3.FONT, 17)

    def col(u):
        return (40, 150, 70) if u <= 0.8 else (235, 165, 30) if u <= 1.0 else (210, 40, 40)

    def items(W, dd, fx):
        out_ = []
        for mi, m in enumerate(mem):
            u = max([max(W[j][k_] for k_ in KEYS) for j in {mi, mirror_of(mem, mi)} if j in W] or [0.0])   # the pair shares its fixes
            out_.append((trimesh.creation.cylinder(radius=1.8 if dd[mi] == 3.0 else 3.6, segment=[m["p"], m["q"]], sections=8), col(u)))
            v = (m["q"] - m["p"]) / m["L"]
            for e_ in (0, 1):
                f = fx.get((mi, e_))
                if f:
                    p0 = m["p"] + v * B.SOCK[dd[mi]][0] if e_ == 0 else m["q"] - v * B.SOCK[dd[mi]][0]
                    p1 = p0 + (v if e_ == 0 else -v) * f[0]
                    out_.append((trimesh.creation.cylinder(radius=B.SOCK[dd[mi]][2] / 2 + f[1], segment=[p0, p1], sections=10), (90, 90, 200)))
        for p_ in nodes.values():
            sp = trimesh.creation.icosphere(subdivisions=1, radius=B.HUB_R); sp.apply_translation(p_); out_.append((sp, (70, 70, 80)))
        return out_
    d1 = [m["d"] for m in mem]
    a, fr = R3.render(items(worst0, d0, {}), size=(820, 520), az=90, el=8)
    b, _ = R3.render(items(worst, d1, fix), size=(820, 520), az=90, el=8, frame=fr)
    canvas = Image.new("RGB", (1660, 640), (255, 255, 255))
    for x0, im, t in ((0, a, "as drawn: 3 mm rods, 10 mm sockets, 2 mm walls"), (840, b, "after the fixes")):
        ImageDraw.Draw(im).text((12, 8), t, fill=(20, 20, 20), font=f17)
        canvas.paste(im, (x0, 100))
    dr = ImageDraw.Draw(canvas)
    for n, (c_, t) in enumerate((((40, 150, 70), "use 0.8 or less"), ((235, 165, 30), "0.8 to 1"), ((210, 40, 40), "over 1, breaks"),
                                  ((90, 90, 200), "socket the check deepened"))):
        dr.rectangle([20 + n * 260, 612, 40 + n * 260, 628], fill=c_); dr.text((48 + n * 260, 610), t, fill=(40, 40, 40), font=f17)
    R3.title(canvas, "Shell rods and nodes, worst use over 14 hits, the 30 cm fall and a post at every rod's middle", sub)
    canvas.save(out, optimize=True)


def main(log=print, src=B.OUT, dst=OUTR, rounds=6):
    t0 = time.time()
    J, nodes, mem, node_g, pl = load_pick(src)
    k, c = J["pick"]["k"], J["pick"]["c"]
    CS = B.cases()
    fix0, d60 = B.shell_fixes()                       # fixes already in the drawn shell (bumper.py reads rods.json)
    fix = {}; added, history = [], []
    for mi in d60:
        mem[mi]["d"] = 6.0
    for (mi, e_), v in fix0.items():
        fix[(mi, e_)] = tuple(v)
    first = None
    for it in range(rounds):
        B.shell_mass(nodes, mem, node_g)                  # each rod's cut length and grams
        rows, worst, shell, kl = run_cases(nodes, mem, fix, node_g, pl, k, c, CS, log=log)
        first = first or (rows, worst)
        fails = {mi: w for mi, w in worst.items() if max(w[key] for key in KEYS) > 1.0}
        top = {key: max(worst.items(), key=lambda kv: kv[1][key]) for key in KEYS}
        history.append(dict(round=it, shell_g=round(shell["m"], 1), cases=len(rows), members_over=len(fails),
                            worst={key: dict(use=round(v[1][key], 2), member=member_name(mem[v[0]]), case=v[1]["case"].get(key))
                                   for key, v in top.items()}))
        log(f"round {it}: shell {shell['m']:.1f} g, {len(rows)} cases, {len(fails)} members over; "
            + "; ".join(f"{key} {v[1][key]:.2f} {member_name(mem[v[0]])} ({v[1]['case'].get(key)})" for key, v in top.items()))
        if not fails:
            break
        done = set()
        for mi, w in sorted(fails.items(), key=lambda kv: -max(kv[1][key] for key in KEYS)):
            if mi in done:
                continue
            mj = mirror_of(mem, mi); done |= {mi, mj}
            m = mem[mi]
            grow_rod = w["rod"] > 1.0 and m["d"] == 3.0
            for key in ("sock", "neck", "glue"):
                if w[key] <= 1.0 or grow_rod:
                    continue
                end = w["end"].get(key, 0)
                s0, dep, bore, wall = sock_of(m, end, fix)
                dmax, wmax = SOCK_MAX[m["d"]]
                if dep >= dmax and wall >= wmax:
                    grow_rod = m["d"] == 3.0
                    if not grow_rod:
                        added.append(dict(fix="none left: socket at its largest", member=member_name(m), end=end, g=0.0,
                                          why=f"{key} use {w[key]:.2f} in {w['case'].get(key)}"))
                    continue
                nd, nw = min(dep + 4.0, dmax), min(wall + 0.75, wmax)
                for mk, ek in {(mi, end), (mj, mirror_end(mem, mi, mj, end))}:
                    fix[(mk, ek)] = (nd, nw)
                    added.append(dict(fix=f"socket {nd:.0f} mm deep, wall {nw:.2f}", member=member_name(mem[mk]), end=ek,
                                      g=round(sock_g(m["d"], s0, dep, bore, wall, nd, nw), 2), why=f"{key} use {w[key]:.2f} in {w['case'].get(key)}"))
            if w["rod"] > 1.0 and m["d"] == 6.0:
                added.append(dict(fix="none left: already a 6 x 4 tube", member=member_name(m), g=0.0,
                                  why=f"carbon bending use {w['rod']:.2f} in {w['case'].get('rod')}"))
            if grow_rod:
                for mk in {mi, mj}:
                    mm = mem[mk]; g0 = mm["g"]; mm["d"] = 6.0
                    for e_ in (0, 1):
                        fix.pop((mk, e_), None)
                    B.shell_mass(nodes, mem, node_g)
                    s3, s6 = B.SOCK[3.0], B.SOCK[6.0]
                    gs = 2 * (math.pi / 4 * ((s6[2] + 4) ** 2 - s6[2] ** 2) * (s6[0] + s6[1]) - math.pi / 4 * ((s3[2] + 4) ** 2 - s3[2] ** 2) * (s3[0] + s3[1])) * B.PETG
                    added.append(dict(fix="rod to a 6 x 4 tube", member=member_name(mm), g=round(mm["g"] - g0 + gs, 1),
                                      why=f"carbon bending use {w['rod']:.2f} in {w['case'].get('rod')}" if w["rod"] > 1.0 else
                                      "its sockets at their largest still over"))
    rows0, worst0 = first
    d0 = [6.0 if m["role"] == "stringer" else 3.0 for m in mem]
    if dst == OUTR or os.environ.get("RODS_PIC"):
        os.makedirs(B.PICS, exist_ok=True)
        picture(nodes, mem, d0, worst0, worst, fix, os.environ.get("RODS_PIC") or os.path.join(B.PICS, "rods.png"),
                f"seen from outside the left side; rods coloured by their worst of carbon bending (x 1.5), socket bearing, the "
                f"printed neck and the glue; {len(added)} fixes, {sum(a['g'] for a in added):.0f} g")
    out = dict(title="Conquest left side bumper, rod and node check (5 Dec)", model=__doc__.split("Model")[1].split("nice -n")[0].strip(),
               limits=dict(M_break_Nm={str(k_): round(v, 2) for k_, v in M_BREAK.items()}, safety=SAFETY, bearing_MPa=BEAR,
                           neck_MPa=S_NECK, pctg_xy=S_XY, pctg_z=S_Z, glue_MPa=GLUE, sock_max=SOCK_MAX),
               rounds=history, passes=not fails, fixes=added, fix_g=round(sum(a["g"] for a in added), 1), cases=rows, cases_first=rows0,
               members=[dict(member=member_name(mem[mi]), d=mem[mi]["d"], **{key: round(w[key], 2) for key in KEYS}, case=w["case"])
                        for mi, w in sorted(worst.items())],
               members_first=[dict(member=member_name(mem[mi]), d=3.0 if mem[mi]["role"] != "stringer" else 6.0,
                                   **{key: round(w[key], 2) for key in KEYS}, case=w["case"]) for mi, w in sorted(worst0.items())],
               shell_fixes=dict(sockets=[[mi, e_, v[0], v[1]] for (mi, e_), v in sorted(fix.items())],
                                tubes=[mi for mi, m in enumerate(mem) if m["d"] == 6.0 and m["role"] != "stringer"]),
               local_k_N_mm=dict(min=round(float(kl.min()), 1), median=round(float(np.median(kl)), 1)), run_s=round(time.time() - t0, 1))
    json.dump(out, open(dst, "w"), indent=1, default=B._np)
    log(f"rods.json written: {'PASS' if not fails else 'over'}; {len(added)} fixes, {out['fix_g']} g; {time.time() - t0:.0f} s")
    return out


if __name__ == "__main__":
    a = sys.argv
    main(src=a[a.index("--json") + 1] if "--json" in a else B.OUT, dst=a[a.index("--out") + 1] if "--out" in a else OUTR)
