"""Pods 1 and 4's mode against the rotor band: ways out (5 Dec, the plate-thick worker for the controller; frame model only, no
design change).

The frame model (duet/tests/frame.py on overseer_duet_topo.frame.json, T5's held modes, the pack held) with each pod's motor, prop
and motor plate as one rigid body at its own CG with its rotary inertia (plate_t.py frame, rotor model) puts pods 1 and 4's first
mode at 224 Hz (E), inside the hover blade-pass band (205 to 250 Hz, E: 6,620 rpm x 2 blades). Each option below changes the frame
data only (a section, a joint, a member, the rotor's height) and reads the new mode, its rotor share and the grams it costs.

  python3 duet/overseer/pod_vib.py [--out duet/overseer/plate_t/pod_vib.json]

Numbers: F frame model, E estimate, C CAD. Run from the repo root.
"""
import os, sys, json, math, copy, argparse
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DUET = os.path.dirname(HERE)
ROOT = os.path.dirname(DUET)
sys.path.insert(0, os.path.join(DUET, "tests"))
sys.path.insert(0, ROOT)
import frame as F  # noqa: E402
from scipy.linalg import eigh  # noqa: E402

FRAME = os.path.join(HERE, "overseer_duet_topo.frame.json")
ASM = os.path.join(HERE, "overseer_duet_topo.assembly.json")
MOTOR = dict(m=81.0, r=13.85, h=26.0)
PROP = dict(m=10.0, L=254.0)
PLATE_G = 4.19                                     # the drawn 3.0 plate at PCTG-CF (M, plate_t prep)
RHO_C = 1.55                                       # g / cm3, carbon tube (E)
BAND = dict(hover_1p=110.4, hover_bp=220.8, full_1p=168.4, full_bp=336.8, hover_bp_band=(205.0, 250.0))   # E, T2


def tube(d, di):
    A = math.pi / 4 * (d * d - di * di); I = math.pi / 64 * (d ** 4 - di ** 4)
    return dict(E=120000.0, G=46153.84615384615, A=A, I=I, J=2 * I, d_out=d, d_in=di, material="carbon tube" if di else "carbon rod")


def base_data(rotor_dz=0.0):
    """the frame data with rotors 1 to 4 as rigid bodies (plate_t.frame_modes, offset model, the 3.0 plate); rotor_dz moves each
    rotor's parts by dz (the motor lower on its pod: dz < 0)"""
    data = json.load(open(FRAME)); A = json.load(open(ASM))
    pods = {p["node"]: p["name"] for p in data["pods"]}
    pg0 = next(p["mass_g"] for p in A["parts"] if p["name"] == "motor plate 1")
    for m in data["masses"]:
        if m["node"] in pods:
            m["mass_g"] = float(m["mass_g"]) + (PLATE_G - pg0)
    for node, name in pods.items():
        k = int(name.split()[-1]); pr = np.asarray(A["props"][k - 1]["centre"], float)
        zb = -37.0 + rotor_dz
        mm, pm, pg = MOTOR["m"], PROP["m"], PLATE_G
        parts = [(mm, pr + [0, 0, zb + MOTOR["h"] / 2 - pr[2]]), (pm, pr + [0, 0, rotor_dz]), (pg, pr + [0, 0, zb - 1.5 - pr[2]])]
        mt = sum(p_[0] for p_ in parts); cg = sum(p_[0] * p_[1] for p_ in parts) / mt
        J = np.zeros(3)
        Jm = np.array([mm * (3 * MOTOR["r"] ** 2 + MOTOR["h"] ** 2) / 12] * 2 + [mm * MOTOR["r"] ** 2 / 2])
        Ip = pm * PROP["L"] ** 2 / 12.0
        for (m_, c_), Jc in zip(parts, (Jm, np.array([Ip / 2, Ip / 2, Ip]), np.array([pg * 21.0 ** 2 / 4] * 2 + [pg * 21.0 ** 2 / 2]))):
            r_ = c_ - cg; J += Jc + m_ * (r_ @ r_ - r_ ** 2)
        for m in data["masses"]:
            if m["node"] == node:
                m["mass_g"] = float(m["mass_g"]) - mt
        data.setdefault("rigid_bodies", []).append(dict(name=f"rotor {k}", cg=cg.tolist(), mass_g=mt, I_gmm2=J.tolist(), nodes=[node]))
    return data


def modes(data, n_show=12):
    model = F.Model(copy.deepcopy(data), layers=False)
    base = max([b for b in model.bodies if not b["name"].startswith("rotor")], key=lambda b: b["mass"])
    bd = F.body_dofs(model, base["master"])
    K, _ = model.assemble(); Kr = model.T.T @ K @ model.T; Mr = model.mass_matrix()
    dg = np.diag(Kr); free = [i for i in np.where(dg > 1e-9 * dg.max())[0] if i not in bd]
    Kf, Mf = Kr[np.ix_(free, free)], Mr[np.ix_(free, free)]
    w, Vh = eigh(Kf, Mf); fh = np.sqrt(np.clip(w, 0, None)) * 1000.0 / (2 * np.pi)
    tot = np.einsum("ij,ij->j", Vh, Mf @ Vh); pos = {dd: i for i, dd in enumerate(free)}
    pods = {p["node"]: p["name"] for p in model.pods}
    out = {}
    for node, name in pods.items():
        k = name.split()[-1]
        rb = [b["master"] for b in model.bodies if b["name"] == f"rotor {k}"]
        ns = [node] + rb
        dofs = [pos[x] for n_ in ns if n_ in model.col for x in range(model.col[n_], model.col[n_] + 6) if x in pos]
        part = np.einsum("ij,ij->j", Vh[dofs], Mf[np.ix_(dofs, dofs)] @ Vh[dofs]) / np.maximum(tot, 1e-30)
        hit = [i for i in range(len(fh)) if part[i] >= 0.25]
        if not hit:
            out[name] = None; continue
        i = hit[0]
        # the mode's shape at the rotor: its CG's translation and its rotation, full dofs
        ur = np.zeros(Kr.shape[0]); ur[free] = Vh[:, i]; uf = model.T @ ur
        sh = {}
        if rb:
            c = model.col[rb[0]]; tr, rot = ur[c:c + 3], ur[c + 3:c + 6]
            sc = max(np.abs(tr).max(), 1e-30)
            sh = dict(trans=[round(float(x / sc), 2) for x in tr], rot_mm=[round(float(x / sc) * 30.0, 2) for x in rot])
        # strain energy by member (and springs), this mode
        se = []
        for m in model.members:
            ix = np.r_[model.idx(m["i"]), model.idx(m["j"])]; kg = m["T"].T @ m["kl"] @ m["T"]
            se.append((float(uf[ix] @ kg @ uf[ix]) / 2, m["name"], m["section"]))
        for s in model.springs:
            D, _ = F.spring_D(s, None); ix = np.r_[model.idx(s["i"]), model.idx(s["j"])]
            se.append((float(uf[ix] @ (s["B"].T @ D @ s["B"]) @ uf[ix]) / 2, s["name"], "spring"))
        bodies = {}
        for b in model.bodies:
            if b["name"].startswith("rotor") or b["master"] not in model.col:
                continue
            c = model.col[b["master"]]; dd = [pos[x] for x in range(c, c + 6) if x in pos]
            if dd:
                bodies[b["name"]] = round(float(Vh[dd, i] @ Mf[np.ix_(dd, dd)] @ Vh[dd, i] / tot[i]), 3)
        st = sum(x[0] for x in se) or 1.0
        top = sorted(se, reverse=True)[:6]
        out[name] = dict(hz=round(float(fh[i]), 1), ke=round(float(part[i]), 3), ke_bodies=bodies, shape=sh,
                         energy=[(nm, sec, round(v / st, 3)) for v, nm, sec in top])
    return out, [round(float(x), 1) for x in fh[:n_show]]


def member_idx(data, names):
    return [k for k, m in enumerate(data["members"]) if m.get("name") in names]


def grams(data, ks, new_sec, old_secs=None):
    """the carbon's own grams change on members ks (E, 1.55 g / cm3); sockets unchanged"""
    X = np.asarray(data["nodes"], float); dg = 0.0
    for k in ks:
        m = data["members"][k]; L = float(np.linalg.norm(X[m["j"]] - X[m["i"]]))
        a0 = data["sections"][m["section"]]["A"]
        dg += (new_sec["A"] - a0) * L * RHO_C * 1e-3
    return round(dg, 2)


def option_section(name, members, sec, note):
    def f(d):
        ks = member_idx(d, members); key = f"opt_{name}"
        d["sections"][key] = dict(sec); dg = grams(d, ks, sec)
        for k in ks:
            d["members"][k]["section"] = key
        return d, dg
    return dict(name=name, note=note, apply=f)


def add_member(name, i_name, j_name, sec, note, sock_d=3.2, twin=True):
    """a new member i-j and, with twin, its y-mirror (P0 -> P3, a + node -> its - node)"""
    def f(d):
        nn = d["node_names"]; key = f"opt_{name}"; d["sections"][key] = dict(sec)
        X = np.asarray(d["nodes"], float); dg = 0.0
        pairs = [(i_name, j_name)] + ([(i_name.replace("P0", "P3"), j_name.replace("+", "-"))] if twin else [])
        for a_, b_ in pairs:
            i, j = nn.index(a_), nn.index(b_); L = float(np.linalg.norm(X[j] - X[i]))
            so = dict(depth_mm=13.5, bore_mm=sock_d, wall_mm=3.0, printed_body="?", material="pctg", bearing_MPa=40.0)
            d["members"].append(dict(i=i, j=j, section=key, role="arm", name=f"{a_}-{b_} (option)", socket_i=dict(so), socket_j=dict(so)))
            dg += sec["A"] * L * RHO_C * 1e-3 + 2 * 0.6                     # + two printed sockets (E, 0.6 g each)
        return d, round(dg, 2)
    return dict(name=name, note=note, apply=f)


def run(out_path=None):
    base = base_data()
    b_modes, b_list = modes(base)
    print("base", json.dumps(b_modes["motor 1"]), b_list[:8], flush=True)
    t64 = tube(6.0, 4.0)
    opts = [
        option_section("arm 6 solid", ["P0-CA0", "P3-CA3"], tube(6.0, 0.0),
                       "pods 1 and 4's arm to the core (tube 6 x 4) as 6 mm solid carbon; same sockets (6.2 bore)"),
        option_section("arm 8 x 6", ["P0-CA0", "P3-CA3"], tube(8.0, 6.0),
                       "the same arm as an 8 x 6 tube (new 8.2 sockets at P0 and the core; breaks the 6 and 3 mm tube set)"),
        option_section("arm 10 x 8", ["P0-CA0", "P3-CA3"], tube(10.0, 8.0), "the same arm as a 10 x 8 tube (new sockets)"),
        option_section("all pod 1 and 4 tubes 6 solid", ["P0-CA0", "P3-CA3", "P0-B7", "P3-B7", "HL+-P0", "HL--P3"], tube(6.0, 0.0),
                       "every 6 x 4 tube at pods 1 and 4 (arm, B7 tie, head boom) as 6 mm solid"),
        option_section("pod 3 mm rods solid", ["P0-B0", "P0-CQF+", "P3-B6", "P3-CQF-"], tube(3.0, 0.0),
                       "pods 1 and 4's 3 x 1.5 rods as 3 mm solid"),
        option_section("lower arm 6 x 4", ["P0-CQF+", "P3-CQF-"], t64,
                       "pods 1 and 4's lower arm rod to the core (3 x 1.5 to CQF+-) as a 6 x 4 tube (6.2 sockets at P0, P3 and the core)"),
        option_section("both arms 6 x 4, upper 6 solid", ["P0-CA0", "P3-CA3"], tube(6.0, 0.0),
                       "(with lower arm 6 x 4) the upper arm 6 mm solid too"),
        add_member("brace CS 3", "P0", "CS+", tube(3.0, 1.5), "a new 3 x 1.5 rod from P0 to CS+ (and P3 to CS-), low under the props"),
        add_member("brace CS 6x4", "P0", "CS+", t64, "a new 6 x 4 tube from P0 to CS+ (and P3 to CS-)", sock_d=6.2),
    ]
    rows = [dict(option="today (3.0 plate)", note="frame model, rotor model", dg=0.0, **{k: b_modes[k] for k in ("motor 1", "motor 2")},
                 low=b_list[:6])]
    combo = {"both arms 6 x 4, upper 6 solid": "lower arm 6 x 4"}
    by = {o["name"]: o for o in opts}
    for o in opts:
        d, dg = o["apply"](copy.deepcopy(base))
        if o["name"] in combo:
            d, dg2 = by[combo[o["name"]]]["apply"](d); dg += dg2
        mo, lst = modes(d)
        rows.append(dict(option=o["name"], note=o["note"], dg=dg, **{k: mo[k] for k in ("motor 1", "motor 2")}, low=lst[:6]))
        print(o["name"], dg, mo["motor 1"]["hz"] if mo["motor 1"] else None, mo["motor 1"]["energy"][:3] if mo["motor 1"] else None, flush=True)
    for dz in (-5.0, -10.0):
        d = base_data(rotor_dz=dz); mo, lst = modes(d)
        rows.append(dict(option=f"rotor {dz:g} lower", note=f"motor, prop and plate {abs(dz):g} mm lower on the pod (a shorter pod; the "
                         "prop plane moves too: fails the 12 mm rod rule from 3 mm, HL+-CA0 11.4, plate_t clear)", dg=0.0,
                         **{k: mo[k] for k in ("motor 1", "motor 2")}, low=lst[:6]))
        print("rotor", dz, mo["motor 1"]["hz"], flush=True)
    for dz in (5.0,):
        d = copy.deepcopy(base); nn = d["node_names"]
        for q in ("P0", "P3"):
            d["nodes"][nn.index(q)][2] += dz
        mo, lst = modes(d)
        rows.append(dict(option=f"pod node {dz:g} up", note=f"pods 1 and 4's node {dz:g} mm higher (closer under the plate), the rotor "
                         "and props where they are: a shorter pod, every member at P0 and P3 re-angled", dg=0.0,
                         **{k: mo[k] for k in ("motor 1", "motor 2")}, low=lst[:6]))
        print("pod node up", dz, mo["motor 1"]["hz"], flush=True)
    res = dict(band=BAND, plate_g=PLATE_G, rows=rows,
               model="frame model (F): T5's held modes, the pack held; pods lumped at their node, each rotor (motor, prop, plate) a rigid "
                     "body at its CG with its inertia (E); sockets rigid (the model has no socket flex)")
    if out_path:
        json.dump(res, open(out_path, "w"), indent=1)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "plate_t", "pod_vib.json"))
    a = ap.parse_args()
    run(a.out)


if __name__ == "__main__":
    main()
