"""The two drones as the bumper study reads them: every bumpered node's centre, bumper axis, hub radius and socket collars
from the current frame model and assembly (read only; the build files are not touched)."""
import copy, json, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DUET = os.path.dirname(HERE)
ROOT = os.path.dirname(DUET)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(DUET, "tests"))
from duet.lib import bumper as BU  # noqa: E402

CFG = dict(
    scout=dict(key="domes", axis="axis", prefix="U", hub_extra=0.0, drop=("R0",),   # R0 (roof hub dome) is being removed
               wash=0.02509),
    overseer=dict(key="tips", axis="v", prefix="X", hub_extra=0.5, drop=(), wash=0.01894),
)
ROD_BORE = 3.2             # Spark 3 Dec: the cage rods become 3.0 x 1.5 carbon tube, socket bore 3.2 (every node drawn here)
BAR_R, BAR_S = 4.0, 15.0     # a printed bar leaving a node (no socket): taken as a collar of this radius and length (E)


def paths(d):
    return os.path.join(DUET, d, f"{d}_duet.frame.json"), os.path.join(DUET, d, f"{d}_duet.assembly.json")


def load(d):
    fr, am = paths(d)
    F = json.load(open(fr)); A = json.load(open(am))
    c = CFG[d]
    nn = F["node_names"]; X = np.array(F["nodes"], float)
    ends = {}
    for cb in A["carbon"]:
        ends[(cb["name"], cb["a"])] = cb["ends"][0]; ends[(cb["name"], cb["b"])] = cb["ends"][1]
    recs = A[c["key"]]
    nodes = {}
    for n, rec in recs.items():
        if n in c["drop"]:
            continue
        i = nn.index(n)
        collars, sockets = [], []
        for m in F["members"]:
            if i not in (m["i"], m["j"]):
                continue
            o = m["j"] if m["i"] == i else m["i"]
            sk = m["socket_i"] if m["i"] == i else m["socket_j"]
            w = X[o] - X[i]; w = w / np.linalg.norm(w)
            if sk is None:
                collars.append((w, BAR_R, BAR_S))
                continue
            e = ends.get((m["name"], n))
            stop = float(np.linalg.norm(np.array(e) - X[i])) if e is not None else 6.0
            bore = ROD_BORE if sk["bore_mm"] < 4.0 else sk["bore_mm"]
            collars.append((w, bore / 2 + sk["wall_mm"], stop + sk["depth_mm"]))
            sockets.append((w, bore, sk["wall_mm"], sk["depth_mm"], stop))
        hub = max(r for _, r, _ in collars if r != BAR_R) + c["hub_extra"]
        nd = BU.local_node(X[i], rec[c["axis"]], collars, hub)
        nd.update(name=n, group=n[0], rec=rec,
                  sockets=[(nd["Rm"].T @ w, b, wl, dp, st) for w, b, wl, dp, st in sockets])
        nodes[n] = nd
    return dict(name=d, F=F, A=A, frame=fr, asm=am, nodes=nodes, cfg=c)


def frame_with(D, laws, masses, reach, node_dm=None):
    """a copy of the frame data with each bumper's law, mass and crown offset replaced; dropped bumpers made rigid and
    massless (the node itself is the contact); node_dm adds PCTG mass (g) at the node (a boss, or one taken away)"""
    F = copy.deepcopy(D["F"])
    nn = F["node_names"]
    pre = D["cfg"]["prefix"]
    for s in F["springs"]:
        if s.get("role") != "bumper":
            continue
        n = nn[s["i"]]
        if n in laws:
            s["curve"] = laws[n]; s["k_rigid"] = laws[n][0][1] / laws[n][0][0]
        elif n in D["cfg"]["drop"]:
            s["curve"] = [[0.02, 2000.0], [0.05, 1.0e5]]; s["k_rigid"] = 1.0e5
    for m in F["masses"]:
        n = nn[m["node"]]
        if n.startswith(pre) and n[1:] in masses:
            m["mass_g"] = masses[n[1:]]
        elif n.startswith(pre) and n[1:] in D["cfg"]["drop"]:
            m["mass_g"] = 0.05
        elif node_dm and n in node_dm and m["what"] == "cage":
            m["mass_g"] = max(0.05, m["mass_g"] + node_dm[n])
    rch = []
    for i, r in zip(F["contact_nodes"], F["contact_reach"]):
        n = nn[i]
        if n.startswith(pre) and n[1:] in reach:
            rch.append(np.round(reach[n[1:]], 3).tolist())
        elif n.startswith(pre) and n[1:] in D["cfg"]["drop"]:
            q = np.asarray(D["A"][D["cfg"]["key"]][n[1:]][D["cfg"]["axis"]], float)
            rch.append(np.round(q * 5.5, 3).tolist())               # the bare roof hub
        else:
            rch.append(r)
    F["contact_reach"] = rch
    return F


def t4(D, F):
    import frame as FR, impact as IM
    m = FR.Model(F, layers=True, assembly=D["asm"])
    r = IM.t4(m)
    dirs = {tuple(np.round(x["dir"], 2)): x for x in r["directions"]}
    top = dirs.get((0.0, 0.0, 1.0))
    worst = r["v_survive_min_mps"]
    return dict(worst=round(float(worst["value"]), 3), worst_case=worst.get("case"),
                mean=round(float(r["v_survive_mean_mps"]), 3),
                corner=round(float(r.get("corners", {}).get("v_survive_min_mps") or np.nan), 3),
                top=round(float(top["v_survive_mps"]), 3) if top else None, mass_frame_g=round(float(m.total_mass), 1))


def hover(D, mass_g):
    import propulsion as PR
    man = copy.deepcopy(D["A"])
    man["propulsion"] = dict(man["propulsion"], cage_thrust_factor=1.0 / (1.0 - D["cfg"]["wash"]))
    h = PR.t2(man, mass_g)
    v = h.get("hover_time_min")
    return float(v["value"] if isinstance(v, dict) else v)
