"""Scout carbon spans, measured on the posed meshes (Spark 3 Dec: "a ton of super short carbon rods ... those nodes that are so
close together to be one body").

For every carbon member: its centre-to-centre length, and its exposed carbon: the length along the rod not held inside either end's
printed body. The rod's line is sampled every 0.5 mm; at each station 8 points on a ring in the socket wall (bore / 2 + 1.0) are
tested against the two end bodies' meshes; a station is held when 5 of the 8 are inside. Exposed = centre-to-centre minus the held
run from each end. The carbon's own grams come from the assembly's cut list.

usage: python3 duet/scout/rodspan.py <assembly.json> <frame.json> [out.json]
"""
import json, os, sys
import numpy as np, trimesh

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from duet.scout.swapcheck import load                                  # noqa: E402


def body_of(n, names):
    """the printed part a frame node belongs to"""
    for p in names:
        if p == f"node {n}":
            return p
    for p, ns in names.items():
        if ns and n in ns:
            return p
    if n[0] == "P" and n[1:].isdigit():
        return f"motor pod {int(n[1:]) + 1}"
    if n in ("HB", "HL", "HR"):
        return "head frame"
    if n[0] == "C":
        return "core"
    return None


def spans(A, parts, F, step=0.5):
    names = {p["name"]: p.get("nodes") for p, _ in parts if p.get("printed")}
    mesh = {p["name"]: m for p, m in parts}
    X = {n: np.asarray(F["nodes"][i], float) for i, n in enumerate(F["node_names"])}
    sec = F["sections"]
    out = []
    for c in A["carbon"]:
        a, b = c["a"], c["b"]; pa, pb = X[a], X[b]; L = float(np.linalg.norm(pb - pa)); u = (pb - pa) / L
        e1 = np.cross(u, [0, 0, 1.0]); e1 = e1 / np.linalg.norm(e1) if np.linalg.norm(e1) > 1e-6 else np.array([1.0, 0, 0])
        e2 = np.cross(u, e1)
        s = sec.get(c["section"], {}); r = float(s.get("bore", s.get("d_out", 3.2) + 0.2)) / 2 + 1.0
        ring = np.array([np.cos(t) * e1 + np.sin(t) * e2 for t in np.linspace(0, 2 * np.pi, 8, endpoint=False)]) * r
        ts = np.arange(0.0, L + 1e-9, step)
        P = (pa[None, None, :] + ts[:, None, None] * u[None, None, :] + ring[None, :, :]).reshape(-1, 3)
        held = np.zeros(len(ts), bool); ends = {}
        for n in (a, b):
            bn = body_of(n, names); ends[n] = bn
            if bn in mesh:
                held |= mesh[bn].contains(P).reshape(len(ts), 8).sum(axis=1) >= 5
        ia = int(np.argmin(held)) if not held.all() else len(ts)                       # held run from a
        ib = int(np.argmin(held[::-1])) if not held.all() else len(ts)                 # held run from b
        exposed = max(0.0, L - ts[min(ia, len(ts) - 1)] - ts[min(ib, len(ts) - 1)]) if not held.all() else 0.0
        out.append(dict(rod=c["name"], section=c["section"], role=c.get("role"), a=a, b=b, body_a=ends[a], body_b=ends[b],
                        centre_mm=round(L, 1), cut_mm=c["cut_mm"], exposed_mm=round(exposed, 1), carbon_g=c["mass_g"],
                        ends=[pa.round(2).tolist(), pb.round(2).tolist()]))
    return sorted(out, key=lambda x: x["exposed_mm"])


if __name__ == "__main__":
    A, parts = load(os.path.abspath(sys.argv[1]))
    F = json.load(open(sys.argv[2]))
    R = spans(A, parts, F)
    for x in R:
        print(f"{x['rod']:<10} {x['section']:<8} centre {x['centre_mm']:6.1f}  cut {x['cut_mm']:6.1f}  exposed {x['exposed_mm']:6.1f}  "
              f"{x['carbon_g']:.2f} g  {x['body_a']} / {x['body_b']}")
    if len(sys.argv) > 3:
        json.dump(R, open(sys.argv[3], "w"), indent=1)
