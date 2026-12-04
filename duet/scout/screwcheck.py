"""Every screw on the Scout installable (Spark 3 Dec: "All screws are able to be screwed in, every single screw"; the motor
screws: a must-pass check on all 16 M2 holes).

Per screw in the assembly's screw list (duet/scout/mounts.py screw(): the seat where its head or washer bears, the axis it goes
in, head and washer size, the driver's path): the head's room (the head or washer diameter + 0.2, from 0.05 off the seat back
along the axis for the head and washer height) and the driver's straight path on from the head's top (tool_d across: 4.0, a hex
key and its ball end; tool_l long: 60 for the motor screws, from below; the key room ACCESS for the rest, 17 over an M2, 20
over an M2.5, 22 over an M3, research 12) must miss every posed part. Left out: the props and the pack (they go on last), and
the parts the screw's own `exclude` names that go on after it (the assembly order: the Radxa's heatsink after its screws, the
camera after its cradle's horn screws); the screw's own part is always checked (its counterbore must give the head room).
A part the screw clamps under its washer with a designed squeeze (`clamps`, `squeeze`: the v2 domes' TPU shelf stands 0.2
over the ring the washer stops on, 4 Dec) is checked from that far back off the seat, so the squeeze is not a missing head
room; its driver's path is checked as any other part's. A miss is an overlap under 0.05 mm3 (M, the posed meshes). A screw that fails gets its clear length along the path.

python3 duet/scout/screwcheck.py <assembly.json> <out.json>
"""
import json, os, sys
import numpy as np
import manifold3d as mf
import trimesh

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from duet.lib import geom as G  # noqa: E402

TOL = 0.05                 # mm3: an overlap under this is a touch (coincident faces)
LAST = ("prop ", "battery")  # go on last: never in a screw's way while it is driven


def load_parts(A, base):
    out = []
    for p in A["parts"]:
        if "mesh" not in p or p["name"].startswith(LAST):
            continue
        path = p["mesh"] if os.path.isabs(p["mesh"]) else os.path.join(base, p["mesh"])
        m = trimesh.load(path, force="mesh")
        if "pose" in p:
            m.apply_transform(np.asarray(p["pose"], float))
        out.append(dict(name=p["name"], tm=m, lo=m.bounds[0], hi=m.bounds[1], mf=None, nodes=p.get("nodes") or []))
    return out


def as_mf(q):
    if q["mf"] is None:
        m = q["tm"]
        q["mf"] = mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))
    return q["mf"]


def overlap(parts, a, b, r, skip):
    """mm3 of each part inside the cylinder a-b of radius r"""
    if np.linalg.norm(b - a) < 1e-6:
        return {}
    cyl = G.cyl(a, b, r, seg=32)
    lo, hi = np.minimum(a, b) - r, np.maximum(a, b) + r
    out = {}
    for q in parts:
        if q["name"] in skip or np.any(q["hi"] < lo) or np.any(q["lo"] > hi):
            continue
        v = float((as_mf(q) ^ cyl).volume())
        if v > TOL:
            out[q["name"]] = round(v, 3)
    return out


def own_part(A, s):
    """the part the screw goes into ("node B3" printed with the rear foot, a node merged into a group or the core)"""
    names = {p["name"] for p in A["parts"]}
    if s["part"] in names:
        return s["part"]
    if s["part"].startswith("node "):
        n = s["part"][5:]
        for p in A["parts"]:
            if n in (p.get("nodes") or []) or p["name"] == f"rear foot {n}":
                return p["name"]
        return "core"
    return s["part"]


def check(A, base):
    parts = load_parts(A, base)
    rows = []
    for s in A.get("screws", []):
        part = own_part(A, s)
        ax = np.asarray(s["axis"], float); ax /= np.linalg.norm(ax)
        seat = np.asarray(s["seat"], float)
        skip = set(x for x in s.get("exclude", []) if x != part)
        top = seat - ax * s["head_h"]
        clamp = set(s.get("clamps", [])) - skip              # a part clamped under the washer with a designed squeeze (the v2
        head = overlap(parts, seat - ax * 0.05, top, s["head_d"] / 2 + 0.1, skip | clamp)   # domes' TPU shelf, 0.2): its head
        if clamp:                                            # room starts the squeeze back from the seat
            head.update(overlap([q for q in parts if q["name"] in clamp], seat - ax * (float(s.get("squeeze", 0.0)) + 0.05), top,
                                s["head_d"] / 2 + 0.1, skip))
        tool = overlap(parts, top, top - ax * s["tool_l"], s["tool_d"] / 2, skip) if s.get("tool", True) else {}
        clear = s["tool_l"]
        if tool:                                               # the clear length along the path (bisection)
            lo_, hi_ = 0.0, s["tool_l"]
            for _ in range(9):
                mid = 0.5 * (lo_ + hi_)
                if overlap(parts, top, top - ax * mid, s["tool_d"] / 2, skip):
                    hi_ = mid
                else:
                    lo_ = mid
            clear = round(lo_, 1)
        rows.append(dict(name=s["name"], part=part, kind=s["kind"], washer=s.get("washer"), seat=s["seat"], axis=s["axis"],
                         head_room=dict(d=round(s["head_d"] + 0.2, 2), h=s["head_h"], hits=head),
                         tool_path=dict(d=s["tool_d"], need=s["tool_l"], clear=clear, hits=tool),
                         after=sorted(skip), **(dict(clamped=sorted(clamp), squeeze_mm=s.get("squeeze", 0.0)) if clamp else {}),
                         pass_=not head and not tool))
    return rows


def motor_table(rows):
    """the 16 M2 motor holes: one row each"""
    out = []
    for r in rows:
        if not r["name"].startswith("motor "):
            continue
        out.append(dict(hole=r["name"], seat_z=round(r["seat"][2], 2), head_room_clear=not r["head_room"]["hits"],
                        washer_recess=r["washer"], path_need_mm=r["tool_path"]["need"], path_clear_mm=r["tool_path"]["clear"],
                        path_d=r["tool_path"]["d"], blocked_by=sorted(set(r["head_room"]["hits"]) | set(r["tool_path"]["hits"])),
                        pass_=r["pass_"]))
    return out


def main():
    am, out = os.path.abspath(sys.argv[1]), sys.argv[2]
    A = json.load(open(am))
    rows = check(A, os.path.dirname(am))
    mt = motor_table(rows)
    res = dict(test="screw access (duet/scout/screwcheck.py)", assembly=os.path.relpath(am, ROOT) if am.startswith(ROOT) else am,
               rule="head room (head or washer d + 0.2, from the seat for its height) and a straight driver path (4.0 across; 60 "
                    "long for the motor screws from below, 17 / 20 / 22 key room over M2 / M2.5 / M3 for the rest) clear of every "
                    "posed part but the props, the pack and the parts the screw goes in before; overlap under 0.05 mm3 (M)",
               n=len(rows), n_pass=sum(r["pass_"] for r in rows), pass_=all(r["pass_"] for r in rows),
               motor_holes=dict(n=len(mt), n_pass=sum(r["pass_"] for r in mt), pass_=bool(mt) and all(r["pass_"] for r in mt), table=mt),
               failures=[r["name"] for r in rows if not r["pass_"]], screws=rows)
    json.dump(res, open(out, "w"), indent=1)
    print(f"screws {res['n_pass']}/{res['n']} pass; motor holes {res['motor_holes']['n_pass']}/{res['motor_holes']['n']}"
          + (f"; FAIL {res['failures']}" if res["failures"] else ""))
    for r in rows:
        if not r["pass_"]:
            print(" ", r["name"], r["part"], "head", r["head_room"]["hits"], "tool", r["tool_path"]["hits"], "clear", r["tool_path"]["clear"])


if __name__ == "__main__":
    main()
