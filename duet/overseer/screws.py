"""Screw install check (Spark 3 Dec: "the motor mount screw orientation needs to be possible to install"; "make sure all the
electronics are actually mountable").

design.py lists every screw of the build in the assembly (`screws`: seat on its seat face, axis out toward the head, size, head
and washer, assembly stage, the parts it clamps, a bench list when it goes in off the drone). On the built meshes in pose it probes
each one for:
  1. head room: the head plus its washer (a cylinder Ø washer (or head) + 0.5, washer + head + 0.3 tall off the seat face);
  2. tool path: a straight cylinder Ø5 (a 2.0 / 2.5 hex key or driver) along the screw axis, from the head's top 60 mm out
     (where that is blocked, except on the motor screws, the same path tilted 10 to 25 deg: a ball-end key, reported as such);
     both against the parts in place when the screw goes in: on the bench only the bench parts, otherwise every part whose
     assembly stage is not later than the screw's (props are fitted last and left out; the parts the screw clamps are out);
  3. head room in the finished drone: the head against every part (props and the E wiring envelope out).
It also sweeps each slide-in path (`slides`): the named parts moved from their place along each listed direction, against the
parts fitted before them; a slide passes if one direction is clear for its whole travel.
Each hole and path reads pass or fail with the parts in its way and the volume that blocks it (mm3, M: from the meshes).

Run (repo root): python3 -m duet.overseer.screws [assembly.json] [--out results.json]
"""
import json, os, sys, argparse
import numpy as np
import trimesh
import manifold3d as mf

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
from duet.lib import geom as G                                  # noqa: E402

ASSEMBLY = os.path.join(HERE, "overseer_duet.assembly.json")
TOOL = dict(d=5.0, L=60.0)               # 2.0 / 2.5 hex key or driver, straight along the axis
SKIP_GROUPS = ("props",)                 # fitted last
FINAL_SKIP = ("wires and plugs",)        # the E envelope of the routed wiring
EPS_MM3 = 0.02
BALL_END = (10.0, 15.0, 20.0, 25.0)      # where the straight path is blocked: a ball-end hex key turns a screw up to 25 deg off
STRICT = ("motor", "motor plate")        # its axis (E); the motor screws keep the straight path (Spark 3 Dec)


def _tilted(o, deg, az):
    e1 = np.cross(o, [0.0, 0.0, 1.0])
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.cross(o, [1.0, 0.0, 0.0])
    e1 = e1 / np.linalg.norm(e1); e2 = np.cross(o, e1)
    a, b = np.radians(deg), np.radians(az)
    return np.cos(a) * o + np.sin(a) * (np.cos(b) * e1 + np.sin(b) * e2)


def to_mf(t):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))


def mesh_path(mesh, adir):
    """the file an assembly's mesh entry names: the path itself (absolute, or from the repo root, or from the assembly's folder),
    else its own folder's name and file beside the assembly (a build or a copied assembly: <adir>/meshes_topo/x.stl), else
    <adir>/meshes/<file> (a bare file name). None when none exists"""
    b = os.path.basename(mesh); d = os.path.basename(os.path.dirname(mesh))
    cands = [mesh] if os.path.isabs(mesh) else [os.path.join(ROOT, mesh), os.path.join(adir, mesh)]
    if d:
        cands.append(os.path.join(adir, d, b))
    cands.append(os.path.join(adir, "meshes", b))
    return next((c for c in cands if os.path.exists(c)), None)


def load_parts(assembly_path):
    """every part's mesh as the assembly names it (meshes_topo included). A part that names a mesh no file matches stops the
    probe (it used to be skipped, so the topo assembly's probe never saw its grown parts: 5 Dec, plate-thick worker)"""
    A = json.load(open(assembly_path))
    adir = os.path.dirname(os.path.abspath(assembly_path))
    out, missing = [], []
    for r in A["parts"]:
        if not r.get("mesh") or r.get("group") in SKIP_GROUPS:
            continue
        f = mesh_path(r["mesh"], adir)
        if f is None:
            missing.append(f"{r['name']}: {r['mesh']}")
            continue
        t = trimesh.load(f, force="mesh")
        if "pose" in r:
            t.apply_transform(np.asarray(r["pose"], float))
        out.append(dict(name=r["name"], group=r.get("group"), stage=r.get("stage", 0), t=t, m=to_mf(t), lo=t.bounds[0], hi=t.bounds[1],
                        mesh=os.path.relpath(f, ROOT) if f.startswith(ROOT) else f))
    if missing:
        raise FileNotFoundError(f"screws.py: {len(missing)} part mesh(es) not found (" + os.path.relpath(os.path.abspath(assembly_path), ROOT)
                                + "): " + "; ".join(missing))
    return A, out


def _hits(reg, parts):
    rb = _bbox(reg)
    hits = {}
    for q in parts:
        if np.any(rb[1] < q["lo"] - 0.1) or np.any(rb[0] > q["hi"] + 0.1):
            continue
        v = float(mf.Manifold.batch_boolean([q["m"], reg], mf.OpType.Intersect).volume())
        if v > EPS_MM3:
            hits[q["name"]] = round(v, 2)
    return hits


def _bbox(m):
    b = m.bounding_box()
    try:
        return np.array(b).reshape(2, 3)
    except Exception:
        return np.array([list(b.min), list(b.max)])


def probe_screw(s, parts):
    seat = np.asarray(s["seat"], float); o = np.asarray(s["out"], float); o = o / np.linalg.norm(o)
    hh = s["washer_t"] + s["head_h"] + 0.3
    r_head = max(s["washer_d"], s["head_d"]) / 2 + 0.25
    head = G.cyl(seat + o * 0.05, seat + o * hh, r_head, seg=32)
    tool = G.cyl(seat + o * hh, seat + o * (hh + TOOL["L"]), TOOL["d"] / 2, seg=32)
    clamps = set(s.get("clamps") or [])
    if s.get("bench"):
        obst = [q for q in parts if q["name"] in s["bench"] and q["name"] not in clamps]
        mode = "bench"
    else:
        obst = [q for q in parts if q["stage"] <= s["stage"] and q["name"] not in clamps]
        mode = f"stage {s['stage']}"
    hb = _hits(head, obst); tb = _hits(tool, obst)
    fb = _hits(head, [q for q in parts if q["name"] not in clamps and q["name"] not in FINAL_SKIP])
    ball = None
    if tb and not hb and s["group"] not in STRICT:
        for deg in BALL_END:
            for az in range(0, 360, 30):
                d = _tilted(o, deg, az)
                if not _hits(G.cyl(seat + o * hh, seat + o * hh + d * TOOL["L"], TOOL["d"] / 2, seg=32), obst):
                    ball = dict(tilt_deg=deg, dir=[round(float(c), 3) for c in d]); break
            if ball:
                break
    ok = not hb and (not tb or ball) and not fb
    return dict(name=s["name"], group=s["group"], size=s["size"], stage=s["stage"], mode=mode, into=s["into"],
                seat=[round(float(c), 2) for c in seat], out=[round(float(c), 3) for c in o],
                washer=f"{s['washer_d']:g} x {s['washer_t']:g}" if s["washer_d"] else "none",
                head_room="pass" if not hb else "fail", head_blocked_by=hb, tool_path="pass" if not tb else "fail", tool_blocked_by=tb,
                ball_end=ball, final_head_room="pass" if not fb else "fail", final_blocked_by=fb,
                result=("pass" if not tb else f"pass, ball-end key at {ball['tilt_deg']:g} deg") if ok else "fail")


def probe_slide(sl, parts, step=1.5):
    names = set(sl["parts"])
    mov = [q for q in parts if q["name"] in names]
    if not mov:
        return dict(name=sl["name"], result="n/a", note="parts not in the build")
    M = mf.Manifold.batch_boolean([q["m"] for q in mov], mf.OpType.Add) if len(mov) > 1 else mov[0]["m"]
    obst = [q for q in parts if q["stage"] < sl["stage"] and q["name"] not in names and q["name"] not in FINAL_SKIP]
    lift = np.asarray(sl.get("lift", [0, 0, 0]), float)
    rows = []
    for d in sl["dirs"]:
        d = np.asarray(d, float); d = d / np.linalg.norm(d)
        first, blk = None, {}
        for s_ in np.arange(0.0, sl["travel"] + 1e-6, step):
            t = lift + d * s_
            h = _hits(M.translate(tuple(float(c) for c in t)), obst)
            if h:
                first, blk = round(float(s_), 1), h
                break
        rows.append(dict(dir=[round(float(c), 3) for c in d], clear=first is None, blocked_at_mm=first, blocked_by=blk))
    clear = [r for r in rows if r["clear"]]
    return dict(name=sl["name"], parts=sl["parts"], stage=sl["stage"], travel_mm=sl["travel"], lift=sl.get("lift"),
                note=sl.get("note", ""), result="pass" if clear else "fail",
                way_in=clear[0]["dir"] if clear else None, dirs=rows)


def run(assembly_path, log=print):
    A, parts = load_parts(assembly_path)
    rows = [probe_screw(s, parts) for s in A.get("screws", [])]
    slides = [probe_slide(sl, parts) for sl in A.get("slides", [])]
    groups = {}
    for r in rows:
        g = groups.setdefault(r["group"], [0, 0]); g[1] += 1; g[0] += r["result"].startswith("pass")
    res = dict(check="screw install (Spark 3 Dec)", assembly=os.path.relpath(os.path.abspath(assembly_path), ROOT), tool=TOOL,
               rule="head + washer room and a straight Ø5 x 60 tool path on the axis, with the parts fitted before it in place (or on "
                    "the bench), and head room in the finished drone; props off. Where the straight path is blocked (not on the motor "
                    "screws) the path tilted up to 25 deg passes as a ball-end key",
               tag="M (built meshes in pose); screw, washer and part envelopes E where design.py says so",
               passed=f"{sum(r['result'].startswith('pass') for r in rows)} of {len(rows)}",
               ball_end=[r["name"] for r in rows if r["result"].startswith("pass,")],
               by_group={k: f"{v[0]} of {v[1]}" for k, v in groups.items()},
               motor_screws=f"{sum(r['result'] == 'pass' for r in rows if r['group'] in STRICT)} of "
                            f"{sum(1 for r in rows if r['group'] in ('motor', 'motor plate'))}",
               meshes={q["name"]: q["mesh"] for q in parts}, slides=slides, screws=rows)
    for r in rows:
        if r["result"] != "pass":
            if r["result"].startswith("pass"):
                log(f"  {r['name']:<28} {r['result']} (straight path blocked by {r['tool_blocked_by']})"); continue
            log(f"  FAIL {r['name']:<28} head {r['head_blocked_by'] or ''} tool {r['tool_blocked_by'] or ''} final {r['final_blocked_by'] or ''}")
    for sl in slides:
        log(f"  slide {sl['name']}: {sl['result']} way in {sl.get('way_in')}"
            + ("" if sl["result"] == "pass" else f" {[(d['dir'], d['blocked_at_mm'], d['blocked_by']) for d in sl['dirs']]}"))
    log(f"screws: {res['passed']} pass {res['by_group']}")
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("assembly", nargs="?", default=ASSEMBLY)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    res = run(a.assembly)
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)
    return res


if __name__ == "__main__":
    main()
