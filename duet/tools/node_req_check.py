"""Rate a node mesh on the requirement (duet/lib/node_req.py): the engine's strength check (topo.build.strength, the drawn part's
check in topo_run) on EVERY case of a requirement setup (setup.json cases_all), each family's index (the engine's over the family's
load factor) against its limit (landing 0.5, hit 1.0, handling 1.0; the shared cases carry theirs in the name), and each socket's pull-out from the setup (req_sockets: at
its full depth; with a skin room, at its bonded skin, rod_room.skin). Every number F (the frame model's loads, the voxel model).
    python3 duet/tools/node_req_check.py duet/overseer/topo/rq_drawn/B1 [--mesh <print-frame stl> | --drone <drone-frame stl>]
        [--h 1.95] [--out rating.json]
Without a mesh: the setup's orig.stl (the drawn node)."""
import os, sys, json, time, argparse, math
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "duet")); sys.path.insert(0, ROOT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("setup")
    ap.add_argument("--mesh", default="")
    ap.add_argument("--drone", default="")
    ap.add_argument("--h", type=float, default=0.0)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    import trimesh
    from topo import Part, Settings
    from duet.scout.topo_run import load_man, drawn_strength
    from duet.lib import node_req as NQ
    sd = a.setup if os.path.isabs(a.setup) else os.path.join(ROOT, a.setup)
    js = json.load(open(os.path.join(sd, "setup.json")))
    allc = js.get("cases_all") or js["cases"]
    drawn, cuts, env = (load_man(os.path.join(sd, f"{k}.stl")) for k in ("drawn", "cuts", "env"))
    regs = {nm: load_man(os.path.join(sd, fn)) for nm, fn in js["regions"].items()}

    def setup(h):
        p = Part(js["key"], h, drawn, cuts, env, build="+z", material=js["material"], log=lambda *_: None)
        p.support("default", regs[js["support"]])
        for c in allc:
            pcs = [(regs[nm], tuple(F)) for nm, F in c["pieces"]]
            if pcs:
                p.load_multi(c["name"], pcs, cls=c["cls"], support=c["support"], accel=c["accel"])
            elif c.get("accel"):
                p.accel_case(c["name"], c["accel"], cls=c["cls"], support=c["support"])
        return p
    mesh = os.path.join(sd, "orig.stl")
    tmp = None
    if a.mesh:
        mesh = a.mesh
    elif a.drone:                                     # drone frame -> the setup's print frame (R, no move: topo_prep's xf)
        t = trimesh.load(a.drone, force="mesh")
        T = np.eye(4); T[:3, :3] = np.asarray(js["R_drone_to_print"], float); t.apply_transform(T)
        tmp = os.path.join("/tmp", f"req_check_{os.getpid()}.stl"); t.export(tmp); mesh = tmp
    h = a.h or js["h"]
    t0 = time.time()
    try:
        st = drawn_strength(setup, h, 1.0, Settings(audit="warn", backend="direct"), mesh, print)
    except ValueError as e:                           # a node with no room (NA: wholly in the L2 field): the strength check reads the
        if "no design cells" not in str(e):           # mesh, not the room, but the layout needs design cells joined to the support:
            raise                                     # the support region's box grown 2 h stands in (taken out of the cuts)
        from duet.scout.topo_prep import box
        rb = np.asarray(regs[js["support"]].bounding_box(), float)
        cube = box(rb[:3] - 2 * h, rb[3:] + 2 * h)
        env = env + cube; cuts = cuts - cube
        st = drawn_strength(setup, h, 1.0, Settings(audit="warn", backend="direct"), mesh, print)
        st["note"] = "no room: the support region's box grown 2 h stood in for the layout's design cells"
    if tmp:
        os.remove(tmp)
    fam = {}
    for r in st["rows"]:
        f, fac, lim = NQ.fac_lim(r["case"])          # the shared cases carry " [xF, limit L]" in the name (topo_prep --req)
        idx = max(float(r.get("inlayer") or 0.0), float(r.get("across") or 0.0)) / fac
        if f not in fam or idx > fam[f]["index"]:
            fam[f] = dict(index=round(idx, 3), case=r["case"], limit=lim, n=0)
    for r in st["rows"]:
        f = NQ.family(r["case"]); fam[f]["n"] += 1
    for f, v in fam.items():
        v["pass"] = v["limit"] is not None and v["index"] <= v["limit"]
        v["gated"] = f in NQ.GATED                    # hit_z (the +-z wall hits) recorded only (the coordinator, 5 Dec)
    socks = []
    skin = {s["socket"]: s for s in ((js.get("rod_room") or {}).get("skin") or [])}
    for s in js.get("req_sockets", []):
        L = (skin.get(s["socket"]) or {}).get("L_skin_mm") or s["depth_mm"]
        cap = NQ.TAU * math.pi * s["rod_d_mm"] * L
        socks.append(dict(socket=s["socket"], pull_N=s["pull_N"], bonded_mm=L, need_mm=s["L_pull_mm"], ratio=round(NQ.SF * s["pull_N"] / cap, 3),
                          ok=NQ.SF * s["pull_N"] <= cap))
    ok = all(v["pass"] for v in fam.values() if v["gated"]) and all(s["ok"] for s in socks) and st.get("fail") is None and set(NQ.REQUIRED) <= set(fam)
    out = dict(setup=os.path.relpath(sd, ROOT), mesh=os.path.relpath(a.drone or mesh, ROOT) if not tmp or a.drone else mesh, h=h,
               cases=len(st["rows"]), families=fam, sockets=socks, strength_fail=st.get("fail"), passes=ok, s=round(time.time() - t0, 1),
               rows=st["rows"])
    if a.out:
        json.dump(out, open(a.out, "w"), indent=1)
    line = " ".join(f"{f} {v['index']} ({('pass' if v['pass'] else 'FAIL') if v['gated'] else 'recorded'} <= {v['limit']})" for f, v in sorted(fam.items()))
    worst_s = max(socks, key=lambda s: s["ratio"]) if socks else None
    print(f"{js['key']}: {line}; pull-out worst {worst_s['socket'] if worst_s else '-'} {worst_s['ratio'] if worst_s else '-'}; "
          f"{'PASS' if ok else 'FAIL'} ({len(st['rows'])} cases, h {h}, {out['s']} s)", flush=True)


if __name__ == "__main__":
    main()
