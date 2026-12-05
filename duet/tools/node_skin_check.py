"""The bonded length each socket of a grown node got (the skin room, Spark 5 Dec): along each bore from its floor, the share of the
bore's wall that has the part's material just outside it (36 points round the bore at bore radius + 0.6, every 0.25 mm), and from
that the length bonded all round from the floor (L_full: the first station under 90 % ends it) and the effective glued length
(L_eff: the sum of each station's share). Pull-out: pi d L_eff tau against SF x the socket's worst pull (the setup's rod_room skin
rows: pull over every landing and crash case, tau and SF as the setup used them). The socket's axis, floor and bore come from the
setup's own region files (the "sock <x>" cylinder: floor - 0.6 to floor + L, bore radius + 1.0, in the print frame).

    python3 duet/tools/node_skin_check.py <setup folder> <mesh in the drone frame> [--out json]
    e.g. duet/scout/topo/rr_skin/B1 runs/duet_scout_topo/B1/rr_skin_rk3/B1_drone.stl

Every number M (the mesh) or F (the setup's frame-model loads); tau and SF E."""
import os, sys, json, math, argparse
import numpy as np
import trimesh

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def socket_axes(setup_dir, js):
    """{socket name: (floor point, unit axis out to the mouth, bore radius)} in the drone frame, from the region cylinders"""
    R = np.asarray(js["R_drone_to_print"], float)
    out = {}
    for nm, f in js["regions"].items():
        if not nm.startswith("sock ") or ":" in nm:
            continue
        V = np.asarray(trimesh.load(os.path.join(setup_dir, f), force="mesh").vertices) @ R      # print -> drone (R orthonormal)
        fl = js["regions"].get(nm + ":floor")
        Vf = np.asarray(trimesh.load(os.path.join(setup_dir, fl), force="mesh").vertices) @ R if fl else None
        c = V.mean(axis=0)
        _, _, vt = np.linalg.svd(V - c, full_matrices=False)
        u = vt[0] / np.linalg.norm(vt[0])
        t = (V - c) @ u
        if Vf is not None and float((Vf.mean(axis=0) - c) @ u) > 0:
            u = -u; t = -t
        p0 = c + u * t.min()                                   # the region's floor end: 0.6 behind the bore's floor
        rad = float(np.median(np.linalg.norm((V - c) - np.outer((V - c) @ u, u), axis=1)))
        out[nm] = (p0 + u * 0.6, u, rad - 1.0, float(t.max() - t.min()) - 0.6)
    return out


def _inside(P, loops):
    """even-odd point in polygon test of points P (n x 2) against every loop of a cross-section"""
    x, y = P[:, 0], P[:, 1]
    odd = np.zeros(len(P), bool)
    for L in loops:
        L = np.asarray(L, float)
        if len(L) < 3:
            continue
        x0, y0 = L[:, 0], L[:, 1]; x1, y1 = np.roll(x0, -1), np.roll(y0, -1)
        c = ((y0[None, :] > y[:, None]) != (y1[None, :] > y[:, None]))
        xi = x0[None, :] + (y[:, None] - y0[None, :]) * (x1 - x0)[None, :] / np.where(y1 == y0, 1e-12, y1 - y0)[None, :]
        odd ^= (np.sum(c & (x[:, None] < xi), axis=1) % 2).astype(bool)
    return odd


def measure(man, a0, u, br, depth, step=0.25, n=36, off=0.6):
    """the share of the bore's wall with material at br + off round it, station by station from the floor (manifold slices
    across the socket's axis: light on memory)"""
    a = np.array([1.0, 0.0, 0.0]) if abs(u[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    v = np.cross(u, a); v /= np.linalg.norm(v); w = np.cross(u, v)
    Rz = np.vstack([v, w, u])
    T = np.hstack([Rz, (-Rz @ a0)[:, None]])
    loc = man.transform(T)
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = (br + off) * np.column_stack([np.cos(th), np.sin(th)])
    share = []
    for t in np.arange(step / 2, depth, step):
        loops = loc.slice(float(t)).to_polygons()
        share.append(float(_inside(ring, loops).mean()) if loops else 0.0)
    share = np.asarray(share)
    full = 0.0
    for s_ in share:
        if s_ < 0.9:
            break
        full += step
    return dict(L_full_mm=round(min(full, depth), 2), L_eff_mm=round(min(float(share.sum() * step), depth), 2),
                share_by_mm=[round(float(x), 2) for x in share[::4]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("setup")
    ap.add_argument("mesh")
    ap.add_argument("--out")
    a = ap.parse_args()
    sd = os.path.join(ROOT, a.setup) if not os.path.isabs(a.setup) else a.setup
    js = json.load(open(os.path.join(sd, "setup.json")))
    rr = js.get("rod_room") or {}
    skin = {r["socket"]: r for r in (rr.get("skin") or [])}
    tau = float(rr.get("skin_tau_MPa") or 6.0); sf = float(rr.get("skin_sf") or 1.1)
    import manifold3d as mf
    tm = trimesh.load(os.path.join(ROOT, a.mesh) if not os.path.isabs(a.mesh) else a.mesh, force="mesh")
    mesh = mf.Manifold(mf.Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))
    del tm
    rows = []
    for nm, (a0, u, br, L_reg) in sorted(socket_axes(sd, js).items()):
        s = skin.get(nm, {})
        depth = float(s.get("depth_mm") or L_reg)
        d = float(s.get("rod_d_mm") or (6.0 if br > 2.3 else 3.0))
        m = measure(mesh, a0, u, br, depth)
        need = sf * float(s.get("pull_N") or 0.0)
        cap = math.pi * d * m["L_eff_mm"] * tau
        rows.append(dict(socket=nm, rod_d_mm=d, depth_mm=round(depth, 2), L_skin_mm=s.get("L_skin_mm"), L_req_pull_mm=s.get("L_pull_mm"),
                         L_floor_mm=s.get("L_floor_mm"), L_bend20_mm=s.get("L_bend20_mm"), pull_N=s.get("pull_N"), **m,
                         pullout_cap_N=round(cap, 1), pullout_need_N=round(need, 1), pullout_ok=bool(cap >= need),
                         k_depth=round(min(1.0, m["L_eff_mm"] / depth), 3)))
    res = dict(setup=a.setup, mesh=a.mesh, tau_MPa=tau, sf=sf, sockets=rows)
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)
    for r in rows:
        print(f"{r['socket']:14s} d {r['rod_d_mm']:g} depth {r['depth_mm']:5.2f} skin {r['L_skin_mm']} (pull needs {r['L_req_pull_mm']}) "
              f"got all round {r['L_full_mm']:5.2f}, effective {r['L_eff_mm']:5.2f} mm; pull-out {r['pullout_cap_N']:.0f} N vs "
              f"{r['pullout_need_N']:.0f} N {'pass' if r['pullout_ok'] else 'FAIL'}")
    return res


if __name__ == "__main__":
    main()
