"""T7 downwash: the repo's tools/scout_v5_downwash.py actuator-disc model, generalised to any manifest with a `props` list.
Same physics, same Cd table, same z-buffer; only the inputs are read from the manifest instead of the Scout's shape tool.

  model   (verbatim from the repo tool) uniform actuator disc at the hover thrust T = all-up / n_props on each swept disc r:
          v_h = sqrt(T / 2 rho A); below the disc v = v_h (1 + x / sqrt(1 + x^2)), x = depth / r, the slipstream contracts to
          r_w = r sqrt(v_h / v); above it the inflow v = v_h (1 - x / sqrt(1 + x^2)) over r. The motor's own footprint (hub_r_mm,
          12.3 on the Scout) is the prop's hub and not counted. Every item cut in 1 mm layers along the prop's axis; each layer's
          section inside the stream minus everything above it in the same prop's stream is what it newly exposes (an item in
          another's shadow costs nothing; items in one layer do not shadow each other). Drag per layer 0.5 rho v^2 Cd A cos^2(rod
          elevation). Loss = drag / total hover thrust (independent of the mass: q scales with T); hover power +1.5 x that.
  Cd (E, the repo tool's table): arm with a rounded nose (rt >= 6) 0.8, pad 1.3, tub 1.3, rod 1.2, node 1.0, wire 1.2,
          body 1.3, plate 2.0. Per part: "cd": value or "cd_kind": one of those keys overrides the name rule (node / wire / rod
          / body); "cd_regions": [{"label", "cd" or "kind", "circles": [[x, y, r]] | "polygons": [[[x, y], ...]]}] split the
          part's sections in plan (in order, first wins; the rest keeps the part's own Cd under "cd_rest_label"), the Scout
          chassis' pad / arm / tub split. Regions need a vertical prop axis.
  Rods:   with a frame (--frame frame.json, duet/SPEC.md 2), every member whose section is carbon is a cylinder node to node (its
          own cos^2), and carbon role-cage meshes are dropped; without one, every carbon mesh is split into its connected pieces
          and each long piece (length >= 4 x width) is a rod on its principal axis (cos^2 of its elevation), the rest bodies.
  Skipped: the props (prop / blade parts and the props' motors), parts with "downwash": false.
  Tilted props: items are moved into the prop's frame (axis -> +z) before slicing.
Validation: python3 duet/tests/downwash.py --validate  (the Scout v5 baseline with the repo tool's own rods and chassis regions
must give the repo tool's number; the generic path's number is printed beside it).
python3 duet/tests/downwash.py <assembly.json> [--overlay o.json] [--frame f.json] [--mass-g 837] [--out res.json]
"""
import argparse, json, math, os, sys, time

import numpy as np
import trimesh
import manifold3d as mf

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mesh_common as mc  # noqa: E402

RHO = 1.2
CD = dict(arm=0.8, pad=1.3, tub=1.3, rod=1.2, node=1.0, wire=1.2, body=1.3, plate=2.0)   # E, scout_v5_downwash.CD (arm: rt >= 6)
DZ = 1.0


def man(t):
    return mf.Manifold(mf.Mesh(np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))


def circle(c, r):
    return mf.CrossSection.circle(r, 64).translate([float(c[0]), float(c[1])])


def poly(q):
    q = np.asarray(q, float)
    if 0.5 * float(np.sum(q[:, 0] * np.roll(q[:, 1], -1) - np.roll(q[:, 0], -1) * q[:, 1])) < 0:
        q = q[::-1]
    return mf.CrossSection([q])


def region_xs(rg):
    xs = mf.CrossSection()
    for x, y, r in rg.get("circles", []):
        xs = xs + circle((x, y), r)
    for q in rg.get("polygons", []):
        xs = xs + poly(q)
    return xs


def kind_of(p):
    """the repo tool's rule on the part's id (its name when it has none): node, wire (led_lead / led_wire / wire / cable), else body"""
    if p.get("cd_kind"):
        return p["cd_kind"]
    n = (p.get("id") or p["name"]).lower()
    if "node" in n:
        return "node"
    if any(w in n for w in ("led_lead", "led_wire", "wire", "cable")):
        return "wire"
    return "body"


def is_prop_part(p, motors):
    n = (p.get("id") or "").lower(); nm = p["name"].lower()
    if p.get("downwash") is False:
        return True
    if p["name"] in motors or (p.get("id") or "") in motors:
        return True
    return nm.startswith("prop") or "blades" in n or n.startswith("prop") or "_prop_" in n or "swept disc" in nm


def rods_from_frame(frame):
    F = json.load(open(frame)) if isinstance(frame, str) else frame
    N = np.asarray(F["nodes"], float); out = []
    for m in F["members"]:
        sec = F["sections"][m["section"]]
        if str(sec.get("material", "")).lower() not in ("carbon", "cf", "carbon rod", "carbon tube"):
            continue
        a, b = N[m["i"]], N[m["j"]]
        out.append((m.get("name") or f"{m['i']}-{m['j']}", a, b, float(sec["d_out"]) / 2))
    return out


def split_rods(mesh, name):
    """connected pieces of a carbon mesh: (name, piece, cos2, is_rod)"""
    out = []
    for k, piece in enumerate(mesh.split(only_watertight=False)):
        V = piece.vertices; c = V.mean(0); w, U = np.linalg.eigh(np.cov((V - c).T)); ax = U[:, -1]
        s = (V - c) @ ax; L = s.max() - s.min(); wd = np.ptp((V - c) @ U[:, 0]) if len(V) > 3 else L
        rod = L >= 4 * max(wd, 1e-6)
        out.append((f"{name} #{k}", piece, 1.0 - float(ax[2]) ** 2 if rod else 1.0, rod))
    return out


def items_from_manifest(M, frame=None, mesh_override=None):
    """[(key, kind, Manifold (drone frame), cos2, cd or None, regions)] for every part in the stream's reach"""
    motors = {p.get("motor") for p in M.get("props", [])}
    rods = rods_from_frame(frame) if frame else None
    out = []
    for p in M["parts"]:
        if is_prop_part(p, motors):
            continue
        carbon = mc.is_carbon(p)
        if rods is not None and carbon and p.get("role") == "cage":
            continue
        m = mesh_override.get(p.get("id") or p["name"]) if mesh_override else None
        m = trimesh.load(m, force="mesh") if isinstance(m, str) else (m if m is not None else mc.load_mesh(p))
        if len(m.faces) < 4:
            continue
        nm = (p.get("id") or p["name"])
        if carbon and rods is None:
            for key, piece, c2, isrod in split_rods(m, nm):
                out.append(dict(name=key, kind="rod" if isrod else kind_of(p), man=man(piece), c2=c2, cd=p.get("cd"), regions=None, part=nm))
            continue
        regs = None
        if p.get("cd_regions"):
            regs = [(rg["label"], region_xs(rg), rg.get("cd", CD.get(rg.get("kind", rg["label"]), CD["body"]))) for rg in p["cd_regions"]]
        out.append(dict(name=nm, kind=kind_of(p), man=man(m), c2=1.0, cd=p.get("cd"), regions=regs, rest=p.get("cd_rest_label"), part=nm))
    for nm, a, b, r in rods or []:
        c2 = 1.0 - ((b[2] - a[2]) / np.linalg.norm(b - a)) ** 2
        out.append(dict(name="rod " + nm, kind="rod", man=man(trimesh.creation.cylinder(radius=r, segment=[a, b], sections=16)), c2=c2, cd=None, regions=None, part="rods"))
    return out


def _to_prop_frame(axis, centre):
    """4x4 taking the drone frame to the prop's: centre to the origin, axis to +z"""
    a = np.asarray(axis, float); a /= np.linalg.norm(a); z = np.array([0, 0, 1.0])
    v = np.cross(a, z); c = float(a @ z)
    if np.linalg.norm(v) < 1e-9:
        R = np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    else:
        K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]]); R = np.eye(3) + K + K @ K / (1 + c)
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = -R @ np.asarray(centre, float); return T


def run_items(items, props, mass_g, cd=None, z_range=None, dz=DZ, detail=False):
    cd = {**CD, **(cd or {})}
    g = 9.81e-3
    T_h = mass_g * g / len(props)
    res = {}; per_prop = []
    for pi, pr in enumerate(props):
        R = float(pr["r_mm"]); Rm = float(pr.get("hub_r_mm", 0.0)); ctr = np.asarray(pr["centre"], float)
        ax = np.asarray(pr.get("axis", [0, 0, 1]), float); ax /= np.linalg.norm(ax)
        vertical = abs(ax[2]) > 0.9999 and ax[2] > 0
        VH = math.sqrt(T_h / (2 * RHO * math.pi * (R * 1e-3) ** 2))
        if vertical:                                                  # the repo's way: the drone frame, the disc at (cx, cy, Z0)
            Z0 = float(ctr[2]); cxy = ctr[:2]; its = [(it, it["man"]) for it in items]
        else:
            Tm = _to_prop_frame(ax, ctr); Z0 = 0.0; cxy = np.zeros(2)
            its = [(it, it["man"].transform(Tm[:3, :])) for it in items]
        def v_at(z):
            x = (Z0 - z) / R
            if x >= 0:
                v = VH * (1 + x / math.sqrt(1 + x * x)); return v, R * math.sqrt(VH / v)
            x = -x
            return VH * (1 - x / math.sqrt(1 + x * x)), R
        bbs = [m.bounding_box() for _, m in its]
        if z_range is not None and vertical:
            z_top, z_bot = z_range
        else:
            z_top = math.ceil(max(b[5] for b in bbs)); z_bot = math.floor(min(b[2] for b in bbs))
        zs = np.arange(z_top, z_bot, -dz)
        shadow = mf.CrossSection(); Fp = 0.0
        for z in zs:
            v, rw = v_at(z + dz / 2)
            reg = circle(cxy, rw if z < Z0 else R) - circle(cxy, Rm)
            secs = []
            for (it, m), bb in zip(its, bbs):
                if bb[2] > z + dz / 2 or bb[5] < z + dz / 2:
                    continue
                s = m.slice(z + dz / 2) ^ reg
                if s.is_empty():
                    continue
                secs.append((it, s))
            for it, s in secs:
                e = s - shadow
                if e.is_empty() or e.area() < 1e-6:
                    continue
                if it["regions"] and vertical:
                    parts = {}; rest = e
                    for lab, xs, cdv in it["regions"]:
                        parts[lab] = (rest ^ xs, cdv); rest = rest - xs
                    parts[it.get("rest") or it["kind"]] = (rest, it["cd"] if it["cd"] is not None else cd.get(it.get("rest") or it["kind"], cd["body"]))
                else:
                    cdv = it["cd"] if it["cd"] is not None else cd.get(it["kind"], cd["body"])
                    parts = {None: (e, cdv)}
                for lab, (gx, cdv) in parts.items():
                    A = gx.area()
                    if A < 1e-6:
                        continue
                    if lab is not None:
                        k = lab
                    elif it["kind"] == "body" or detail:
                        k = it["name"] if not it["name"].startswith("rod ") else "rod"
                    else:
                        k = it["kind"]
                    if it["kind"] == "rod" and not detail:
                        k = "rod"
                    key = (k, "above" if z >= Z0 else "below")
                    F = 0.5 * RHO * v * v * cdv * it["c2"] * A * 1e-6
                    r = res.setdefault((pi, key), dict(A=0.0, F=0.0, zA=0.0, vA=0.0))
                    r["A"] += A; r["F"] += F; r["zA"] += A * (Z0 - (z + dz / 2)); r["vA"] += A * v
                    Fp += F
            for it, s in secs:
                shadow = shadow + s
        per_prop.append(dict(prop=pi + 1, drag_mN=round(Fp * 1e3, 1), loss_pct=round(100 * Fp / T_h, 3), v_h=round(VH, 3)))
    agg = {}
    for (pi, key), r in res.items():
        a = agg.setdefault(key, dict(A=0.0, F=0.0, zA=0.0, vA=0.0))
        for k in a:
            a[k] += r[k]
    tot = sum(r["F"] for r in agg.values()); below = sum(r["F"] for (k, w), r in agg.items() if w == "below")
    Ttot = T_h * len(props)
    rows = [dict(item=k, where=w, area_mm2=round(r["A"], 1), mean_depth_mm=round(r["zA"] / r["A"], 1), v_ms=round(r["vA"] / r["A"], 2),
                 drag_mN=round(r["F"] * 1e3, 2), pct_hover=round(100 * r["F"] / Ttot, 3)) for (k, w), r in sorted(agg.items(), key=lambda kv: -kv[1]["F"])]
    return dict(loss_pct=round(100 * tot / Ttot, 3), loss_below_pct=round(100 * below / Ttot, 3), loss_above_pct=round(100 * (tot - below) / Ttot, 3),
                drag_mN=round(tot * 1e3, 1), hover_T_per_prop_N=round(T_h, 4), hover_power_increase_pct=round(150 * tot / Ttot, 2),
                mass_g=mass_g, rows=rows, per_prop=per_prop)


def manifest_mass(M):
    return float(sum(float(p.get("mass_g", 0.0) or 0.0) for p in M["parts"]))


def run(manifest, overlay=None, frame=None, mass_g=None, cd=None, log=print):
    M, info = mc.load_manifest(manifest, overlay) if isinstance(manifest, str) else (manifest, dict(manifest="dict"))
    props = M.get("props")
    if not props:
        return dict(test="T7 downwash", applies=False, why="no props list")
    t0 = time.time()
    its = items_from_manifest(M, frame)
    m = mass_g or (M.get("propulsion", {}) or {}).get("all_up_g") or manifest_mass(M)
    r = run_items(its, props, m, cd)
    out = dict(test="T7 downwash", applies=True, manifest=info, loss_pct=mc.tagged(r["loss_pct"], "E", note="hover thrust lost to parts in the slipstream (actuator disc, Cd E)"),
               hover_power_increase_pct=mc.tagged(r["hover_power_increase_pct"], "E"), detail=r, items=len(its), rods="frame" if frame else "mesh pieces",
               props=[dict(centre=p["centre"], r_mm=p["r_mm"], axis=p.get("axis", [0, 0, 1]), hub_r_mm=p.get("hub_r_mm", 0.0)) for p in props],
               seconds=round(time.time() - t0, 1))
    if log: log(f"  downwash {r['loss_pct']:.2f} % of hover (below {r['loss_below_pct']:.2f}, above {r['loss_above_pct']:.2f}); {len(its)} items, mass {m:.0f} g ({time.time() - t0:.0f} s)")
    return mc.to_jsonable(out)


# ---------------------------------------------------------------- validation on the Scout v5 baseline
def scout_v5_repo_inputs():
    """the repo tool's own rods (sockets floor to floor) and chassis regions, read from scout_v5_shape in the copy"""
    mc.repo_tools()
    import scout_v5_shape as S
    K = json.load(open(os.path.join(mc.ensure_copy(), "systems", "scout_v5.cage_loads.json")))["node_loads"]
    rods = [(nm, np.array(a), np.array(b), S.ROD_R) for nm, (a, b) in S.rod_ends(S.sockets(K)).items()]
    arms = []
    for k in range(4):
        a, d, n, L = S.arm_frame(k); s2 = L - S.ARM["seat"]
        sf = S.ARM["flare"][0 if S.MOTORS[k][0] > 0 else 1][1]
        e = [(-1.0, S.arm_w(k, -1.0) / 2), (sf, S.arm_w(k, sf) / 2), (s2, S.arm_w(k, s2) / 2)]
        q = np.array([a + d * s_ + n * w_ for s_, w_ in e] + [a + d * s_ - n * w_ for s_, w_ in e[::-1]])
        arms.append(q.tolist())
    regions = [dict(label="pad", kind="pad", circles=[[float(x), float(y), 15.0] for x, y in S.MOTORS]),
               dict(label="arm", cd=0.8 if S.ARM.get("rt", 0.0) >= 6.0 else 1.3, polygons=arms)]
    return rods, regions


def validate(log=print):
    """the Scout v5 baseline three ways: the repo tool itself (in the copy), this tool with the repo's rods / regions / z range /
    837 g, and this tool's generic path (rods from the mesh, regions from the overlay, z from the geometry, the manifest's mass)"""
    root = mc.ensure_copy()
    t = time.time()
    r = mc.run_py([os.path.join(root, "tools", "scout_v5_downwash.py"), "--json", "/tmp/claude-0/scout_v5_downwash_repo.json"], cwd=root)
    line = [l for l in r.stdout.splitlines() if l.startswith("total")]
    repo_pct = float(line[0].split(":")[1].split("%")[0]) if line else None
    if log: log(f"  repo tool: {line[0] if line else r.stdout[-300:] + r.stderr[-300:]} ({time.time() - t:.0f} s)")
    man_p = os.path.join(mc.RO_REPO, "systems", "scout_v5.assembly.json")
    ov = os.path.join(mc.HERE, "baselines", "scout_v5.overlay.json")
    M, _ = mc.load_manifest(man_p, ov)
    rods, regions = scout_v5_repo_inputs()
    for p in M["parts"]:
        if p.get("id") == "scout_v5_chassis":
            p["cd_regions"] = regions; p["cd_rest_label"] = "tub"
    its = [it for it in items_from_manifest(M, frame=None) if not it["name"].startswith("scout_v5_cage_rods")]
    for nm, a, b, rr in rods:
        c2 = 1.0 - ((b[2] - a[2]) / np.linalg.norm(b - a)) ** 2
        its.append(dict(name="rod " + nm, kind="rod", man=man(trimesh.creation.cylinder(radius=rr, segment=[a, b], sections=16)), c2=c2, cd=None, regions=None, part="rods"))
    same = run_items(its, M["props"], 837.0, z_range=(45.0, -54.0))
    gen = run_items(items_from_manifest(M, frame=None), M["props"], 837.0)
    gen_m = run_items(items_from_manifest(M, frame=None), M["props"], manifest_mass(M))
    ok = repo_pct is not None and abs(same["loss_pct"] - repo_pct) <= 0.01
    if log:
        log(f"  this tool, repo inputs: {same['loss_pct']:.2f} % ({same['drag_mN']:.0f} mN) -> {'MATCH' if ok else 'MISMATCH'} vs repo {repo_pct}")
        log(f"  this tool, generic (mesh rods, overlay regions, geometry z): {gen['loss_pct']:.2f} % at 837 g, {gen_m['loss_pct']:.2f} % at the manifest's {manifest_mass(M):.0f} g")
    return mc.to_jsonable(dict(repo_tool_pct=repo_pct, repo_tool_line=line[0] if line else None, this_tool_repo_inputs_pct=same["loss_pct"],
                               match=ok, generic_pct_837g=gen["loss_pct"], generic_pct_manifest_mass=gen_m["loss_pct"],
                               rows_repo_inputs=same["rows"][:12], rows_generic=gen["rows"][:12]))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("manifest", nargs="?"); ap.add_argument("--overlay"); ap.add_argument("--frame"); ap.add_argument("--mass-g", type=float)
    ap.add_argument("--out"); ap.add_argument("--validate", action="store_true")
    a = ap.parse_args(argv)
    if a.validate:
        res = validate()
    else:
        res = run(a.manifest, a.overlay, a.frame, a.mass_g)
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
