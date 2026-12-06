"""Duet design model: one description of a drone (nodes, carbon members, printed parts, bought parts, rigid bodies,
springs) that writes everything the tests need from the same numbers:
  <name>.assembly.json  the repo's system_check manifest (+ props, propulsion, sensors)
  <name>.frame.json     the frame model of duet/SPEC.md
  meshes/*.stl          every printed part (manifold3d, watertight) and simple bought-part envelopes
Units mm, g, N, MPa. x nose, y left, z up.
"""
import json, os
import numpy as np
import trimesh
from . import geom as G
from . import materials as MATS

CARBON_RHO = 1.6e-3                    # g/mm3 (pultruded / roll-wrapped, E; research may refine)
# printed densities per material (duet/lib/materials.py; Spark's spools 6 Dec: PCTG 3D-Fuel Pro PCTG 1.23, PCTG-CF RANKI CF PCTG 1.28
# est; foaming TPU domes, foaming PLA covers); PCTG was 1.21 (Push Plastic TDS)
PCTG_RHO, TPU_RHO = MATS.rho("pctg"), MATS.rho("tpu")
EPOXY_G = 0.08                         # per socket joint (E)

SECTIONS = {
    # sockets per the joints research (materials_and_joints.md): depth >= 5 d for the rod, 4 d for the tube; wall 0.75 x bore at
    # crash-loaded mouths for the rod (2.4), 0.5 x bore for the tube (3.1); E as the repo uses, so both sides of every comparison match
    "rod3":   dict(d_out=3.0, d_in=0.0, bore=3.2, wall=2.4, depth=15.0, E=120e3, strength_MPa=1000.0, material="carbon rod"),
    "tube64": dict(d_out=6.0, d_in=4.0, bore=6.2, wall=3.1, depth=24.0, E=120e3, strength_MPa=600.0, material="carbon tube"),
    # a short tie (33 to 36 mm between bosses): 4 d sockets, so the two socket bodies never meet on the rod
    "rod3s":  dict(d_out=3.0, d_in=0.0, bore=3.2, wall=2.4, depth=12.0, E=120e3, strength_MPa=1000.0, material="carbon rod"),
}
for s in SECTIONS.values():
    ro, ri = s["d_out"] / 2, s["d_in"] / 2
    s["A"] = float(np.pi * (ro ** 2 - ri ** 2))
    s["I"] = float(np.pi / 4 * (ro ** 4 - ri ** 4))
    s["J"] = 2 * s["I"]
    s["G"] = s["E"] / 2.6              # as the repo (tools/cage_loads.py), so baseline and Duet use the same carbon
    s["g_per_mm"] = s["A"] * CARBON_RHO
# a printed PCTG bar (6 wide x 8 deep) inside one printed part: where close nodes are merged into one print (Spark's rule: a
# member that only links printed parts close together is printed, never carbon). No sockets, no cut; E and strength (E).
_EP, _SP = MATS.MAT["pctg"]["E"], MATS.MAT["pctg"]["strength_xy"]
SECTIONS["bar68"] = dict(d_out=8.0, d_in=0.0, bore=0.0, wall=5.0, depth=0.0, E=_EP, strength_MPa=_SP, material="pctg",
                         printed=True, w=6.0, h=8.0, A=48.0, I=144.0, J=311.0, G=_EP / 2.7, g_per_mm=48.0 * PCTG_RHO)
SECTIONS["bar66"] = dict(SECTIONS["bar68"], d_out=6.0, h=6.0, A=36.0, I=108.0, J=183.0, g_per_mm=36.0 * PCTG_RHO)   # 6 x 6 (Spark's least post)
# the same bars in PCTG-CF (arms, pods, motor mounts): stiffer and stronger in plane, a little denser
_EC, _SC, _RC = MATS.MAT["pctg_cf"]["E"], MATS.MAT["pctg_cf"]["strength_xy"], MATS.rho("pctg_cf")
SECTIONS["bar68cf"] = dict(SECTIONS["bar68"], E=_EC, strength_MPa=_SC, material="pctg_cf", G=_EC / 2.7, g_per_mm=48.0 * _RC)
SECTIONS["bar66cf"] = dict(SECTIONS["bar66"], E=_EC, strength_MPa=_SC, material="pctg_cf", G=_EC / 2.7, g_per_mm=36.0 * _RC)


def _drop_null_shells(t, min_mm3=0.01):
    """a boolean can leave a closed shell of zero volume (a folded sliver) inside a part; the solid check counts it as an inner
    shell. Drop shells under min_mm3, keep every real one (an inner void's shell has a real negative volume)."""
    try:
        parts = t.split(only_watertight=False)
    except Exception:
        return t
    if len(parts) <= 1:
        return t
    keep = [q for q in parts if abs(q.volume) >= min_mm3]
    if len(keep) == len(parts) or not keep:
        return t
    return trimesh.util.concatenate(keep)


def _same_or_mirror(t, written, tol=0.02):
    """(file, mirrored) of an earlier printed solid that t equals, or equals mirrored left-right (y -> -y), else None.
    Volume and bounds first, then every vertex of t within tol of the other's surface (and the other's vertices of t's)."""
    import trimesh as _tm
    for fn, w in written:
        if abs(abs(w.volume) - abs(t.volume)) > 1e-4 * max(abs(t.volume), 1.0):
            continue
        for mirrored in (False, True):
            ww = w.copy()
            if mirrored:
                ww.apply_transform(np.diag([1.0, -1.0, 1.0, 1.0]))
            if not np.allclose(ww.bounds, t.bounds, atol=tol):
                continue
            d1 = np.abs(_tm.proximity.signed_distance(ww, t.vertices)).max()
            d2 = np.abs(_tm.proximity.signed_distance(t, ww.vertices)).max()
            if max(d1, d2) < tol:
                return fn, mirrored
    return None


class Design:
    def __init__(self, name, machine, outdir):
        self.name, self.machine, self.outdir = name, machine, outdir
        self.nodes = {}          # name -> dict(p, kind, body, mass_g)
        self.members = []
        self.parts = []          # manifest rows (meshes written later)
        self.solids = {}         # part name -> manifold / trimesh
        self.bodies = {}         # rigid bodies for the frame model
        self.springs = []
        self.props = []
        self.extra = {}
        self.node_solids = {}    # node name -> manifold (printed socket nodes)
        self.stops = {}          # (member index, end) -> socket bottom distance from node centre
        self.shared = {}         # part name -> (file key, local manifold / trimesh, 4x4 pose): one file, many instances
        self.dedupe = False      # write(): a printed part that is an exact copy or left-right mirror of an earlier one reuses
                                 # its file with a pose (one file to slice; the manifest's `pose`, as Spark's own assemblies do)

    # ---------------- topology
    def node(self, name, p, kind="cage", body=None, mass_g=0.0, material="pctg"):
        """material: the printed part that holds this node's sockets (its bearing capacity in the frame model)"""
        self.nodes[name] = dict(p=np.asarray(p, float), kind=kind, body=body, mass_g=mass_g, material=material)
        return name

    def member(self, a, b, section="rod3", role="cage", name=None):
        assert a in self.nodes and b in self.nodes and a != b, (a, b)
        for m in self.members:
            if {m["a"], m["b"]} == {a, b}:
                return m
        m = dict(a=a, b=b, section=section, role=role, name=name or f"{a}-{b}")
        self.members.append(m)
        return m

    def dirs_at(self, n, printed=True):
        out = []
        p = self.nodes[n]["p"]
        for k, m in enumerate(self.members):
            if not printed and SECTIONS[m["section"]].get("printed"):
                continue
            if n in (m["a"], m["b"]):
                q = self.nodes[m["b"] if m["a"] == n else m["a"]]["p"]
                out.append((k, (q - p) / np.linalg.norm(q - p), SECTIONS[(m.get("sec_at") or {}).get(n, m["section"])]))
        return out

    def socket_stops(self, n, min_stop=3.0, gap=3.0):
        """distance from the node centre to each socket's bottom so no two bores come closer than `gap` (research: >= 3 mm of wall between bores)"""
        ds = self.dirs_at(n, printed=False)
        stops = {}
        for k, u, s in ds:
            r_i = s["bore"] / 2
            need = min_stop
            for k2, u2, s2 in ds:
                if k2 == k:
                    continue
                c = float(np.clip(np.dot(u, u2), -1, 1)); th = np.arccos(c)
                r_j = s2["bore"] / 2
                if th < np.pi / 2:
                    need = max(need, (r_i + r_j + gap) / max(np.sin(th), 0.05))
                else:
                    need = max(need, r_j + gap)
            stops[k] = float(max(need, getattr(self, "min_stop", {}).get((k, n), 0.0)))   # min_stop: a socket start moved out
        return stops                                                                     # (the Scout's v2 bumper faces)

    # ---------------- printed nodes
    def build_node(self, n, extra=None, hub_extra=0.5, depth_scale=1.0, wall_override=None, neck_r=None, gap=3.0):
        ds = self.dirs_at(n, printed=False)
        stops = self.socket_stops(n, gap=gap)
        dirs = [u for _, u, _ in ds]
        bore = [s["bore"] for _, _, s in ds]
        depth = [s["depth"] * depth_scale for _, _, s in ds]
        wall = [s["wall"] if s.get("wall_fixed") else (wall_override or s["wall"]) for _, _, s in ds]   # wall_fixed: a landing socket
        rs = [stops[k] for k, _, _ in ds]
        for k, _, _ in ds:
            self.stops[(k, n)] = stops[k]
        hub_r = max((b / 2 + w for b, w in zip(bore, wall)), default=3.5) + hub_extra   # no socket (a printed bracket's end): a 4 mm hub
        solid = G.node(self.nodes[n]["p"], dirs, bore, depth, wall, rs, hub_r=hub_r, extra=extra, neck_r=neck_r)
        self.node_solids[n] = solid
        return solid

    def bar(self, a, b):
        """the printed bar of a printed-section member, node centre to node centre (the hubs close its ends): w across,
        h in the vertical plane through the member (printed flat, its w face on the bed)"""
        s = SECTIONS[[m for m in self.members if {m["a"], m["b"]} == {a, b}][0]["section"]]
        pa, pb = self.nodes[a]["p"], self.nodes[b]["p"]
        ex = (pb - pa) / np.linalg.norm(pb - pa)
        up = np.array([0.0, 0.0, 1.0]) - ex * ex[2]
        ez = up / np.linalg.norm(up) if np.linalg.norm(up) > 1e-6 else np.array([1.0, 0.0, 0.0])
        ey = np.cross(ez, ex)
        L = float(np.linalg.norm(pb - pa))
        local = G.box([0.0, -s["w"] / 2, -s["h"] / 2], [L, s["w"] / 2, s["h"] / 2])
        return local.transform(G._affine(np.column_stack([ex, ey, ez]), pa))

    def set_stop(self, n, stop):
        """for member ends inside a printed body (core bosses): socket bottom distance"""
        for k, m in enumerate(self.members):
            if n in (m["a"], m["b"]):
                self.stops.setdefault((k, n), stop)

    # ---------------- carbon
    def carbon(self):
        rows = []
        for k, m in enumerate(self.members):
            if SECTIONS[m["section"]].get("printed"):
                continue
            pa, pb = self.nodes[m["a"]]["p"], self.nodes[m["b"]]["p"]
            sa = self.stops.get((k, m["a"]), 0.0); sb = self.stops.get((k, m["b"]), 0.0)
            ea, eb = G.member_ends(pa, pb, sa, sb)
            L = float(np.linalg.norm(eb - ea))
            s = SECTIONS[m["section"]]
            rows.append(dict(k=k, name=m["name"], section=m["section"], role=m["role"], a=m["a"], b=m["b"],
                             ends=[ea.tolist(), eb.tolist()], cut_mm=round(L, 1), centre_mm=round(float(np.linalg.norm(pb - pa)), 1),
                             mass_g=round(L * s["g_per_mm"], 2)))
        return rows

    # ---------------- parts
    def part(self, name, solid=None, role="structure", material="pctg", mass_g=None, printed=False, protect=False,
             group=None, color=None, note="", tag="M", box=None, cyl=None, cg=None, swap=False, share=None):
        row = dict(name=name, role=role, material=material, printed=printed, protect=protect, tag=tag,
                   group=group or role, color=color, note=note)
        if share is not None:                       # (key, local solid, 4x4 pose): the file holds the local solid
            key, local, T = share
            self.shared[name] = (key, local if isinstance(local, trimesh.Trimesh) else G.to_trimesh(local), np.asarray(T, float))
        if swap:
            row["swap"] = True
        if solid is not None:
            t = solid if isinstance(solid, trimesh.Trimesh) else G.to_trimesh(solid)
            t = _drop_null_shells(t)
            self.solids[name] = t
            if mass_g is None:
                rho = MATS.rho(material)
                mass_g = abs(float(t.volume)) * rho
            if cg is None:
                cg = t.center_mass.tolist() if t.is_volume else t.centroid.tolist()
        row["mass_g"] = round(float(mass_g or 0.0), 2)
        if cg is not None:
            row["cg"] = [round(float(v), 2) for v in cg]
        self.parts.append(row)
        return row

    def bought_box(self, name, lo, hi, mass_g, protect=True, color="#333333", note="", tag="E", group="bought", cg=None):
        solid = G.box(lo, hi)
        return self.part(name, solid, role="bought", material="bought", mass_g=mass_g, protect=protect, group=group,
                         color=color, note=note, tag=tag, cg=cg if cg is not None else ((np.asarray(lo) + np.asarray(hi)) / 2).tolist())

    def bought_cyl(self, name, p, q, r, mass_g, protect=True, color="#333333", note="", tag="E", group="bought", role="bought"):
        solid = G.cyl(p, q, r)
        return self.part(name, solid, role=role, material="bought", mass_g=mass_g, protect=protect, group=group,
                         color=color, note=note, tag=tag, cg=((np.asarray(p) + np.asarray(q)) / 2).tolist())

    # ---------------- mass and CG
    def mass_cg(self, exclude_swap=False):
        m = 0.0; mc = np.zeros(3)
        for r in self.parts:
            if exclude_swap and r.get("swap"):
                continue
            if r.get("mass_g", 0) and "cg" in r:
                m += r["mass_g"]; mc += r["mass_g"] * np.asarray(r["cg"])
        return m, mc / max(m, 1e-9)

    # ---------------- write
    def write(self, thrust_centre, propulsion, sensors, cage_open=None, openings=None, frame_extra=None, cg_tol=3.0):
        os.makedirs(os.path.join(self.outdir, "meshes"), exist_ok=True)
        rows, written, keys, taken = [], [], {}, set()
        MIR = np.diag([1.0, -1.0, 1.0, 1.0])
        for r in self.parts:
            r = dict(r)
            if r["name"] in self.shared:
                key, local, T = self.shared[r["name"]]
                fn = "meshes/" + key + ".stl"
                if key not in keys:
                    local.export(os.path.join(self.outdir, fn)); keys[key] = fn
                r["mesh"] = os.path.abspath(os.path.join(self.outdir, fn)); r["pose"] = T.round(9).tolist()
            elif r["name"] in self.solids:
                t = self.solids[r["name"]]
                hit = _same_or_mirror(t, written) if (self.dedupe and r.get("printed")) else None
                if hit is not None:
                    fn, mirrored = hit
                    r["mesh"] = os.path.abspath(os.path.join(self.outdir, fn))
                    if mirrored:
                        r["pose"] = MIR.tolist()
                else:
                    fn = "meshes/" + "".join(c if c.isalnum() else "_" for c in r["name"].lower()).strip("_")[:60] + ".stl"
                    if fn in taken:                       # two names that differ only in a sign (node KB+ / KB-, not mirrors to
                        nm_ = r["name"].replace("+", " p").replace("-", " m")   # 0.02): the second keeps its sign, never overwrites
                        fn = "meshes/" + "".join(c if c.isalnum() else "_" for c in nm_.lower()).strip("_")[:60] + ".stl"
                    taken.add(fn)
                    t.export(os.path.join(self.outdir, fn))
                    r["mesh"] = os.path.abspath(os.path.join(self.outdir, fn))
                    if r.get("printed"):
                        written.append((fn, t))
            elif not any(k in r for k in ("mesh", "box", "cylinder", "sphere")):   # mass-only rows (epoxy): a 0.3 mm ball at the cg (no fit volume)
                r["sphere"] = dict(center=list(map(float, r.get("cg", [0, 0, 0]))), r=0.3)
            if "pose" in r and "cg" in r:              # a posed row's cg is in its file's frame (system_check applies the pose)
                Ti = np.linalg.inv(np.asarray(r["pose"], float))
                r["cg"] = [round(float(v), 3) for v in (Ti @ np.r_[np.asarray(r["cg"], float), 1.0])[:3]]
            rows.append(r)
        if self.dedupe:                                   # files an earlier build wrote that no part uses now
            used = {os.path.basename(r["mesh"]) for r in rows if "mesh" in r}
            for f in os.listdir(os.path.join(self.outdir, "meshes")):
                if f.endswith(".stl") and f not in used:
                    os.remove(os.path.join(self.outdir, "meshes", f))
        cage_names = [n for n, v in self.nodes.items() if v["kind"] == "cage"]
        idx = {n: i for i, n in enumerate(cage_names)}
        shell_rods = [[idx[m["a"]], idx[m["b"]]] for m in self.members if m["role"] == "cage" and m["a"] in idx and m["b"] in idx]
        shell_rods += [[idx[a], idx[b]] for a, b in getattr(self, "shell_chords", ()) if a in idx and b in idx]   # a post split by
        # an in-line node: its line is still rod
        cage_open = [dict(o, ring=[idx[q] if isinstance(q, str) else int(q) for q in o["ring"]]) if "ring" in o else o
                     for o in (cage_open or [])]
        m_all, cg_all = self.mass_cg()
        manifest = dict(
            name=self.name, machine=self.machine, title=f"{self.name} (Duet)",
            cg_ref=list(map(float, thrust_centre)), thrust_axis=[0, 0, 1], cg_tol_mm=cg_tol, cage_margin_mm=3.0,
            balance_no_swap_gate=False,
            openings=openings or [], parts=rows,
            cage_shell=dict(nodes=[self.nodes[n]["p"].round(3).tolist() for n in cage_names], node_names=cage_names,
                            rods=shell_rods, open=cage_open or [], rod_r_mm=1.5, node_r_mm=6.0),
            props=self.props, propulsion=propulsion, sensors=sensors,
            mass_total_g=round(m_all, 1), cg=cg_all.round(2).tolist(), carbon=self.carbon(), **self.extra)
        with open(os.path.join(self.outdir, f"{self.name}.assembly.json"), "w") as f:
            json.dump(manifest, f, indent=1)
        frame = self.frame_json(frame_extra or {})
        with open(os.path.join(self.outdir, f"{self.name}.frame.json"), "w") as f:
            json.dump(frame, f, indent=1)
        return manifest, frame

    def frame_json(self, extra):
        names = list(self.nodes)
        idx = {n: i for i, n in enumerate(names)}
        secs = {}
        for k, s in SECTIONS.items():
            secs[k] = {kk: s[kk] for kk in ("E", "G", "A", "I", "J", "g_per_mm", "d_out", "d_in", "material", "strength_MPa")}
        mem = []
        for k, m in enumerate(self.members):
            s = SECTIONS[m["section"]]
            def sock(n):
                v = self.nodes[n]
                if s.get("printed"):
                    return None
                mat = v.get("material", "pctg")
                se = SECTIONS[(m.get("sec_at") or {}).get(n, m["section"])]      # one end's own socket (SOCK_AT), else the member's
                return dict(depth_mm=se["depth"], bore_mm=se["bore"], wall_mm=se["wall"], printed_body=v["body"] or n,
                            material=mat, bearing_MPa=MATS.bearing(mat))
            mem.append(dict(i=idx[m["a"]], j=idx[m["b"]], section=m["section"], role=m["role"], name=m["name"],
                            socket_i=sock(m["a"]), socket_j=sock(m["b"])))
        bodies = []
        for bn, b in self.bodies.items():
            bodies.append(dict(name=bn, mass_g=round(b["mass_g"], 2), cg=list(map(float, b["cg"])),
                               I_gmm2=b.get("I"), nodes=[idx[n] for n in b["nodes"]]))
        masses = [dict(node=idx[n], mass_g=round(v["mass_g"], 2), what=v["kind"]) for n, v in self.nodes.items()
                  if v["mass_g"] > 0 and v["body"] is None]
        springs = []
        for s in self.springs:
            s = dict(s); s["i"] = idx[s["i"]]; s["j"] = idx[s["j"]]
            springs.append(s)
        out = dict(name=self.name, nodes=[self.nodes[n]["p"].round(3).tolist() for n in names], node_names=names,
                   node_kinds=[self.nodes[n]["kind"] for n in names],
                   sections=secs, members=mem, springs=springs, rigid_bodies=bodies, masses=masses,
                   contact_nodes=[idx[n] for n, v in self.nodes.items() if v["kind"] == "cage"],
                   capacities=dict(socket_shear_MPa=10.0, socket_bearing_MPa=40.0, node_MPa=40.0))
        out.update({k: v for k, v in extra.items()})
        for key in ("landing_nodes", "contact_nodes"):
            if key in out:
                out[key] = [idx[n] if isinstance(n, str) else n for n in out[key]]
        if "protected" in out:
            for p in out["protected"]:
                if "node" in p:
                    p["node"] = idx[p["node"]]
        for key in ("sensors", "pods"):
            for p in out.get(key, []):
                if "node" in p:
                    p["node"] = idx[p["node"]]
        return out
