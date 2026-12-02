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

CARBON_RHO = 1.6e-3                    # g/mm3 (pultruded / roll-wrapped, E; research may refine)
PCTG_RHO, TPU_RHO = 1.23e-3, 1.21e-3
EPOXY_G = 0.08                         # per socket joint (E)

SECTIONS = {
    # sockets per the joints research (materials_and_joints.md): depth >= 5 d for the rod, 4 d for the tube; wall 0.75 x bore at
    # crash-loaded mouths for the rod (2.4), 0.5 x bore for the tube (3.1); E as the repo uses, so both sides of every comparison match
    "rod3":   dict(d_out=3.0, d_in=0.0, bore=3.2, wall=2.4, depth=15.0, E=120e3, strength_MPa=1000.0, material="carbon rod"),
    "tube64": dict(d_out=6.0, d_in=4.0, bore=6.2, wall=3.1, depth=24.0, E=120e3, strength_MPa=600.0, material="carbon tube"),
}
for s in SECTIONS.values():
    ro, ri = s["d_out"] / 2, s["d_in"] / 2
    s["A"] = float(np.pi * (ro ** 2 - ri ** 2))
    s["I"] = float(np.pi / 4 * (ro ** 4 - ri ** 4))
    s["J"] = 2 * s["I"]
    s["G"] = s["E"] / 2.6              # as the repo (tools/cage_loads.py), so baseline and Duet use the same carbon
    s["g_per_mm"] = s["A"] * CARBON_RHO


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

    # ---------------- topology
    def node(self, name, p, kind="cage", body=None, mass_g=0.0):
        self.nodes[name] = dict(p=np.asarray(p, float), kind=kind, body=body, mass_g=mass_g)
        return name

    def member(self, a, b, section="rod3", role="cage", name=None):
        assert a in self.nodes and b in self.nodes and a != b, (a, b)
        for m in self.members:
            if {m["a"], m["b"]} == {a, b}:
                return m
        m = dict(a=a, b=b, section=section, role=role, name=name or f"{a}-{b}")
        self.members.append(m)
        return m

    def dirs_at(self, n):
        out = []
        p = self.nodes[n]["p"]
        for k, m in enumerate(self.members):
            if n in (m["a"], m["b"]):
                q = self.nodes[m["b"] if m["a"] == n else m["a"]]["p"]
                out.append((k, (q - p) / np.linalg.norm(q - p), SECTIONS[m["section"]]))
        return out

    def socket_stops(self, n, min_stop=3.0, gap=3.0):
        """distance from the node centre to each socket's bottom so no two bores come closer than `gap` (research: >= 3 mm of wall between bores)"""
        ds = self.dirs_at(n)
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
            stops[k] = float(need)
        return stops

    # ---------------- printed nodes
    def build_node(self, n, extra=None, hub_extra=0.5, depth_scale=1.0, wall_override=None, neck_r=None, gap=3.0):
        ds = self.dirs_at(n)
        stops = self.socket_stops(n, gap=gap)
        dirs = [u for _, u, _ in ds]
        bore = [s["bore"] for _, _, s in ds]
        depth = [s["depth"] * depth_scale for _, _, s in ds]
        wall = [wall_override or s["wall"] for _, _, s in ds]
        rs = [stops[k] for k, _, _ in ds]
        for k, _, _ in ds:
            self.stops[(k, n)] = stops[k]
        hub_r = max(b / 2 + w for b, w in zip(bore, wall)) + hub_extra
        solid = G.node(self.nodes[n]["p"], dirs, bore, depth, wall, rs, hub_r=hub_r, extra=extra, neck_r=neck_r)
        self.node_solids[n] = solid
        return solid

    def set_stop(self, n, stop):
        """for member ends inside a printed body (core bosses): socket bottom distance"""
        for k, m in enumerate(self.members):
            if n in (m["a"], m["b"]):
                self.stops.setdefault((k, n), stop)

    # ---------------- carbon
    def carbon(self):
        rows = []
        for k, m in enumerate(self.members):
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
             group=None, color=None, note="", tag="M", box=None, cyl=None, cg=None, swap=False):
        row = dict(name=name, role=role, material=material, printed=printed, protect=protect, tag=tag,
                   group=group or role, color=color, note=note)
        if swap:
            row["swap"] = True
        if solid is not None:
            t = solid if isinstance(solid, trimesh.Trimesh) else G.to_trimesh(solid)
            self.solids[name] = t
            if mass_g is None:
                rho = TPU_RHO if material == "tpu" else PCTG_RHO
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
        rows = []
        for r in self.parts:
            r = dict(r)
            if r["name"] in self.solids:
                fn = "meshes/" + "".join(c if c.isalnum() else "_" for c in r["name"].lower()).strip("_")[:60] + ".stl"
                self.solids[r["name"]].export(os.path.join(self.outdir, fn))
                r["mesh"] = os.path.abspath(os.path.join(self.outdir, fn))
            elif not any(k in r for k in ("mesh", "box", "cylinder", "sphere")):   # mass-only rows (epoxy): a 1 mm ball at the cg
                r["sphere"] = dict(center=list(map(float, r.get("cg", [0, 0, 0]))), r=1.0)
            rows.append(r)
        cage_names = [n for n, v in self.nodes.items() if v["kind"] == "cage"]
        idx = {n: i for i, n in enumerate(cage_names)}
        shell_rods = [[idx[m["a"]], idx[m["b"]]] for m in self.members if m["role"] == "cage" and m["a"] in idx and m["b"] in idx]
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
                return dict(depth_mm=s["depth"], bore_mm=s["bore"], wall_mm=s["wall"], printed_body=v["body"] or n)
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
