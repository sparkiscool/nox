"""Frame-level joint changes for the V2 frames (duet/joints/STUDY.md, 4 Dec): every candidate of the joint study as a list of
edits on a frame-model dict (duet/SPEC.md section 2), so a pick goes into a frame without regenerating a node or part mesh.

    from duet.joints import frames
    F2, dm = frames.apply("overseer", F, frames.PICKS["overseer"])      # (new frame dict, mass change g, E)
    python3 -m duet.joints.frames <scout|overseer> <pick> [out.frame.json]  # writes the pick's frame beside the V2 one

Edits (each a tuple; node and member names as the frame has them):
  ("sock", member, end, dict(depth=, wall=, print_dir=))  end "i", "j" or "*" (both); depth and wall in mm; the collar's
                                                          printed mass difference goes to that end's node (E)
  ("through", node, member_a, member_b, bore_mm)          the two members are one rod passing through `node` (glued in a
                                                          through-bore of bore_mm): both sockets at that node go null (SPEC 2:
                                                          continuous through the node) and each member keeps a "through" mark
                                                          that duet/joints/study.py checks (the net axial force over the bore)
  ("member", a, b, section, role, depth, wall[, name])    a new member between two nodes, sockets depth / wall both ends
  ("node", name, xyz, body)                               a new node slaved to a rigid body (or free when body is None)
  ("section", member, section, depth, wall)               a member's section (3 mm rod / 6 x 4 tube), its sockets resized
  ("move", [nodes], dxyz, body)                           move nodes (and the body's CG when body names a rigid body)
  ("print_dir", body, build_dir)                          a printed body's build direction (drone axes), in the frame's
                                                          print_dirs (frame.Model reads them; the node rollout prints it so)
Masses: a new member's carbon (g_per_mm x L) half to each end, each new or grown collar's PCTG (annulus x depth x 1.27e-3 g/mm3, E)
to its node or body. Every number E unless the frame says otherwise.
"""
import os, sys, json, math, copy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
RHO_PCTG = 1.23e-3            # g/mm3, PCTG (Spark's spool, 3D-Fuel Pro PCTG TDS 1.23, research print_materials.md; was 1.27) spec
FRAMES = {"scout": ("duet/scout/scout_duet.frame.json", "duet/scout/scout_duet.assembly.json"),
          "overseer": ("duet/overseer/overseer_duet_topo.frame.json", "duet/overseer/overseer_duet_topo.assembly.json")}
BORE = {3.0: 3.2, 6.0: 6.2}   # the bores (Spark 27 Oct: OD + 0.2, the coupons)


def collar_g(bore, wall, depth):
    r = bore / 2.0
    return math.pi * ((r + wall) ** 2 - r ** 2) * depth * RHO_PCTG


def _ni(F, name):
    return F["node_names"].index(name)


def _mi(F, name):
    for k, m in enumerate(F["members"]):
        if m.get("name") == name:
            return k
    raise KeyError(name)


def _add_mass(F, node, g, what):
    """lumped mass at a node; a node slaved to a rigid body puts it on the node (frame.Model carries it through the body)"""
    if abs(g) < 1e-9:
        return
    F.setdefault("masses", []).append(dict(node=int(node), mass_g=round(float(g), 4), what=what))


def _sock(F, m, end, depth, wall, bore, body):
    return dict(depth_mm=float(depth), bore_mm=float(bore), wall_mm=float(wall), printed_body=body, material="pctg",
                bearing_MPa=float(F.get("capacities", {}).get("socket_bearing_MPa", 40.0)))


def _body_of(F, node):
    for b in F.get("rigid_bodies") or []:
        if node in b["nodes"]:
            return b["name"]
    return F["node_names"][node]


def apply(drone, F, edits, print_dirs=None):
    """(new frame dict, mass change g E, notes). print_dirs: the base model's {body: {build_dir, material}} (needed with a
    print_dir edit, so every other body keeps its own)"""
    F = copy.deepcopy(F); dm = 0.0; notes = []
    X = lambda i: np.asarray(F["nodes"][i], float)   # noqa: E731
    for e in edits:
        op = e[0]
        if op == "node":
            _, name, xyz, body = e
            F["nodes"].append([float(c) for c in xyz]); F["node_names"].append(name)
            if F.get("node_kinds") is not None:
                F["node_kinds"].append(body or "cage")
            i = len(F["nodes"]) - 1
            if body:
                next(b for b in F["rigid_bodies"] if b["name"] == body)["nodes"].append(i)
        elif op == "member":
            _, a, b, sec, role, depth, wall = e[:7]
            name = e[7] if len(e) > 7 else f"{a}-{b}"
            i, j = _ni(F, a), _ni(F, b); S = F["sections"][sec]; d = float(S["d_out"]); bore = BORE[round(d)]
            L = float(np.linalg.norm(X(j) - X(i)))
            m = dict(i=i, j=j, section=sec, role=role, name=name,
                     socket_i=_sock(F, None, "i", depth, wall, bore, _body_of(F, i)),
                     socket_j=_sock(F, None, "j", depth, wall, bore, _body_of(F, j)))
            F["members"].append(m)
            g_c = float(S["g_per_mm"]) * L
            g_i = collar_g(bore, wall, depth); g_j = g_i
            _add_mass(F, i, g_c / 2 + g_i, f"joints: {m['name']} half carbon + collar (E)")
            _add_mass(F, j, g_c / 2 + g_j, f"joints: {m['name']} half carbon + collar (E)")
            dm += g_c + g_i + g_j; notes.append(f"{m['name']} {sec} {L:.0f} mm: {g_c + g_i + g_j:.1f} g")
        elif op == "section":
            _, name, sec, depth, wall = e
            k = _mi(F, name); m = F["members"][k]; S0 = F["sections"][m["section"]]; S = F["sections"][sec]
            L = float(np.linalg.norm(X(m["j"]) - X(m["i"])))
            g = (float(S["g_per_mm"]) - float(S0["g_per_mm"])) * L
            bore = BORE[round(float(S["d_out"]))]
            for end, node in (("socket_i", m["i"]), ("socket_j", m["j"])):
                s0 = m.get(end)
                if not s0:
                    continue
                gc = collar_g(bore, wall, depth) - collar_g(float(s0["bore_mm"]), float(s0["wall_mm"]), float(s0["depth_mm"]))
                _add_mass(F, node, gc, f"joints: {name} collar to {sec} (E)"); g += gc
                m[end] = dict(s0, depth_mm=float(depth), wall_mm=float(wall), bore_mm=bore)
            _add_mass(F, m["i"], (float(S["g_per_mm"]) - float(S0["g_per_mm"])) * L / 2, f"joints: {name} carbon (E)")
            _add_mass(F, m["j"], (float(S["g_per_mm"]) - float(S0["g_per_mm"])) * L / 2, f"joints: {name} carbon (E)")
            m["section"] = sec; dm += g; notes.append(f"{name} to {sec}: {g:+.1f} g")
        elif op == "sock":
            _, name, end, spec = e
            k = _mi(F, name); m = F["members"][k]
            for key, node in (("socket_i", m["i"]), ("socket_j", m["j"])):
                if end not in ("*", key[-1]) or not m.get(key):
                    continue
                s0 = m[key]; s1 = dict(s0)
                if "depth" in spec:
                    s1["depth_mm"] = float(spec["depth"])
                if "wall" in spec:
                    s1["wall_mm"] = float(spec["wall"])
                gc = collar_g(float(s1["bore_mm"]), float(s1["wall_mm"]), float(s1["depth_mm"])) - \
                    collar_g(float(s0["bore_mm"]), float(s0["wall_mm"]), float(s0["depth_mm"]))
                _add_mass(F, node, gc, f"joints: {name} {key} collar (E)"); dm += gc
                m[key] = s1; notes.append(f"{name} {key} {s0['depth_mm']}/{s0['wall_mm']} -> {s1['depth_mm']}/{s1['wall_mm']}: {gc:+.2f} g")
        elif op == "through":
            _, node, ma, mb, bore_len = e
            n = _ni(F, node)
            for name in (ma, mb):
                m = F["members"][_mi(F, name)]
                key = "socket_i" if m["i"] == n else "socket_j"
                # SPEC 2: a null socket is continuous through the node; the through-bore's own check (the net axial force
                # over the bore) is duet/joints/study.py's, kept with the member
                m.setdefault("through", []).append(dict(node=node, end=key[-1], pair=[ma, mb], bore_mm=float(bore_len),
                                                        was=m[key]))
                m[key] = None
            notes.append(f"{ma} and {mb} one rod through {node} ({bore_len} mm bore)")
        elif op == "move":
            _, names, dxyz, body = e
            dxyz = np.asarray(dxyz, float)
            for nm in names:
                i = _ni(F, nm); F["nodes"][i] = (X(i) + dxyz).tolist()
            if body:
                b = next(b for b in F["rigid_bodies"] if b["name"] == body); b["cg"] = (np.asarray(b["cg"], float) + dxyz).tolist()
            notes.append(f"moved {names} by {dxyz.tolist()}")
        elif op == "body_mass":
            _, body, dg, to_node = e
            b = next(b for b in F["rigid_bodies"] if b["name"] == body)
            f = (b["mass_g"] + dg) / b["mass_g"]; b["mass_g"] = b["mass_g"] + dg
            if b.get("I_gmm2"):
                b["I_gmm2"] = [v * f for v in b["I_gmm2"]]
            _add_mass(F, _ni(F, to_node), -dg, f"joints: moved from {body} (E)")
            notes.append(f"{-dg:.1f} g from {body} to {to_node}")
        elif op == "print_dir":
            _, body, bd = e
            if print_dirs is None:
                raise ValueError("print_dir edit needs the base print_dirs")
            pd = F.get("print_dirs") or copy.deepcopy(print_dirs)
            pd[body] = dict(pd.get(body, {}), build_dir=[float(c) for c in bd])
            F["print_dirs"] = pd; notes.append(f"{body} prints with build direction {np.round(bd, 3).tolist()}")
        else:
            raise ValueError(op)
    return F, dm, notes


# ---------------------------------------------------------------------------------------------- the picks (DEFAULT, 4 Dec)
# the study's finalists (duet/joints/STUDY.md); off until a frame script sets JOINTS to one of these names: the Overseer's
# duet/overseer/v2.py JOINTS, the Scout's params key JOINTS (duet/scout/design.py). Mirror: every edit is on the centre line
# or names both mirror members.
_THROUGH_B7 = [("move", ["B7", "XB7"], [3.0, 0.0, 0.0], None), ("through", "B7", "B6-B7", "B7-B0", 40.0)]
_T70 = [("sock", "T7-T0", "*", dict(depth=13.5, wall=3.0))]
PICKS = {
    # Overseer: the ring one rod through B7 (B7 onto the B0-B6 line), the next joint T7-T0 13.5 / 3.0
    "overseer_through": _THROUGH_B7 + _T70,
    # the margin: and the next two joints, the ring's sockets at B0 / B6 30 deep (from 22.5), B1-CS+ / B5-CS- 24 (from 18)
    "overseer_margin": _THROUGH_B7 + _T70 + [("sock", "B7-B0", "j", dict(depth=30.0)), ("sock", "B6-B7", "i", dict(depth=30.0)),
                                             ("sock", "B1-CS+", "*", dict(depth=24.0)), ("sock", "B5-CS-", "*", dict(depth=24.0))],
    # no move, no through-bore: B7 printed dish up, T7-T0 13.5 / 3.0, the ring's four sockets 30 (research rule 29: B7's two
    # ring sockets then lie in one layer band, so this one is the runner-up's alternative only)
    "overseer_printz": [("print_dir", "B7", (0.0, 0.0, 1.0))] + _T70 + [("sock", "B7-B0", "*", dict(depth=30.0)),
                                                                        ("sock", "B6-B7", "*", dict(depth=30.0))],
    # Scout: a 3 mm tie from the boom's head socket HB to the cage's front bottom node B7 (below the camera), 15 / 3.0 sockets
    # (at 10 / 2.0 its B7 socket was first in the corner hit on UB7)
    "scout_tie": [("member", "HB", "B7", "c_struct", "head", 15.0, 3.0)],
    # a 3 mm brace from a new socket on the head frame's top to the core's roof node CR0
    "scout_brace": [("node", "HT", (92.0, 0.0, 2.0), "head"), ("member", "HT", "CR0", "c_struct", "head", 10.0, 2.0)],
    # the boom's socket in the core 22 deep (from 18): rests on the boom tube surviving (see STUDY.md, the carbon check)
    "scout_boom22": [("sock", "CH-HB", "i", dict(depth=22.0))],
    "scout_chup": [("move", ["CH"], [0.0, 0.0, 12.0], None)],     # the boom's core socket 12 up: boom and struts 18 apart
}


def apply_pick(drone, F, pick):
    """the frame dict with a pick's edits, its note extended (the design scripts' JOINTS hook)"""
    edits = PICKS[pick]
    pd = None
    if any(e[0] == "print_dir" for e in edits):
        sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
        import layers as LY
        pd = LY.print_dirs(os.path.join(ROOT, FRAMES[drone][1]), F)
    F2, dm, notes = apply(drone, F, edits, print_dirs=pd)
    F2["note"] = (F2.get("note") or "") + f" | joints {pick} (duet/joints/STUDY.md, {dm:+.1f} g E): " + "; ".join(notes)
    F2["joints_pick"] = dict(name=pick, dm_g=round(dm, 2), notes=notes)
    return F2


def main():
    drone, pick = sys.argv[1], sys.argv[2]
    fr, am = FRAMES[drone]
    F2 = apply_pick(drone, json.load(open(os.path.join(ROOT, fr))), pick)
    out = sys.argv[3] if len(sys.argv) > 3 else os.path.join(ROOT, fr.replace(".frame.json", f".{pick}.frame.json"))
    json.dump(F2, open(out, "w"), indent=1)
    print(out, f"mass {F2['joints_pick']['dm_g']:+.1f} g (E)", *F2["joints_pick"]["notes"], sep="\n  ")


if __name__ == "__main__":
    main()
