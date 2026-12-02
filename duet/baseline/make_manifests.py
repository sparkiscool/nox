"""Copy Spark's two assembly manifests (read-only repo, commit 3390ad1) into duet/baseline/ with absolute mesh paths, plus the
keys Duet's tests read (SPEC 1): props, propulsion, sensors; nothing of the repo's own content changed.

  overseer.assembly.json  <- systems/overseer.assembly.json (61 parts; cg_ref (66.47, 0, 82) and thrust_axis are the repo's)
     props: the four 1045 discs at systems/overseer.cage.json motors_xy, z 82 (parts/prop_*/part.stl z 75..89), r 127
     propulsion: SunnySky X2216 880 KV, 1045, 4S, the Zeee 4S 5200 in the assembly (76.96 Wh at 3.7 V a cell)
  scout_v5.assembly.json  <- systems/scout_v5.assembly.json (63 parts)
     cg_ref (0, 0, 26.2): the thrust centre on the prop plane (tools/scout_v5_shape.py balances to (0, 0)); thrust_axis z;
     cg_tol_mm 3 (the rule's DEFAULT)
     mass_extras: tools/scout_v5_shape.py EXTRAS (strap, USB lead, servo lead, G/flex, screws: 36.5 g), which the repo's own
     balance counts (its note: ~832 g, CG (+0.6, -0.1, -0.7))
     props: the four SL5125 discs at scout_v5_shape.MOTORS, z 26.2, r 64.7
     propulsion: EMAX ECO II 2004, kv 3000 (KV not recorded, dimensions.md D 19: the repo sizes the frame for the 3000 KV),
     Gemfan SL5125, 4S 1500 (22.2 Wh)
Run: python3 duet/baseline/make_manifests.py
"""
import json, os, sys, io, contextlib

REPO = "/home/claude/sparkiscool/noxen"
HERE = os.path.dirname(os.path.abspath(__file__))


def absolutize(d):
    for p in d["parts"]:
        if "mesh" in p and not os.path.isabs(p["mesh"]):
            q = os.path.join(REPO, p["mesh"])
            assert os.path.exists(q), q
            p["mesh"] = q
    return d


def overseer():
    d = absolutize(json.load(open(os.path.join(REPO, "systems", "overseer.assembly.json"))))
    cage = json.load(open(os.path.join(REPO, "systems", "overseer.cage.json")))
    d["props"] = [dict(centre=[round(x, 3), round(y, 3), 82.0], axis=[0, 0, 1], r_mm=127.0, motor=f"motor {k + 1}")
                  for k, (x, y) in enumerate(cage["motors_xy"])]
    d["propulsion"] = dict(motor="SunnySky X2216 880 KV II", kv=880, prop="1045", cells=4, pack_mAh=5200, pack_Wh=76.96, chemistry="lipo",
                           note="the Zeee 4S 5200 in the assembly (dimensions.md M); X2216 + 1045 per the assembly's motor and prop parts")
    d["sensors"] = [dict(name="Unitree L2", part="Unitree L2", min_hz=100), dict(name="camera left", part="camera left", min_hz=100),
                    dict(name="camera right", part="camera right", min_hz=100),
                    dict(name="FC", part="FC stack (MicoAir743-Lite on 55A 4-in-1)", min_hz=100)]
    d["duet_note"] = "Copy of the repo's systems/overseer.assembly.json (commit 3390ad1), mesh paths absolute; props, propulsion, sensors added by duet/baseline/make_manifests.py"
    return d


def scout_v5():
    d = absolutize(json.load(open(os.path.join(REPO, "systems", "scout_v5.assembly.json"))))
    for p in (os.path.join(REPO, "tools"), REPO):
        sys.path.insert(0, p)
    with contextlib.redirect_stdout(io.StringIO()):
        import scout_v5_shape as S5
    d.setdefault("cg_ref", [0.0, 0.0, float(S5.Z_PROP)]); d.setdefault("thrust_axis", [0, 0, 1]); d.setdefault("cg_tol_mm", 3.0)
    d["mass_extras"] = [dict(name=k, mass_g=float(g), at=[float(v) for v in at], tag="E") for k, (g, at) in S5.EXTRAS.items()]
    d["props"] = [dict(centre=[float(x), float(y), float(S5.Z_PROP)], axis=[0, 0, 1], r_mm=float(S5.PROP_R), motor=None) for x, y in S5.MOTORS]
    d["propulsion"] = dict(motor="EMAX ECO II 2004", kv=3000, prop="Gemfan Hurricane SL 5125", cells=4, pack_mAh=1500, pack_Wh=22.2, chemistry="lipo",
                           note="KV not recorded (dimensions.md D 19); the repo sizes the frame for the 3000 KV, so T2 gates on it and lists every KV")
    cam = next(p["name"] for p in d["parts"] if p["name"].startswith("camera:"))
    d["sensors"] = [dict(name="camera (Arducam on the tilt head)", part=cam, min_hz=100), dict(name="FC", part="FC MicoAir743 AIO", min_hz=100)]
    d["duet_note"] = ("Copy of the repo's systems/scout_v5.assembly.json (commit 3390ad1), mesh paths absolute; cg_ref, thrust_axis, cg_tol_mm, "
                      "mass_extras (tools/scout_v5_shape.py EXTRAS), props, propulsion, sensors added by duet/baseline/make_manifests.py")
    return d


if __name__ == "__main__":
    for nm, f in (("overseer", overseer), ("scout_v5", scout_v5)):
        d = f(); out = os.path.join(HERE, f"{nm}.assembly.json")
        json.dump(d, open(out, "w"), indent=1, ensure_ascii=False)
        print(f"wrote {out}: {len(d['parts'])} parts")
