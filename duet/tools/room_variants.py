"""Set up one node in every room variant of duet/lib/node_room.py (VARIANTS), each in its own pass folder rr_<variant>, with the
drone built once (Spark 4 Dec: compare a field of room setups, not one). The drone's own prep main() runs once per variant with
--rod-room and NODE_ROOM=<variant>; its system build is cached for the later variants (the parts' setups only read it).
    python3 duet/tools/room_variants.py scout B1 [--variants base,e3,...]        # flags as pass 8: --v7 --landing --seat-exact
    python3 duet/tools/room_variants.py overseer B1 --build /tmp/rr_overseer_build
Each variant writes duet/<drone>/topo/rr_<variant>/<part>/ (setup.json carries rod_room with the variant's numbers) and
duet/<drone>/topo/rr_<variant>/rod_room_<part>.json (the Overseer's field check; the Scout's: duet/tools/node_room_fields.py)."""
import os, sys, time, argparse

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("drone", choices=["scout", "overseer"])
    ap.add_argument("part")
    ap.add_argument("--variants", default="")
    ap.add_argument("--build", default="/tmp/rr_overseer_build")
    a = ap.parse_args()
    os.chdir(ROOT)
    from duet.lib import node_room as NR
    vs = [v for v in (a.variants.split(",") if a.variants else NR.VARIANTS) if v]
    if a.drone == "scout":
        import duet.scout.topo_prep as TP
        cache = {}
        orig = TP.build_system

        def build_system():
            if "s" not in cache:
                cache["s"] = orig()
            return cache["s"]
        TP.build_system = build_system
        flags = ["--v7", "--landing", "--seat-exact", "--rod-room"]
    else:
        import duet.overseer.topo_prep as TP
        import duet.overseer.design as DS
        cache = {}
        orig = DS.main

        def ds_main(P, outdir=None, quiet=False, **k):
            if outdir not in cache:
                cache[outdir] = orig(P, outdir=outdir, quiet=quiet, **k)
            return cache[outdir]
        DS.main = ds_main
        flags = ["--rod-room", "--build", a.build]
    for v in vs:
        os.environ["NODE_ROOM"] = v
        sys.argv = [TP.__file__, "--pass", f"rr_{v}", "--only", a.part] + flags
        t0 = time.time()
        TP.main()
        print(f"variant {v}: {NR.params()} in {time.time() - t0:.0f} s", flush=True)


if __name__ == "__main__":
    main()
