"""Overseer node setups on the requirement's cases (duet/lib/node_req.py; the coordinator, 5 Dec): the drawn node's own setup (pass
rq_drawn: the prep as built, full sockets, to rate the drawn node) and each rod-room variant's (pass rq_<variant>: the room the runs
grow in), one drone build for all. The plain pass runs first: a rod room, once installed, stays in the process.
    python3 duet/tools/req_prep.py B1,B0,... [--variants skin26_bf] [--build /tmp/rr_overseer_build] [--no-drawn]
        [--no-dome T0,...,T7 --suffix _nd --build /tmp/rr_overseer_build_nd]
-> duet/overseer/topo/rq_drawn/<part>/, duet/overseer/topo/rq_<variant>/<part>/ (setup.json: cases = each family's governing cases,
cases_all = every case, requirement, req_sockets)"""
import os, sys, time, argparse

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("parts")
    ap.add_argument("--variants", default="skin26_bf")
    ap.add_argument("--build", default="/tmp/rr_overseer_build")
    ap.add_argument("--no-drawn", action="store_true")
    ap.add_argument("--no-dome", default="", help="nodes built bare, no dome or seat (NO_DOME added to the build's params; "
                    "Spark 5 Dec: bumpers only on the bottom nodes), e.g. T0,T1,...,T7")
    ap.add_argument("--suffix", default="", help="appended to each pass name (rq_drawn<suffix>, rq_<variant><suffix>)")
    a = ap.parse_args()
    os.chdir(ROOT)
    import duet.overseer.topo_prep as TP
    import duet.overseer.design as DS
    from duet.lib import node_req as NQ
    cache = {}
    orig = DS.main

    nd = tuple(x for x in a.no_dome.split(",") if x)

    def ds_main(P, outdir=None, quiet=False, **k):
        if nd:                                        # the build's own NO_DOME, these nodes added (no edit to v2.py)
            P = dict(P, NO_DOME=tuple(sorted(set(P.get("NO_DOME") or ()) | set(nd))))
        if outdir not in cache:
            cache[outdir] = orig(P, outdir=outdir, quiet=quiet, **k)
        return cache[outdir]
    DS.main = ds_main
    NQ.install(TP)
    passes = ([] if a.no_drawn else [(f"rq_drawn{a.suffix}", None)]) + [(f"rq_{v}{a.suffix}", v) for v in a.variants.split(",") if v]
    for pas, v in passes:
        if v:
            os.environ["NODE_ROOM"] = v
            flags = ["--rod-room", "--build", a.build]
        else:
            os.environ.pop("NODE_ROOM", None)
            flags = ["--build", a.build]
        sys.argv = [TP.__file__, "--pass", pas, "--only", a.parts] + flags
        t0 = time.time()
        TP.main()
        print(f"pass {pas}: {time.time() - t0:.0f} s", flush=True)


if __name__ == "__main__":
    main()
