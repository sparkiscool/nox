"""Overseer node setups on the shared requirement (duet/overseer/req_loads.py through topo_prep --req; duet/lib/node_req.py
install_req keeps every case and adds req_sockets; the coordinator, 5 Dec): the drawn node's own setup (pass rq_drawn: the prep as
built, full sockets, to rate the drawn node) and each rod-room variant's (pass rq_<variant>: the room the runs grow in), one drone
build (V2 as merged: the top ring bare, NO_DOME in v2.py) and one case set for all. The plain pass runs first: a rod room, once
installed, stays in the process.
    python3 duet/tools/req_prep.py B1,B0,... [--plan "full26=B0,B1;full26_b7x=B7"] [--build /tmp/rr_overseer_bare] [--no-drawn]
        [--cases thrust] [--sfx _x]
-> duet/overseer/topo/rq_drawn/<part>/, duet/overseer/topo/rq_<variant>/<part>/ (setup.json: cases = each family's governing cases,
cases_all = every landing and hit case and the most loading handling cases, requirement, req_sockets)"""
import os, sys, time, argparse

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("parts", help="the drawn pass's parts")
    ap.add_argument("--plan", default="", help="variant=part,part;variant=part ... (each variant's pass on its own parts)")
    ap.add_argument("--build", default="/tmp/rr_overseer_bare")
    ap.add_argument("--no-drawn", action="store_true")
    ap.add_argument("--sfx", default="", help="a suffix on every pass name (a layout candidate's setups beside the committed ones)")
    ap.add_argument("--cases", default="all", choices=("all", "thrust"), help="all: the shared requirement's cases + the pods' "
                    "thrust (node_req.thrust_cases); thrust: the thrust case alone (passes named <pass>_thr, to merge into a "
                    "setup prepped without it: python3 -m duet.lib.node_req merge <src> <dst>)")
    a = ap.parse_args()
    os.chdir(ROOT)
    import duet.overseer.topo_prep as TP
    import duet.overseer.design as DS
    import duet.overseer.req_loads as RL
    from duet.lib import node_req as NQ
    cache, ccache = {}, {}
    orig, orig_rc = DS.main, RL.req_cases

    def ds_main(P, outdir=None, quiet=False, **k):
        if outdir not in cache:
            cache[outdir] = orig(P, outdir=outdir, quiet=quiet, **k)
        return cache[outdir]

    def req_cases(frame, assembly, log=print):
        if (frame, assembly) not in ccache:
            ccache[(frame, assembly)] = ((orig_rc(frame, assembly, log) if a.cases == "all" else [])
                                         + NQ.thrust_cases(frame, assembly, log))
        return ccache[(frame, assembly)]
    DS.main = ds_main; RL.req_cases = req_cases
    NQ.install_req(TP)
    plan = [(v, ps) for v, ps in (x.split("=", 1) for x in a.plan.split(";") if x.strip())]
    sfx = ("_thr" if a.cases == "thrust" else "") + a.sfx
    passes = ([] if a.no_drawn else [("rq_drawn" + sfx, None, a.parts)]) + [(f"rq_{v}{sfx}", v, ps) for v, ps in plan]
    for pas, v, ps in passes:
        if v:
            os.environ["NODE_ROOM"] = v
            flags = ["--rod-room", "--req", "--build", a.build]
        else:
            os.environ.pop("NODE_ROOM", None)
            flags = ["--req", "--build", a.build]
        # each slide's first direction only (5 Dec, nodes5): the FC stack's +z alternative swept a 39 x 30 x 13 box through RC's hub
        # and left RC's room no cell joined to its support (no design cells on every RC run); the parts worker's passes use the same
        # (topo_prep --slide-first, pass3: "RC's legs close the top by design"); the FC slides out -y
        flags.append("--slide-first")
        sys.argv = [TP.__file__, "--pass", pas, "--only", ps] + flags
        t0 = time.time()
        TP.main()
        print(f"pass {pas} ({ps}): {time.time() - t0:.0f} s", flush=True)


if __name__ == "__main__":
    main()
