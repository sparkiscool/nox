"""Why the research landing.py pick and v2land.py S0 disagree: one frame, node-only (printed nodes, sockets and spring
capacities count; carbon stress and Euler do not), sockets x 1.5 on every member.
Models: "research" = landing.model_for (study S2 / OS1 dome laws, layer print dirs); "build" = v2land.model S0 (the
frame's own dome laws, assembly print dirs); "v2" = a v2 foot (B, T specs as JSON).
Case groups: flat + 8 tilts (both), frame.py one-node corner hits on the landing nodes with d_z <= -0.3 (research),
one foot at 30 deg (v2land).
python3 duet/bumpers/v2gap.py <drone> <branch|research> <research|build|v2> [B json] [T json]
The research sim is read from NOXEN (default /mnt/project-files/noxen); its frame copy with "research"."""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[_v] = "1"
import sys, json, time, warnings
warnings.filterwarnings("ignore")
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
NOXEN = os.environ.get("NOXEN", "/mnt/project-files/noxen")
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
from duet.bumpers import v2land as L, drones as DR, v2 as V
sys.path.insert(1, os.path.join(NOXEN, "duet", "bumper-research", "sim"))
import landing as LD
import frame as FR, impact as IM

IM._utils_at = L._utils_node_only


def main():
    drone, src, mdl = sys.argv[1:4]
    if src == "research":
        N = os.path.join(NOXEN, "duet")
        DR.paths = lambda d: (f"{N}/{d}/{d}_duet.frame.json", f"{N}/{d}/{d}_duet.assembly.json")
    D = DR.load(drone)
    if mdl == "research":
        M = LD.model_for(D, "pick", 1.5)
    elif mdl == "build":
        M = L.model(D, None, None, 1.5)
    else:
        M = L.model(D, V.spec(drone, **json.loads(sys.argv[5])), V.spec(drone, **json.loads(sys.argv[4])), 1.5)
    groups = {"landings": [L._case(M, d, nm) for nm, d in L.landings()], "corners": [], "one foot 30": L.one_foot(M)}
    lands = set(M.landing_nodes)
    for c in FR.build_cases(M, "full"):
        if c["kind"] == "corner" and M.contact_nodes[c["touch"][0]] in lands and c["d"][2] <= -0.3:
            groups["corners"].append(dict(c, g=1.0))
    t0 = time.time()
    print(f"== {drone} frame={src} model={mdl} mass {M.total_mass:.1f} g", flush=True)
    for gn, cs in groups.items():
        rows = []
        for c in cs:
            r = IM.run_case(M, c, v_ref=3.0)
            v = r["v_survive_mps"]
            ff = r["first_failure"] or {}
            rows.append((round(100 * v * v / (2 * 9.81), 1), ff.get("check"), (ff.get("where") or "")[:20], c["name"][:42]))
        rows.sort()
        if not rows:
            print(f"   {gn}: no cases", flush=True)
            continue
        print(f"   {gn}: worst {rows[0]}  next {rows[1][:3] if len(rows) > 1 else ''}  ({time.time() - t0:.0f}s)", flush=True)


if __name__ == "__main__":
    main()
