"""runs/duet_scout_topo/index.md: one row per part and pass (setup hash, status, mass drawn / topo, worst index drawn / topo, gate,
print axis, fmm path), from each run folder's summary.json, result.json and log.txt (a folder with neither is running or queued).
Run: python3 duet/scout/topo_index.py"""
import os, json, glob, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
RUNS = os.path.join(ROOT, "runs", "duet_scout_topo")


def _f(x, n=2):
    return "-" if x is None else (f"{x:.{n}f}" if isinstance(x, (int, float)) else str(x))


def row(d):
    part, pas = d.split(os.sep)[-2:]
    sm = os.path.join(d, "summary.json"); rj = os.path.join(d, "result.json"); lg = os.path.join(d, "log.txt")
    s = json.load(open(sm)) if os.path.exists(sm) else {}
    r = json.load(open(rj)) if os.path.exists(rj) else {}
    status = "done" if s else ("running" if os.path.exists(lg) and time.time() - os.path.getmtime(lg) < 900 else "stalled or queued")
    rv = os.path.join(RUNS, "revoked.json")
    rv = json.load(open(rv)).get("runs", {}) if os.path.exists(rv) else {}
    if f"{part}/{pas}" in rv:
        status = "revoked: " + rv[f"{part}/{pas}"]
    elif s.get("status"):
        status = s["status"]
    elif s:
        status = "accepted" if s.get("accepted") else "done, not accepted"
        if s.get("accept_fail"):                     # pass 4: the reasons (topo_run.py accept_v4)
            status += ": " + "; ".join(s["accept_fail"])
    g = s.get("gate") or {}
    gate = "-" if not g else ("PASS" if g["gate"]["ok"] else "FAIL") + " / " + ("2.0 ok" if g["wall2"]["ok"] else "under 2.0")
    gm = s.get("gate_mirror")
    if gm:
        gate += " / mirror print " + ("PASS" if gm["gate"]["ok"] else "FAIL") + ("" if gm["wall2"]["ok"] else " (under 2.0)")
    if s.get("mirror"):
        gate += f" / off mirror {s['mirror']['max_mm']} mm"
    pd = s.get("print_down_drone")
    last = ""
    if not s and os.path.exists(lg):
        tail = [l_ for l_ in open(lg).read().splitlines() if l_.strip()][-1:]
        last = tail[0][:90] if tail else ""
    return (f"| {part} | {s.get('setup_hash', r.get('setup_hash', '-'))} | {pas} | {status}{(' (' + last + ')') if last else ''} | "
            f"{_f(s.get('mass_drawn_g'))} / {_f(s.get('mass_topo_g'))} | {_f(s.get('worst_drawn'), 3)} / {_f(s.get('worst_topo'), 3)} | {gate} | "
            f"down {pd} (build +z in the print frame) | {s.get('fmm_path', r.get('fmm_path', '-'))} |")


def main():
    dirs = sorted(d for d in glob.glob(os.path.join(RUNS, "*", "*")) if os.path.isdir(d) and not d.split(os.sep)[-2].startswith("_"))
    lines = ["# Duet Scout topology runs (Spark's v2 engine, duet/topo)", "",
             f"Updated {time.strftime('%Y-%m-%d %H:%M UTC', time.gmtime())} by duet/scout/topo_index.py. Setups: duet/scout/topo/<pass>/<part>/ "
             "(topo_prep.py); runs: duet/scout/topo_run.py. Mass drawn = the part as designed today; worst index = topo/build.py strength on the "
             "same grid and cases (lower is stronger). Gate = nox/solid_check.py on the exact file (erode 0.9) / again at erode 1.0 (no wall under 2.0); pass 4 adds the twin's mirrored "
             "print file and a centre-line part's surface off its own mirror (M). Pass 4 accepts at equal mass: gate, 2.0 wall, mirror, index "
             "no weaker than drawn, mass at most drawn + 10 %. Passes 5 and 6: the print file gated as the engine wrote it in its print pose "
             "(bed, or bed and mirror for one of a pair), mass at most 1.10 x max(drawn, the drawn part at the 2.6 wall rule: ref); an "
             "interface-bound part (nodes, pods, LED clips) at equal mass with ref; head, cradle and core are one-sided by design (their "
             "drawn parts read 14.4, 12.5 and 6.8 mm off their own mirror, M), so their mirror offset is reported, not gated. Pass 6 is "
             "step 23's core, node R0 and node B3, and the cradle and B1 set up again.",
             "", "| part | setup hash | pass | status | mass g drawn / topo | worst index drawn / topo | gate | print axis | fmm path |",
             "|---|---|---|---|---|---|---|---|---|"]
    lines += [row(d) for d in dirs]
    open(os.path.join(RUNS, "index.md"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
