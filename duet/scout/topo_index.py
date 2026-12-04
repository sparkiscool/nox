"""runs/duet_scout_topo/index.md: one row per part and pass (setup hash, status, the field: grid h, generated volume and its scale,
the layout settings that differ from the pass's usual ones; mass drawn / topo, worst index drawn / topo, gate, print axis, fmm path),
from each run folder's summary.json, result.json and log.txt (a folder with neither is running or queued).
Run: python3 duet/scout/topo_index.py"""
import os, json, glob, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
RUNS = os.path.join(ROOT, "runs", "duet_scout_topo")


SKIP = {"time_limit_s", "mem_limit_gb", "checkpoint_every", "min_member_mm", "export_pose", "backend"}   # run plumbing, or set by h


def _settings(d):
    rj = os.path.join(d, "result.json")
    try:
        return ((json.load(open(rj)).get("layout") or {}).get("settings") or {}) if os.path.exists(rj) else {}
    except ValueError:
        return {}


def _scale(d):
    lg = os.path.join(d, "log.txt")
    if not os.path.exists(lg):
        return None
    import re
    for ln in open(lg, errors="replace"):
        m = re.search(r"cm3 \(x ([0-9.]+)\)", ln)
        if m:
            return float(m.group(1))
    return None


def usual(dirs):
    """per pass (the run name before its first '_'), each setting's most common value over that pass's runs"""
    from collections import Counter
    by = {}
    for d in dirs:
        by.setdefault(d.split(os.sep)[-1].split("_")[0], []).append(_settings(d))
    out = {}
    for pas, ss in by.items():
        keys = set(k for s in ss for k in s)
        out[pas] = {k: Counter(json.dumps(s.get(k), sort_keys=True) for s in ss if k in s).most_common(1)[0][0] for k in keys}
    return out


def field(d, s, r, U):
    st = _settings(d); pas = d.split(os.sep)[-1].split("_")[0]; u = U.get(pas, {})
    off = [f"{k} {st[k]}" for k in sorted(st) if k not in SKIP and k in u and json.dumps(st[k], sort_keys=True) != u[k]]
    sc = _scale(d)
    h = s.get("h", r.get("h")); g = s.get("gen_cm3", r.get("gen_cm3"))
    return (f"{_f(h)} / {_f(g, 3)}{f' (x {sc:g})' if sc else ''}", "; ".join(off) or "-")


def _f(x, n=2):
    return "-" if x is None else (f"{x:.{n}f}" if isinstance(x, (int, float)) else str(x))


def row(d, U=None):
    part, pas = d.split(os.sep)[-2:]
    sm = os.path.join(d, "summary.json"); rj = os.path.join(d, "result.json"); lg = os.path.join(d, "log.txt")
    s = json.load(open(sm)) if os.path.exists(sm) else {}
    r = json.load(open(rj)) if os.path.exists(rj) else {}
    status = "done" if s else ("running" if os.path.exists(lg) and time.time() - os.path.getmtime(lg) < 900 else "stalled or queued")
    rvj = os.path.join(RUNS, "revoked.json")
    rvj = json.load(open(rvj)) if os.path.exists(rvj) else {}
    rv, stp = rvj.get("runs", {}), rvj.get("stopped", {})
    if f"{part}/{pas}" in rv:
        status = "revoked: " + rv[f"{part}/{pas}"]
    elif f"{part}/{pas}" in stp and not s:
        status = "stopped: " + stp[f"{part}/{pas}"]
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
    hg, off = field(d, s, r, U or {})
    return (f"| {part} | {s.get('setup_hash', r.get('setup_hash', '-'))} | {pas} | {status}{(' (' + last + ')') if last else ''} | "
            f"{hg} | {off} | {_f(s.get('mass_drawn_g'))} / {_f(s.get('mass_topo_g'))} | {_f(s.get('worst_drawn'), 3)} / {_f(s.get('worst_topo'), 3)} | {gate} | "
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
             "", "The field (SPEC.md 0, Spark 4 Dec): h = the layout grid (mm), gen = the generated volume (cm3) and its scale on the "
             "equal-mass volume; settings = the layout settings that differ from the most common value in the same pass (none: '-'). "
             "Runs revoked after acceptance are in revoked.json.",
             "", "| part | setup hash | pass | status | h mm / gen cm3 (scale) | settings off the pass's usual | mass g drawn / topo | "
             "worst index drawn / topo | gate | print axis | fmm path |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    U = usual(dirs)
    lines += [row(d, U) for d in dirs]
    open(os.path.join(RUNS, "index.md"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
