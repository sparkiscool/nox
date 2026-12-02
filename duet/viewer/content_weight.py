"""fill the page's "Weight and hover time first" block of duet/viewer/content.json (2 Dec, Spark: "the scout and overseer are
both way too heacy we need massive weight reductions, we dont have hard collision numbers right now but hover time is way too
low" and "also i want to make sure that we have as little blocking thrust as possible from the props").

Every number is E from the same tests on every design: T1 mass, T2 hover with each design's own measured T7 downwash (run_struct
--wash), T7 downwash (actuator disc, the repo tool's model), T4 crash survival (frame model). Older versions:
duet/results/hover/versions.json; the Duet now: duet/results/<drone>_duet.json; the cuts: duet/<drone>/weight_ladder.json.
"""
import json, os
R = "/home/user/nox/duet/results"
P = "/home/user/nox/duet/viewer/content.json"
C = json.load(open(P))
V = json.load(open(f"{R}/hover/versions.json"))
v = lambda x: x["value"] if isinstance(x, dict) else x


def now(drone):
    S = json.load(open(f"{R}/{drone}_duet.json")); M = json.load(open(f"{R}/{drone}_duet.mesh.json"))
    T2 = S["T2"]; T4 = S["T4"]
    assert "T7 downwash" in (T2.get("cage_thrust_factor_source") or ""), f"{drone}: run_struct without --wash"
    A = json.load(open(f"/home/user/nox/duet/{drone}/{drone}_duet.assembly.json"))
    cage = round(sum(p.get("mass_g", 0) for p in A["parts"] if p.get("role") == "cage"), 1)
    return dict(cage=cage, mass=v(S["T1"]["mass_g"]), hover=v(T2["hover_time_min"]), wash=v(M["t7"]["loss_pct"]),
                crash_min=v(T4["v_survive_min_mps"]), crash_mean=v(T4["v_survive_mean_mps"]), tw=v(T2.get("thrust_to_weight")))


def ladder(drone):
    f = f"/home/user/nox/duet/{drone}/weight_ladder.json"
    return json.load(open(f)) if os.path.exists(f) else []


items = []
for drone, name, cur, cur_label in (("scout", "Scout", "scout_v5", "Your Scout v5"), ("overseer", "Overseer", "overseer", "Your Overseer")):
    c, p, n = V[cur], V[f"{drone}_duet_prev"], now(drone)
    rows = [dict(label=cur_label, short="yours", kind="current", **{k: c[k] for k in ("mass", "cage", "hover", "wash", "crash_min", "crash_mean")}),
            dict(label="Duet before this pass", short="Duet before", kind="prev", **{k: p[k] for k in ("mass", "cage", "hover", "wash", "crash_min", "crash_mean")}),
            dict(label="Duet now", short="Duet now", kind="new", **{k: n[k] for k in ("mass", "cage", "hover", "wash", "crash_min", "crash_mean")})]
    dm = c["mass"] - n["mass"]; dh = 100 * (n["hover"] / c["hover"] - 1)
    answer = f"{n['mass']:.0f} g and {n['hover']:.1f} min hover (yours {c['mass']:.0f} g, {c['hover']:.1f} min)"
    note = (f"Against yours: {dm:.0f} g lighter, {dh:.0f} % more hover, {c['wash']:.1f} to {n['wash']:.1f} % of the thrust blocked "
            f"by the frame, crash survival {c['crash_min']:.2f} to {n['crash_min']:.2f} m/s worst case. Hover counts each design's own "
            f"blocked thrust, so the numbers before this pass read a little lower than the page showed (it used a fixed 3 to 4 %).")
    items.append(dict(name=name, answer=answer, rows=rows, ladder=ladder(drone), note=note))
C["weight"] = dict(
    lede=("Weight and hover time now come first, the thrust the frame blocks second, crash survival third. The crush domes stay "
          "and take the crash energy, so the cage is sized for occasional hits only, with no constant load on it. Every cut below "
          "was built and run through the same tests; the survivable impact speed is what to set the speed limit under."),
    items=items,
    recommendation=C.get("weight", {}).get("recommendation"),
)
json.dump(C, open(P, "w"), indent=1)
print("weight block written:", [(i["name"], i["answer"]) for i in items])
