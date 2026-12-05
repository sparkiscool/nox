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
    d = M["t7"]["detail"]
    return dict(cage=cage, mass=v(S["T1"]["mass_g"]), hover=v(T2["hover_time_min"]), wash=v(M["t7"]["loss_pct"]),
                wash_below=round(d["loss_below_pct"], 2), wash_above=round(d["loss_above_pct"], 2),
                crash_min=v(T4["v_survive_min_mps"]), crash_mean=v(T4["v_survive_mean_mps"]), tw=v(T2.get("thrust_to_weight")))


def plan(frame, prop_r):
    """the cage seen from above and from the side: members (flagged where they cross a prop's disc), domes, prop discs"""
    import re
    F = json.load(open(frame)); N = F["nodes"]
    discs = []
    for pr in F.get("protected") or []:
        d = pr.get("disc")
        if d:
            discs.append((d["centre"][0], d["centre"][1], d["centre"][2], d["r_mm"]))
        elif pr.get("node") is not None:
            x, y, z = N[pr["node"]]; discs.append((x, y, z, prop_r))
    pods = {pd["node"] for pd in F.get("pods") or [] if pd.get("node") is not None}
    lines = []
    for m in F["members"]:
        a, b = N[m["i"]], N[m["j"]]
        wash = ""
        if m["i"] in pods or m["j"] in pods:              # a motor's own arm: every drone has one, so not flagged
            wash = "arm"
        for t in [k / 12 for k in range(13)] if not wash else []:
            x, y, z = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2]))
            for dx, dy, dz, r in discs:
                if (0.3 * r) ** 2 < (x - dx) ** 2 + (y - dy) ** 2 < (0.95 * r) ** 2:   # the blades' working annulus
                    wash = "below" if z < dz else (wash or "above")
        lines.append([round(a[0], 1), round(a[1], 1), round(a[2], 1), round(b[0], 1), round(b[1], 1), round(b[2], 1), wash])
    domes = []
    for sp in F.get("springs") or []:
        if sp.get("role") != "bumper":
            continue
        mr = re.search(r"dome R ([\d.]+)", sp.get("note") or "")
        x, y, z = N[sp["i"]]                              # no radius in the note: the drone's usual dome (drawing only)
        domes.append([round(x, 1), round(y, 1), round(z, 1), float(mr.group(1)) if mr else (20.0 if prop_r < 100 else 31.0)])
    return dict(lines=lines, domes=domes, discs=[[round(a, 1) for a in d] for d in discs],
                below=sum(1 for l in lines if l[6] == "below"), above=sum(1 for l in lines if l[6] == "above"), members=len(lines))


def group_removed(rs):
    """one row per reason: what went (counted by kind, names in brackets), grams summed"""
    import collections, re
    g = collections.OrderedDict()
    for r in rs:
        g.setdefault(r["why"], []).append(r)
    out = []
    for why, xs in g.items():
        kinds = collections.OrderedDict()
        for x in xs:
            w = x["what"]
            m = re.match(r"(node|dome|rod)\s+(\S+)", w)
            if m:
                kinds.setdefault(m.group(1), []).append(m.group(2))
            else:
                kinds.setdefault(w, [])
        parts = []
        for k, names in kinds.items():
            if k in ("node", "dome"):
                parts.append(f'{len(names)} {k}{"s" if len(names) > 1 else ""} ({", ".join(names)})')
            elif k == "rod":
                parts.append(f'{len(names)} rod{"s" if len(names) > 1 else ""}')
            else:
                parts.append(k)
        stage, _, rest = why.partition(": ")
        why_t = (rest[:1].upper() + rest[1:]) if rest else why
        out.append(dict(what=f'{stage[:1].upper() + stage[1:]}: ' + "; ".join(parts) if rest else "; ".join(parts),
                        grams=round(sum(float(x.get("grams") or 0) for x in xs), 1), why=why_t))
    return out


def ladder(drone, every=False):
    """the cuts that were kept, plus the domes-off and dome-first references (every=True: all rows)"""
    f = f"/home/user/nox/duet/{drone}/weight_ladder.json"
    L = json.load(open(f)) if os.path.exists(f) else []
    if every:
        return L
    keep = lambda x: str(x.get("kept", "")).startswith("yes") or str(x.get("step", "")).startswith(("dome-first", "domes dropped"))
    return [x for x in L if keep(x)]



def speed_limit():
    """the speed limit to fly under near walls: each drone's worst face and worst corner hit (T4, frame model, E)"""
    out = []
    for drone, name in (("scout", "Scout"), ("overseer", "Overseer")):
        T4 = json.load(open(f"{R}/{drone}_duet.json"))["T4"]
        w, c = v(T4["v_survive_min_mps"]), v(T4["corners"]["v_survive_min_mps"])
        lo = min(w, c)
        lim = int(lo * 2) / 2.0 if lo >= 1.0 else round(lo, 1)       # down to the half m/s under the worst hit
        up = int(w * 2) / 2.0
        if c < w:
            out.append(f"{name}: {lim:.1f} m/s near walls keeps every hit survivable, corners included (worst face {w:.1f}, "
                       f"worst corner {c:.1f} m/s)" + (f"; up to {up:.1f} a corner hit can buckle one rod, a cheap one to swap."
                                                        if up > lim else "."))
        else:
            out.append(f"{name}: {lim:.1f} m/s near walls keeps every hit survivable (worst {lo:.1f} m/s).")
    return "Speed limit (E, until a drop test confirms the domes): " + " ".join(out)

items = []
for drone, name, cur, cur_label in (("scout", "Scout", "scout_v5", "Your Scout v5"), ("overseer", "Overseer", "overseer", "Your Overseer")):
    c, p, n = V[cur], V[f"{drone}_duet_prev"], now(drone)
    rows = [dict(label=cur_label, short="yours", kind="current", **{k: c[k] for k in ("mass", "cage", "hover", "wash", "wash_below", "wash_above", "crash_min", "crash_mean")}),
            dict(label="Duet before this pass", short="Duet before", kind="prev", **{k: p[k] for k in ("mass", "cage", "hover", "wash", "wash_below", "wash_above", "crash_min", "crash_mean")}),
            dict(label="Duet now", short="Duet now", kind="new", **{k: n[k] for k in ("mass", "cage", "hover", "wash", "wash_below", "wash_above", "crash_min", "crash_mean")})]
    dm = c["mass"] - n["mass"]; dh = 100 * (n["hover"] / c["hover"] - 1)
    answer = f"{n['mass']:.0f} g and {n['hover']:.1f} min hover (yours {c['mass']:.0f} g, {c['hover']:.1f} min)"
    note = (f"Against yours: {dm:.0f} g lighter, {dh:.0f} % more hover, {c['wash']:.1f} to {n['wash']:.1f} % of the thrust blocked "
            f"by the frame, crash survival {c['crash_min']:.2f} to {n['crash_min']:.2f} m/s worst case. Hover counts each design's own "
            f"blocked thrust, so the numbers before this pass read a little lower than the page showed (it used a fixed 3 to 4 %).")
    prop_r = 64.7 if drone == "scout" else 127.0
    pk = lambda r: dict(cage=r["cage"], wash=r["wash"], wash_below=r.get("wash_below"))
    plans = [dict(label=cur_label, **pk(c), **plan(c["frame"], prop_r)),
             dict(label="Duet before this pass", **pk(p), **plan(p["plan_frame"], prop_r)),
             dict(label="Duet now", **pk(n), **plan(f"/home/user/nox/duet/{drone}/{drone}_duet.frame.json", prop_r))]
    df = f"{R}/top/{drone}_dome_first/{drone}_duet.frame.json"       # the dome-first concept, built on the side (not kept)
    lr = [x for x in ladder(drone, every=True) if str(x.get("step", "")).startswith("dome-first")]
    if os.path.exists(df) and lr:
        x = lr[-1]
        A = json.load(open(df.replace(".frame.json", ".assembly.json")))
        cg = round(sum(q.get("mass_g", 0) for q in A["parts"] if q.get("role") == "cage"), 1)
        plans.append(dict(label="Dome-first concept, not kept", cage=cg, wash=x["wash"], wash_below=x.get("wash_below"),
                          why=x.get("kept"), **plan(df, prop_r)))
    rf = f"/home/user/nox/duet/{drone}/removed.json"
    removed = group_removed(json.load(open(rf))) if os.path.exists(rf) else []
    items.append(dict(name=name, answer=answer, rows=rows, ladder=ladder(drone), note=note, plans=plans, removed=removed))
# the cage research (duet/research/cage_structure.md, 2 Dec): rules in my words, proven cages' share against ours
CS = {x["n"]: x for x in json.load(open("/home/user/nox/duet/research/cage_structure.json"))["sources"]}
USE = (2, 4, 7, 8, 9, 10, 14, 16, 17)
have = {x.get("id") for x in C.get("sources") or []}
C.setdefault("sources", []).extend(dict(id=f"cage_s{n}", title=CS[n]["title"], url=CS[n]["url"]) for n in USE if f"cage_s{n}" not in have)
share = lambda r: f'{100 * r["cage"] / r["mass"]:.0f} %'
ours = []
for it in items:
    for r in it["rows"]:
        if r["kind"] in ("current", "new"):
            ours.append(dict(drone=f'Duet {it["name"]} now' if r["kind"] == "new" else r["label"], cage=f'{r["cage"]:.0f} g',
                             takeoff=f'{r["mass"]:.0f} g', share=share(r),
                             how="cage and TPU crush domes" if r["kind"] == "new" else "cage only, no domes"))
research = dict(
    title="What the cage research says",
    rules=[
        dict(text="Proven caged drones keep the cage at 14 to 22 % of take-off weight: thin carbon, few joints, members allowed to flex.",
             sources=["cage_s8", "cage_s9", "cage_s7"]),
        dict(text="On a printed cage the nodes weigh more than the tubes, so the cut starts with fewer, lighter nodes and longer members (bigger cells).",
             sources=[]),
        dict(text="One tube across a prop disc covers about 3 % of it. Above the props, anything half a prop diameter or more upstream costs "
                  "almost nothing; below, the jet stays fast at any distance, so members under the props cost the most.",
             sources=["cage_s14", "cage_s16"]),
        dict(text="Keep members out of each disc from a third of its radius to the tip. One that must cross runs straight over the motor, "
                  "where the blade roots do little work.", sources=["cage_s17"]),
        dict(text="Let a few soft parts take the hit, not a heavier cage: one thin carbon rod that buckles elastically takes about 1.5 J, and "
                  "the Scout hitting at 2 m/s carries about 1.4 J. No gimbal: the EPFL one cost 56 g, 15 % of take-off.",
             sources=["cage_s8", "cage_s7"]),
        dict(text="Elios 3 uses a fixed carbon cage with a soft coating on elastomer mounts, rated for 100 or more hits under 2 m/s. "
                  "Its cage weight and rod count are not published.", sources=["cage_s2", "cage_s4"]),
    ],
    table=[dict(drone="EPFL Euler-spring cage", cage="40 g", takeoff="282 g", share="14 %", how="24 thin rods that buckle and spring back"),
           dict(drone="EPFL origami cage", cage="150 g", takeoff="1034 g", share="15 %", how="16 segments of 1.5 mm carbon tube"),
           dict(drone="EPFL Gimball", cage="84 g", takeoff="385 g", share="22 %", how="carbon cage on a 56 g gimbal"),
           dict(drone="Tensegrity drone", cage="95 g", takeoff="300 g", share="32 %", how="6 carbon rods on strings, survived 7.8 m/s"),
           dict(drone="Elios 3", cage="not published", takeoff="1900 g", share="not published", how="fixed carbon cage, elastomer mounts")] + ours,
    note=("Cage share = cage over take-off weight. Ours count nodes, tubes and domes. The research found no measured test of a thin tube above "
          "versus below a small prop, so the blocked thrust on this page comes from the repo's actuator-disc model (E)."),
)
C["weight"] = dict(
    lede=("Weight and hover time now come first, the thrust the frame blocks second, crash survival third. The crush domes stay "
          "and take the crash energy, so the cage is sized for occasional hits only, with no constant load on it. Every cut below "
          "was built and run through the same tests; the survivable impact speed is what to set the speed limit under."),
    items=items,
    research=research,
    recommendation=speed_limit(),
)
json.dump(C, open(P, "w"), indent=1)
print("weight block written:", [(i["name"], i["answer"]) for i in items])
