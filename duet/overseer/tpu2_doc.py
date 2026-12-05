"""TPU_V2.md's result sections from the field file (duet/results/overseer_v2_tpu_field.json), the finalists, the build results and
the stance: the @@ markers in duet/overseer/TPU_V2.md are replaced once (run after tpu2_field.py collect and tpu2_build.py)."""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
DOC = os.path.join(HERE, "TPU_V2.md")
FIELD = os.path.join(ROOT, "duet", "results", "overseer_v2_tpu_field.json")
PRINT = os.path.join(HERE, "print_tpu2", "results.json")
COUP = os.path.join(ROOT, "duet", "bumpers", "print_v3", "results.json")
NOTES = os.path.join(ROOT, "duet", "results", "tpu2", "notes.json")   # the words: why, lessons, funnel, hook, open
TOPPED_G = 2353.9                    # V2 as drawn before the top ring went bare (M, overseer_duet.assembly.json at b5c5715f)
BARE_G = 2283.1                      # V2 with the top ring bare, today's feet (M, design.main, 5 Dec)


def f1(x):
    return "" if x is None else f"{x:.1f}"


def fin(J, cid):
    f = J["finals"].get(cid) or {}
    s = (f.get("run_v2") or {}).get("summary") or {}
    w = {x["dir"]: x["v_safe"] for x in f.get("walls", [])}
    return dict(worst=s.get("worst_cm"), case=s.get("worst_case"), fail=s.get("worst_fail"),
                bounce=(f.get("rebound") or {}).get("bounce_cm"), walls=w)


def vs(r):
    """the skid's safe speed (m/s, F) or a dash where it was not run"""
    v = r.get("v_skid")
    return "not run" if v is None else f"{v:.2f} m/s"


def short_case(c):
    c = c or ""
    for k, v in (("tilt20", "20 deg tilt"), ("tilt30", "30 deg tilt"), ("one foot XB1", "one side foot"),
                 ("one foot XB2", "one rear corner foot"), ("flat", "flat")):
        if c.startswith(k):
            return v
    return c[:24]


def main():
    J = json.load(open(FIELD))
    N = json.load(open(NOTES)) if os.path.exists(NOTES) else {}
    rows = {r["id"]: r for r in J["rows"]}
    pk, base = J["pick"], J["baseline"]
    ru = J["runners_up"]
    P = json.load(open(PRINT)) if os.path.exists(PRINT) else {}
    C = json.load(open(COUP)) if os.path.exists(COUP) else {}
    st = P.get("stance", {})
    fp, fb = fin(J, pk["id"]), fin(J, "F00")
    dg = pk["mass_g"] - base["mass_g"]
    s = open(DOC).read()

    # 1. the answer
    dur = rows[pk["id"]]["durability"]
    ans = [f"**The pick: {pk['id']}, {pk['label']}** (TPU 95A honeycomb columns on today's faces, plates and screws; the top ring "
           f"bare). " + N.get("why", ""),
           "",
           "| | Today's feet | The pick |",
           "|---|---|---|",
           f"| Safe landing height, screen (F) | {f1(base['h_land'])} cm ({short_case(base['worst_case'])}) | "
           f"{f1(pk['h_land'])} cm ({short_case(pk['worst_case'])}) |"]
    if fp["worst"] is not None and fb["worst"] is not None:
        ans.append(f"| Safe landing height, full model with the eight 30 deg tilts (F) | {f1(fb['worst'])} cm | {f1(fp['worst'])} cm "
                   f"({'the velcro pack strap' if 'velcro' in str(fp['fail'] or '') else short_case(fp['case'])}) |")
        rp, rb = pk.get("final_read") or {}, base.get("final_read") or {}
        if rp.get("h_feet") is not None:
            ans.append(f"| The feet's own limit, full model (joints, F) | {f1(rb.get('h_feet'))} cm | {f1(rp['h_feet'])} cm"
                       f"{' (every case resolved)' if rp.get('resolved') else ''} |")
    ans += [f"| Flat landing (F) | {f1(base['h_flat'])} cm | {f1(pk['h_flat'])} cm |",
            f"| Side hit, safe speed (F) | {base['v_side']:.2f} m/s | {pk['v_side']:.2f} m/s |",
            f"| Skid onto one foot, safe speed (F) | {vs(base)} | {vs(pk)} |"]
    if fp["bounce"] is not None and fb["bounce"] is not None:
        ans.append(f"| Bounce from 30 cm (F) | {f1(fb['bounce'])} cm | {f1(fp['bounce'])} cm |")
    ans += [f"| Whole drone (F model; drawn {BARE_G:.1f} g with today's feet, M) | {base['mass_g']:.1f} g | {pk['mass_g']:.1f} g "
            f"({dg:+.1f}) |",
            f"| Durability (E) | | {dur['cls']}: {dur['landings']} landings, {dur['year_loss_pct']:.0f} % a year, {dur['verdict']} |"]
    if st:
        ans.append(f"| Ride height (C) | | {st['rise_mm']:+.1f} mm |")
    ans += ["", f"Against V2 as drawn with its top domes ({TOPPED_G:.1f} g, M): the top ring bare saves {TOPPED_G - BARE_G:.1f} g (M: "
            "eight domes with their PCTG plates, 16 M3 x 12 and 16 Ruthex M3 inserts, 50.6 g; the eight T nodes without seats, 21.1 g; "
            f"the rods 0.9 g longer), and the pick's feet add {dg:+.1f} g (E), so the drone ends {TOPPED_G - BARE_G - dg:.1f} g lighter.",
            "", "**Runners-up.**"]
    for r in ru:
        fr = fin(J, r["id"])
        rd = r.get("final_read") or {}
        full = ""
        if fr["worst"] is not None:
            full = f"; full model {f1(fr['worst'])} cm, the feet's own {f1(rd.get('h_feet'))} cm"
            if not rd.get("resolved"):
                full += f" with {len(rd.get('unresolved', []))} failing cases left unladdered"
        ans.append(f"- {r['id']}, {r['label']}: screen {f1(r['h_land'])} cm ({short_case(r['worst_case'])}), flat {f1(r['h_flat'])}, "
                   f"{r['mass_g']:.1f} g, life {r['life']}{full}. " + (N.get("ru_why") or {}).get(r["id"], ""))
    s = s.replace("@@ANSWER@@", "\n".join(ans), 1)

    # 4. the field
    fl = ["## 4. The field (bare top ring, F; grams E)", "",
          "Every option on the same drone, safe landing height first (the lowest of the five landings), its governing landing, the "
          "flat landing, the side hit's safe speed, grams of the whole drone, the life class, and the score (cm per kg). A grey row "
          "in the picture fails durability or a gate. The first screen ran on V2 with its top domes (`duet/results/tpu2/screen_topped/`,"
          " 11 options, today's foot 30.1 cm there); the bare top ring changes the order (R11, a stop in every foot, led there at "
          "71.0 cm and lands 45.1 bare), so every number here is the bare drone's. A c after a landing height: every case was dropped at that "
          "height (the refined, confirmed rows); the others carry the screen's estimate.", "",
          "| Id | Family | Option | Landing cm | Governs | Flat cm | Side m/s | Skid m/s | g | Life | Score |",
          "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in sorted(J["rows"], key=lambda r: -r["score"]):
        d = r["durability"]
        fl.append(f"| {r['id']} | {r['family']} | {r['label']} | {f1(r['h_land'])}{' c' if r.get('confirmed') else ''} | "
                  f"{short_case(r['worst_case'])} | "
                  f"{f1(r['h_flat'])} | {r['v_side']:.2f} | {vs(r['rules'])} | {r['mass_g']:.1f} | {d['cls']}{'' if d['verdict'] == 'pass' else ' (fail)'}"
                  f" | {r['score']:.1f} |")
    fl += ["", "**What the field says (F).**"] + [f"- {x}" for x in N.get("lessons", [])]
    s = s.replace("@@FIELD@@", "\n".join(fl), 1)

    # 5. what the pick changes
    ch = ["## 5. What the pick changes", ""]
    for nm, x in (P.get("parts") or {}).items():
        files = ", ".join(f"`{os.path.relpath(f['file'], ROOT) if os.path.isabs(f['file']) else f['file']}`" for f in x["files"])
        mi = x.get("mirror") or {}
        mtx = ("" if not mi else f"; its mirror {'is the same body' if mi.get('self_mirror') else '`' + str(mi.get('file')) + '`'}, "
               f"solid check {mi.get('gate')}")
        ch.append(f"- **{nm.replace('_', ' ')}** on {', '.join(x.get('nodes', []))}: {files} (solid check "
                  f"{'PASS' if all(f['gate'] == 'PASS' for f in x['files']) else 'FAIL'}{mtx}); {x.get('part_g_E', '')} g "
                  "with its plate and screws (E).")
    if st:
        t, p = st["today"], st["pick"]
        ch += ["", f"**Stance (C, the drawn V2, columns stretched along their axes).** The crowns stand {st['rise_mm']:.1f} mm lower, so "
               f"the drone rides {st['rise_mm']:.1f} mm higher: the gap under the lowest middle part ({p['lowest_middle']}) "
               f"{t['gap_under_middle_mm']:.1f} to {p['gap_under_middle_mm']:.1f} mm, the CG over the ground {t['cg_over_ground_mm']:.1f}"
               f" to {p['cg_over_ground_mm']:.1f} mm, the tip-over angle {t['tip_deg']:.1f} to {p['tip_deg']:.1f} deg."]
    ch += ["", N.get("funnel", "")]
    ch += ["", "**In V2.** `v2.py` takes the pick's foot with `TPU2=pick` (its one hook line on RINGS, `tpu2.hook`): the drawn column, "
           "its law and grams. " + N.get("hook_note", "")]
    co = C.get("coupons") or []
    if co:
        ch += ["", "## 6. Drop coupons before the set", "",
               "`duet/bumpers/print_v3/` (README: the print order, pre-crush, the rig, the expected crush per drop height and the "
               "decision). Each foot is dropped on with a 1.0 kg striker from 5 to 50 cm next to today's foot as the control; the "
               "set in `duet/overseer/print_tpu2/` is printed only when the pick's coupons crush where their laws say (E).", ""]
        for e in co:
            ok = all(f["gate"] == "PASS" for f in e["files"])
            ch.append(f"- {e['kind']} {e['id']}, {e['role'].replace('_', ' ')} ({', '.join(e['nodes'])}): "
                      f"`{os.path.basename(e['files'][0]['file'])}` and {len(e['files']) - 1} "
                      f"modifier{'' if len(e['files']) == 2 else 's'}, solid check "
                      f"{'PASS' if ok else 'FAIL'}, {e['tpu_g_E']} g TPU (E).")
    s = s.replace("@@CHANGES@@", "\n".join(ch), 1)

    # 8. the soft mount
    so = ["## 8. The soft core mount (the alternative, not picked)", "",
          "The TPU soft core mount (`duet/tests/soft_mount_field.py` forms: the core on TPU flexures or sleeves) was tested alone with "
          "today's feet. It is not picked: it puts TPU outside the feet, skids, strips and bumpers (Spark's rule) and it moves the "
          "sensor mounts under the 100 Hz rule. It stays here as the alternative.", "",
          "| Id | Form | Landing cm | Flat cm | Side m/s | Added g | Sensors at 100 Hz | Life |", "|---|---|---|---|---|---|---|---|"]
    for r in sorted([r for r in J["rows"] if r["family"] == "soft mount"], key=lambda r: r["id"]):
        iso = (r.get("info") or {}).get("iso") or {}
        so.append(f"| {r['id']} | {r['label']} | {f1(r['h_land'])} | {f1(r['h_flat'])} | {r['v_side']:.2f} | "
                  f"{iso.get('added_g', '')} | {'yes' if r['rules'].get('sensors_ok') else 'no'} | "
                  f"{r['durability']['cls']}, {r['durability']['year_loss_pct']:.0f} % a year, {r['durability']['verdict']} |")
    s = s.replace("@@SOFT@@", "\n".join(so), 1)

    # 9. open
    op = ["## 9. Open questions and what is not verified", ""] + [f"- {x}" for x in N.get("open", [])]
    s = s.replace("@@OPEN@@", "\n".join(op), 1)
    open(DOC, "w").write(s)
    print("written", DOC)


if __name__ == "__main__":
    main()
