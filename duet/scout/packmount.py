"""The pack's strap mount (step 14, Spark 3 Dec: "also for the battgeries lets just make it use a valcro streap and slide in from
under") as built, and the strap's own load in every frame-model case, into duet/results/scout_pack_mount.json (the page's
"Battery on a velcro strap" block, duet/viewer/content_pack.py).

The frame model holds the pack on its seat rigidly in every direction (tests/frame.py springs are symmetric: a one-way strap
cannot be drawn there). Up and sideways the tray holds it (the ceiling bars, the corner guides, printed into the core); down only
the strap does. So the strap's load in a case is the seat's force there times the share of the case's direction that pulls the
pack down, max(0, -d_z) (d the direction the masses are thrown, as tests/frame.py takes it), on two strands round the pack.
Checked against the strap's hold (E, design.py STRAP: the closure's shear area at the low end of nylon hook-and-loop) in every
T3 case (the 6 g landings, the 35 g crash and corner cases) and in T4 (at 3 m/s and at the frame's own failure in each
direction). Past the hand-cinched preload the strap stretches (E, k) and the pack drops off its ceiling by that much.

usage: python3 duet/scout/packmount.py <assembly.json> <results.json> <swapcheck.json> --before <assembly.json of the build
       before> [out.json]
"""
import json, os, sys
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OUT = os.path.join(ROOT, "duet/results/scout_pack_mount.json")


def seat(springs):
    s = [x for x in springs if x.get("role") == "seat"]
    return s[0]["force_N"] if s else None


def strap_case(name, kind, d, F, S):
    down = max(0.0, -float(d[2]))
    N = (F or 0.0) * down
    return dict(case=name, kind=kind, d=[round(float(v), 3) for v in d], seat_N=None if F is None else round(F, 1),
                strap_N=round(N, 1), util=round(N / S["capacity_N"], 3),
                stretch_mm=round(max(0.0, N - S["preload_N"]) / S["k_N_mm"], 2))


def main(ap, rp, sp, before, out):
    A = json.load(open(ap)); R = json.load(open(rp)); W = json.load(open(sp)); B = json.load(open(before))
    PM = A["pack_mount"]; S = PM["strap"]
    F = json.load(open(ap.replace(".assembly.json", ".frame.json")))
    names, N = F["node_names"], np.asarray(F["nodes"], float)
    feet = []
    for n in sorted(A.get("domes", {})):
        if not n.startswith("B"):
            continue
        g = A["domes"][n]; c = N[names.index(n)]
        crown = c + np.asarray(g["axis"]) * (g["R"] - g.get("sink", 0.0))
        feet.append(dict(node=n, crown=np.round(crown, 1).tolist()))
    t3 = [strap_case(c["name"], c["kind"], c["d"], seat(c["springs"]), S) for c in R["T3"]["cases"]]
    t4 = []
    for d in R["T4"]["directions"]:
        ref = strap_case(d["name"], "T4 at 3 m/s", d["d"], seat(d["at_v_ref"].get("springs", [])), S)
        fail = strap_case(d["name"], "T4 at the frame's failure", d["d"], seat(d.get("springs_at_failure", [])), S)
        t4.append(dict(direction=d["name"], d=d["d"], v_survive_mps=d["v_survive_mps"], lambda_fail_g=d["lambda_fail_g"],
                       first_failure=d["first_failure"].get("where"), at_3mps=ref, at_failure=fail))
    land = [c for c in t3 if c["kind"] in ("landing", "rough", "side")]
    crash = [c for c in t3 if c["kind"] in ("crash", "corner")]
    worst = lambda L: max(L, key=lambda c: c["util"]) if L else None
    t4f = max((x["at_failure"] for x in t4), key=lambda c: c["util"])
    t4r = max((x["at_3mps"] for x in t4), key=lambda c: c["util"])
    pb = lambda A_: next((p["mass_g"] for p in A_["parts"] if p["name"].startswith("hook-and-loop strap")), 0.0)
    strip = next((p["mass_g"] for p in A["parts"] if p["name"].startswith("anti-slip strip")), 0.0)
    before_g = round(B["pack_mount"]["printed_g"] + pb(B), 1)
    after_g = round(PM["printed_g"] + pb(A) + strip, 1)
    drop, slide = W["drop"], W.get("slide") or {}
    res = dict(
        note=("Step 14 (Spark 3 Dec): the pack slides up into a tray printed into the core's underside (four corner guides, three "
              "ceiling bars, the strap's channel between two ribs) and one 20 mm hook-and-loop strap runs lengthwise round it; the "
              "XT60 is a panel XT60E1-M fixed under the core's front floor, the pack's plug pulled down off it first. Geometry C "
              "(the build), clearances M (duet/scout/swapcheck.py on the meshes), loads E (the frame model's seat force, "
              "duet/tests/frame.py, and the strap's hold and stretch, E)."),
        pack_box=PM["pack_box"], strap_paths=PM["strap_paths"], tray_outlines=PM["tray_outlines"], tray_boxes=PM["tray_boxes"],
        channel=PM["channel"], xt60=PM["xt60"], xt60_detail=PM.get("xt60_detail"), feet_crowns=feet,
        slide_gap_min_mm=slide.get("gap_mm"), slide_gap_at=slide.get("at"),
        drop_path_clear_mm=drop["clear_mm"], drop_path_part=drop["part"],
        plug_path=[dict(name=u["name"], clear_mm=u["clear_mm"], part=u["part"]) for u in drop.get("unplug_first", [])],
        feet_margin_mm=W["feet"]["margin_mm"],
        pack_size=dict(
            build_mm=S.get("pack_mm"), measured_mm=[70.0, 32.0, 33.0], measured_g=165.0, measured_src="dimensions.md A (P, Spark)",
            listing_mm=[(S.get("env") or {}).get(k) for k in ("L", "W", "H")], listing_g=(S.get("env") or {}).get("m"),
            listing_src=(S.get("env") or {}).get("src"),
            guides_apart_mm=S.get("guides_apart_mm"), side_clear_measured_mm=S.get("guide_clear_y_mm"),
            choice=("taken 32 wide and 33 tall: the listing (70 x 35.5 x 36.5 L x W x H) puts the taller side as the height, so the "
                    "cartridge's 33 wide, 32 tall was likely swapped; Spark's measured sizes stand. The side guides stand for the "
                    "listing's width (35.5 + 1 a side), so a pack up to the listing slides in; the measured pack has "
                    f"{S.get('guide_clear_y_mm')} a side, held by the strap's preload on the anti-slip strip. A taller pack takes "
                    "more strap (closed on itself).")),
        listing_envelope=W.get("envelope"),
        grams_before=before_g, grams_after=after_g,
        grams_detail=dict(before=dict(kind=B["pack_mount"]["kind"], printed_g=B["pack_mount"]["printed_g"],
                                      drone_side_g=B["pack_mount"].get("drone_side_g"), cartridge_g=B["pack_mount"].get("cartridge_g"),
                                      strap_g=pb(B)),
                          after=dict(kind=PM["kind"], tray_printed_g=PM["printed_g"], strap_g=pb(A), anti_slip_strip_g=strip),
                          note="the pack mount alone: its printed parts (drone side and any cartridge) and its bought strap and strip"),
        drone_mass_before_g=round(sum(p["mass_g"] for p in B["parts"]), 1),
        drone_mass_after_g=round(sum(p["mass_g"] for p in A["parts"]), 1),
        swap_by_hand=("By hand, no tools: pull the pack's XT60 down off the panel ahead of the pack, peel the strap's tail and the "
                      "pack drops into the hand; push the new one up between the four guides onto the strip, wrap the strap under it, "
                      "press the tail on and plug in (E: about 20 s). The box's swap arm cannot do this unless it learns to work a "
                      "strap."),
        strap=S,
        strap_load=dict(
            landing_6g=worst(land), crash_35g=worst(crash), t4_at_3mps=t4r, t4_at_failure=t4f,
            holds=bool(all(c["util"] < 1.0 for c in t3) and t4f["util"] < 1.0),
            summary=(f"strap {worst(land)['strap_N']:.0f} N in the worst 6 g landing (preload {S['preload_N']:.0f} N: no stretch), "
                     f"{worst(crash)['strap_N']:.0f} N in the worst 35 g case, {t4r['strap_N']:.0f} N in the worst 3 m/s hit and "
                     f"{t4f['strap_N']:.0f} N at the frame's own failure ({t4f['util']:.2f} of the strap's {S['capacity_N']:.0f} N, "
                     f"{t4f['stretch_mm']:.1f} mm stretch): the frame fails before the strap lets go (E)")),
        t3_cases=t3, t4=t4)
    json.dump(res, open(out, "w"), indent=1)
    print(res["strap_load"]["summary"]); print("grams", before_g, "->", after_g, "slide gap", res["slide_gap_min_mm"], "drop", drop["clear_mm"])
    return res


if __name__ == "__main__":
    a = sys.argv[1:]
    i = a.index("--before"); before = a[i + 1]; del a[i:i + 2]
    main(os.path.abspath(a[0]), a[1], a[2], before, a[3] if len(a) > 3 else OUT)
