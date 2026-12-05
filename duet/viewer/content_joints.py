"""add the joint study (duet/joints/STUDY.md, 4 Dec) to the page: one card at the top of content.json "overnight", titled
"Stronger joints for landings (4 Dec)".

Reads only committed results: duet/joints/results.json (python3 -m duet.joints.report), the field figures and the pick pictures
in duet/joints/pics/, and the coupon pictures in duet/coupons/landing_model/pics/ (build_joints.py). The repo root is this
file's own (or NOX_ROOT), so a worktree writes its own content.json:
    python3 duet/viewer/content_joints.py
"""
import base64, json, math, os

ROOT = os.environ.get("NOX_ROOT") or os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
P = os.path.join(ROOT, "duet/viewer/content.json")
TITLE = "Stronger joints for landings (4 Dec)"
G = 9.81


def img(path, alt, w):
    fp = os.path.join(ROOT, path or "")
    if not path or not os.path.exists(fp):
        return ""
    u = "data:image/png;base64," + base64.b64encode(open(fp, "rb").read()).decode()
    return (f'<figure style="margin:4px 0"><img src="{u}" alt="{alt}" style="width:100%;max-width:{w}px;height:auto;display:block;'
            f'margin:0 auto;background:#fff;border-radius:6px"></figure>')


def mps(h):
    return math.sqrt(2 * G * h / 100.0)


def cm(h):
    return f"{h:.0f}" if h >= 10 else f"{h:.1f}"


def main():
    R = json.load(open(os.path.join(ROOT, "duet/joints/results.json")))
    C = json.load(open(P))
    rows, figs, lst = [], "", []
    for drone in ("scout", "overseer"):
        d = R.get(drone)
        if not d:
            continue
        for f in d.get("final", []):
            pk = " (pick)" if f.get("top") == 1 else " (runner-up)" if f.get("top") == 2 else ""
            rows.append([drone.capitalize(), f["label"] + pk, f"{f['dm_g']:+.1f}",
                         f"{cm(f['worst_cm'])} ({mps(f['worst_cm']):.2f} m/s){' clears 30' if f['worst_cm'] >= 30 else ''}",
                         f"{f['case']}: {f['check']} {f['where']}",
                         f"{cm(f['low'])} / {cm(f['high'])}" if f.get("low") is not None and f.get("high") is not None else "n/a",
                         f"{cm(f['rods'])}" if f.get("rods") is not None else "n/a",
                         f.get("crash") or "n/a"])
        figs += img(d.get("fig"), f"the {drone} joint field", 1000)
        for n, p in (d.get("pick_figs") or {}).items():
            figs += img(p, f"the {drone} pick {n}", 1100)
        lst += d.get("card_lines", [])
    text = R.get("card_text") or (
        "Each drone's worst landing on the picked model was set by one joint: the Scout's head boom socket at the core, the "
        "Overseer's bottom ring glued into B7. A field of rigid fixes (deeper or through sockets, sleeves, print directions, "
        "braces, member changes) was dropped on both V2 frames and scored by the height that breaks the first joint (F).")
    card = dict(
        title=TITLE, wide=True, text=text,
        headers=["Drone", "Candidate", "g (E)", "Worst landing to 30 deg, cm (F)", "Case and joint", "Low / high cm (F, screen)",
                 "Carbon check cm (F, screen)", "Crash T4 (F)"],
        rows=rows, list=lst, svg=figs,
        note=("Method, the whole field, sources and the node rollout's socket specs: duet/joints/STUDY.md. Coupons: "
              "duet/coupons/landing_model/ (build_joints.py, README). The picks are frame changes behind a flag, off until you "
              "switch them: duet/joints/frames.py PICKS."),
    )
    ov = C.get("overnight") or {"lede": "", "groups": []}
    ov["groups"] = [g for g in ov.get("groups", []) if g.get("title") != TITLE]
    ov["groups"].insert(0, card)
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("joints card:", len(rows), "rows; content.json", P)


if __name__ == "__main__":
    main()
