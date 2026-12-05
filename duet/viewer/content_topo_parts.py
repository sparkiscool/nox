"""add the card "Overseer parts through topology (5 Dec)" at the top of content.json "overnight" (its own band, build.py TOPO):
each printed part that has been through topology, drawn (grey) beside its topology result (green when taken, amber when not),
one picture, short labels in it. Spark (5 Dec): "why do i not see any parts that went though topology we have been doing that
for three days". Status and numbers: duet/overseer/NOTES.md, "Topology on every printed part (V2)".

Reads the drawn meshes from duet/overseer/meshes/ and each run's <part>_drone.stl (same pose) from duet/overseer/topo_runs/
under SRC (default the repo root; TOPO_SRC overrides it while round 2 still runs in a worktree). Writes the sheet to
duet/overseer/topo_runs/topo_parts_sheet.jpg and the card (embedded).

    python3 duet/viewer/content_topo_parts.py [repo root]
"""
import base64, json, os, sys
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

ROOT = sys.argv[1] if len(sys.argv) > 1 else os.environ.get("NOX_ROOT", os.path.abspath(os.path.join(os.path.dirname(__file__), "../..")))
SRC = os.environ.get("TOPO_SRC", ROOT)
sys.path.insert(0, ROOT)
from duet.viewer.node_poster import render                      # noqa: E402
from duet.viewer.content_node_preview import decimate           # noqa: E402

P = os.path.join(ROOT, "duet/viewer/content.json")
OUT = os.path.join(ROOT, "duet/overseer/topo_runs/topo_parts_sheet.jpg")
TITLE = "Overseer parts through topology (5 Dec)"
GREY, GREEN, AMBER = (159, 180, 201), (98, 210, 162), (236, 172, 72)
# part, drawn mesh, run (its <part>_drone.stl), taken, label (short: Spark 5 Dec, no data on the page)
PARTS = [   # pass5 (5 Dec, GitHub runs 47503141998 and round 6a 47512940859, the requirement): duet/overseer/topo/pass5/picks.json, NOTES "pass5 results"
    ("Pack rear stop", "pack_rear_stop", "rearstop/pass5", True, "taken: passes, same grams"),
    ("Motor plate (x4)", "motor_plate", "plate1/pass5", True, "taken: passes, 0.7 g lighter"),
    ("Motor pod 2 (and 3)", "motor_pod_2", "pod2/pass5_g70", True, "taken: passes, 1.2 g heavier"),
    ("Node B3", "node_b3", "B3/rq_full26_q60", True, "taken: 1.1 g lighter, passes the requirement"),
    ("Motor pod 1 (and 4)", "motor_pod_1", "pod1/pass5_g100h12", True, "taken: passes, 3.1 g heavier"),   # round 6a (47512940859)
    ("Node CMB", "node_cmb", "CMB/pass5_g100h12", True, "taken: passes, same grams"),                    # round 6a
    ("Node RC", "node_rc", "RC/pass5_g130", False, "not taken: loose bits, weak to a push"),
    ("Pack carrier", "pack_carrier", "carrier/pass5_g130", False, "not taken: loose bits, weak landing"),
    ("Core (front piece)", "core", "coreA/pass5_g130", False, "not taken: weak in a tilted landing"),
    ("Head mount", "head_mount", "head/pass2_g60", False, "not taken: new runs stopped early"),
]
TW, TH, HEAD, GAP, COLS = 560, 300, 58, 14, 2
BG = (10, 37, 64)


def font(sz, bold=False):
    f = "/usr/share/fonts/truetype/dejavu/DejaVuSans" + ("-Bold" if bold else "") + ".ttf"
    return ImageFont.truetype(f, sz) if os.path.exists(f) else ImageFont.load_default()


def mesh(path, target=2600):
    m = trimesh.load(path, force="mesh")
    return decimate(np.asarray(m.vertices, float), np.asarray(m.faces, int), target)


def drawn_pose(drawn):
    """the assembly pose of the first row using meshes/<drawn>.stl (the motor plate's mesh is in its own frame, posed four times;
    a run's <part>_drone.stl is in the drone's frame), else None"""
    A = json.load(open(os.path.join(ROOT, "duet/overseer/overseer_duet.assembly.json")))
    for r in A["parts"]:
        if (r.get("mesh") or "").endswith("/" + drawn + ".stl"):
            return np.asarray(r["pose"], float) if r.get("pose") else None
    return None


def tile(name, drawn, run, taken, label):
    part = run.split("/")[0]
    Vd, Fd = mesh(os.path.join(ROOT, "duet/overseer/meshes", drawn + ".stl"))
    Pd = drawn_pose(drawn)
    if Pd is not None:
        Vd = Vd @ Pd[:3, :3].T + Pd[:3, 3]
    Vt, Ft = mesh(os.path.join(SRC, "duet/overseer/topo_runs", run, part + "_drone.stl"))
    c = (Vd.min(0) + Vd.max(0)) / 2
    Vd, Vt = Vd - c, Vt - c                                     # same pose: one shift keeps them registered
    w = max(np.ptp(Vd[:, 0]), np.ptp(Vt[:, 0])) * 1.18
    im = render([(Vd - [w / 2, 0, 0], Fd, GREY), (Vt + [w / 2, 0, 0], Ft, GREEN if taken else AMBER)], W=TW, H=TH)
    t = Image.new("RGB", (TW, TH + HEAD), BG)
    t.paste(im, (0, HEAD))
    d = ImageDraw.Draw(t)
    d.text((12, 6), name, fill=(235, 241, 247), font=font(22, True))
    d.text((12, 33), label, fill=GREEN if taken else AMBER, font=font(18))
    d.text((TW // 4 - 22, TH + HEAD - 26), "drawn", fill=GREY, font=font(16))
    d.text((3 * TW // 4 - 36, TH + HEAD - 26), "topology", fill=GREEN if taken else AMBER, font=font(16))
    return t


def sheet():
    tiles = [tile(*p) for p in PARTS]
    rows = (len(tiles) + COLS - 1) // COLS
    W, H = COLS * TW + (COLS + 1) * GAP, rows * (TH + HEAD) + (rows + 1) * GAP
    S = Image.new("RGB", (W, H), (6, 24, 43))
    for i, t in enumerate(tiles):
        S.paste(t, (GAP + (i % COLS) * (TW + GAP), GAP + (i // COLS) * (TH + HEAD + GAP)))
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    S.save(OUT, "JPEG", quality=80, optimize=True, progressive=True)
    return OUT


def main():
    sheet()
    u = "data:image/jpeg;base64," + base64.b64encode(open(OUT, "rb").read()).decode()
    pic = (f'<figure style="margin:4px 0"><img src="{u}" alt="each Overseer part drawn beside its topology result: green taken, '
           f'amber not taken yet" style="width:100%;max-width:1150px;height:auto;display:block;margin:0 auto;border-radius:6px">'
           f'<figcaption>Green: taken. Amber: not taken yet.</figcaption></figure>')
    C = json.load(open(P))
    ov = C.setdefault("overnight", dict(lede="", groups=[]))
    ov["groups"] = [g for g in ov.get("groups", []) if g.get("title") != TITLE]
    ov["groups"].insert(0, dict(title=TITLE, wide=True, svg=pic))
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("topology parts card written:", os.path.getsize(OUT) // 1024, "kB")


if __name__ == "__main__":
    main()
