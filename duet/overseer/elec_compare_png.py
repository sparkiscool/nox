"""A picture of the Overseer's electronics, V1 (Spark's noxen Overseer, as the page draws it) beside V2 (V1's models on V2's mounts,
elec_v1_models.py), each part in its page colour, the same view and scale: the Pi and its cooler close up, and the whole electronics
set. Flat shading, painter's order (no matplotlib).

  python3 duet/overseer/elec_compare_png.py [v2 assembly] -> duet/overseer/previews_elec/elec_v1_v2.png, pi_v1_v2.png
"""
import os, sys, json
import numpy as np
import trimesh
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
NOXEN = "/home/claude/sparkiscool/noxen"
OUT = os.path.join(HERE, "previews_elec")
V1_NAMES = {"Pi 5 + Active Cooler": "Pi 5 + Active Cooler", "Pi 5 Active Cooler (fins and fan)": "Pi 5 Active Cooler (fins and fan)",
            "FC stack (MicoAir743-Lite on 55A 4-in-1)": "FC stack", "ESC cap": "ESC cap", "UBEC 5 V": "UBEC 5 V", "buck 12 V": "buck 12 V",
            "RX XR2": "RX XR2", "flow MTF-02P": "flow MTF-02P"}
V2_NAMES = ("Pi 5 + Active Cooler", "Pi 5 Active Cooler (fins and fan)", "power board", "FC MicoAir743-Lite", "ESC cap", "UBEC 5 V",
            "buck 12 V", "RX XR2", "flow MTF-02P", "light switch")
PI = ("Pi 5 + Active Cooler", "Pi 5 Active Cooler (fins and fan)")


def load(path, names, base):
    A = json.load(open(path)); out = []
    for r in A["parts"]:
        if r["name"] not in names or not r.get("mesh"):
            continue
        p = r["mesh"] if os.path.isabs(r["mesh"]) else os.path.join(base, r["mesh"])
        if not os.path.exists(p) and os.path.exists(os.path.join(ROOT, r["mesh"])): p = os.path.join(ROOT, r["mesh"])  # repo-relative
        t = trimesh.load(p, force="mesh")
        pose = r.get("pose")
        if isinstance(pose, dict):
            t.apply_translation(pose.get("t", [0, 0, 0]))
        elif pose is not None:
            t.apply_transform(np.asarray(pose, float))
        out.append((r["name"], t, r.get("color") or "#1c1c1c"))
    return out


def rgb(c):
    c = c.lstrip("#"); return np.array([int(c[i:i + 2], 16) for i in (0, 2, 4)], float)


def draw(scenes, view, px, title, path, labels):
    d = np.asarray(view, float); d /= np.linalg.norm(d)
    r = np.cross([0, 0, 1.0], d); r /= np.linalg.norm(r); u = np.cross(d, r)
    L = np.array([0.4, -0.3, 0.86]); L /= np.linalg.norm(L)
    # one scale for both: the larger extent
    ext, cs = 0.0, []
    for parts in scenes:
        V = np.vstack([t.vertices for _, t, _ in parts]); c = V.mean(0); cs.append(c)
        a, b = (V - c) @ r, (V - c) @ u; ext = max(ext, np.ptp(a), np.ptp(b))
    s = (px - 40) / ext
    W = px * len(scenes); H = px + 34
    img = Image.new("RGB", (W, H), (246, 246, 243)); g = ImageDraw.Draw(img)
    for k, parts in enumerate(scenes):
        tris, cols, depth = [], [], []
        for _, t, col in parts:
            T = t.vertices[t.faces]; n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
            nn = np.linalg.norm(n, axis=1); ok = nn > 1e-12; n = n[ok] / nn[ok, None]; T = T[ok]
            vis = n @ d > 0
            T, n = T[vis], n[vis]
            shade = 0.35 + 0.65 * np.clip(n @ L, 0, 1)
            base = rgb(col); base = np.where(base < 40, base + 46, base)     # the page lifts near-black parts the same way
            cols.append((base[None, :] * shade[:, None]).clip(0, 255)); tris.append(T); depth.append(T.mean(1) @ d)
        T = np.concatenate(tris); C = np.concatenate(cols); Z = np.concatenate(depth)
        o = np.argsort(Z)
        P = T - cs[k]
        X = px * k + px / 2 + (P @ r) * s; Y = 24 + px / 2 - (P @ u) * s
        for i in o:
            g.polygon([(X[i, j], Y[i, j]) for j in range(3)], fill=tuple(int(v) for v in C[i]))
        g.text((px * k + 8, 6), labels[k], fill=(20, 20, 20))
    g.text((8, H - 14), title, fill=(90, 90, 90))
    os.makedirs(os.path.dirname(path), exist_ok=True); img.save(path)
    return path


def main():
    v2 = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "overseer_duet.assembly.json")
    a = load(os.path.join(NOXEN, "systems/overseer.assembly.json"), set(V1_NAMES), NOXEN)
    b = load(v2, set(V2_NAMES), os.path.dirname(v2))
    view = (0.9, -1.1, 0.8)
    print(draw([[x for x in a if x[0] in PI], [x for x in b if x[0] in PI]], view, 520, "Pi 5 + Active Cooler: V1's model, V2 turned 180 "
               "deg (ports forward) on V2's posts; same view and scale", os.path.join(OUT, "pi_v1_v2.png"), ["V1", "V2"]))
    print(draw([a, b], view, 620, "electronics: V1 (Spark's Overseer) and V2 (V1's models on V2's mounts); same view and scale",
               os.path.join(OUT, "elec_v1_v2.png"), ["V1", "V2"]))


if __name__ == "__main__":
    main()
