"""Pictures of a whole assembly (the Duet Scout or Overseer manifest), every part in its own colour (the manifest's `color`, else by
material), flat-shaded in painter's order as render_png does, from a few views. The props are drawn as thin discs.

    python3 duet/viewer/assembly_png.py <assembly.json> <out_dir> [--px 900] [--prefix scout]
    -> <out_dir>/<prefix>_iso.png, _side.png, _front.png, _top.png, _below.png
"""
import argparse, json, os, sys
import numpy as np
import trimesh
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "tests"))
import mesh_common as mc                                             # noqa: E402

MAT = dict(pctg=(232, 228, 218), pctg_cf=(70, 70, 74), petg=(225, 225, 225), tpu=(240, 140, 60), tpu_foam=(240, 140, 60),
           carbon=(30, 30, 32), epoxy=(120, 100, 60), bought=(70, 150, 110))
VIEWS = dict(iso=(1.0, -1.3, 0.9), side=(0.0, -1.0, 0.0), front=(1.0, 0.0, 0.0), top=(0.0, 0.0, 1.0), below=(0.6, -0.8, -0.9))


def _hex(c):
    c = c.lstrip("#"); return tuple(int(c[i:i + 2], 16) for i in (0, 2, 4))


def _basis(view):
    d = np.asarray(view, float); d /= np.linalg.norm(d)
    up = np.array([0.0, 0.0, 1.0]) if abs(d[2]) < 0.99 else np.array([1.0, 0.0, 0.0])
    r = np.cross(up, d); r /= np.linalg.norm(r)
    return d, r, np.cross(d, r)


def load(asm_path):
    A, _ = mc.load_manifest(asm_path)
    out = []
    for p in A["parts"]:
        try:
            m = mc.load_mesh(p, posed=True)
        except Exception:                                            # noqa: BLE001  (a part with no shape)
            continue
        if m is None or not len(m.faces):
            continue
        col = _hex(p["color"]) if p.get("color") else MAT.get(str(p.get("material", "")).lower(), (150, 150, 150))
        out.append((m, col))
    for pr in A.get("props") or ():                                  # the prop discs
        c = np.asarray(pr.get("centre") or pr.get("center"), float); r = float(pr.get("r_mm") or pr.get("radius_mm") or 63.5)
        disc = trimesh.creation.cylinder(radius=r, height=0.6, sections=72); disc.apply_translation(c)
        out.append((disc, (150, 190, 230)))
    return A, out


def render(parts, view, px=900, bg=(255, 255, 255, 255)):
    d, r, u = _basis(view)
    allv = np.vstack([m.vertices for m, _ in parts]); ctr = (allv.min(0) + allv.max(0)) / 2
    a_all, b_all = (allv - ctr) @ r, (allv - ctr) @ u
    ss = 2; W = px * ss
    s = 0.92 * px / max(np.ptp(a_all), np.ptp(b_all)) * ss
    lit = np.array([0.35, -0.45, 0.82]); lit /= np.linalg.norm(lit)
    polys = []
    for m, col in parts:
        P = m.vertices - ctr
        X = W / 2 + (P @ r) * s; Y = W / 2 - (P @ u) * s; Z = P @ d
        n = m.face_normals; F = m.faces
        sh = 0.40 + 0.60 * np.clip(np.abs(n @ lit), 0, 1)
        for i in range(len(F)):
            f = F[i]
            polys.append((Z[f].mean(), [(X[f[0]], Y[f[0]]), (X[f[1]], Y[f[1]]), (X[f[2]], Y[f[2]])],
                          tuple(int(min(255, k * sh[i])) for k in col) + (255,)))
    polys.sort(key=lambda t: t[0])
    img = Image.new("RGBA", (W, W), bg); dr = ImageDraw.Draw(img)
    for _, pts, c in polys:
        dr.polygon(pts, fill=c, outline=c)
    return img.resize((px, px), Image.LANCZOS)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("assembly"); ap.add_argument("out"); ap.add_argument("--px", type=int, default=900)
    ap.add_argument("--prefix", default="scout"); ap.add_argument("--views", default=",".join(VIEWS))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    A, parts = load(a.assembly)
    for v in a.views.split(","):
        p = os.path.join(a.out, f"{a.prefix}_{v}.png")
        render(parts, VIEWS[v], a.px).convert("RGB").save(p, optimize=True)
        print(p)


if __name__ == "__main__":
    main()
