"""Pictures of the V2 bumpers as the page's Bumpers up close draws them, from the page's own data files (no matplotlib).

    python3 duet/viewer/bumper_preview.py            (after python3 -m duet.viewer.build)
    -> duet/viewer/domes_preview/<drone>_<ring>.png: whole, cut in half on y = 0 (the page's two views and camera), and the
       cut face straight on; the honeycomb's walls are meshed from the file's sparse loops (domecut.hex_mesh, as the page's
       hexMesh) and its lines on the cut drawn as the page's hexCut does. A small z-buffer rasteriser, 2x supersampled.
"""
import base64, json, math, os, sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import domecut as DC  # noqa: E402

DATA = os.path.join(HERE, "site", "data")
OUT = os.path.join(HERE, "domes_preview")
BG = (10, 37, 64)
CUT = {"wall": "#e9f1f8", "skin": "#8fd3ff", "solid": "#62d2a2", "infill": "#ff5c8a", "plate": "#f2b134"}
LATTICE = "#e0507c"
NAMES = {"scout": "Scout S2", "overseer": "Overseer OS1"}


def rgb(h):
    return np.array([int(h[i:i + 2], 16) for i in (1, 3, 5)], float)


def font(size):
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/dejavu/DejaVuSans.ttf"):
        if os.path.exists(p): return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def unpack(p):
    q = np.frombuffer(base64.b64decode(p["p"]), "<i2").astype(float).reshape(-1, 3)
    V = np.asarray(p["mn"]) + (q + 32768) * np.asarray(p["sp"]) / 65535
    F = np.frombuffer(base64.b64decode(p["i"]), "<u2" if p["it"] == 16 else "<u4").astype(np.int64).reshape(-1, 3)
    return V, F


def hex_cut(sp):
    """the honeycomb's lines on the cut (y = 0), as the page's hexCut: rectangles in (x, z), one a line a layer"""
    lh, q, hw, dx = sp["lh"], sp["q"], sp["w"] / 2, 0.01
    P, F = [], []
    for li, ls in enumerate(sp["L"]):
        z0, z1 = li * lh, (li + 1) * lh
        for zi, zn in enumerate(sp["zones"]):
            xs = []
            for b, z in zip(ls, sp["Z"][li]):
                if z != zi: continue
                a = np.frombuffer(base64.b64decode(b), "<i2").astype(float).reshape(-1, 2) * q
                bnext = np.roll(a, 1, 0)
                hit = (a[:, 1] > 0) != (bnext[:, 1] > 0)
                xs += (a[hit, 0] + a[hit, 1] / (a[hit, 1] - bnext[hit, 1]) * (bnext[hit, 0] - a[hit, 0])).tolist()
            xs.sort()
            for k in range(0, len(xs) - 1, 2):
                x = np.arange(xs[k], xs[k + 1] + 1e-9, dx)
                if len(x) < 1: continue
                on = DC.hex_dist(x, np.zeros_like(x), zn["D"], sp["ang"], zn["o"]) < hw
                e = np.flatnonzero(np.diff(np.r_[0, on.astype(np.int8), 0]))
                for a_, b_ in zip(e[::2], e[1::2]):
                    xa, xb = x[a_], (x[b_] if b_ < len(x) else xs[k + 1])
                    v = len(P)
                    P += [(xa, 0, z0), (xb, 0, z0), (xb, 0, z1), (xa, 0, z1)]; F += [(v, v + 1, v + 2), (v, v + 2, v + 3)]
    return np.asarray(P, float).reshape(-1, 3), np.asarray(F, np.int64).reshape(-1, 3)


def lit(base, n, eye_dir):
    """MeshStandardMaterial's lights on the page, as plain Lambert: hemisphere + key + rim + under; both sides lit"""
    n = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    n = np.where((n @ eye_dir < 0)[:, None], -n, n)
    sky, ground = rgb("#dff1ff") / 255, rgb("#0a2540") / 255
    t = (0.5 + 0.5 * n[:, 2])[:, None]
    c = (ground * (1 - t) + sky * t) * 0.8
    for d, s, col in (((0.7, -0.9, 1.3), 1.1, (1, 1, 1)), ((-1.0, 0.8, 0.35), 0.6, rgb("#8fd3ff") / 255), ((-0.2, -0.3, -1), 0.3, (1, 1, 1))):
        L = np.asarray(d, float); L /= np.linalg.norm(L)
        c = c + s * np.clip(n @ L, 0, 1)[:, None] * np.asarray(col)
    return np.clip(base / 255 * c * 0.75, 0, 1) * 255


def raster(W, H, items, proj):
    """items [(V, F, colour or None for lit, base, bias)]: z-buffered, colour per face"""
    img = np.zeros((H, W, 3)); img[:] = BG
    zb = np.full((H, W), np.inf)
    ys, xs = np.mgrid[0:H, 0:W] + 0.5
    for V, F, flat, base, bias in items:
        if not len(F): continue
        S, Z, eye_dir = proj(V)
        if flat: cols = np.tile(rgb(flat), (len(F), 1))
        else: cols = lit(rgb(base), np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), eye_dir)
        for f, c in zip(F, cols):
            p = S[f]; z = Z[f] - bias
            x0, x1 = int(max(0, np.floor(p[:, 0].min()))), int(min(W, np.ceil(p[:, 0].max()) + 1))
            y0, y1 = int(max(0, np.floor(p[:, 1].min()))), int(min(H, np.ceil(p[:, 1].max()) + 1))
            if x1 <= x0 or y1 <= y0: continue
            px, py = xs[y0:y1, x0:x1], ys[y0:y1, x0:x1]
            (ax, ay), (bx, by), (cx, cy) = p
            den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
            if abs(den) < 1e-12: continue
            w0 = ((by - cy) * (px - cx) + (cx - bx) * (py - cy)) / den
            w1 = ((cy - ay) * (px - cx) + (ax - cx) * (py - cy)) / den
            w2 = 1 - w0 - w1
            m = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
            if not m.any(): continue
            d = w0 * z[0] + w1 * z[1] + w2 * z[2]
            sub = zb[y0:y1, x0:x1]
            m &= d < sub
            sub[m] = d[m]; img[y0:y1, x0:x1][m] = c
    return img


def persp(W, H, target, dirv, dist, fov=30.0):
    dirv = np.asarray(dirv, float); dirv /= np.linalg.norm(dirv)
    eye = target + dirv * dist
    f = -dirv; r = np.cross(f, (0, 0, 1)); r /= np.linalg.norm(r); u = np.cross(r, f)
    foc = (H / 2) / math.tan(math.radians(fov / 2))

    def proj(V):
        v = V - eye
        x, y, z = v @ r, v @ u, v @ f
        return np.stack([W / 2 + x / z * foc, H / 2 - y / z * foc], 1), z, dirv
    return proj


def ortho_front(W, H, cx, cz, s):
    def proj(V):
        return np.stack([W / 2 + (V[:, 0] - cx) * s, H / 2 - (V[:, 2] - cz) * s], 1), V[:, 1], np.array([0.0, -1.0, 0.0])
    return proj


def panel(d, view, W, H):
    P = {k: unpack(v) for k, v in d["parts"].items()}
    col = d.get("col") or "#3a7bd5"
    pc = d.get("plate_col") or CUT["plate"]
    R = max(d["r"], d["top"] * 0.75); c = np.array([0.0, 0.0, d["top"] * 0.45])
    if view == "whole":
        items = [(*P["whole"], None, col, 0.0)] + ([(*P["plate"], None, pc, 0.0)] if "plate" in P else [])
        dist = R / math.sin(math.radians(15)) * 1.05
        return raster(W, H, items, persp(W, H, c, (0.8, -1, 0.85), dist))
    sp = dict(d["sparse"])
    sp["loops"] = [[np.frombuffer(base64.b64decode(b), "<i2").astype(int).tolist() for b in layer] for layer in sp["L"]]
    sp["zl"] = sp["Z"]
    lat = DC.hex_mesh(sp)
    items = [(*P["half"], None, col, 0.0), (*lat, None, LATTICE, 0.0)]
    items += [(*P[k], CUT[k], None, 0.02) for k in ("wall", "skin", "solid") if k in P]
    items.append((*hex_cut(d["sparse"]), CUT["infill"], None, 0.03))
    if "plate_half" in P: items += [(*P["plate_half"], None, pc, 0.0), (*P["plate_cut"], pc, None, 0.02)]
    if view == "cut":
        dist = R / math.sin(math.radians(15)) * 1.05
        return raster(W, H, items, persp(W, H, c, (0.3, -1, 0.42), dist))
    s = min(W / (2 * d["r"] + 4), H / (d["top"] + 4)) * 0.92
    return raster(W, H, items, ortho_front(W, H, 0.0, d["top"] / 2, s))


def picture(fn):
    d = json.load(open(fn))
    ss, W, H = 2, 520, 520
    views = [("whole", "Whole"), ("cut", "Cut in half (the page's view)"), ("face", "The cut face, straight on")]
    tiles = [Image.fromarray(panel(d, v, W * ss, H * ss).astype(np.uint8)).resize((W, H), Image.LANCZOS) for v, _ in views]
    top, bot = 70, 96
    img = Image.new("RGB", (W * 3 + 40, H + top + bot), BG)
    dr = ImageDraw.Draw(img)
    zs = d["sparse"]["zones"]
    fill = " + ".join(f"{z['rho'] * 100:.0f} % (cell {z['D']:.1f} mm)" for z in zs)
    ring = "feet" if d["g"] == "foot" else "tops"
    dr.text((16, 12), f"{NAMES.get(d['drone'], d['drone'])} {ring} ({', '.join(d['keys'])}): TPU 95A, honeycomb {fill}",
            fill=(233, 241, 248), font=font(22))
    dr.text((16, 42), "As the page draws it: a model of what the slicer lays down (E), from the print file as saved (the bed at z = 0)",
            fill=(160, 190, 215), font=font(14))
    for i, (t, (_, lab)) in enumerate(zip(tiles, views)):
        x = 10 + i * (W + 10)
        img.paste(t, (x, top))
        dr.text((x + 8, top + 8), lab, fill=(233, 241, 248), font=font(15))
    keys = [("Wall", CUT["wall"]), ("Top and bottom skin", CUT["skin"]), ("Solid (modifier)", CUT["solid"]),
            ("Honeycomb lines on the cut", CUT["infill"]), ("Honeycomb walls", LATTICE), ("TPU outside", d.get("col") or "#3a7bd5")]
    if d.get("plate"): keys.append(("PCTG plate", d.get("plate_col") or CUT["plate"]))
    x, y = 16, top + H + 14
    for lab, c in keys:
        dr.rectangle([x, y + 2, x + 16, y + 18], fill=tuple(int(v) for v in rgb(c)))
        dr.text((x + 22, y + 1), lab, fill=(233, 241, 248), font=font(14))
        x += 32 + int(dr.textlength(lab, font=font(14)))
    a = d["cut_mm2"]
    dr.text((16, y + 34), f"Cut face (mm2, E): wall {a['wall']:.0f}, skin {a['skin']:.0f}, solid {a['solid']:.0f}, honeycomb lines "
            f"{a['infill']:.0f} of {d['sparse_mm2']:.0f} sparse; {d['layers']} layers of 0.2 mm, {d['top']:.1f} mm tall, "
            f"{2 * d['r']:.1f} mm across", fill=(160, 190, 215), font=font(14))
    os.makedirs(OUT, exist_ok=True)
    out = os.path.join(OUT, os.path.basename(fn).replace("_dome_", "_").replace(".json", ".png"))
    img.save(out, optimize=True)
    return out


if __name__ == "__main__":
    fns = sorted(f for f in os.listdir(DATA) if "_dome_" in f and json.load(open(os.path.join(DATA, f))).get("law") == "hex")
    for f in fns: print(picture(os.path.join(DATA, f)))
