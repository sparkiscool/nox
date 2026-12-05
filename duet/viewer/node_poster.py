"""a still picture of the page's node view (4 Dec), drawn left and grown right with the rods, from the same packed data and the
same camera direction the 3D view starts at: shown while the 3D view loads, and kept where WebGL cannot start. Plain numpy
z-buffer, orthographic, Lambert shading (no browser or GL needed).
    python3 duet/viewer/node_poster.py site/data/node_<drone>_B1.json out.jpg"""
import json, base64, sys, numpy as np
from PIL import Image

def dec(P):
    q = np.frombuffer(base64.b64decode(P["p"]), "<i2").reshape(-1, 3).astype(float)
    V = np.array(P["mn"]) + (q + 32768) * np.array(P["sp"]) / 65535
    I = np.frombuffer(base64.b64decode(P["i"]), "<u2" if P["it"] == 16 else "<u4").reshape(-1, 3).astype(int)
    return V, I

def cyl(a, b, r, n=14):
    a, b = np.array(a), np.array(b); d = b - a; L = np.linalg.norm(d); u = d / L
    t = np.cross(u, [0, 0, 1.0]); t = t if np.linalg.norm(t) > 1e-6 else np.cross(u, [1.0, 0, 0]); t /= np.linalg.norm(t); w = np.cross(u, t)
    ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = np.cos(ang)[:, None] * t + np.sin(ang)[:, None] * w
    V = np.r_[a + r * ring, b + r * ring]
    F = [[i, (i + 1) % n, n + i] for i in range(n)] + [[(i + 1) % n, n + (i + 1) % n, n + i] for i in range(n)]
    return V, np.array(F)

def render(objs, cam=(0.25, -1.0, 0.55), W=900, H=500):
    zc = np.array(cam, float); zc /= np.linalg.norm(zc); xr = np.cross([0, 0, 1.0], zc); xr /= np.linalg.norm(xr); yr = np.cross(zc, xr)
    allV = np.vstack([o[0] for o in objs]); P = allV @ np.c_[xr, yr]
    lo, hi = P.min(0), P.max(0); s = 0.9 * min(W / (hi[0] - lo[0]), H / (hi[1] - lo[1])); c = (lo + hi) / 2
    zb = np.full((H, W), -1e9); img = np.zeros((H, W, 3)); img[:] = (10, 37, 64)
    L = np.array([0.4, -0.6, 0.7]); L /= np.linalg.norm(L)
    for V, F, col in objs:
        X = (V @ xr - c[0]) * s + W / 2; Y = H / 2 - (V @ yr - c[1]) * s; Z = V @ zc
        T = V[F]; n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
        shade = 0.35 + 0.65 * np.abs(n @ L)
        for k, (i, j, m) in enumerate(F):
            xs, ys = np.array([X[i], X[j], X[m]]), np.array([Y[i], Y[j], Y[m]])
            x0, x1 = int(max(0, np.floor(xs.min()))), int(min(W - 1, np.ceil(xs.max()))); y0, y1 = int(max(0, np.floor(ys.min()))), int(min(H - 1, np.ceil(ys.max())))
            if x1 < x0 or y1 < y0: continue
            gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
            d = (ys[1] - ys[2]) * (xs[0] - xs[2]) + (xs[2] - xs[1]) * (ys[0] - ys[2])
            if abs(d) < 1e-9: continue
            a = ((ys[1] - ys[2]) * (gx - xs[2]) + (xs[2] - xs[1]) * (gy - ys[2])) / d
            b = ((ys[2] - ys[0]) * (gx - xs[2]) + (xs[0] - xs[2]) * (gy - ys[2])) / d
            g = 1 - a - b; ins = (a >= 0) & (b >= 0) & (g >= 0)
            if not ins.any(): continue
            z = a * Z[i] + b * Z[j] + g * Z[m]
            sub = zb[y0:y1 + 1, x0:x1 + 1]; upd = ins & (z > sub)
            sub[upd] = z[upd]; img[y0:y1 + 1, x0:x1 + 1][upd] = np.array(col) * shade[k]
    return Image.fromarray(img.clip(0, 255).astype(np.uint8))

def scene(path, gap=60):
    N = json.load(open(path)); objs = []
    Vd, Fd = dec(N["parts"]["drawn"]); Vg, Fg = dec(N["parts"]["grown"])
    w = max(np.ptp(Vd[:, 0]), np.ptp(Vg[:, 0]))
    offs = {"drawn": np.array([-(w / 2 + gap / 2), 0, 0]), "grown": np.array([w / 2 + gap / 2, 0, 0])}
    objs.append((Vd + offs["drawn"], Fd, (159, 180, 201))); objs.append((Vg + offs["grown"], Fg, (98, 210, 162)))
    for k in offs:
        for r in N["rods"]:
            V, F = cyl(np.array(r[:3]) + offs[k], np.array(r[3:6]) + offs[k], r[6]); objs.append((V, F, (120, 125, 135)))
    if N.get("mark"):
        V, F = cyl(np.array(N["mark"]["at"]) + offs["grown"] - [0, 0, 2.2], np.array(N["mark"]["at"]) + offs["grown"] + [0, 0, 2.2], 2.2, 10)
        objs.append((V, F, (255, 92, 138)))
    return objs

def poster(path, out, quality=78):
    from PIL import Image as _I
    im = render(scene(path))
    im.save(out, "JPEG", quality=quality, optimize=True, progressive=True)
    return out


if __name__ == "__main__":
    print(poster(sys.argv[1], sys.argv[2]))
