"""Overseer camera layouts compared on coverage (E): 400 000 random directions, a direction is seen when it falls inside any
camera's frame (DECXIN 2633V2, 89 x 73 deg landscape, dimensions.md). Horizon: the level circle; band: within 30 deg of level;
gap: the largest stretch of the level circle no camera sees. No occlusion here: duet/tests/fields.py checks each camera's own
field against the drone. Writes duet/results/sensors/cameras.json."""
import json, os
import numpy as np
HF, VF = 89.0, 73.0
CAM_G, CAM_W = 15.0, 1.0           # E: dimensions.md (about 15 g); about 1 W on USB 2.0 (5 V, 0.2 A) for a global-shutter UVC camera


def cam(yaw, pitch):
    y, p = np.radians(yaw), np.radians(pitch)
    a = np.array([np.cos(p) * np.cos(y), np.cos(p) * np.sin(y), np.sin(p)])
    r = np.cross(a, [0, 0, 1.0]); r /= np.linalg.norm(r); return a, r, np.cross(r, a)


def seen(D, cams):
    tx, ty = np.tan(np.radians(HF / 2)), np.tan(np.radians(VF / 2)); s = np.zeros(len(D), bool)
    for yaw, pitch in cams:
        a, r, u = cam(yaw, pitch); z = D @ a; zz = np.where(z > 1e-9, z, 1.0)
        s |= (z > 1e-9) & (np.abs(D @ r / zz) <= tx) & (np.abs(D @ u / zz) <= ty)
    return s


def score(cams):
    rng = np.random.default_rng(0); D = rng.normal(size=(400000, 3)); D /= np.linalg.norm(D, axis=1)[:, None]
    band = np.abs(np.degrees(np.arcsin(D[:, 2]))) <= 30.0
    az = np.radians(np.arange(0, 360, 0.5)); H = np.c_[np.cos(az), np.sin(az), np.zeros_like(az)]
    sh = seen(H, cams); s = seen(D, cams)
    run, gap = 0.0, 0.0
    for v in np.r_[sh, sh]:
        run = 0.0 if v else run + 0.5; gap = max(gap, run)
    return dict(horizon=round(100 * sh.mean(), 1), band=round(100 * s[band].mean(), 1), sphere=round(100 * s.mean(), 1), gap=round(min(gap, 360.0), 1))


LAYOUTS = [
    dict(name="Your Overseer: two cameras beside the L2, 45 deg out, 10 down", short="yours: 2 at 45 out", cams=[(45, -10), (-45, -10)], blocked=[]),
    dict(name="Duet before: two 30 deg out, a third inside the cage looking back 40 deg down", short="Duet before",
         cams=[(30, -10), (-30, -10), (180, -40)], blocked=[180]),
    dict(name="Duet now: three spaced 120 deg (two 60 deg out beside the L2, one at the tail), all 10 down, all outside the cage",
         short="Duet now: 3 at 120", cams=[(60, -10), (-60, -10), (180, -10)], blocked=[]),
    dict(name="Three at 120 deg the other way round (one on the nose, two rear quarters)", short="3 at 120, nose one",
         cams=[(0, -10), (120, -10), (-120, -10)], blocked=[]),
]
out = []
for L in LAYOUTS:
    n = len(L["cams"]); s = score(L["cams"])
    out.append(dict(name=L["name"], short=L["short"], **s, n=n,
                    cost=f"{n} cameras, {n * CAM_G:.0f} g, about {n * CAM_W:.0f} W, {n} of the Pi 5's 4 USB ports",
                    cams=[[y, HF, y in L["blocked"]] for y, _ in L["cams"]], l2=60))
rec = ("Three cameras spaced 120 degrees: two 60 degrees out beside the L2 and one at the tail, all outside the cage. It sees "
       f"{out[2]['horizon']:.0f} % of the horizon against {out[1]['horizon']:.0f} % for the Duet layout before and "
       f"{out[0]['horizon']:.0f} % for yours, and its largest blind gap shrinks from {out[1]['gap']:.0f} to {out[2]['gap']:.0f} degrees. "
       "It is the same three cameras, grams, watts and ports as the Duet layout before; against your two it adds one camera, "
       f"{CAM_G:.0f} g, about {CAM_W:.0f} W and one USB port. The 31 degree gap dead ahead is the L2's field, so nothing is blind "
       "in the direction it flies. Flipping it (one camera on the nose) covers the same share but puts that camera in the L2's field.")
os.makedirs("/home/user/nox/duet/results/sensors", exist_ok=True)
json.dump(dict(layouts=out, recommendation=rec), open("/home/user/nox/duet/results/sensors/cameras.json", "w"), indent=1)
for o in out:
    print(o["short"], o["horizon"], o["band"], o["sphere"], o["gap"])
