"""The slap, as a picture (duet/LANDING_MODEL.md, why the pick is dynamic): one Scout landing tilted 20 deg tail first
(tilt20 az180) from 20 cm, stepped in time by landing_model.Dyn, against a flat landing from the same height. Plots the ground
force and the worst joint's utilisation over time, with the quasi-static model's utilisation for the same drop as a dashed line.
Writes duet/results/landing_model_slap.json and .png (PIL, no matplotlib). Every number F.
    python3 duet/tests/landing_slap_plot.py [drone] [h_cm] [tilt] [az]      (or: replot)
"""
import os, sys, json, math
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
import numpy as np                     # noqa: E402
import landing_field as LF             # noqa: E402
import landing_model as LM             # noqa: E402
from PIL import Image, ImageDraw, ImageFont   # noqa: E402


def font(sz):
    for f in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/dejavu/DejaVuSans.ttf"):
        if os.path.exists(f):
            return ImageFont.truetype(f, sz)
    return ImageFont.load_default()


def trace(M, d, h, caps, member):
    D = LM.Dyn(M, dt=0.05)
    H = D.run(d, math.sqrt(2 * 9.81 * h / 100.0))
    U = LM.utils(M, caps, LM.raw_loads(M, H["f"]), H["buck"])
    um = U.reshape(len(U), -1).max(1)
    k = [m["name"] for m in M.members].index(member)
    return dict(t=[round(float(x), 3) for x in H["t"]], Fb=[round(float(x), 2) for x in H["Fb"]],
                util=[round(float(x), 4) for x in um], util_member=[round(float(x), 4) for x in U[:, k].max(1)])


def qs_util(M, case, caps, h):
    """the quasi-static utilisation at the drop height h (the path's state where the stored energy reaches m g h)"""
    p = LM.qs_path(M, case)
    Wt = M.total_mass * LM.G_MM * h * 10.0
    for seg in p["segs"]:
        W1 = seg["W0"] + seg["uFF"] * (seg["l1"] ** 2 - seg["l0"] ** 2) / 2
        if W1 >= Wt:
            lam = math.sqrt(seg["l0"] ** 2 + 2 * (Wt - seg["W0"]) / seg["uFF"])
            return float(LM._seg_utils(M, caps, seg, [lam])[0][0])
    return float("nan")


def nice(x):
    e = 10 ** math.floor(math.log10(x))
    return next(m * e for m in (1, 2, 2.5, 5, 10) if m * e >= x)


def plot(res, out):
    W, H0 = 1200, 620
    im = Image.new("RGB", (W, H0), (255, 255, 255)); dr = ImageDraw.Draw(im)
    F, Fs, Fb = font(18), font(15), font(22)
    L, R = 90, W - 30
    panels = [(70, 280, "Force through the feet into the frame, N (F)", "Fb"), (350, 560, "Head boom joint CH-HB, utilisation (1 = breaks, F)", "util_member")]
    tmax = max(max(r["t"]) for r in res["runs"].values())
    tmax = min(tmax, 120.0)
    cols = {"tilt": (200, 60, 40), "flat": (40, 90, 200)}
    dr.text((L, 14), res["title"], fill=(20, 20, 20), font=Fb)
    for y0, y1, lab, key in panels:
        vmax = max(max(v for t, v in zip(r["t"], r[key]) if t <= tmax) for r in res["runs"].values())
        if key == "util_member":
            vmax = max(vmax, 1.1, res["qs_util_tilt"] * 1.1)
        step = nice(vmax / 5); vmax = step * math.ceil(vmax / step + 0.02); nt = int(round(vmax / step))
        dr.rectangle((L, y0, R, y1), outline=(160, 160, 160))
        dr.text((L, y0 - 24), lab, fill=(40, 40, 40), font=F)
        for q in range(0, nt + 1):
            v = step * q; y = y1 - (y1 - y0) * v / vmax
            dr.line((L - 5, y, L, y), fill=(120, 120, 120))
            dr.text((8, y - 9), f"{v:.0f}" if step >= 1 else f"{v:.2f}".rstrip("0").rstrip("."), fill=(80, 80, 80), font=Fs)
        X = lambda t: L + (R - L) * t / tmax            # noqa: E731
        Y = lambda v: y1 - (y1 - y0) * v / vmax         # noqa: E731
        if key == "util_member":
            dr.line((L, Y(1.0), R, Y(1.0)), fill=(0, 0, 0), width=1)
            for x in range(L, R, 14):
                dr.line((x, Y(res["qs_util_tilt"]), x + 7, Y(res["qs_util_tilt"])), fill=cols["tilt"], width=2)
            dr.text((R - 470, Y(res["qs_util_tilt"]) - 22), f"quasi-static model, same tilted drop: {res['qs_util_tilt']:.2f}",
                    fill=cols["tilt"], font=Fs)
        for nm, r in res["runs"].items():
            pts = [(X(t), Y(v)) for t, v in zip(r["t"], r[key]) if t <= tmax]
            dr.line(pts, fill=cols[nm], width=3)
    for q in range(0, int(tmax) + 1, 20):
        x = L + (R - L) * q / tmax
        dr.text((x - 10, 566), f"{q}", fill=(80, 80, 80), font=Fs)
    dr.text((W // 2 - 60, 588), "time from first touch, ms", fill=(40, 40, 40), font=F)
    dr.text((R - 520, 74), f"tilted 20 deg, tail first: head boom peaks {res['peak_tilt']:.2f} at {res['t_peak_tilt']:.0f} ms (the slap)",
            fill=cols["tilt"], font=Fs)
    dr.text((R - 520, 96), f"flat: head boom peaks {res['peak_flat']:.2f}", fill=cols["flat"], font=Fs)
    im.save(out, optimize=True)


def main():
    base = os.path.join(ROOT, "duet", "results", "landing_model_slap")
    if sys.argv[1:2] == ["replot"]:                       # redraw from the saved json, no new solve
        plot(json.load(open(base + ".json")), base + ".png")
        return
    drone = sys.argv[1] if len(sys.argv) > 1 else "scout"
    h = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
    tilt = float(sys.argv[3]) if len(sys.argv) > 3 else 20.0
    az = float(sys.argv[4]) if len(sys.argv) > 4 else 180.0
    member = "CH-HB"
    M = LF.load(drone)
    caps = LM.Caps(M, LM.capset(**LM.CAP_V2))
    t, a = math.radians(tilt), math.radians(az)
    d_t = [math.sin(t) * math.cos(a), math.sin(t) * math.sin(a), -math.cos(t)]
    runs = {"tilt": trace(M, d_t, h, caps, member), "flat": trace(M, [0, 0, -1.0], h, caps, member)}
    case = next(c for c in LM.case_set(M) if c["name"].startswith(f"tilt{tilt:.0f} az{az:.0f} "))
    qs = qs_util(M, case, caps, h)
    pk = lambda r: (max(r["util_member"]), r["t"][int(np.argmax(r["util_member"]))])   # noqa: E731
    res = dict(drone=drone, h_cm=h, tilt=tilt, az=az, member=member, caps="v2", runs=runs, qs_util_tilt=qs,
               peak_tilt=pk(runs["tilt"])[0], t_peak_tilt=pk(runs["tilt"])[1], peak_flat=pk(runs["flat"])[0],
               title=f"{drone.capitalize()} landing from {h:.0f} cm on the v2 values: flat (blue) and tilted 20 deg tail first (red)")
    json.dump(res, open(base + ".json", "w"), indent=0)
    plot(res, base + ".png")
    print(f"tilt peak {res['peak_tilt']:.2f} at {res['t_peak_tilt']:.1f} ms, flat peak {res['peak_flat']:.2f}, QS tilt {qs:.2f} (F)")


if __name__ == "__main__":
    main()
