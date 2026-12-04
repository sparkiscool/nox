"""T9b, the L2's whole field (Spark 4 Dec: "the lidar as it is placed right now is not getting nearly enough view as it scans, it
looks very blocked"). The Unitree L2 sees the whole hemisphere above its base plane, 360 x 90 deg (96 deg in its negative-angle mode,
read here as 3 deg below the base plane all round: dimensions.md M; nothing in it, not even clear glass). The older field check
(fields.py) cast a 75 deg cone only.

Rays leave the L2's optical centre (OPT_H above the base centre on its up axis, E) over the field on an equal-area grid (each ray the
same solid angle), and the first drone part each ray meets is counted, by kind:

  3 mm rods, 6 x 4 tubes, nodes (printed cage nodes and pods), domes (TPU crushers), props (the swept discs), LEDs, cameras,
  head mount (the L2's own mount), body (core, carrier, pack, electronics, motors), other

Blocked share = the share of the field's solid angle whose first hit is a drone part (the L2 itself is left out). Both modes:
normal (elevation 0 to 90) and negative-angle (-3 to 90). Writes a json and an equirectangular map (azimuth across, elevation up,
both in the L2's own frame; blocked rays coloured by kind) as a PNG.

    python3 duet/tests/l2_field.py <assembly.json> --out <json> [--png <png>] [--base x,y,z --axis x,y,z] [--label text]

The L2's pose comes from the assembly's design_params (L2 base and tilt) unless --base / --axis are given. Tags: the meshes are M
(C for the bought envelopes), the optical centre height E.
"""
import os, sys, json, argparse, math
import numpy as np
import trimesh

OPT_H = 40.0          # optical centre above the base face, mm (E: the scan window's middle on the 65 mm body)
NEG_DEG = 3.0         # negative-angle mode: this far below the base plane all round
KINDS = ["3 mm rods", "6 x 4 tubes", "nodes", "domes", "props", "LEDs", "cameras", "head mount", "body", "other"]
COLOURS = {"3 mm rods": (220, 60, 60), "6 x 4 tubes": (140, 20, 120), "nodes": (240, 160, 40), "domes": (60, 160, 60),
           "props": (40, 110, 220), "LEDs": (250, 230, 60), "cameras": (30, 200, 200), "head mount": (120, 120, 120),
           "body": (90, 60, 30), "other": (0, 0, 0)}


def kind_of(name, part):
    n = name.lower(); g = (part or {}).get("group", "") or ""; mat = (part or {}).get("material", "")
    if n.endswith(" disc") or n.startswith("prop"):
        return "props"
    if mat == "carbon" or "carbon" in n or "tube" in n or "rod" in n or "spoke" in n:
        if "6 x 4" in n or "6x4" in n or "shell tubes" in n:
            return "6 x 4 tubes"
        if "3 x" in n or "3.0" in n or "3 mm" in n:
            return "3 mm rods"
        return "6 x 4 tubes" if "head rods" in n else "3 mm rods"
    if g == "crushers" or n.startswith("dome") or "feet" in n or "foot" in n:
        return "domes"
    if g == "lights" or "led" in n:
        return "LEDs"
    if g == "camera" or n.startswith("camera"):
        return "cameras"
    if "head mount" in n:
        return "head mount"
    if g in ("cage nodes", "pods") or n.startswith("node") or "nodes" in n or n.startswith("motor pod"):
        return "nodes"
    return "body"


def resolve(path, asm_path):
    if path and os.path.exists(path):
        return path
    for root in (os.path.dirname(os.path.abspath(asm_path)), os.getcwd()):
        for cand in (os.path.join(root, path or ""), os.path.join(root, "meshes", os.path.basename(path or ""))):
            if path and os.path.exists(cand):
                return cand
    return None


def scene(A, asm_path, skip):
    ms, owner = [], []
    parts = {p["name"]: p for p in A["parts"]}
    for p in A["parts"]:
        if p["name"] in skip or not p.get("mesh"):
            continue
        f = resolve(p["mesh"], asm_path)
        if f is None:
            continue
        try:
            m = trimesh.load(f, force="mesh")
        except Exception:
            continue
        if p.get("pose"):
            m.apply_transform(np.asarray(p["pose"], float))
        ms.append(m); owner += [kind_of(p["name"], p)] * len(m.faces)
    for k, pr in enumerate(A.get("props", [])):
        d = trimesh.creation.cylinder(radius=pr["r_mm"], height=2 * pr.get("half_t_mm", 4.0), sections=64)
        d.apply_translation(pr["centre"]); ms.append(d); owner += ["props"] * len(d.faces)
    return trimesh.util.concatenate(ms), np.array(owner), parts


def frame(axis):
    a = np.asarray(axis, float); a = a / np.linalg.norm(a)
    e1 = np.cross([0.0, 1.0, 0.0], a)
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.cross([1.0, 0.0, 0.0], a)
    e1 /= np.linalg.norm(e1); e2 = np.cross(a, e1)
    return a, e1, e2


def run(asm_path, base=None, axis=None, d_az=2.0, d_sin=None, label=None, png=None, skip_l2=("Unitree L2",)):
    A = json.load(open(asm_path))
    if base is None or axis is None:
        L2 = A["design_params"]["L2"]; t = math.radians(L2["tilt"])
        base = np.asarray(L2["base"], float) if base is None else base
        axis = np.array([math.cos(t), 0.0, -math.sin(t)]) if axis is None else axis
    base = np.asarray(base, float); a, e1, e2 = frame(axis)
    O = base + OPT_H * a
    # equal-area grid: azimuth steps d_az, sin(elevation) in equal steps from sin(-NEG) to 1
    n_az = int(round(360.0 / d_az)); s0 = math.sin(math.radians(-NEG_DEG))
    n_el = int(round((1.0 - s0) / (d_sin or (math.radians(d_az)))))
    s = s0 + (np.arange(n_el) + 0.5) * (1.0 - s0) / n_el
    el = np.arcsin(s); az = np.radians((np.arange(n_az) + 0.5) * d_az)
    E, Z = np.meshgrid(el, az, indexing="ij")
    D = (np.cos(E)[..., None] * (np.cos(Z)[..., None] * e1 + np.sin(Z)[..., None] * e2) + np.sin(E)[..., None] * a).reshape(-1, 3)
    S, own, parts = scene(A, asm_path, set(skip_l2))
    tri = S.ray.intersects_first(np.tile(O, (len(D), 1)), D)
    hit = tri >= 0
    kind = np.full(len(D), "", dtype=object); kind[hit] = own[tri[hit]]
    elv = np.degrees(E.ravel())
    out = dict(assembly=os.path.relpath(os.path.abspath(asm_path)), label=label, base=base.round(2).tolist(), axis=a.round(4).tolist(),
               optical_centre=O.round(2).tolist(), opt_h_mm=OPT_H, rays=int(len(D)), d_az_deg=d_az,
               tags="meshes M (bought envelopes C), optical centre height E",
               note="share of the field's solid angle whose first hit is a part of the drone (the L2 left out); equal-area rays")
    for mode, lo in (("normal", 0.0), ("negative", -NEG_DEG)):
        sel = elv >= lo
        n = int(sel.sum()); b = hit & sel
        out[mode] = dict(elev_from_deg=lo, rays=n, blocked_pct=round(100.0 * b.sum() / n, 2),
                         by_kind={k: round(100.0 * int(((kind == k) & b).sum()) / n, 2) for k in KINDS if ((kind == k) & b).any()})
    if png:
        draw(png, E, Z, hit.reshape(E.shape), kind.reshape(E.shape), out, label)
        out["png"] = os.path.relpath(os.path.abspath(png))
    return out


def draw(png, E, Z, hit, kind, out, label, scale=3):
    """equirectangular map, azimuth 0 to 360 across, elevation -3 to 90 up (each row one equal-area band)"""
    from PIL import Image, ImageDraw
    ne, na = E.shape
    img = np.full((ne, na, 3), 245, np.uint8)
    for k, c in COLOURS.items():
        img[(kind == k) & hit] = c
    zero = int(np.searchsorted(E[:, 0], 0.0))
    img = img[::-1]                                              # elevation up
    sy = max(scale, int(np.ceil(300 / ne)))                     # rows tall enough to read (each still an equal-area band)
    im = Image.fromarray(img).resize((na * scale, ne * sy), Image.NEAREST)
    W, H = im.size; pad_b = 70; top = 44
    canvas = Image.new("RGB", (W + 20, H + pad_b + top), (255, 255, 255)); canvas.paste(im, (10, top))
    dr = ImageDraw.Draw(canvas)
    yz = top + (ne - zero) * sy
    dr.line([(10, yz), (10 + W, yz)], fill=(0, 0, 0), width=1)
    for deg in (0, 90, 180, 270, 360):
        x = 10 + int(W * deg / 360); dr.line([(x, top), (x, top + H)], fill=(180, 180, 180)); dr.text((x - 8, top + H + 2), str(deg), fill=(0, 0, 0))
    dr.text((10, 6), f"{label or ''}: blocked {out['normal']['blocked_pct']} % (normal), {out['negative']['blocked_pct']} % (negative mode, from -3 deg)",
            fill=(0, 0, 0))
    dr.text((10, 22), "azimuth from the L2's +x side across, elevation up (equal-area rows, so area = solid angle; black line: base plane)",
            fill=(90, 90, 90))
    x = 10; y = top + H + 20
    for k, c in COLOURS.items():
        pct = out["negative"]["by_kind"].get(k)
        if pct is None:
            continue
        dr.rectangle([x, y, x + 12, y + 12], fill=c); s_ = f"{k} {pct}%"; dr.text((x + 16, y), s_, fill=(0, 0, 0)); x += 16 + 7 * len(s_) + 14
    os.makedirs(os.path.dirname(os.path.abspath(png)), exist_ok=True)
    canvas.save(png)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("assembly"); ap.add_argument("--out", required=True); ap.add_argument("--png")
    ap.add_argument("--base"); ap.add_argument("--axis"); ap.add_argument("--label"); ap.add_argument("--daz", type=float, default=2.0)
    ap.add_argument("--l2", default="Unitree L2")
    a = ap.parse_args()
    v = lambda s: None if s is None else np.array([float(x) for x in s.split(",")])
    r = run(a.assembly, v(a.base), v(a.axis), d_az=a.daz, label=a.label, png=a.png, skip_l2=(a.l2,))
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    json.dump(r, open(a.out, "w"), indent=1)
    print(json.dumps({k: r[k] for k in ("normal", "negative")}))


if __name__ == "__main__":
    main()
