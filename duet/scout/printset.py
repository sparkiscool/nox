"""The Scout's print files: every printed part of the build, posed, put on its own print direction, written once per distinct
print (a part used twice is one file printed twice; a mirror image is its own file), solid-checked as written, pictured.

Spark (3 Dec): "ready to print". A file is listed READY only when `nox/solid_check.py` reads PASS on that exact file and it fits
the A1 mini (180 cube). The print direction is the build's own pick for the part (`print_down` in the assembly, the layer rule's
choice), else its largest flat face (duet/scout/coupons.py orient). Mass is the file's volume x its material's density (M);
supports and time are E (coupons.print_time_min). Pictures: duet/viewer/render_png.py, as the file sits on the bed.

    python3 -m duet.scout.printset [assembly.json] [--jobs 2] [--no-solid]
    -> duet/scout/print/<name>.stl, print/previews/<name>.png, print/print.json, print/README.md
"""
import argparse, base64, hashlib, json, os, re, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
from duet.scout.coupons import orient, print_time_min           # noqa: E402
from duet.lib import materials as MATS                          # noqa: E402
from duet.viewer.render_png import mesh_png                      # noqa: E402

OUT = os.path.join(HERE, "print")
BED = 180.0


def bed_square(m):
    """(3 Dec, step 23's core 181.9 long) the smallest square that holds the part's footprint over turns about z (0 to 90 deg in 0.5
    steps; the slicer turns a part on the plate): (side mm, turn deg). A part fits when that side and its height are <= BED"""
    from scipy.spatial import ConvexHull
    p = np.asarray(m.vertices, float)[:, :2]
    h = p[ConvexHull(p).vertices]
    best = (1e9, 0.0)
    for a in np.arange(0.0, 90.01, 0.5):
        r = np.radians(a); q = h @ np.array([[np.cos(r), np.sin(r)], [-np.sin(r), np.cos(r)]])
        side = float(max(q.max(0) - q.min(0)))
        if side < best[0] - 1e-9:
            best = (side, float(a))
    return round(best[0], 1), best[1]
NAMES = {"pctg": "PCTG", "pctg_cf": "PCTG-CF", "tpu_foam": "foaming TPU", "tpu": "TPU"}


def fix(m):
    return os.path.join(ROOT, m[m.find("duet/"):]) if m and "duet/" in m else (os.path.join(ROOT, m) if m and not os.path.isabs(m) else m)


def posed(p):
    t = trimesh.load(fix(p["mesh"]), force="mesh")
    if p.get("pose") is not None:
        t.apply_transform(np.asarray(p["pose"], float))
    return t


def slug(s):
    return re.sub(r"[^a-z0-9]+", "_", s.lower()).strip("_")


def run_print(p):
    """a swapped topology part's run print file (runs/<...>/<part>_print.stl), else None"""
    rd = os.path.join(ROOT, (p.get("topo") or {}).get("run") or "")
    if not (p.get("topo") or {}).get("run") or not os.path.isdir(rd):
        return None
    c = sorted(x for x in os.listdir(rd) if x.endswith("_print.stl"))
    return os.path.join(rd, c[0]) if c else None


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


def solid(path):
    r = subprocess.run(["nice", "-n", "10", sys.executable, os.path.join(ROOT, "nox", "solid_check.py"), path],
                       capture_output=True, text=True, cwd=ROOT)
    line = (r.stdout.strip().splitlines() or [""])[-1]
    ok = r.returncode == 0 and " PASS " in f" {line} "
    return ("PASS" if ok else "FAIL"), line.replace(path, "").strip()[:300]


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("assembly", nargs="?")
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--no-solid", action="store_true")
    a = ap.parse_args(argv)
    path = a.assembly or next(f for f in (os.path.join(HERE, "scout_duet_topo.assembly.json"), os.path.join(HERE, "scout_duet.assembly.json"))
                              if os.path.exists(f))
    A = json.load(open(path))
    os.makedirs(os.path.join(OUT, "previews"), exist_ok=True)
    groups = {}
    for p in A["parts"]:
        if not p.get("printed"):
            continue
        mir = p.get("pose") is not None and np.linalg.det(np.asarray(p["pose"], float)[:3, :3]) < 0
        key = (os.path.basename(fix(p["mesh"])), bool(mir))
        groups.setdefault(key, []).append(p)
    cache_f = os.path.join(OUT, "solid_cache.json")
    cache = json.load(open(cache_f)) if os.path.exists(cache_f) else {}
    rows = []
    for (mesh, mir), ps in groups.items():
        p = ps[0]
        down = p.get("print_down")
        name = slug(p["name"])
        f = os.path.join(OUT, name + ".stl")
        runf = run_print(p)
        if runf:                     # a topology part: its run's own print file, the file the gate read PASS on, as is
            m = trimesh.load(runf, force="mesh")
            if mir:                  # the twin of the run's part: the same print mirrored in x, still face down
                m.apply_transform(np.diag([-1.0, 1.0, 1.0, 1.0]))
                m.export(f)
            else:
                shutil.copyfile(runf, f)
            n = np.array([0.0, 0.0, -1.0])
            area = float(m.area_faces[(m.face_normals[:, 2] < -0.999) & (m.triangles_center[:, 2] < m.bounds[0, 2] + 0.02)].sum())
        else:
            t = posed(p)
            m, n, area = orient(t, down=down if down else None)
            m.export(f)
        mat = str(p.get("material") or "pctg").lower()
        rho = MATS.rho(mat)                                         # g/mm3
        vol = abs(m.volume)
        dome = (A.get("domes") or {}).get(p["name"].split()[-1]) if p["name"].startswith("dome") else None
        tmin, sup = print_time_min(m)
        ext = [round(float(x), 1) for x in m.extents]
        rows.append(dict(file=os.path.relpath(f, ROOT), name=p["name"], parts=[q["name"] for q in ps], qty=len(ps), mirrored=mir,
                         material=NAMES.get(mat, mat), material_key=mat,
                         grams=round(p["mass_g"], 2) if dome else round(vol * rho, 2),
                         infill=f'gyroid {dome["rho"] * 100:.0f} %, {dome.get("walls", 1)} wall' if dome else "solid", support_g_E=round(sup * rho, 2),
                         time_min_E=round(tmin, 0), size_mm=ext, fits=bool(bed_square(m)[0] <= BED and ext[2] <= BED),
                         bed_turn_deg=bed_square(m)[1],
                         bed_contact_mm2=round(float(area), 0), down=[round(float(x), 3) for x in (down or n)],
                         from_mesh=os.path.relpath(runf or fix(p["mesh"]), ROOT), sha=sha(f)))
        png = mesh_png(f, view=(1, -1.3, 0.9), px=240)
        open(os.path.join(OUT, "previews", name + ".png"), "wb").write(base64.b64decode(png.split(",", 1)[1]))
        rows[-1]["preview"] = os.path.relpath(os.path.join(OUT, "previews", name + ".png"), ROOT)

    def job(r):
        if a.no_solid:
            return r, ("not run", "")
        k = r["sha"]
        if k in cache:
            return r, tuple(cache[k])
        return r, solid(os.path.join(ROOT, r["file"]))
    with ThreadPoolExecutor(a.jobs) as ex:
        for r, (v, line) in ex.map(job, rows):
            r["solid"] = v; r["solid_line"] = line
            if v in ("PASS", "FAIL"):
                cache[r["sha"]] = [v, line]
            print(f'{r["name"]:24s} x{r["qty"]} {r["material"]:12s} {r["grams"]:6.2f} g  {"x".join(str(x) for x in r["size_mm"])}  solid {v}', flush=True)
    json.dump(cache, open(cache_f, "w"), indent=1)
    rows.sort(key=lambda r: (r["material"], -r["grams"]))
    keep = {r["file"] for r in rows}
    for fn in os.listdir(OUT):                                     # a file no longer in the build goes
        fp = os.path.join(OUT, fn)
        if fn.endswith(".stl") and os.path.relpath(fp, ROOT) not in keep:
            os.remove(fp)
    out = dict(assembly=os.path.relpath(path, ROOT), files=rows, n_files=len(rows), n_parts=sum(r["qty"] for r in rows),
               all_pass=all(r["solid"] == "PASS" for r in rows), all_fit=all(r["fits"] for r in rows),
               grams_by_material={k: round(sum(r["grams"] * r["qty"] for r in rows if r["material"] == k), 1) for k in {r["material"] for r in rows}},
               tags="grams M (file volume x density); time and supports E")
    json.dump(out, open(os.path.join(OUT, "print.json"), "w"), indent=1)
    readme(out)
    print(f'{out["n_files"]} files, {out["n_parts"]} parts, all solid PASS: {out["all_pass"]}, all fit: {out["all_fit"]}')
    return out


def readme(o):
    L = ["# Scout print files", "",
         f"From `{o['assembly']}`. Every file is posed on its print direction and placed on the bed as written: import as saved, "
         "do not re-orient. READY = `nox/solid_check.py` PASS on that exact file and it fits the A1 mini. Grams M (volume x density), "
         "time and supports E.", "",
         "| File | Qty | Parts | Material | Infill | g each | Size mm | Bed contact mm2 | Supports g (E) | Time min (E) | Solid | Picture |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in o["files"]:
        L.append(f"| `{os.path.basename(r['file'])}` | {r['qty']} | {', '.join(r['parts'])} | {r['material']} | {r['infill']} | {r['grams']:.2f} | "
                 f"{' x '.join(str(x) for x in r['size_mm'])} | {r['bed_contact_mm2']:.0f} | {r['support_g_E']:.2f} | {r['time_min_E']:.0f} | "
                 f"{'READY' if r['solid'] == 'PASS' and r['fits'] else r['solid']} | `{os.path.basename(r['preview'])}` |")
    L += ["", "By material: " + ", ".join(f"{k} {v} g" for k, v in sorted(o["grams_by_material"].items())), "",
          "PCTG-CF needs the hardened nozzle. Foaming TPU domes print unfoamed (about 190 C) crown up, no supports. "
          "The core is " + " x ".join(str(x) for x in next((r["size_mm"] for r in o["files"] if r["name"] == "core"), [])) +
          " on the 180 bed: centre it, alone on its plate, no brim.", ""]
    for mat, fs in sorted({r["material"]: [x for x in o["files"] if x["material"] == r["material"]] for r in o["files"]}.items()):
        small = [os.path.basename(x["file"]) for x in fs if x["bed_contact_mm2"] < 400 and x["name"] != "core"]   # the core fills the bed: no brim
        g = sum(x["grams"] * x["qty"] for x in fs)
        L += [f"## Slicing prompt: {mat}", "", "```",
              "Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git fetch, check out "
              "claude/duet-version-u2vinb (the Duet branch).",
              f"Part: Duet Scout, {mat} files in duet/scout/print/ ({len(fs)} files, {sum(x['qty'] for x in fs)} parts, {g:.1f} g {mat}, "
              + ("every one solid_check PASS" if all(x["solid"] == "PASS" for x in fs) else
                 "solid_check NOT PASS on " + ", ".join(os.path.basename(x["file"]) for x in fs if x["solid"] != "PASS") + ": do not print those")
              + "): " + ", ".join(f"{os.path.basename(x['file'])} x{x['qty']}" for x in fs) + ".",
              f"Bambu Studio, A1 mini, {mat}: import each file as saved (its print face down, do not re-orient), "
              + ("no supports, crown up as saved. Dry the spool 70 C for 8 h; about 190 C so it does not foam, about 113 % flow, 20 to 30 mm/s, "
                 "fan low, 0.2 mm layers, 1 wall, 3 top and 2 bottom layers, gyroid at each file's infill in duet/scout/print/README.md "
                 "(floor domes 20 %, top domes 25 %). Weigh each: within 10 % of its grams there."
                 if "TPU" in mat else
                 "tree(auto) supports 30 deg global, kept out of the sockets and screw holes"
                 + (f", brim 5 mm on {', '.join(small)} (bed contact under 400 mm2)" if small else "")
                 + ". Solid parts: 6 wall loops, 100 % infill, 5 top and 5 bottom layers, 0.16 to 0.20 mm layers"
                 + (", hardened nozzle" if "CF" in mat else "")
                 + (". The core alone on its plate, centred, no brim (" + str(next(x["size_mm"][0] for x in fs if x["name"] == "core")) + " mm long on the 180 bed)" if any(x["name"] == "core" for x in fs) else "") + ".")
              + " Arrange as many per plate as fit.",
              "Ctrl+R slice; report time, filament g, support g per plate (over about 25 % of a part's mass: stop and tell Spark). "
              "Check the sockets and screw holes stay free of support.",
              "Send to the A1 mini only after Spark says go.", "```", ""]
    open(os.path.join(OUT, "README.md"), "w").write("\n".join(L))


if __name__ == "__main__":
    main()
