"""The Overseer's print files: duet/scout/printset.py's method (imported, not changed) on the Overseer's assembly, written to
duet/overseer/print/: every printed part on its own print direction, one file per distinct print (a mirror twin is its own file),
nox/solid_check.py on each exact file, a picture of each (duet/viewer/render_png.py, as it sits on the bed) and one contact sheet.

    python3 -m duet.overseer.printset [assembly.json] [--jobs 2] [--no-solid]
    -> duet/overseer/print/<name>.stl, previews/<name>.png, previews/_sheet.png, print.json, README.md

Default assembly: overseer_duet_topo.assembly.json (after topo_swap.py), else overseer_duet.assembly.json. A topology part's file is
its run's own print file (the one the gate read PASS on); its mirror twin is posed from the swapped mesh and laid on its own
print_down.
"""
import os, sys, json, base64, io

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
from duet.scout import printset as PS                         # noqa: E402

OUT = os.path.join(HERE, "print")
_readme = PS.readme


from duet.lib import materials as MATS                         # noqa: E402
# each material's spool (Spark, 6 Dec: "make sure the rest of our material is based off the right spools") and how to print it
SPOOL = {
    "PCTG": (MATS.MAT["pctg"].get("spool", "3D-Fuel Pro PCTG") + ", 1.75 mm",
             "dry 70 C for 6 to 8 h; nozzle 250 to 280 C, bed 80 C on textured PEI, slow (3D-Fuel's page)"),
    "PCTG-CF": (MATS.MAT["pctg_cf"].get("spool", "RANKI Carbon Fiber PCTG") + ", black, 1.75 mm",
                "hardened nozzle; RANKI gives no print settings: start at the PCTG's 250 to 280 C, bed 80 C, dried the same (E)"),
    "TPU": ("TPU 95A, spool not named here (the feet study owns it)", ""),
    "foaming TPU": ("foaming TPU, the feet study's spool", ""),
}


def spools(s):
    """the README's material cell names its spool; each slicing prompt says which spool to load"""
    out = []
    for ln in s.split("\n"):
        if ln.startswith("| `"):
            c = ln.split(" | ")
            if c[3] in SPOOL:
                c[3] = f"{c[3]}: {SPOOL[c[3]][0]}"
            ln = " | ".join(c)
        elif ln.startswith("| File |"):
            ln = ln.replace("| Material |", "| Material: spool |")
        out.append(ln)
        if ln.startswith("Part: Duet Overseer, "):
            mat = ln[len("Part: Duet Overseer, "):].split(" files in ")[0]
            if mat in SPOOL:
                out.append(f"Spool: {SPOOL[mat][0]}" + (f"; {SPOOL[mat][1]}." if SPOOL[mat][1] else "."))
    return "\n".join(out)


def readme(o):
    _readme(o)                                     # the Scout's README, written into OUT (patched below), then named for the Overseer
    f = os.path.join(OUT, "README.md")
    s = open(f).read().replace("# Scout print files", "# Overseer print files").replace("Duet Scout", "Duet Overseer")
    s = s.replace("duet/scout/print", "duet/overseer/print")
    open(f, "w").write(spools(s))


def sheet(out, cols=6, px=240):
    """every file's picture on one PNG, named, with its grams and solid verdict"""
    from PIL import Image, ImageDraw
    rows = out["files"]
    n = len(rows); r_ = (n + cols - 1) // cols
    W, H = cols * px, r_ * (px + 34)
    im = Image.new("RGB", (W, H), (255, 255, 255)); dr = ImageDraw.Draw(im)
    for i, r in enumerate(rows):
        x, y = (i % cols) * px, (i // cols) * (px + 34)
        p = Image.open(os.path.join(ROOT, r["preview"])).convert("RGBA").resize((px, px))
        im.paste(p, (x, y), p)                     # its alpha as the mask: the part on white
        dr.text((x + 6, y + px + 2), f'{os.path.basename(r["file"])[:34]} x{r["qty"]}', fill=(20, 20, 20))
        dr.text((x + 6, y + px + 17), f'{r["grams"]:.1f} g {r["material"]} solid {r["solid"]}', fill=(20, 110, 40) if r["solid"] == "PASS" else (180, 30, 30))
    f = os.path.join(OUT, "previews", "_sheet.png")
    im.save(f)
    return f


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0].startswith("--"):
        dflt = next(f for f in (os.path.join(HERE, "overseer_duet_topo.assembly.json"), os.path.join(HERE, "overseer_duet.assembly.json"))
                    if os.path.exists(f))
        argv = [dflt] + argv
    PS.OUT, PS.readme = OUT, readme
    os.makedirs(os.path.join(OUT, "previews"), exist_ok=True)
    out = PS.main(argv)
    print("sheet", os.path.relpath(sheet(out), ROOT))
    return out


if __name__ == "__main__":
    main()
