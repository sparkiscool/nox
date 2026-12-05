"""Write the wall-rule reference (ref.stl, setup.json ref_mm3: topo_prep.wall_ref) into setups already prepared:

  python3 duet/scout/topo_ref.py --pass pass4 [part ...]

and check it: nox/solid_check.py at erode 0.9 and 1.0 on ref.stl (in the print frame) as a line per part.
"""
import os, sys, json, argparse, subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("parts", nargs="*")
    ap.add_argument("--pass", dest="pas", default="pass4")
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    from duet.scout.topo_prep import wall_ref
    base = os.path.join(HERE, "topo", a.pas)
    for p in a.parts or sorted(os.listdir(base)):
        od = os.path.join(base, p)
        f = os.path.join(od, "setup.json")
        if not os.path.exists(f):
            continue
        js = json.load(open(f))
        js.update(wall_ref(od))
        json.dump(js, open(f, "w"), indent=1)
        line = f"{p}: orig {js['orig_mm3']:.0f} mm3, at the wall rule {js['ref_mm3']:.0f} (x {js['ref_mm3'] / js['orig_mm3']:.3f}), interfaces {js.get('drawn_net_mm3')}"
        if a.check:
            for er in (0.9, 1.0):
                r = subprocess.run([sys.executable, os.path.join(ROOT, "nox", "solid_check.py"), os.path.join(od, "ref.stl"), "--erode", str(er)],
                                   capture_output=True, text=True, cwd=ROOT)
                line += f" | erode {er}: {'PASS' if r.returncode == 0 else 'FAIL'}"
        print(line, flush=True)


if __name__ == "__main__":
    main()
