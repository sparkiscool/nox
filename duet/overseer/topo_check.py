"""The assembled drone's checks after a topology swap (topo_swap.py runs it): T7 downwash and run_struct (T1-T5: mass, hover, T3,
T4, modes), protection's T6 system_check without fit, probes or sphere (cage first, the shell: 0.4 GB, 2 s; the full check needs
13.5 GB on this build), and nox/solid_check.py on every printed file (each file once).

  python3 duet/overseer/topo_check.py <frame.json> <assembly.json> <out.json>
"""
import os, sys, json, subprocess
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import downwash as DW, run_struct as RS, protection as PR   # noqa: E402


def solid_all(A):
    seen, rows = set(), []
    for p in A["parts"]:
        if not p.get("printed") or not p.get("mesh") or p["mesh"] in seen or not p.get("material", "").startswith(("pctg", "tpu")):
            continue
        seen.add(p["mesh"])
        for _ in range(3):        # a check the box killed (no verdict line: the core's, with another job's memory) runs again
            r = subprocess.run([sys.executable, os.path.join(ROOT, "nox", "solid_check.py"), p["mesh"]], capture_output=True, text=True, cwd=ROOT)
            out = [ln for ln in r.stdout.strip().splitlines() if " PASS " in ln or " FAIL " in ln]
            if out:
                break
        ok = bool(out) and r.returncode == 0 and " PASS " in out[-1]
        rows.append(dict(part=p["name"], mesh=os.path.relpath(p["mesh"], ROOT), verdict="PASS" if ok else ("FAIL" if out else "NO VERDICT"),
                         rc=r.returncode, last=(out[-1] if out else (r.stderr.strip().splitlines() or [""])[-1])[:160]))
    return rows


def main():
    frm, asm, out = sys.argv[1:4]
    A = json.load(open(asm))
    wp = out.replace(".json", "_downwash.json")
    dw = DW.run(asm, frame=frm, log=None); json.dump(dict(t7=dw), open(wp, "w"), indent=1, default=float)
    st = RS.run(frm, asm, log=lambda *a: None, chart=False, wash=wp)
    M, _ = PR.mc.load_manifest(asm, None); T6 = PR.t6_manifest(M)
    rt = PR.system_check({k: v for k, v in T6.items() if k not in ("props", "propulsion", "sensors")}, False, False)
    sol = solid_all(A)
    res = dict(struct=st, t6=PR.mc.to_jsonable(PR.summarize_sc(rt)), solid=sol, wash_pct=dw["loss_pct"]["value"],
               solid_fails=[r["part"] for r in sol if r["verdict"] != "PASS"])
    json.dump(res, open(out, "w"), indent=1, default=float)
    hd = st.get("head") or st.get("headline") or {}
    for k, v in hd.items():
        print(k, v.get("value") if isinstance(v, dict) else v)
    print("t6:", res["t6"]["summary"])
    print("solid:", len(sol), "files,", len(res["solid_fails"]), "fail", res["solid_fails"])


if __name__ == "__main__":
    main()
