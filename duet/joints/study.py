"""The joint study (duet/joints/STUDY.md, 4 Dec): raise each V2 drone's worst landing on the picked landing model (--model v2,
duet/LANDING_MODEL.md) for the least mass, tracking the whole frame's worst case and the joint that governs it.

Two kinds of candidate:
  geometry  a frame edit list (duet/joints/frames.py: a brace, a member's section, a new member, the head moved, a foot off):
            its own dynamic solves (landing_model.Dyn: zeta 0.05, mu 0.6, give-back 50 %, concrete, Euler plateau, as --model v2)
  capacity  a "probe" on a solved geometry: socket depth or wall, a node's print direction, a rod through a node, the bond cap,
            the wall-aware bearing. The load history does not depend on a capacity, so every probe is read off the same solves
            (as duet/tests/landing_field.py reads its capacity sets): one ladder of drops serves the whole capacity field.

    python3 -m duet.joints.study ladder <drone> <geom> <stage>      # drop every case of the stage at its heights, store histories
    python3 -m duet.joints.study qs <drone> <geom>                  # the QS paths of the whole case set (the fast screen)
    python3 -m duet.joints.study score <drone> <stage> [geoms]      # every probe on every stored geometry -> results json

Histories go to runs/duet_joints/tmp/ (not committed), the scores to duet/joints/results_<drone>.json. Every height F.
Mirror: the frames are left-right mirror images (CLAUDE.md), so the "half" stages drop only the cases falling toward +y or
on the centre line (the confirm data: az135 1.571 against az225 1.563, one foot XB2 1.463 against XB4 1.451 at 28.5 cm, F).
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, math, copy, time, pickle, glob
import numpy as np
import warnings
warnings.filterwarnings("ignore")

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "duet", "tests")); sys.path.insert(0, ROOT)
import frame as FR                      # noqa: E402
import landing_model as LM              # noqa: E402
from duet.joints import frames as JF    # noqa: E402
from duet.joints.field import GEOM, PROBES, STAGES   # noqa: E402

G = 9.81
TMP = os.path.join(ROOT, "runs", "duet_joints", "tmp")
IDX = {n: q for q, n in enumerate(LM.CHECKS)}


# ------------------------------------------------------------------------------------------------------------- loading
def print_dirs(drone):
    p = os.path.join(ROOT, "runs", "duet_joints", f"print_dirs_{drone}.json")
    if os.path.exists(p):
        return json.load(open(p))
    import layers as LY
    fr, am = JF.FRAMES[drone]
    pd = LY.print_dirs(os.path.join(ROOT, am), json.load(open(os.path.join(ROOT, fr))))
    os.makedirs(os.path.dirname(p), exist_ok=True)
    json.dump(pd, open(p, "w"), indent=1)
    return pd


def base_frame(drone):
    return json.load(open(os.path.join(ROOT, JF.FRAMES[drone][0])))


def geom_model(drone, geom):
    pd = print_dirs(drone)
    F, dm, notes = JF.apply(drone, base_frame(drone), GEOM[drone][geom]["edits"], print_dirs=pd)
    M = FR.Model(F, layers=True, print_dirs=F.get("print_dirs") or pd)
    M.joint_dm, M.joint_notes, M.joint_frame = dm, notes, F
    return M


def select(M, sel):
    cs = LM.case_set(M)
    if sel == "half":
        return [c for c in cs if float(np.asarray(c["d"])[1]) >= -1e-6]
    return [c for c in cs if any(c["name"].startswith(s) for s in sel)]


# ------------------------------------------------------------------------------------------------------------ probes
def lame(bore, wall):
    ri = bore / 2.0; ro = ri + wall
    return (ro * ro + ri * ri) / (ro * ro - ri * ri)


class Probe:
    """one capacity variant on one model: a model view (print directions) and its capacity arrays (CAP_V2 and the edits).
    spec keys: caps (capset overrides), bdir {body: build dir}, bdir_sock {(member, end): build dir}, sock {(member, end "i" "j"
    "*"): dict(depth, wall)}, wall_model (Lame hoop factor on bearing), sleeve {(member, end): dict(Ls_in, Ls)}, through
    [(node, ma, mb, bore)], dm (g, E)"""

    def __init__(self, M, spec):
        self.spec = spec; self.M0 = M; dm = float(spec.get("dm", 0.0))
        Mv = copy.copy(M)
        bd = spec.get("bdir") or {}; bds = spec.get("bdir_sock") or {}
        name2k = {m["name"]: k for k, m in enumerate(M.members)}
        if bd or bds:
            Mv.layer_b = M.layer_b.copy()
            for k, m in enumerate(M.members):
                for e, nd in ((0, m["i"]), (1, m["j"])):
                    sk = m["sock"][e]
                    if not sk:
                        continue
                    body = sk.get("printed_body") or M.node_names[nd]
                    b = bds.get((m["name"], "ij"[e])) or bd.get(body)
                    if b is not None:
                        b = np.asarray(b, float); Mv.layer_b[k, e] = b / np.linalg.norm(b)
        self.M = Mv
        self.key = json.dumps([sorted((k, [round(float(x), 4) for x in v]) for k, v in bd.items()),
                               sorted((f"{k[0]}|{k[1]}", [round(float(x), 4) for x in v]) for k, v in bds.items())])
        caps = LM.Caps(Mv, LM.capset(**dict(LM.CAP_V2, **spec.get("caps", {}))))
        cs = caps.cs; fpl = cs["rate"] * cs["knock"]; cap_d = cs.get("bond_cap_d")
        for (name, end), s in (spec.get("sock") or {}).items():
            if name not in name2k:
                continue
            k = name2k[name]; mm = M.members[k]
            for e in (0, 1):
                if end not in ("*", "ij"[e]) or not mm["sock"][e]:
                    continue
                sk = mm["sock"][e]; d = mm["dout"]
                L0 = float(sk["depth_mm"]); L1 = float(s.get("depth", L0))
                w0 = float(sk.get("wall_mm") or 3.0); w1 = float(s.get("wall", w0)); bore = float(sk.get("bore_mm") or JF.BORE[round(d)])
                caps.pull[k, e] = math.pi * d * (min(L1, cap_d * d) if cap_d else L1) * cs["tau"] * fpl
                caps.side[k, e] *= L1 / L0; caps.mom[k, e] *= (L1 / L0) ** 2
                if spec.get("wall_model") and w1 != w0:
                    f = lame(bore, w0) / lame(bore, w1)
                    caps.side[k, e] *= f; caps.mom[k, e] *= f
                dm += JF.collar_g(bore, w1, L1) - JF.collar_g(bore, w0, L0)
        # a 6 x 4 sleeve glued over a 3 mm rod's end, Ls_in of it in a 6.2 socket: pull-out the lesser of the sleeve from the
        # node (pi 6 Ls_in tau, the node's layers) and the rod from the sleeve (pi 3 Ls tau, carbon on carbon: no layer factor);
        # bearing on 6 instead of 3 (E)
        for (name, end), s in (spec.get("sleeve") or {}).items():
            if name not in name2k:
                continue
            k = name2k[name]; mm = M.members[k]
            for e in (0, 1):
                if end not in ("*", "ij"[e]) or not mm["sock"][e] or mm["dout"] > 4:
                    continue
                sk = mm["sock"][e]; L0 = float(sk["depth_mm"]); w0 = float(sk.get("wall_mm") or 3.0)
                Cn = math.pi * 6.0 * (min(s["Ls_in"], cap_d * 6.0) if cap_d else s["Ls_in"]) * cs["tau"] * fpl
                Cr = math.pi * mm["dout"] * (min(s["Ls"], cap_d * mm["dout"]) if cap_d else s["Ls"]) * cs["tau"] * fpl
                kf = float(LM.kfac(np.array([abs(float(Mv.layer_a[k, e] @ Mv.layer_b[k, e]))]), np.array([caps.r[k, e]]),
                                   cs["layer_rule"])[0]) if caps.layers else 1.0
                caps.pull[k, e] = min(Cn, Cr / kf)
                f = 6.0 / mm["dout"]
                caps.side[k, e] *= f * s["Ls_in"] / L0; caps.mom[k, e] *= f * (s["Ls_in"] / L0) ** 2
                dm += s["Ls"] * 0.02513 + JF.collar_g(6.2, w0, s["Ls_in"]) - JF.collar_g(float(sk.get("bore_mm") or 3.2), w0, L0)
        # a rod through a node: both ends' socket checks off (null sockets), the net axial force over the bore checked (E)
        self.through = []
        thr = list(spec.get("through") or [])
        seen = set()
        for md in M.data["members"]:                         # through marks the geometry carries (frames.py)
            for t in md.get("through") or []:
                key = (t["node"], tuple(t["pair"]))
                if key not in seen:
                    seen.add(key); thr.append((t["node"], t["pair"][0], t["pair"][1], t["bore_mm"], t.get("was")))
        for item in thr:
            node, ma, mb, bore_len = item[:4]; was = item[4] if len(item) > 4 else None
            n = M.node_names.index(node); ends = []
            for name in (ma, mb):
                k = name2k[name]; mm = M.members[k]; e = 0 if mm["i"] == n else 1
                caps.pull[k, e] = caps.side[k, e] = caps.mom[k, e] = np.inf
                a = mm["R"][0] if e == 0 else -mm["R"][0]          # a tension member's pull on the node, per unit N
                ends.append((k, e, a))
            u = ends[0][2] / np.linalg.norm(ends[0][2]); d = M.members[ends[0][0]]["dout"]
            Leff = min(bore_len, cap_d * d) if cap_d else bore_len
            cap = math.pi * d * Leff * cs["tau"] * fpl
            body = (was or {}).get("printed_body") or node
            pdir = (M.print_dirs or {}).get(body) or {}
            b = bd.get(body) or pdir.get("build_dir")
            kk = 1.0
            if b is not None and caps.layers:
                b = np.asarray(b, float); b = b / np.linalg.norm(b)
                r = FR.strength_ratio(pdir.get("material")) or 1.0
                kk = float(LM.kfac(np.array([abs(float(u @ b))]), np.array([r]), cs["layer_rule"])[0])
            self.through.append(dict(ends=[(k, e, float(a @ u)) for k, e, a in ends], cap=cap * kk, name=f"{ma}+{mb} through {node}",
                                     k=kk))
        self.caps = caps; self.dm = dm

    def samples(self, raw, buck, su, sw):
        """per sample (util, label) maxima"""
        U = LM.utils(self.M, self.caps, raw, buck)
        S_ = U.shape[0]; flat = U.reshape(S_, -1); kq = np.argmax(flat, 1); um = flat[np.arange(S_), kq]
        lab = [("u", int(q)) for q in kq]
        for t in self.through:
            net = np.abs(sum(raw["N"][:, k] * s for k, e, s in t["ends"])) / t["cap"]
            better = net > um
            um = np.where(better, net, um)
            lab = [("t", t["name"]) if bt else l for bt, l in zip(better, lab)]
        better = su > um
        um = np.where(better, su, um)
        lab = [("s", w) if bt else l for bt, l, w in zip(better, lab, sw)]
        return um, lab

    def label(self, lab):
        kind, q = lab
        if kind == "u":
            mi, c = divmod(q, len(LM.CHECKS))
            return LM.CHECKS[c], self.M.members[mi]["name"]
        if kind == "t":
            return "through-bore glue", q
        return "spring capacity", q


def probes_for(M, drone):
    out = []
    for nm, spec in PROBES[drone].items():
        if spec.get("geoms") and M.geom not in spec["geoms"]:
            continue
        out.append(Probe(M, dict(spec, name=nm)))
    return out


def spring_part(M, sd):
    if any(s["cap"] for s in M.springs):
        su, sw = LM.spring_util(M, sd.astype(float))
    else:
        su, sw = np.zeros(len(sd)), [""] * len(sd)
    return su, sw


def eval_history(M, probes, f, buck, sd):
    """{probe name: (peak util, check, where, sample index)}"""
    su, sw = spring_part(M, sd)
    out = {}; raws = {}
    for p in probes:
        if p.key not in raws:
            raws[p.key] = LM.raw_loads(p.M, f)
        um, lab = p.samples(raws[p.key], buck, su, sw)
        q = int(np.argmax(um)); chk, wh = p.label(lab[q])
        out[p.spec["name"]] = (float(um[q]), chk, wh, q)
    return out


# ------------------------------------------------------------------------------------------------------------- ladders
def hist_path(drone, geom, case, h):
    safe = "".join(ch if ch.isalnum() else "_" for ch in case)[:60]
    return os.path.join(TMP, drone, geom, f"{safe}__{h:g}.npz")


def ladder(drone, geom, stage, log=print):
    st = STAGES[drone][stage]
    M = geom_model(drone, geom); M.geom = geom
    cases = select(M, st["cases"])
    D = LM.Dyn(M, dt=0.05)
    log(f"{drone} {geom}: mass {M.total_mass:.1f} g (dm {M.joint_dm:+.2f} E), cg {np.round(M.cg, 2).tolist()}, w1 {D.w1:.4f} rad/ms, "
        f"{len(cases)} cases x {len(st['heights'])} heights; {'; '.join(M.joint_notes)}")
    os.makedirs(os.path.join(TMP, drone, geom), exist_ok=True)
    meta = dict(drone=drone, geom=geom, mass_g=M.total_mass, dm_g=M.joint_dm, cg=M.cg.tolist(), notes=M.joint_notes, w1=D.w1,
                runs=[])
    mp = os.path.join(TMP, drone, geom, "meta.json")
    if os.path.exists(mp):
        old = json.load(open(mp)); meta["runs"] = old.get("runs", [])
    done = {(r["case"], r["h"]) for r in meta["runs"]}
    for c in cases:
        for h in st["heights"]:
            if (c["name"], h) in done and os.path.exists(hist_path(drone, geom, c["name"], h)):
                continue
            t0 = time.time()
            H = D.run(c["d"], math.sqrt(2 * G * h / 100.0))
            f = H["f"]; big = float(np.nanmax(np.abs(f)))
            dt_ = np.float16 if big < 6.0e4 else np.float32
            np.savez_compressed(hist_path(drone, geom, c["name"], h), f=f.astype(dt_), buck=H["buck"].astype(np.float32),
                                sd=H["sd"].astype(np.float32), t=H["t"].astype(np.float32))
            meta["runs"].append(dict(case=c["name"], kind=c.get("kind_l"), h=h, s=round(time.time() - t0, 1),
                                     unconverged=int(H["unconverged"]), ke_end=float(H["ke"][-1] / H["ke0"])))
            json.dump(meta, open(mp, "w"), indent=1)
            log(f"  {c['name'][:48]:48s} {h:6.1f} cm  {time.time() - t0:5.1f} s", flush=True)
    return meta


def qs(drone, geom, log=print):
    """the QS path of every case (the fast screen; its capacity reads are in score)"""
    M = geom_model(drone, geom); M.geom = geom
    out = []
    t0 = time.time()
    for c in LM.case_set(M):
        p = LM.qs_path(M, c)
        out.append(dict(name=c["name"], kind=c.get("kind_l"), segs=[{k: v for k, v in s.items() if k != "buckled"} for s in p["segs"]],
                        end=p["end"]))
    os.makedirs(os.path.join(TMP, drone, geom), exist_ok=True)
    pickle.dump(out, open(os.path.join(TMP, drone, geom, "qs.pkl"), "wb"))
    log(f"{drone} {geom} QS paths: {len(out)} cases, {time.time() - t0:.0f} s")


def qs_first(M, probe, path, n=16, n_bis=24):
    segs = path["segs"]
    if not segs:
        return None
    for seg in segs:
        l0, l1 = seg["l0"], seg["l1"]
        if l1 >= 1e5 - 1 or not np.isfinite(l1):
            l1 = min(l0 + max(50.0, 4 * (l1 - l0) if np.isfinite(l1) else 50.0), 1e5)
        def at(lams):
            lams = np.asarray(lams, float)
            f = seg["f0"][None] + lams[:, None, None] * seg["fF"][None]
            sd = seg["s0"][None] + lams[:, None, None] * seg["sF"][None]
            su, sw = spring_part(M, sd)
            um, lab = probe.samples(LM.raw_loads(probe.M, f), None, su, sw)
            return um, lab
        g = np.linspace(l0, l1, n + 1)[1:]
        um, lab = at(g)
        hit = np.where(um >= 1.0)[0]
        if not len(hit):
            continue
        j = int(hit[0]); lo = g[j - 1] if j > 0 else l0; hi = g[j]
        for _ in range(n_bis):
            mid = 0.5 * (lo + hi)
            if at([mid])[0][0] < 1.0:
                lo = mid
            else:
                hi = mid
        um, lab = at([hi])
        W = seg["W0"] + seg["uFF"] * (hi ** 2 - l0 ** 2) / 2.0
        v = math.sqrt(2 * max(W, 0.0) / M.total_mass)
        chk, wh = probe.label(lab[0])
        return dict(h=100 * v * v / (2 * G), check=chk, where=wh)
    seg = segs[-1]
    W = seg["W0"] + seg["uFF"] * (seg["l1"] ** 2 - seg["l0"] ** 2) / 2.0
    v = math.sqrt(2 * max(W, 0.0) / M.total_mass)
    return dict(h=100 * v * v / (2 * G), check="none to " + path["end"], where="", open=True)


# ------------------------------------------------------------------------------------------------------------- scoring
def score_geom(drone, geom, stage=None, log=print):
    """every probe of the field on one stored geometry: per probe per case the ladder height, and the worst over the cases"""
    M = geom_model(drone, geom); M.geom = geom
    probes = probes_for(M, drone)
    mp = os.path.join(TMP, drone, geom, "meta.json")
    res = dict(geom=geom, mass_g=round(M.total_mass, 2), dm_g=round(M.joint_dm, 2), cg=np.round(M.cg, 2).tolist(),
               notes=M.joint_notes, probes={}, qs={})
    if os.path.exists(mp):
        meta = json.load(open(mp))
        runs = meta["runs"]
        if stage:
            hs_ok = set(STAGES[drone][stage]["heights"])
            runs = [r for r in runs if r["h"] in hs_ok]
        by_case = {}
        for r in runs:
            pth = hist_path(drone, geom, r["case"], r["h"])
            if not os.path.exists(pth):
                continue
            Z = np.load(pth)
            ev = eval_history(M, probes, Z["f"].astype(np.float64), Z["buck"].astype(np.float64), Z["sd"].astype(np.float64))
            by_case.setdefault(r["case"], {"kind": r.get("kind"), "runs": []})["runs"].append((r["h"], ev, float(Z["t"][0])))
        for p in probes:
            nm = p.spec["name"]; rows = []
            for case, d in by_case.items():
                rr = sorted(d["runs"], key=lambda x: x[0])
                hs = [x[0] for x in rr]; us = [max(x[1][nm][0], 1e-6) for x in rr]
                h, flag = LM.ladder_height(hs, us)
                # the run nearest the break names the joint
                q = int(np.argmin([abs(u - 1.0) for u in us]))
                rows.append(dict(case=case, kind=d["kind"], h=round(h, 1), flag=flag, check=rr[q][1][nm][1], where=rr[q][1][nm][2],
                                 us=[round(u, 3) for u in us], hs=hs))
            rows.sort(key=lambda x: x["h"])
            res["probes"][nm] = dict(worst=rows[0]["h"] if rows else None, flag=rows[0]["flag"] if rows else "",
                                     case=rows[0]["case"] if rows else None, check=rows[0]["check"] if rows else None,
                                     where=rows[0]["where"] if rows else None, low=rows[:6], dm_probe=round(p.dm, 2), dm_total=round(M.joint_dm + p.dm, 2))
    qp = os.path.join(TMP, drone, geom, "qs.pkl")
    if os.path.exists(qp):
        paths = pickle.load(open(qp, "rb"))
        for p in probes:
            rows = []
            for path in paths:
                r = qs_first(M, p, path)
                if r:
                    rows.append(dict(case=path["name"], kind=path["kind"], **{k: (round(v, 1) if isinstance(v, float) else v) for k, v in r.items()}))
            rows.sort(key=lambda x: x["h"])
            res["qs"][p.spec["name"]] = dict(worst=rows[0]["h"], case=rows[0]["case"], check=rows[0]["check"], where=rows[0]["where"],
                                             low=rows[:4], dm_total=round(M.joint_dm + p.dm, 2))
    return res


def score(drone, stage, geoms=None, log=print):
    out_p = os.path.join(HERE, f"results_{drone}.json")
    J = json.load(open(out_p)) if os.path.exists(out_p) else {}
    J.setdefault(stage, {})
    geoms = geoms or sorted(d for d in os.listdir(os.path.join(TMP, drone)) if os.path.isdir(os.path.join(TMP, drone, d)))
    for g in geoms:
        if g not in GEOM[drone]:
            continue
        t0 = time.time()
        r = score_geom(drone, g, stage)
        J[stage][g] = r
        json.dump(J, open(out_p, "w"), indent=1, default=float)
        best = sorted(((v["worst"] or 0, k) for k, v in r["probes"].items()), reverse=True)[:3]
        log(f"{g:14s} dm {r['dm_g']:+6.2f} g  base {r['probes'].get('c0', {}).get('worst')} "
            f"({r['probes'].get('c0', {}).get('case', '')[:24]} {r['probes'].get('c0', {}).get('where')})  best {best}  "
            f"[{time.time() - t0:.0f} s]", flush=True)
    return J


# --------------------------------------------------------------------------------------- the full v2 run on one candidate
BRACKET = {"low": dict(tau=4.0, rate=1.0, bearing=30.0), "high": dict(tau=8.0, rate=1.4)}   # landing_field.py's v2 low / high


def probe_spec(drone, name, caps_over=None):
    """a probe of the field (or a '+'-joined list of them, merged) as one spec"""
    spec = {}
    for nm in name.split("+"):
        p = PROBES[drone][nm]
        for k, v in p.items():
            if k in ("sock", "sleeve", "bdir", "bdir_sock", "caps"):
                spec.setdefault(k, {}).update(v)
            elif k == "dm":
                spec["dm"] = spec.get("dm", 0.0) + v
            elif k != "what":
                spec[k] = v
    if caps_over:
        spec["caps"] = dict(spec.get("caps", {}), **caps_over)
    spec["name"] = name
    return spec


def full(drone, geom, pname, caps_over=None, log=print, n_top=3, n_max=4, thresh=0.95, n_more=3, tilt30=False):
    """landing_model.run_v2 on one candidate, its checks those of the probe (the through-bore, the sleeve, a print direction):
    the QS pass over every case, every case dropped at 0.3 x the QS worst (8 to 40 cm), the top n_top solved by secant in
    sqrt(h), every case dropped again at the worst height and any unsolved one at or over 0.95 solved too. On o0 / s0 with c0
    it is run_v2 itself (the check: 17.2 / 23.1 cm). Every number F"""
    M = geom_model(drone, geom); M.geom = geom
    P = Probe(M, probe_spec(drone, pname, caps_over))
    t0 = time.time()
    rows = []
    cases = LM.case_set(M)
    if tilt30:          # Spark 4 Dec: "more just landing"; the target (DEFAULT) any tilt up to 30 deg: the eight faces at 30 too
        cases += LM.case_set(M, tilt=30.0, corners=False, flat=False, foot_tilt=None)
    for c in cases:
        r = qs_first(M, P, LM.qs_path(M, c))
        rows.append(dict(case=c["name"], kind=c.get("kind_l"), h_qs=round(r["h"], 1), check=r["check"], where=r["where"], c=c))
    rows.sort(key=lambda x: x["h_qs"]); wq = rows[0]
    log(f"  {drone} {geom} {pname}: mass {M.total_mass + P.dm:.1f} g (dm {M.joint_dm + P.dm:+.2f}); QS worst {wq['h_qs']} cm "
        f"{wq['case'][:30]} ({wq['check']} {wq['where']}) [{time.time() - t0:.0f} s]", flush=True)
    D = LM.Dyn(M, dt=0.05)

    def drop(c, h):
        H = D.run(c["d"], math.sqrt(2 * G * h / 100.0))
        su, sw = spring_part(M, H["sd"].astype(float))
        um, lab = P.samples(LM.raw_loads(P.M, H["f"]), H["buck"], su, sw)
        q = int(np.argmax(um)); chk, wh = P.label(lab[q])
        return float(um[q]), chk, wh

    def adaptive(c, h0):
        runs = []; h = h0
        for _ in range(n_max):
            u, chk, wh = drop(c, h); runs.append((h, u, chk, wh))
            if abs(u - 1.0) < 0.04:
                break
            if len(runs) == 1:
                hn = h / max(u, 1e-3) ** 2
            else:
                (ha, ua), (hb, ub) = [(r_[0], r_[1]) for r_ in runs[-2:]]
                va, vb = math.sqrt(ha), math.sqrt(hb)
                vn = vb + (1.0 - ub) * (vb - va) / (ub - ua) if abs(ub - ua) > 1e-6 else vb / max(ub, 1e-3)
                hn = max(vn, 0.1) ** 2
            h = float(np.clip(hn, 0.35 * h, 2.8 * h))
        pts = sorted(runs, key=lambda r_: r_[0])
        hs_ = [r_[0] for r_ in pts]; us = [max(r_[1], 1e-6) for r_ in pts]
        hh = pts[0][0] / us[0] ** 2 if len(pts) == 1 else LM.ladder_height(hs_, us)[0]
        last = min(runs, key=lambda r_: abs(r_[1] - 1.0))
        return hh, last, runs
    hs = float(np.clip(0.3 * wq["h_qs"], 8.0, 40.0))
    for x in rows:
        x["u_screen"], x["screen_check"], x["screen_where"] = drop(x["c"], hs)
    top = sorted(rows, key=lambda x: -x["u_screen"])[:n_top]
    log(f"    screen at {hs:.1f} cm: " + ", ".join(f"{x['case'][:20]} {x['u_screen']:.2f}" for x in top) + f" [{time.time() - t0:.0f} s]",
        flush=True)
    out = []
    for x in top:
        h, last, runs = adaptive(x["c"], float(np.clip(hs / max(x["u_screen"], 0.05) ** 2, 4.0, 200.0)))
        out.append(dict(case=x["case"], kind=x["kind"], h_cm=round(h, 1), check=last[2], where=last[3], h_qs=x["h_qs"],
                        runs=[(round(a, 1), round(b, 3), cc, w) for a, b, cc, w in runs]))
        log(f"    dyn {x['case'][:40]:40s} {h:6.1f} cm  {last[2]} {last[3]} [{time.time() - t0:.0f} s]", flush=True)
    hw = min(d["h_cm"] for d in out)
    conf = []
    for x in rows:
        u, chk, wh = drop(x["c"], hw); conf.append((x["case"], round(u, 3), chk, wh))
    done = {d["case"] for d in out}
    more = [c_ for c_ in sorted(conf, key=lambda c_: -c_[1]) if c_[0] not in done and c_[1] >= thresh][:n_more]
    log(f"    confirm at {hw:.1f} cm: " + ", ".join(f"{c_[0][:20]} {c_[1]:.2f}" for c_ in sorted(conf, key=lambda c_: -c_[1])[:5]),
        flush=True)
    for name, u, _, _ in more:
        x = next(r_ for r_ in rows if r_["case"] == name)
        h, last, runs = adaptive(x["c"], float(np.clip(hw / max(u, 0.05) ** 2, 4.0, 200.0)))
        out.append(dict(case=name, kind=x["kind"], h_cm=round(h, 1), check=last[2], where=last[3], h_qs=x["h_qs"], from_confirm=True,
                        runs=[(round(a, 1), round(b, 3), cc, w) for a, b, cc, w in runs]))
        log(f"    dyn (confirm) {name[:40]:40s} {h:6.1f} cm  {last[2]} {last[3]}", flush=True)
    w = min(out, key=lambda d: d["h_cm"])
    res = dict(drone=drone, geom=geom, probe=pname, caps_over=caps_over, tilt30=tilt30, mass_g=round(M.total_mass + P.dm, 1),
               worst_mps=round(math.sqrt(2 * G * w["h_cm"] / 100.0), 2),
               dm_g=round(M.joint_dm + P.dm, 2), cg=np.round(M.cg, 2).tolist(), worst_cm=w["h_cm"], worst_case=w["case"],
               worst_check=w["check"], worst_where=w["where"], qs_worst_cm=wq["h_qs"], qs_case=wq["case"], cases=out,
               screen=[{k: v for k, v in x.items() if k != "c"} for x in rows], confirm=conf, s=round(time.time() - t0),
               tag="F (dm E)")
    log(f"  => {drone} {geom} {pname}: worst {w['h_cm']} cm, {w['case'][:30]} ({w['check']} {w['where']}) [{time.time() - t0:.0f} s]",
        flush=True)
    tag = ("" if not caps_over else "__" + "_".join(f"{k}{v:g}" for k, v in sorted(caps_over.items()))) + ("__t30" if tilt30 else "")
    out_p = os.path.join(HERE, "full", f"{drone}__{geom}__{pname}{tag}.json")
    os.makedirs(os.path.dirname(out_p), exist_ok=True)
    json.dump(res, open(out_p, "w"), indent=1, default=float)
    return res


if __name__ == "__main__":
    cmd, drone = sys.argv[1], sys.argv[2]
    if cmd == "ladder":
        for g in sys.argv[3].split(","):
            ladder(drone, g, sys.argv[4])
    elif cmd == "stage":                  # stage <drone> <geoms> <stage>: the ladders, the QS paths, the scores
        gs = sys.argv[3].split(",")
        for g in gs:
            ladder(drone, g, sys.argv[4])
            score(drone, sys.argv[4], [g])
        for g in gs:
            if not os.path.exists(os.path.join(TMP, drone, g, "qs.pkl")):
                qs(drone, g)
        score(drone, sys.argv[4], gs)
    elif cmd == "full":                   # full <drone> <geom> <probe[+probe]> [low|high]
        full(drone, sys.argv[3], sys.argv[4], BRACKET.get(sys.argv[5]) if len(sys.argv) > 5 else None, tilt30="t30" in sys.argv[5:])
    elif cmd == "crash":                  # crash <drone> <geoms>: T4 (impact.py, pinned, corners) on each geometry, the frame
        import impact as IM               # model's own capacities; a through-bore is not in T4 (its sockets are null): noted
        for g in sys.argv[3].split(","):
            M = geom_model(drone, g); t0 = time.time()
            r = IM.t4(M, "pinned", corners=True)
            w = r["v_survive_min_mps"]; cr = r.get("corners", {})
            res = dict(drone=drone, geom=g, v_min_mps=w["value"], case=w["case"], failure=w["failure"],
                       v_mean_mps=r["v_survive_mean_mps"], corner_v_min_mps=cr.get("v_survive_min_mps"),
                       corner_case=cr.get("case"), corner_failure=cr.get("failure"), pass_1p5=bool(w["value"] >= 1.5),
                       through=[t["through"] for t in M.data["members"] if t.get("through")], tag="F")
            os.makedirs(os.path.join(HERE, "full"), exist_ok=True)
            json.dump(res, open(os.path.join(HERE, "full", f"{drone}__{g}__t4.json"), "w"), indent=1, default=float)
            print(f"{drone} {g}: T4 v_min {w['value']:.2f} m/s ({w['case'][:50]}; {(w['failure'] or {}).get('check')} "
                  f"{(w['failure'] or {}).get('where')}), corners {cr.get('v_survive_min_mps')} [{time.time() - t0:.0f} s]", flush=True)
    elif cmd == "fit":                    # fit <drone> <geoms>: the changed carbon against every part, the sensor fields
        from duet.joints import fit as FT
        for g in sys.argv[3].split(","):
            r = FT.fit(drone, g)
            print(drone, g, json.dumps(r["members"])[:600], json.dumps(r["fields"]), flush=True)
    elif cmd == "qs":
        qs(drone, sys.argv[3])
    elif cmd == "cases":
        M = geom_model(drone, sys.argv[3] if len(sys.argv) > 3 else list(GEOM[drone])[0])
        for c in LM.case_set(M):
            print(repr(c["name"]), c.get("kind_l"), np.round(c["d"], 3).tolist())
        print("probes", len(PROBES[drone]), "geoms", len(GEOM[drone]), M.layer_note)
    elif cmd == "score":
        score(drone, sys.argv[3], sys.argv[4].split(",") if len(sys.argv) > 4 else None)
