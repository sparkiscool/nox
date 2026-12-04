"""Overseer rebuild from the loads (Spark 4 Dec: "every single place where we use a carbon rod needs to be geometrically optimal,
the least number of rods, structurally sound"): member removal and downsizing on a ground structure, in the frame model.

Start: a frame json whose members are every candidate (the build's ground structure: the drum, the core and carrier ties, the head's
candidate supports, the pods' arms, chords, spokes and lateral braces). Then a greedy pass, mirror pair by mirror pair, heaviest first:
take the pair out; if every gate still holds keep it out, else try it one section down (a 6 x 4 tube to a 3.0 x 1.5 rod in a 15 mm
socket); repeat until a whole pass changes nothing. Gates (each evaluated on the trial frame, cheapest first):

  1. no mechanism: the pin-jointed truss (printed nodes and bodies rigid, every member a two-force link) has no motion but the six
     rigid ones (the drawn PCTG bars are links too; the crush tips and the pack are left out); every node keeps three members
  2. cut lengths: 3 mm rods <= 418 mm (420 sticks), 6 x 4 tubes <= 1000
  3. T5 (pack held, as run_struct): every sensor >= 100 Hz (FC, L2, cameras); every pod's first mode >= POD_HZ (the 1P band's top
     plus 15 %) and its member directions span three ways (the smallest singular value of their unit vectors >= POD_SV)
  4. T3 flight cases (6 g flat, rough, side): worst utilisation <= FLIGHT_UTIL; every T3 case (the 35 g crash and corner hits
     too): every socket check (pull-out, side, moment, the print-layer rule on) <= SOCKET_UTIL, the printed parts hold
  5. the cage shell stays closed (nox/system_check.py's ray test: every ray from the centroid meets a triangle of cage rods, but
     through the bottom rim opening), as the shell rule asks
  6. T4 (pinned Euler, the print-layer rule on): crash speed min, mean and corner each >= CRASH_FRAC x the reference

Masses: a removed member takes its carbon (half to each end node, as design.bodies lumps it) and its two socket bodies (E per
section) off its nodes. Tags: frame model on C geometry and E masses (the repo's F; written E here, as run_struct does).

    python3 -m duet.overseer.ground <ground.frame.json> <ground.assembly.json> --out <json> [--fixed a,b] [--drop a,b] [--ref x,y,z]
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, copy, time, argparse
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import frame as F           # noqa: E402
import impact as IM         # noqa: E402
import pod_stiffness as PS  # noqa: E402

POD_HZ = 168.4 * 1.15       # the 1P band's top (T2: full throttle 168.4 Hz) plus the research's 15 %
POD_SV = 0.35               # pod members' unit directions: smallest singular value (0 = all in one plane)
FLIGHT_UTIL = 1.0
SOCKET_UTIL = 1.0
SOCKET_CHECKS = ("pullout_i", "pullout_j", "side_i", "side_j", "moment_i", "moment_j")
CRASH_FRAC = 0.95
SENSOR_HZ = 100.0
CUT = {"rod": 418.0, "tube": 1000.0}
SOCK_G = {"rod3d": 0.5, "rod3": 0.8, "tube64t": 1.4, "tube64s": 1.7, "tube64": 2.0, "tube64m": 2.0}   # one socket body, g (E)
DOWN = {"tube64": "rod3", "tube64t": "rod3", "tube64s": "rod3", "tube64m": "rod3", "rod3": "rod3d"}


def is_rod(sec):
    return sec.startswith("rod")


def fib_dirs(n):
    i = np.arange(n) + 0.5; phi = np.arccos(1 - 2 * i / n); th = np.pi * (1 + 5 ** 0.5) * i
    return np.stack([np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)], 1)


def shell_gap(N, E, ring, n=2000):
    """nox/system_check.py cage_shell's test on cage nodes N and cage rods E (index pairs), the one opening a ring of node indexes:
    the share of rays from the centroid that meet no triangle of rods and do not pass through the opening"""
    adj = {i: set() for i in range(len(N))}
    for a, b in E:
        adj[a].add(b); adj[b].add(a)
    tris = sorted({tuple(sorted((a, b, c))) for a, b in E for c in adj[a] & adj[b]})
    c0 = N.mean(0); D = fib_dirs(n)
    P = N[list(ring)]; pc = P.mean(0); nrm = np.linalg.svd(P - pc)[2][2]
    den = D @ nrm; t = ((pc - c0) @ nrm) / np.where(np.abs(den) > 1e-12, den, np.nan)
    X = c0 + t[:, None] * D; e1 = P[0] - pc; e1 /= np.linalg.norm(e1); e2 = np.cross(nrm, e1)
    ang = np.arctan2((P - pc) @ e2, (P - pc) @ e1); Q = 1.02 * (P - pc)[np.argsort(ang)] @ np.stack([e1, e2], 1)
    xy = (X - pc) @ np.stack([e1, e2], 1); inside = np.zeros(n, bool)
    for i in range(len(Q)):
        a_, b_ = Q[i], Q[(i + 1) % len(Q)]
        cr = ((a_[1] > xy[:, 1]) != (b_[1] > xy[:, 1])) & (xy[:, 0] < (b_[0] - a_[0]) * (xy[:, 1] - a_[1]) / (b_[1] - a_[1] + 1e-12) + a_[0])
        inside ^= cr
    skip = inside & (t > 0)
    hit = np.zeros(n, bool)
    for a, b, c in tris:
        e1_, e2_ = N[b] - N[a], N[c] - N[a]; pv = np.cross(D, e2_); det = pv @ e1_
        ok = np.abs(det) > 1e-12; inv = np.where(ok, 1 / np.where(ok, det, 1), 0)
        tv = c0 - N[a]; u = (pv @ tv) * inv; qv = np.cross(tv, e1_); v = (D @ qv) * inv; tt = (qv @ e2_) * inv
        hit |= ok & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (tt > 0)
    return float((~hit & ~skip).mean())


def mirror_names(d):
    X = np.array(d["nodes"], float); nn = d["node_names"]; mm = {}
    for i, n in enumerate(nn):
        q = X[i] * [1, -1, 1]
        j = int(np.argmin(np.linalg.norm(X - q, axis=1)))
        mm[n] = nn[j] if np.linalg.norm(X[j] - q) < 1.0 else n
    return mm


def groups_of(d):
    mm = mirror_names(d); nn = d["node_names"]
    name = {frozenset((nn[m["i"]], nn[m["j"]])): m["name"] for m in d["members"]}
    out, seen = [], set()
    for m in d["members"]:
        if m["name"] in seen:
            continue
        a, b = nn[m["i"]], nn[m["j"]]
        twin = name.get(frozenset((mm[a], mm[b])))
        g = tuple(sorted({m["name"], twin} - {None}))
        seen.update(g); out.append(g)
    return out


class Ground:
    def __init__(self, frame_path, asm_path, ref=None, log=print):
        self.d0 = json.load(open(frame_path)); self.asm = asm_path; self.log = log
        self.nn = self.d0["node_names"]; self.X = np.array(self.d0["nodes"], float)
        self.by = {m["name"]: m for m in self.d0["members"]}
        self.groups = groups_of(self.d0)
        self.secs = self.d0["sections"]
        for s in self.secs.values():                  # the frame file drops the "printed" flag: a PCTG bar is a printed span (no
            if str(s.get("material", "")).startswith("pctg"):     # cut, no sockets, never removed by the greedy)
                s["printed"] = True
        self.ref = ref; self.allow_mech = 0; self.sensor_floor = {}
        kinds = self.d0.get("node_kinds", [])
        self.cage_ix = [i for i, k in enumerate(kinds) if k == "cage"]
        pos = {i: j for j, i in enumerate(self.cage_ix)}
        self.ring = [pos[self.nn.index(f"B{k}")] for k in range(8) if f"B{k}" in self.nn and self.nn.index(f"B{k}") in pos]
        self.cache = {}

    # ------------------------------------------------------------------ the trial frame
    def L(self, m):
        return float(np.linalg.norm(self.X[m["j"]] - self.X[m["i"]]))

    def member_g(self, name, sec):
        m = self.by[name]; s = self.secs[sec]
        return max(self.L(m) - 20.0, 5.0) * s["g_per_mm"] + 2 * SOCK_G.get(sec, 0.0)

    def frame(self, keep, sec):
        d = copy.deepcopy(self.d0)
        body_of = {}
        for b in d["rigid_bodies"]:
            for i in b["nodes"]:
                body_of[i] = b
        mass = {mm["node"]: mm for mm in d["masses"]}
        mem = []
        for m in d["members"]:
            s0 = m["section"]
            if m["name"] in keep:
                s1 = sec.get(m["name"], s0)
                if s1 != s0:
                    m = dict(m, section=s1)
                    dg = (self.member_g(m["name"], s1) - self.member_g(m["name"], s0)) / 2
                    for e in ("socket_i", "socket_j"):
                        if m.get(e):
                            m[e] = dict(m[e], depth_mm=self.sock_depth(s1), bore_mm=3.2 if is_rod(s1) else 6.2)
                    self._shift(d, body_of, mass, m, dg)
                mem.append(m)
            else:
                self._shift(d, body_of, mass, m, -self.member_g(m["name"], s0) / 2)
        d["members"] = mem
        return d

    @staticmethod
    def sock_depth(sec):
        return {"rod3d": 9.0, "rod3": 15.0, "tube64t": 12.0, "tube64s": 15.0, "tube64": 18.0, "tube64m": 18.0}.get(sec, 15.0)

    def _shift(self, d, body_of, mass, m, dg):
        for e in ("i", "j"):
            i = m[e]
            if i in body_of:
                body_of[i]["mass_g"] = max(1.0, body_of[i]["mass_g"] + dg)
            elif i in mass:
                mass[i]["mass_g"] = max(0.5, mass[i]["mass_g"] + dg)

    # ------------------------------------------------------------------ gates
    def mechanisms(self, d):
        """pin-jointed truss: free nodes 3 dof, rigid bodies 6 (the pack left out), tips and bar-only nodes left out"""
        nn = d["node_names"]; X = np.array(d["nodes"], float)
        body_of = {}; bodies = [b for b in d["rigid_bodies"] if b["name"] != "pack"]
        for b in bodies:
            for i in b["nodes"]:
                body_of[i] = b["name"]
        # carbon and the drawn PCTG bars (a 12 x 12 bar's EA, 248 kN, is a link as stiff as a 3 mm tube's); TPU and softer left out.
        # A node held only by its bar (the rear camera's bracket, printed with RB) is part of that print: left out, its stiffness
        # is the sensor gate's (T5 >= 100 Hz) on the frame model with the node's bending
        carb = {}
        for m in d["members"]:
            if not self.secs[m["section"]].get("printed") and self.secs[m["section"]]["E"] > 10000:
                for e in ("i", "j"):
                    carb[m[e]] = carb.get(m[e], 0) + 1
        truss = [m for m in d["members"] if self.secs[m["section"]]["E"] > 1000 and (not self.secs[m["section"]].get("printed")
                 or all(carb.get(m[e], 0) or m[e] in body_of for e in ("i", "j")))]
        used = {}
        for m in truss:
            for e in ("i", "j"):
                used[m[e]] = used.get(m[e], 0) + 1
        free = [i for i in range(len(nn)) if i not in body_of and used.get(i, 0) > 0]
        col = {}; n = 0
        for i in free:
            col[i] = n; n += 3
        bcol = {}
        for b in bodies:
            bcol[b["name"]] = (n, np.asarray(b["cg"], float)); n += 6
        C = np.zeros((len(truss), n))

        def row(i, e, sgn, r):
            if i in body_of:
                c0, cg = bcol[body_of[i]]
                r[c0:c0 + 3] += sgn * e
                r[c0 + 3:c0 + 6] += sgn * np.cross(X[i] - cg, e)
            else:
                r[col[i]:col[i] + 3] += sgn * e
        for k, m in enumerate(truss):
            e = X[m["j"]] - X[m["i"]]; e /= np.linalg.norm(e)
            row(m["i"], e, -1.0, C[k]); row(m["j"], e, 1.0, C[k])
        # scale: rotations in rad x 100 mm so the singular values compare
        sv = np.linalg.svd(C, compute_uv=False)
        rank = int((sv > 1e-8 * sv.max()).sum())
        low = [i for i in free if used.get(i, 0) < 3]
        return dict(mechanisms=n - 6 - rank, dof=n, members=len(truss), under3=[nn[i] for i in low])

    def shell(self, d):
        """the cage shell's open share on this trial frame (cage nodes, cage rods between them, the bottom rim the one opening)"""
        if len(self.ring) < 3:
            return 0.0
        pos = {i: j for j, i in enumerate(self.cage_ix)}
        E = [(pos[m["i"]], pos[m["j"]]) for m in d["members"] if m["role"] == "cage" and m["i"] in pos and m["j"] in pos]
        return round(shell_gap(self.X[self.cage_ix], E, self.ring), 4)

    def cuts(self, d):
        bad = []
        for m in d["members"]:
            s = m["section"]
            if self.secs[s].get("printed") or self.secs[s]["E"] < 10000:
                continue
            Lc = self.L(m) - 6.0          # centre to centre less the two socket stops (E, about 3 each: the cut list is the build's)
            if Lc > CUT["rod" if is_rod(s) else "tube"]:
                bad.append((m["name"], round(Lc, 1)))
        return bad

    def evaluate(self, keep, sec, full=True):
        key = (frozenset(keep), frozenset(sec.items()))
        if key in self.cache:
            return self.cache[key]
        d = self.frame(keep, sec)
        out = dict(ok=False, why=None)
        mech = self.mechanisms(d); out["mech"] = mech
        if mech["mechanisms"] > self.allow_mech or mech["under3"]:
            out["why"] = f"mechanism {mech['mechanisms']} {mech['under3']}"; self.cache[key] = out; return out
        cb = self.cuts(d)
        if cb:
            out["why"] = f"cut {cb}"; self.cache[key] = out; return out
        out["shell_gap"] = self.shell(d)
        if out["shell_gap"] > 0.0:
            out["why"] = f"shell open {100 * out['shell_gap']:.1f} %"; self.cache[key] = out; return out
        model = F.Model(d, layers=True, assembly=self.asm)
        r5 = F.t5(model)
        sens = {s["name"]: s.get("first_mode_hz") for s in r5["sensors"]}
        out["sensors"] = sens
        lo = [k for k, v in sens.items() if v is None or v < self.sensor_floor.get(k, SENSOR_HZ)]
        if lo:
            out["why"] = f"sensor {lo} {[sens[k] for k in lo]}"; self.cache[key] = out; return out
        ps = PS.pods(model)
        pods = []
        for pr in ps["pods"]:
            ref = model.node_names.index(pr["node"])
            dirs = [PS._unit(model.X[m["j"] if m["i"] == ref else m["i"]] - model.X[ref]) for m in model.members if ref in (m["i"], m["j"])]
            sv = float(np.linalg.svd(np.array(dirs), compute_uv=False).min()) if len(dirs) >= 3 else 0.0
            pods.append(dict(node=pr["node"], hz=pr.get("first_pod_mode_hz"), sv=round(sv, 3), lat=pr["lateral_N_per_mm"],
                             vert=pr["vertical_N_per_mm"], hub=pr.get("hub_lateral_N_per_mm"), tors=pr["torsion_arm_axis_Nm_per_rad"]))
        out["pods"] = pods
        bad = [p for p in pods if (p["hz"] or 0) < POD_HZ or p["sv"] < POD_SV]
        if bad:
            out["why"] = f"pod {[(p['node'], p['hz'], p['sv']) for p in bad]}"; self.cache[key] = out; return out
        r3 = F.t3(model, "full")
        fl = [c for c in r3["cases"] if c["kind"] in ("landing", "rough", "side")]
        out["flight_util"] = round(max(c["util_max"] for c in fl), 3)
        if out["flight_util"] > FLIGHT_UTIL:
            w = max(fl, key=lambda c: c["util_max"])
            out["flight_weak"] = sorted(((c["util_max"], c.get("worst_member") or "", c.get("worst_check") or "") for c in fl
                                         if c["util_max"] > FLIGHT_UTIL), reverse=True)
            out["why"] = f"flight util {out['flight_util']} ({w['name'][:40]})"; self.cache[key] = out; return out
        sk = {n: max(u[q] for q in SOCKET_CHECKS) for n, u in r3["member_util"].items()}
        ws = max(sk, key=sk.get); out["socket_util"] = round(sk[ws], 3)
        if sk[ws] > SOCKET_UTIL:
            out["socket_weak"] = sorted(((v, n, max(SOCKET_CHECKS, key=lambda q: r3["member_util"][n][q])) for n, v in sk.items()
                                         if v > SOCKET_UTIL), reverse=True)
            out["why"] = f"socket util {sk[ws]} ({ws})"; self.cache[key] = out; return out
        if full:
            r4 = IM.t4(model, "pinned")
            out["crash"] = dict(min=r4["v_survive_min_mps"]["value"], mean=r4["v_survive_mean_mps"],
                                corner=(r4.get("corners") or {}).get("v_survive_min_mps"),
                                fail=r4["v_survive_min_mps"]["failure"].get("where"))
            weak = []
            for kind, cases in (("dir", r4.get("directions") or []), ("corner", (r4.get("corners") or {}).get("cases") or [])):
                for x in cases:                               # directions: v_survive_mps, first_failure; corners: v, failure
                    ff = x.get("first_failure") or x.get("failure") or {}
                    v = x.get("v_survive_mps", x.get("v"))
                    if v is not None:
                        weak.append((float(v), kind, ff.get("where") or "", ff.get("check") or ""))
            out["crash_weak"] = sorted(weak)
            if self.ref:
                rmin, rmean, rcor = self.ref
                c = out["crash"]
                if c["min"] < CRASH_FRAC * rmin or c["mean"] < CRASH_FRAC * rmean or (c["corner"] or 0) < CRASH_FRAC * rcor:
                    out["why"] = f"crash {c}"; self.cache[key] = out; return out
        out["ok"] = True
        out["mass_g"] = round(sum(self.member_g(n, sec.get(n, self.by[n]["section"])) for n in keep), 1)
        out["rods"] = sum(1 for n in keep if is_rod(sec.get(n, self.by[n]["section"])) and not self.secs[sec.get(n, self.by[n]["section"])].get("printed"))
        out["tubes"] = sum(1 for n in keep if not is_rod(sec.get(n, self.by[n]["section"])) and not self.secs[sec.get(n, self.by[n]["section"])].get("printed"))
        self.cache[key] = out
        return out

    # ------------------------------------------------------------------ the greedy
    def band_clearance(self):
        """every member but the arms' (they hold the pods under the discs): rod surface to the nearest swept band (the repo's 12)"""
        sys.path.insert(0, ROOT)
        from duet.lib import geom as G
        out = {}
        discs = [p["disc"] for p in self.d0.get("protected", []) if p.get("disc")]
        for m in self.d0["members"]:
            if m["role"] == "arm" or not discs:
                continue
            pa, pb = self.X[m["i"]], self.X[m["j"]]
            r = self.secs[m["section"]]["d_out"] / 2
            out[m["name"]] = round(min(G.seg_to_disc(pa, pb, np.asarray(q["centre"], float), q["r_mm"], q["half_h_mm"]) for q in discs) - r, 2)
        return out

    def size_up(self, keep, sec, fixed, bc, max_it=16):
        """sizing before removal: while only the crash gate fails, the member that fails first in the failing gate's weakest hit
        (min: every direction; corner: the corner hits; mean: the weakest direction not already at its largest) goes one size up
        with its mirror twin: a socket check (moment, pull-out, bearing) on a 9 mm socket -> 15 mm; otherwise 3 mm -> 6 x 4 (12 mm
        sockets) -> 6 x 4 (18); a 6 x 4 never where its surface would come under 12 mm from a swept band"""
        hist = []
        twin = {n: g for g in self.groups for n in g}
        for it in range(max_it):
            r = self.evaluate(keep, sec)
            why = str(r.get("why", ""))
            if r["ok"] or not why.startswith(("crash", "flight", "socket")):
                return sec, r, hist
            if why.startswith("flight"):                    # a flight case over 1: its most loaded member
                gate = "flight"
                cand = [(u, "flight", where, check) for u, where, check in r.get("flight_weak", [])]
            elif why.startswith("socket"):                  # a socket over 1 in any T3 case: that member, a socket size up
                gate = "socket"
                cand = [(u, "socket", where, check) for u, where, check in r.get("socket_weak", [])]
            else:
                c = r["crash"]; rmin, rmean, rcor = self.ref
                gate = "min" if c["min"] < CRASH_FRAC * rmin else "corner" if (c["corner"] or 0) < CRASH_FRAC * rcor else "mean"
                cand = [w for w in r.get("crash_weak", []) if (w[1] == "corner") == (gate == "corner")]
            pick = None
            for v, kind, where, check in cand:
                if where not in self.by or where in fixed or where not in keep:
                    continue
                s0 = sec.get(where, self.by[where]["section"])
                sock = any(k in check for k in ("moment", "pull", "bearing", "socket", "side"))
                s1 = "rod3" if (s0 == "rod3d" and sock) else {"rod3d": "tube64t", "rod3": "tube64t", "tube64t": "tube64",
                                                                "tube64s": "tube64", "tube64m": "tube64"}.get(s0)
                if s1 is None or (not is_rod(s1) and is_rod(s0) and bc.get(where, 99.0) - 1.5 < 12.0):
                    continue
                pick = (where, s0, s1, v, check); break
            if pick is None:
                return sec, r, hist
            where, s0, s1, v, check = pick
            sec = dict(sec); sec.update({n: s1 for n in twin.get(where, (where,))})
            self.log(f"  size up ({gate} {v:.2f} m/s, {check} {where}): {twin.get(where, (where,))} {s0} -> {s1}")
            hist.append(dict(step="up", gate=gate, v=v, check=check, group=list(twin.get(where, (where,))), frm=s0, to=s1))
        return sec, self.evaluate(keep, sec), hist

    def run(self, fixed=(), drop=(), max_pass=6, clr=12.0):
        bc = self.band_clearance()
        self.too_close = {k: v for k, v in bc.items() if v < clr}
        if self.too_close:
            self.log(f"not candidates (under {clr} mm from a swept band): {self.too_close}")
        keep = {m["name"] for m in self.d0["members"]} - set(drop) - set(self.too_close)
        sec = {}
        fixed = set(fixed) | {m["name"] for m in self.d0["members"] if self.secs[m["section"]].get("printed")}
        t0 = time.time()
        start = self.evaluate(keep, sec)
        self.log(f"start: {len(keep)} members, ok {start['ok']} {start.get('why') or ''} crash {start.get('crash')} "
                 f"sensors {start.get('sensors')}")
        hist = [dict(step="start", members=len(keep), result=_slim(start))]
        if not start["ok"] and str(start.get("why", "")).startswith(("crash", "flight", "socket")) and self.ref:
            sec, start, up = self.size_up(keep, sec, fixed, bc)
            hist += up
            self.log(f"sized: ok {start['ok']} {start.get('why') or ''} crash {start.get('crash')}")
            hist.append(dict(step="sized", members=len(keep), sec=dict(sec), result=_slim(start)))
        if not start["ok"]:
            return dict(ok=False, start=_slim(start), keep=sorted(keep), sec=sec, history=hist)
        for ps in range(max_pass):
            changed = False
            order = sorted([g for g in self.groups if all(n in keep for n in g) and not (set(g) & fixed)],
                           key=lambda g: -sum(self.member_g(n, sec.get(n, self.by[n]["section"])) for n in g))
            for g in order:
                if not all(n in keep for n in g):
                    continue
                r = self.evaluate(keep - set(g), sec)
                if r["ok"]:
                    keep -= set(g); changed = True
                    self.log(f"  [{time.time() - t0:5.0f} s] out {g}: {r['rods']} rods {r['tubes']} tubes {r['mass_g']} g crash {r.get('crash')}")
                    hist.append(dict(step="remove", group=list(g), result=_slim(r)))
                    continue
                why = r["why"]
                s0 = sec.get(g[0], self.by[g[0]]["section"])
                if s0 in DOWN and s0 != "rod3":
                    s2 = dict(sec); s2.update({n: DOWN[s0] for n in g})
                    r2 = self.evaluate(keep, s2)
                    if r2["ok"]:
                        sec = s2; changed = True
                        self.log(f"  [{time.time() - t0:5.0f} s] down {g} {s0} -> {DOWN[s0]}: {r2['mass_g']} g crash {r2.get('crash')}")
                        hist.append(dict(step="down", group=list(g), to=DOWN[s0], result=_slim(r2)))
                        continue
                hist.append(dict(step="kept", group=list(g), why=why))
            self.log(f"pass {ps + 1}: {len(keep)} members ({time.time() - t0:.0f} s)")
            if not changed:
                break
        fin = self.evaluate(keep, sec)
        return dict(ok=True, start=_slim(start), final=_slim(fin), keep=sorted(keep), not_candidates=self.too_close,
                    drop=sorted({m["name"] for m in self.d0["members"]} - keep), sec=sec, history=hist,
                    seconds=round(time.time() - t0, 1))


def _slim(r):
    return {k: v for k, v in r.items() if k != "crash_weak"}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("frame"); ap.add_argument("assembly"); ap.add_argument("--out", required=True)
    ap.add_argument("--fixed", default=""); ap.add_argument("--drop", default="")
    ap.add_argument("--ref", default="2.141,2.612,1.215", help="crash min, mean, corner of the reference (ladder row 27, layers on)")
    ap.add_argument("--passes", type=int, default=6)
    ap.add_argument("--allow-mech", type=int, default=0, help="truss mechanisms allowed (Spark's 3-rod head: its 3, held by the rods' bending)")
    ap.add_argument("--sensor-floor", default="", help="name=hz,... : that sensor gated at hz, not 100 (Spark's own L2 head, which "
                                                         "holds less than 100 in this frame: its start value, never made worse)")
    a = ap.parse_args(argv)
    sp = lambda s: [x for x in s.split(",") if x]
    G = Ground(a.frame, a.assembly, ref=[float(x) for x in a.ref.split(",")]); G.allow_mech = a.allow_mech
    G.sensor_floor = {kv.rsplit("=", 1)[0]: float(kv.rsplit("=", 1)[1]) for kv in a.sensor_floor.split(";") if kv}
    res = G.run(fixed=sp(a.fixed), drop=sp(a.drop), max_pass=a.passes)
    res.update(frame=os.path.relpath(os.path.abspath(a.frame)), gates=dict(pod_hz=POD_HZ, pod_sv=POD_SV, flight_util=FLIGHT_UTIL,
               crash_frac=CRASH_FRAC, sensor_hz=SENSOR_HZ, sensor_floor=G.sensor_floor, allow_mech=G.allow_mech, cut=CUT, ref=a.ref), tags="frame model on C geometry, E masses")
    json.dump(res, open(a.out, "w"), indent=1, default=float)
    print("wrote", a.out)


if __name__ == "__main__":
    main()
