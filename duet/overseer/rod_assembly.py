"""Rod assembly check (6 Dec; Spark, relayed: "just like the core and battery how they could not be possibly assembled with the
current rod layout i want you to check all the other rods that they are possible to assemble").

Every carbon rod and tube of the frame must slide fully into both of its sockets in some real build order. The check models the
build as a sequence of straight moves on the built frame and assembly (any build: the paths are arguments) and reports:
  1. sockets: each rod end's socket from the frame (depth, bore, C) and its floor, wall run and bore measured on the part's mesh (M);
  2. allowances (E): what a rod gives when a part slides onto it off its axis: the bore's play (half the nominal radial clearance,
     printed bores run small), the rod tilting in both bores, and its elastic S-bend between two parallel ends (guided-guided:
     strain 6 d r / S^2, force 12 E I d / S^3) capped by a safe strain (half the frame's carbon strength over E) and a hand force;
  3. the order: parts (nodes, pods, core, head, carrier, stops) join one at a time by one straight move m. A rod is glued into the
     part that comes first (a cantilever, slid in along its own axis) and the part that comes second slides onto every such rod at
     once: rod i seats only if the angle between m and its axis is within atan(allow_i / (depth_i - lead-in)) (or rides in, glued
     into the moving part first, where that socket is the shallower one). Forward and backward beam searches, single-part moves and
     annealing (three fixed seeds; deterministic) minimise the rods that cannot seat (problem rods), then the rods that must bend;
     each part's m is the direction inside the most of its rods' cones (then refined minimax). A rod with both ends in one rigid
     part, or one that no order seats, is a problem rod with its proposed fixes checked on the geometry (a through-socket: the bore
     out of the part's back clear of its other bores and the rod's whole feed length clear behind it; an open-side socket and cap;
     an open-side slot run on past the floor; printed in; split or layout);
  4. epoxy (J-B Weld Original): a part move that bends a rod needs that rod's other joint cured, so the glue-ups break there; a
     glue-up holds at most pot_min / joint_min joints (E);
  5. access (M, the meshes in pose): each part's sweep along m against what is in place (parts, finished rods), a fingertip behind
     it to push it home, each rod's insertion path into its first part, a swab at each joint's mouth, and every screw and slide with
     duet/overseer/screws.py's probe on this order's stages (the FC stack's M3 studs from under the shelf added as their own probe).
Writes a JSON and an HTML page with inline SVG pictures (the order by glue-up, problem rods in red).

Run (repo root):
  python3 -m duet.overseer.rod_assembly [--frame duet/overseer/overseer_duet.frame.json]
      [--assembly duet/overseer/overseer_duet.assembly.json] [--out duet/overseer/rod_assembly.json]
      [--html duet/overseer/assembly_order/index.html] [--redesign core,pack carrier,pack rear stop] [--beam 40] [--anneal 40000]
Tags: C (frame / CAD), M (meshes), E (assumptions below), F (frame model).
"""
import json, os, sys, math, argparse, time
import numpy as np
import trimesh
import manifold3d as mf

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
from duet.overseer import screws as SC                         # noqa: E402

FRAME = os.path.join(HERE, "overseer_duet.frame.json")
ASSEMBLY = os.path.join(HERE, "overseer_duet.assembly.json")

# every assumption (E) in one place; the JSON repeats it
ASSUME = dict(
    sigma_frac=0.5,     # E: bend stress while assembling <= half the frame's carbon strength (3 x 1.5: 1000 MPa, 6 x 4: 600 MPa)
    hand_N=15.0,        # E: the side force one hand keeps on a rod while the other pushes a part home
    clear_frac=0.5,     # E: half the nominal radial clearance (bore - OD) / 2 counts as play (printed bores run small)
    chamfer=0.6,        # C: SOCKET_FX lead-in at every mouth (0.6 x 45 deg)
    pot_min=20.0,       # E: J-B Weld Original working time (maker: sets in 4 to 6 h, cures 15 to 24 h; working time not given)
    joint_min=1.5,      # E: minutes a joint (butter the rod end and the bore, push home, wipe)
    swab_d=10.0, swab_L=40.0,    # E: a finger or swab at a joint's mouth
    hand_d=16.0, hand_L=40.0,    # E: a fingertip pushing a part home
    cone_max=60.0,      # E: a move more than this off a rod's axis does not count as sliding onto it (the rod is wrestled in)
    sweep_step=1.5,     # mm between the sweep's samples
    eps_mm3=0.05,       # a hit smaller than this is noise (mm3)
)
REDESIGN = ("core", "pack carrier", "pack rear stop")   # Spark 6 Dec: the core / battery area is being redesigned (another worker)
PENDING = ("the battery's two carbon rods and their printed front and rear stops (Spark 6 Dec: the pack carrier and rear stop are "
           "dropped, the pack straps to two rods; round 9c) are not in this frame yet; re-run when they land",
           "the FC stack mount (core-bench worker): the stack's M3 studs come up through the shelf from below; re-run when the fix lands")


def unit(v):
    v = np.asarray(v, float); return v / np.linalg.norm(v)


def perp(u):
    e1 = np.cross(u, [0.0, 0.0, 1.0])
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.cross(u, [1.0, 0.0, 0.0])
    e1 = unit(e1); return e1, np.cross(u, e1)


def fib_sphere(n):
    i = np.arange(n) + 0.5
    phi = np.arccos(1 - 2 * i / n); th = np.pi * (1 + 5 ** 0.5) * i
    return np.c_[np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)]


SPH = fib_sphere(8000)


def cyl_mf(p, q, r, seg=20):
    p = np.asarray(p, float); q = np.asarray(q, float); L = float(np.linalg.norm(q - p))
    c = mf.Manifold.cylinder(L, r, r, seg)
    z = unit(q - p); x, y = perp(z)
    R = np.column_stack([x, y, z])
    return c.transform(np.column_stack([R, p]).tolist())


def bbox(m):
    b = m.bounding_box()
    try:
        return np.array(b).reshape(2, 3)
    except Exception:
        return np.array([list(b.min), list(b.max)])


def hits(reg, obst, eps=None):
    eps = ASSUME["eps_mm3"] if eps is None else eps
    rb = bbox(reg); out = {}
    for q in obst:
        if np.any(rb[1] < q["lo"] - 0.1) or np.any(rb[0] > q["hi"] + 0.1):
            continue
        v = float(mf.Manifold.batch_boolean([q["m"], reg], mf.OpType.Intersect).volume())
        if v > eps:
            out[q["name"]] = round(v, 2)
    return out


def ang(a, b):
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1, 1))))


# ------------------------------------------------------------------------------------------------------------ the model
def load(frame_path, asm_path, redesign=REDESIGN, log=print):
    F = json.load(open(frame_path))
    A, parts = SC.load_parts(asm_path)
    prow = {r["name"]: r for r in A["parts"]}
    for q in parts:
        q["printed"] = bool(prow.get(q["name"], {}).get("printed"))
    P = {q["name"]: q for q in parts}
    names = F["node_names"]
    carb = {c["name"]: c for c in A.get("carbon", [])}
    raw = []
    for m in F["members"]:
        si, sj = m.get("socket_i"), m.get("socket_j")
        if not si or not sj:
            continue                                   # a printed member: part of its body
        c = carb.get(m["name"])
        na, nb = names[m["i"]], names[m["j"]]
        if c is None:
            log(f"  no carbon row for {m['name']}: skipped"); continue
        ea, eb = np.asarray(c["ends"][0], float), np.asarray(c["ends"][1], float)
        if c["a"] != na:
            ea, eb = eb, ea
        raw.append((m, na, nb, si, sj, ea, eb, c))
    # each socket body key -> the printed part whose mesh holds its floor (M)
    cand = [q for q in parts if q["printed"]]
    votes = {}
    for m, na, nb, si, sj, ea, eb, c in raw:
        u = unit(eb - ea)
        for key, Fp, uo in ((si["printed_body"], ea, u), (sj["printed_body"], eb, -u)):
            pt = Fp - uo * 0.4
            for q in cand:
                if np.all(pt > q["lo"] - 1) and np.all(pt < q["hi"] + 1) and bool(q["t"].contains([pt])[0]):
                    votes.setdefault(key, {}).setdefault(q["name"], 0); votes[key][q["name"]] += 1
    body = {}
    for key, v in votes.items():
        body[key] = max(v, key=v.get)
    for m, na, nb, si, sj, ea, eb, c in raw:
        for key in (si["printed_body"], sj["printed_body"]):
            if key not in body:                        # fall back on the names
                for nm in (key, "node " + key, {"core": "core", "head": "head mount", "carrier": "pack carrier"}.get(key, "")):
                    if nm in P:
                        body[key] = nm; break
                else:
                    raise KeyError(f"no part holds socket body {key}")
    rods = []
    for m, na, nb, si, sj, ea, eb, c in raw:
        sec = F["sections"][m["section"]]
        u = unit(eb - ea)
        ends = []
        for node, s, Fp, uo in ((na, si, ea, u), (nb, sj, eb, -u)):
            d = float(s["depth_mm"])
            ends.append(dict(node=node, part=body[s["printed_body"]], F=Fp, u=uo, d=d, bore=float(s["bore_mm"]),
                             mouth=Fp + uo * d))
        S = float(np.linalg.norm(ends[0]["mouth"] - ends[1]["mouth"]))
        do, di = float(sec["d_out"]), float(sec.get("d_in") or 0.0)
        rods.append(dict(name=m["name"], section=m["section"], role=m["role"], d_out=do, d_in=di, E=float(sec["E"]),
                         I=float(np.pi / 64 * (do ** 4 - di ** 4)), strength=float(sec.get("strength_MPa", 600.0)),
                         L=float(np.linalg.norm(eb - ea)), S=S, ends=ends,
                         redesign=any(e["part"] in redesign for e in ends)))
    model = dict(frame=os.path.relpath(os.path.abspath(frame_path), ROOT), assembly=os.path.relpath(os.path.abspath(asm_path), ROOT),
                 A=A, parts=parts, P=P, rods=rods, body=body, redesign=list(redesign))
    return model


def measure_sockets(model, log=print):
    """each socket on its part's mesh (M): floor solid behind the bore's bottom, the bore clear on its axis, and the wall's run from
    the floor to the mouth at 8 points round the bore (r = bore / 2 + 0.8, outside the lead-in): median = the socket's depth on
    the mesh, min = an open side (the rays start 1.6 off the floor, past the 1.0 vent)"""
    P = model["P"]
    by_part = {}
    for r in model["rods"]:
        for e in r["ends"]:
            by_part.setdefault(e["part"], []).append(e)
    a = np.linspace(0, 2 * np.pi, 8, endpoint=False)
    for pn, ends in by_part.items():
        t = P[pn]["t"]
        O, D, tag = [], [], []
        for j, e in enumerate(ends):
            u = e["u"]; e1, e2 = perp(u); rr = e["bore"] / 2 + 0.8
            for k in range(8):                                   # in the wall, outward: the first face hit is the mouth
                O.append(e["F"] + u * 1.6 + rr * (math.cos(a[k]) * e1 + math.sin(a[k]) * e2)); D.append(u); tag.append((j, "w"))
            O.append(e["F"] + u * 0.25); D.append(-u); tag.append((j, "f"))      # in the bore, back: the floor 0.25 away
            O.append(e["F"] + u * 0.3); D.append(u); tag.append((j, "b"))        # in the bore, out: nothing before the mouth
        O = np.asarray(O); D = np.asarray(D)
        loc, ri, _ = t.ray.intersects_location(O, D, multiple_hits=False)
        first = np.full(len(O), np.inf)
        for p_, k in zip(loc, ri):
            first[k] = min(first[k], float(np.dot(p_ - O[k], D[k])))
        runs = {}
        for k, (j, kind) in enumerate(tag):
            e = ends[j]
            if kind == "w":
                runs.setdefault(j, []).append(1.6 + first[k])
            elif kind == "f":
                e["floor_M"] = bool(first[k] < 0.6)
            else:
                e["bore_clear_M"] = bool(first[k] > e["d"] - 0.8)
        for j, e in enumerate(ends):
            rr_ = [x for x in runs[j] if np.isfinite(x)] or [0.0]
            e["d_M"] = round(float(np.median(rr_)), 2)
            e["d_M_min"] = round(float(min(rr_)), 2)
    return model


def allowances(model):
    """per rod end (the end in the part that moves onto the rod): the cone half-angle of moves that seat it (E)"""
    ch = ASSUME["chamfer"]
    for r in model["rods"]:
        ro = r["d_out"] / 2
        eps = ASSUME["sigma_frac"] * r["strength"] / r["E"]
        S = max(r["S"], 1.0)
        d_strain = eps * S ** 2 / (6 * ro)
        d_force = ASSUME["hand_N"] * S ** 3 / (12 * r["E"] * r["I"])
        r["bend_mm"] = round(min(d_strain, d_force), 3)
        r["bend_by"] = "strain" if d_strain < d_force else "hand force"
        r["eps"] = eps
        for k, e in enumerate(r["ends"]):
            o = r["ends"][1 - k]
            c = ASSUME["clear_frac"] * max(e["bore"] - r["d_out"], 0.0) / 2
            co = ASSUME["clear_frac"] * max(o["bore"] - r["d_out"], 0.0) / 2
            tilt = S * min(2 * co / o["d"], 2 * c / e["d"])
            play = c + tilt
            de = max(e["d"] - ch, 0.5)
            e["play_mm"] = round(play, 3)
            e["allow_mm"] = round(play + r["bend_mm"], 3)
            cm = math.radians(ASSUME["cone_max"])
            e["alpha"] = min(math.atan((play + r["bend_mm"]) / de), cm)
            e["alpha_play"] = min(math.atan(play / de), cm)
            e["d_eff"] = de
    return model


# ------------------------------------------------------------------------------------------------------------ one move
def _refine(m0, U, AL):
    from scipy.optimize import minimize
    e1, e2 = perp(m0)

    def f(x):
        m = unit(m0 + x[0] * e1 + x[1] * e2)
        return float(np.max(np.arccos(np.clip(U @ m, -1, 1)) / AL))
    best = minimize(f, [0.0, 0.0], method="Nelder-Mead", options=dict(xatol=1e-5, fatol=1e-6, maxiter=400))
    m = unit(m0 + best.x[0] * e1 + best.x[1] * e2)
    return m if f(best.x) <= f([0.0, 0.0]) else m0


def best_move(U, AL):
    """the move inside the most cones (rod axes U, half-angles AL), then the least worst ratio angle / half-angle on those"""
    U = np.asarray(U, float); AL = np.asarray(AL, float); k = len(U)
    if k == 0:
        return None, np.zeros(0, bool), np.zeros(0)
    extra = [U]
    if k > 1:
        ii, jj = np.triu_indices(k, 1)
        s = U[ii] + U[jj]; n = np.linalg.norm(s, axis=1); extra.append(s[n > 1e-6] / n[n > 1e-6][:, None])
    extra.append(unit(U.sum(0))[None, :] if np.linalg.norm(U.sum(0)) > 1e-6 else U[:1])
    C = np.vstack([SPH] + extra)
    R = np.arccos(np.clip(C @ U.T, -1, 1)) / AL[None, :]
    ins = R <= 1.0
    cnt = ins.sum(1)
    top = np.where(cnt == cnt.max())[0]
    worst = np.where(ins, R, 0.0).max(1)
    j = top[np.argmin(worst[top])]
    sub = ins[j]
    m = _refine(C[j], U[sub], AL[sub]) if sub.any() else C[j]
    R2 = np.arccos(np.clip(U @ m, -1, 1)) / AL
    sub2 = R2 <= 1.0 + 1e-9
    if sub2.sum() < sub.sum():
        m = C[j]; R2 = R[j]; sub2 = sub
    return m, sub2, R2


# ------------------------------------------------------------------------------------------------------------ the order
def graph(model):
    parts = sorted({e["part"] for r in model["rods"] for e in r["ends"]})
    by_part = {p: [] for p in parts}
    for i, r in enumerate(model["rods"]):
        for k, e in enumerate(r["ends"]):
            by_part[e["part"]].append((i, k))
    return parts, by_part


def step_eval(model, P, placed, cache):
    """P joins the parts in `placed`: its engaged rods (the other end in place), the best move, the rods it seats and bends"""
    rods = model["rods"]
    eng = []
    for i, r in enumerate(rods):
        a, b = r["ends"]
        if a["part"] == P and b["part"] in placed and b["part"] != P:
            eng.append((i, 0))
        elif b["part"] == P and a["part"] in placed and a["part"] != P:
            eng.append((i, 1))
    key = (P, tuple(sorted(eng)))
    if key in cache:
        return cache[key]
    if not eng:
        res = dict(part=P, eng=[], m=None, seat=[], fail=[], bend=[], ratio={}, rides={})
    else:
        U = [rods[i]["ends"][k]["u"] for i, k in eng]
        # the rod goes in by the shallower socket: either it waits in the part in place and this part's socket slides onto it,
        # or it is glued into this part first (on the bench) and rides in with it into the other part's socket
        AL = [max(rods[i]["ends"][k]["alpha"], rods[i]["ends"][1 - k]["alpha"]) for i, k in eng]
        m, sub, R = best_move(U, AL)
        seat, fail, bend, ratio, rides = [], [], [], {}, {}
        for (i, k), ok, rr in zip(eng, sub, R):
            e = rods[i]["ends"][k]
            th = math.acos(float(np.clip(np.dot(m, e["u"]), -1, 1)))
            ratio[i] = round(float(rr), 3)
            o = rods[i]["ends"][1 - k]
            if ok:
                seat.append(i)
                if th > max(e["alpha_play"], o["alpha_play"]) + 1e-9:
                    bend.append(i)
                rides[i] = o["alpha"] > e["alpha"]       # glued into the moving part first, rides in with it
            else:
                fail.append(i)
        res = dict(part=P, eng=eng, m=m, seat=seat, fail=fail, bend=bend, ratio=ratio, rides=rides)
    cache[key] = res
    return res


def search(model, beam=40, anneal_iters=40000, log=print):
    parts, by_part = graph(model)
    rods = model["rods"]
    same = [i for i, r in enumerate(rods) if r["ends"][0]["part"] == r["ends"][1]["part"]]
    cache = {}
    neigh = {p: set() for p in parts}
    for r in rods:
        a, b = r["ends"][0]["part"], r["ends"][1]["part"]
        if a != b:
            neigh[a].add(b); neigh[b].add(a)
    states = [dict(seq=[p], placed=frozenset([p]), cost=0, nb=0, rs=0.0, steps=[step_eval(model, p, frozenset(), cache)])
              for p in parts]
    for _ in range(len(parts) - 1):
        nxt = {}
        for s in states:
            front = set().union(*(neigh[q] for q in s["placed"])) - s["placed"]
            for P in sorted(front):
                ev = step_eval(model, P, s["placed"], cache)
                if not ev["eng"]:
                    continue
                c = s["cost"] + len(ev["fail"]); nb = s["nb"] + len(ev["bend"])
                rs = s["rs"] + (max(ev["ratio"][i] for i in ev["seat"]) if ev["seat"] else 0.0)
                pl = s["placed"] | {P}
                cand = dict(seq=s["seq"] + [P], placed=pl, cost=c, nb=nb, rs=rs, steps=s["steps"] + [ev])
                o = nxt.get(pl)
                if o is None or (c, nb, rs) < (o["cost"], o["nb"], o["rs"]):
                    nxt[pl] = cand
        if not nxt:
            break
        states = sorted(nxt.values(), key=lambda s: (s["cost"], s["nb"], s["rs"], s["seq"]))[:beam]
    fwd = states[0]
    rev = search_back(model, parts, neigh, cache, beam)
    best = min([fwd, rev], key=lambda s: (s["cost"], s["nb"], s["rs"]))
    how = "forward" if best is fwd else "backward (disassembly)"
    c0 = best["cost"]
    best = improve(model, best["seq"], neigh, cache)
    c1 = best["cost"]
    k_ = lambda s: (s["cost"], s["nb"], round(s["rs"], 6))
    runs = [improve(model, anneal(model, best, neigh, cache, iters=anneal_iters, seed=sd)["seq"], neigh, cache)
            for sd in (1, 2, 3)] if anneal_iters else []
    best = min([best] + runs, key=k_)
    how += f", then single-part moves ({c0} to {c1}) and annealing, three seeds ({c1} to {best['cost']})"
    best["how"] = how
    log(f"  order ({best['how']}): {len(best['seq'])} parts, {best['cost']} rods unseatable by any part's move, {best['nb']} seated "
        f"with a bend (beam {beam}; forward {fwd['cost']}, backward {rev['cost']}; {len(cache)} moves evaluated)")
    best["same_part"] = same
    return best


def evaluate(model, seq, neigh, cache):
    placed = frozenset(); steps = []; c = nb = 0; rs = 0.0
    for k, P in enumerate(seq):
        if k and not (neigh[P] & placed):
            return None
        ev = step_eval(model, P, placed, cache)
        steps.append(ev); c += len(ev["fail"]); nb += len(ev["bend"])
        rs += max(ev["ratio"][i] for i in ev["seat"]) if ev["seat"] else 0.0
        placed = placed | {P}
    return dict(seq=list(seq), placed=placed, cost=c, nb=nb, rs=rs, steps=steps)


def improve(model, seq, neigh, cache, rounds=6):
    """local search on the order: take one part out and put it back anywhere else while that lowers (problems, bends, ratios)"""
    best = evaluate(model, seq, neigh, cache)
    key = lambda s: (s["cost"], s["nb"], round(s["rs"], 6))
    for _ in range(rounds):
        moved = False
        for i in range(len(seq)):
            for j in range(len(seq)):
                if i == j:
                    continue
                s2 = best["seq"][:i] + best["seq"][i + 1:]
                s2 = s2[:j] + [best["seq"][i]] + s2[j:]
                ev = evaluate(model, s2, neigh, cache)
                if ev is not None and key(ev) < key(best):
                    best = ev; moved = True
        if not moved:
            break
    return best


def anneal(model, start, neigh, cache, iters=20000, seed=1, T0=3.0):
    """simulated annealing on the order (one part moved anywhere per try; problems + 0.02 x bends; fixed seed, so it re-runs the same)"""
    import random
    rnd = random.Random(seed)
    key = lambda s: s["cost"] + 0.02 * s["nb"] + 1e-4 * s["rs"]
    cur = best = start
    n = len(start["seq"])
    for it in range(iters):
        T = T0 * (1 - it / iters) + 0.05
        seq = list(cur["seq"])
        i, j = rnd.randrange(n), rnd.randrange(n)
        if i == j:
            continue
        seq.insert(j, seq.pop(i))
        ev = evaluate(model, seq, neigh, cache)
        if ev is None:
            continue
        d = key(ev) - key(cur)
        if d <= 0 or rnd.random() < math.exp(-d / T):
            cur = ev
            if key(cur) < key(best):
                best = cur
    return best


def _connected(nodes, neigh):
    nodes = set(nodes)
    if not nodes:
        return True
    seen = set(); st = [next(iter(nodes))]
    while st:
        q = st.pop()
        if q in seen:
            continue
        seen.add(q); st.extend((neigh[q] & nodes) - seen)
    return seen == nodes


def search_back(model, parts, neigh, cache, beam):
    """the same search taken apart from the finished frame: the part that goes in last is the one whose rods to all the rest fit
    one move best (the tightest steps decided first)"""
    full = frozenset(parts)
    states = [dict(rem=full, back=[], cost=0, nb=0, rs=0.0)]
    for _ in range(len(parts) - 1):
        nxt = {}
        for s in states:
            for P in sorted(s["rem"]):
                rest = s["rem"] - {P}
                if not (neigh[P] & rest) or not _connected(rest, neigh):
                    continue
                ev = step_eval(model, P, rest, cache)
                c = s["cost"] + len(ev["fail"]); nb = s["nb"] + len(ev["bend"])
                rs = s["rs"] + (max(ev["ratio"][i] for i in ev["seat"]) if ev["seat"] else 0.0)
                o = nxt.get(rest)
                if o is None or (c, nb, rs) < (o["cost"], o["nb"], o["rs"]):
                    nxt[rest] = dict(rem=rest, back=s["back"] + [ev], cost=c, nb=nb, rs=rs)
        states = sorted(nxt.values(), key=lambda s: (s["cost"], s["nb"], s["rs"], sorted(s["rem"])))[:beam]
    s = states[0]
    first = sorted(s["rem"])[0]
    steps = [step_eval(model, first, frozenset(), cache)] + s["back"][::-1]
    return dict(seq=[ev["part"] for ev in steps], placed=full, cost=s["cost"], nb=s["nb"], rs=s["rs"], steps=steps)


# ------------------------------------------------------------------------------------------------------------ glue-ups
def glueups(model, plan):
    """steps into glue-ups (one epoxy mix each). Each rod's two joints:
      waits: glued into the part placed first at that part's step (a cantilever), its other end when the next part slides on;
      rides: its socket in the moving part is the shallower one, so it is glued into the moving part first and rides in with it
             (both joints at that step; one that bends is glued into its part on the bench first, a bench glue-up, and sets);
      problem rods: both joints at their fix, when the second of their parts is in.
    A move that bends a waiting rod needs that rod's first joint set: its part's glue-up must be an earlier one and the build waits
    (4 to 6 h) before this one. A glue-up holds at most pot_min / joint_min joints (E); a step's joints in its moving part (the ones
    wet as it slides on) stay in one glue-up, its new cantilevers may spill into the next"""
    rods = model["rods"]; seq = plan["seq"]
    cap = int(ASSUME["pot_min"] // ASSUME["joint_min"])
    step_of = {p: k for k, p in enumerate(seq)}
    problems = set(plan["problem_rods"])
    kind = {}; bench = []
    for si, ev in enumerate(plan["steps"]):
        for i in ev["seat"]:
            if ev["rides"].get(i):
                kind[i] = "ride_bench" if i in ev["bend"] else "ride"
                if i in ev["bend"]:
                    bench.append((i, ev["part"]))
            else:
                kind[i] = "wait"
    per = []                                     # (joints wet at the slide, joints that may spill)
    for si, ev in enumerate(plan["steps"]):
        P = ev["part"]
        wet = 0; spill = 0
        for i in ev["seat"]:
            wet += {"wait": 1, "ride": 2, "ride_bench": 1}[kind[i]]
        for i, r in enumerate(rods):
            ks = [e["part"] for e in r["ends"]]
            if i in problems:
                if max(step_of[q] for q in ks) == si:
                    spill += 2
            elif kind.get(i) == "wait" and P in ks and min(step_of[q] for q in ks) == si:
                spill += 1                       # its cantilever into this part, for a later part
        per.append((wet, spill))
    gl = []; cur = dict(kind="frame", steps=[], joints=0, bench=[], wait=False, why="the first frame mix")
    batch_of = {}
    set_before = 0                               # glue-ups before this index have set (the last wait)
    for si, ev in enumerate(plan["steps"]):
        P = ev["part"]; wet, spill = per[si]
        first_parts = {rods[i]["ends"][1 - k]["part"] for i, k in ev["eng"] if i in ev["bend"] and kind.get(i) == "wait"}
        cure = any(batch_of.get(q, -1) >= set_before for q in first_parts)
        pot = cur["joints"] + wet > cap and cur["steps"]
        if cure or pot:
            if cure:
                set_before = len(gl) + 1
            gl.append(cur)
            cur = dict(kind="frame", steps=[], joints=0, bench=[], wait=bool(cure),
                       why=("let the earlier glue-ups set (4 to 6 h): this glue-up bends rods held by them" if cure
                            else "a new mix: the last one's working time is used up"))
        cur["steps"].append(si); cur["joints"] += wet
        while spill:
            room = max(cap - cur["joints"], 0)
            take = min(room, spill)
            cur["joints"] += take; spill -= take
            if spill:
                gl.append(cur)
                cur = dict(kind="frame", steps=[si], joints=0, bench=[], wait=False,
                           why="a new mix for the rest of the step's joints (cantilevers, problem-rod fixes)")
        batch_of[P] = len(gl)                    # where its last joints (its cantilevers) are
    if cur["steps"]:
        gl.append(cur)
    bgl = []
    for k in range(0, len(bench), cap):
        bgl.append(dict(kind="bench", steps=[], joints=len(bench[k:k + cap]), bench=bench[k:k + cap], wait=False,
                        why="on the bench, before the frame: these rods ride in with their part and bend, so their first joint sets first"))
    plan["rod_kind"] = kind
    return bgl + gl, cap


# ------------------------------------------------------------------------------------------------------------ access
def rod_mf(r):
    return cyl_mf(r["ends"][0]["F"], r["ends"][1]["F"], r["d_out"] / 2)


def access(model, plan, log=print):
    """sweep, push, rod paths and swabs on the meshes in pose (M)"""
    P = model["P"]; rods = model["rods"]
    rodm = [dict(name="rod " + r["name"], m=rod_mf(r)) for r in rods]
    for q in rodm:
        b = bbox(q["m"]); q["lo"], q["hi"] = b[0], b[1]
    placed = []; done = set(); rows = []
    seq = plan["seq"]
    for si, ev in enumerate(plan["steps"]):
        Pn = ev["part"]; part = P[Pn]
        eng = {i for i, _ in ev["eng"]}
        obst_parts = [P[q] for q in placed]
        obst_rods = [rodm[i] for i in done]
        row = dict(step=si + 1, part=Pn)
        if ev["m"] is not None:
            m = np.asarray(ev["m"])
            sk = [(i, k) for i, k in ev["eng"] if i in ev["seat"]] or ev["eng"]        # the travel that seats its rods (fixes go in later)
            T = max(rods[i]["ends"][k]["d"] / max(float(np.dot(m, rods[i]["ends"][k]["u"])), 0.2) for i, k in sk) + 2.0
            first = None; blk = {}
            for s_ in np.arange(ASSUME["sweep_step"], T + 1e-6, ASSUME["sweep_step"]):
                mm = part["m"].translate(tuple(float(c) for c in (-m * s_)))
                h = hits(mm, obst_parts + obst_rods)
                if h:
                    first, blk = round(float(s_), 1), h
                    break
            row["sweep"] = dict(travel_mm=round(T, 1), clear=first is None, blocked_at_mm=first, blocked_by=blk)
            # a fingertip behind the part along -m
            V = np.asarray(part["t"].vertices); c0 = V.mean(0)
            back = float(np.max((V - c0) @ (-m)))
            ok = None
            for deg in (0.0, 20.0, 40.0):
                for az in (range(0, 360, 30) if deg else [0]):
                    e1, e2 = perp(-m); a_, b_ = math.radians(deg), math.radians(az)
                    d = math.cos(a_) * (-m) + math.sin(a_) * (math.cos(b_) * e1 + math.sin(b_) * e2)
                    p0 = c0 + (-m) * (back + 1.0)
                    reg = cyl_mf(p0, p0 + d * ASSUME["hand_L"], ASSUME["hand_d"] / 2)
                    if not hits(reg, obst_parts + obst_rods + [rodm[i] for i in ev["seat"]]):
                        ok = deg; break
                if ok is not None:
                    break
            row["push"] = dict(clear=ok is not None, tilt_deg=ok)
            # each engaged rod's own path into its first part (slid along its axis, its far end past this part's floor)
            paths = {}
            for i, k in ev["eng"]:
                e = rods[i]["ends"][k]; o = rods[i]["ends"][1 - k]
                reg = cyl_mf(e["F"] - e["u"] * 0.0, e["F"] - e["u"] * o["d"], rods[i]["d_out"] / 2)
                h = hits(reg, [x for x in obst_parts if x["name"] != o["part"]] + obst_rods)
                if h:
                    paths[rods[i]["name"]] = h
            row["rod_paths_blocked"] = paths
        placed.append(Pn)
        for i, r in enumerate(rods):
            if i not in done and all(e["part"] in placed for e in r["ends"]):
                done.add(i)
        # a swab at each joint finished here
        sw = {}
        here = [i for i in done if i in eng or (i in plan["problem_rods"] and Pn in [e["part"] for e in rods[i]["ends"]])]
        obst = [P[q] for q in placed] + [rodm[j] for j in done]
        for i in here:
            for e in rods[i]["ends"]:
                if e["part"] != Pn:
                    continue
                u = e["u"]; e1, e2 = perp(u); ok = False
                for deg in (45.0, 60.0, 75.0, 90.0, 30.0):
                    for az in range(0, 360, 45):
                        a_, b_ = math.radians(deg), math.radians(az)
                        d = math.cos(a_) * u + math.sin(a_) * (math.cos(b_) * e1 + math.sin(b_) * e2)
                        p0 = e["mouth"] + u * 1.0 + d * (r_ := rods[i]["d_out"] / 2 + ASSUME["swab_d"] / 2 + 0.5)
                        reg = cyl_mf(p0, p0 + d * ASSUME["swab_L"], ASSUME["swab_d"] / 2)
                        if not hits(reg, obst):
                            ok = True; break
                    if ok:
                        break
                if not ok:
                    sw[rods[i]["name"]] = "no swab room at the mouth"
        row["swab_blocked"] = sw
        rows.append(row)
    return rows


# ------------------------------------------------------------------------------------------------------------ screws
def stud_probes(A, core):
    """the FC stack's studs: the assembly lists their nylon nuts (from above); each stud's own head sits under the shelf, its
    driver from below (v2.py: "the M3 x 30 studs up from under the shelf"). The shelf's underside is found on the core's mesh (M)"""
    out = []
    for s in A.get("screws", []):
        if "nut on the stack's stud" not in s.get("into", ""):
            continue
        p = np.asarray(s["seat"], float)
        zs = []
        for a_ in np.radians(np.arange(0, 360, 45)):              # rays beside the stud's clearance hole, under its head
            q = p + 2.4 * np.array([math.cos(a_), math.sin(a_), 0.0])
            loc, _, _ = core["t"].ray.intersects_location([q + [0, 0, 0.5]], [[0.0, 0.0, -1.0]])
            z = np.sort(loc[:, 2])[::-1] if len(loc) else []
            if len(z) >= 2:
                zs.append(float(z[1]))                           # the shelf's top, then its underside
        if not zs:
            continue
        zb = float(np.median(zs))
        out.append(dict(s, name=s["name"].replace("nylon nut", "stud head"), seat=[float(p[0]), float(p[1]), zb], out=[0.0, 0.0, -1.0],
                        washer_d=0.0, washer_t=0.0, head_d=5.5, head_h=3.0, clamps=[], into="M3 x 30 stud up through the shelf (its head under it)",
                        note="added by rod_assembly.py: the stud's head and driver from below (the assembly lists only the nut)"))
    return out


def screw_check(model, plan, log=print):
    """screws.py's probe on this order's stages: frame step k = stage k, the domes on after the frame, then the assembly's own
    electronics stages in their order. A screw that fails at its stage is tried at every earlier frame step after its host part
    is in (the latest that passes is where it must go in); none passes = no tool path"""
    A = model["A"]; P = model["P"]; rods = model["rods"]
    seq = plan["seq"]; nF = len(seq)
    step_of = {p: k + 1 for k, p in enumerate(seq)}
    DOMES = nF + 1
    st = {}
    for q in model["parts"]:
        nm = q["name"]
        if nm in step_of:
            st[nm] = step_of[nm]
        elif nm.startswith("dome "):
            st[nm] = DOMES
        elif q.get("group") == "carbon" or nm.startswith("carbon tubes"):
            st[nm] = None                                       # replaced by one solid per rod
        elif q["stage"] == 0:                                   # bonded to its host at the frame stage (stops, pads, XT60W-M)
            host = min((p for p in seq), key=lambda p: float(np.linalg.norm(P[p]["t"].bounds.mean(0) - q["t"].bounds.mean(0))))
            st[nm] = step_of[host]
        else:
            st[nm] = DOMES + q["stage"]
    probe_parts = []
    for q in model["parts"]:
        if st.get(q["name"]) is None:
            continue
        probe_parts.append(dict(q, stage=st[q["name"]]))
    done_at = {}
    for i, r in enumerate(rods):
        done_at[i] = max(step_of[e["part"]] for e in r["ends"])
        m = rod_mf(r); b = bbox(m)
        probe_parts.append(dict(name="rod " + r["name"], group="carbon", stage=done_at[i], m=m, lo=b[0], hi=b[1]))
    screws = [dict(s) for s in A.get("screws", [])] + stud_probes(A, P["core"]) if "core" in P else [dict(s) for s in A.get("screws", [])]
    rows = []
    for s in screws:
        s0 = dict(s)
        s0["stage"] = DOMES if s["stage"] == 0 else DOMES + s["stage"]
        res = SC.probe_screw(s0, probe_parts)
        res["at"] = s0["stage"]
        stage_of = {q["name"]: q["stage"] for q in probe_parts}
        blk = set(res.get("head_blocked_by", {})) | set(res.get("tool_blocked_by", {}))
        own = sorted(b for b in blk if stage_of.get(b, 0) >= s0["stage"])
        if own:
            res["own_stage_blocked"] = own                       # its own item (or one of its stage): an earlier step cannot help
        if not res["result"].startswith("pass") and not s.get("bench") and not own:
            host = None
            seat = np.asarray(s["seat"], float)
            dmin = 1e9
            for p in seq:
                d = float(np.linalg.norm(P[p]["t"].nearest.on_surface([seat])[1][0]))
                if d < dmin:
                    dmin, host = d, p
            lo = step_of.get(host, 1)
            found = None
            for k in range(s0["stage"] - 1, lo - 1, -1):         # earlier electronics stages, the domes, then the frame steps
                r1 = SC.probe_screw(dict(s0, stage=k), probe_parts)
                if r1["head_room"] == "pass" and r1["tool_path"] == "pass" or r1["result"].startswith("pass"):
                    found = k; break
            res["host"] = host
            res["latest_step"] = found
        rows.append(res)
    slides = []
    for sl in A.get("slides", []):
        s0 = dict(sl, stage=DOMES + sl["stage"])
        slides.append(SC.probe_slide(s0, probe_parts))
    model["probe_parts"] = probe_parts
    return rows, slides, DOMES


def when_words(k, nF, DOMES, names, gl_of):
    """a screw that passes with stages <= k in goes in before stage k + 1"""
    if k is None:
        return None
    if k + 1 <= nF:
        return f"in the frame build: after step {k}, before step {k + 1} (glue-up {gl_of[k + 1]})"
    if k + 1 == DOMES:
        return "after the frame, before the bumper domes"
    return f"before electronics stage {k + 1 - DOMES} ({names[k + 1 - DOMES]})"


def electronics(model, plan, gl, sc, sl, DOMES):
    """where each electronics stage goes in relative to the frame's glue-ups: after the frame (cured) when every screw and slide of
    the stage passes there; earlier when a screw passes only before a later part is in (a frame step or an earlier electronics
    stage; for a stage that must jump ahead of another, the jumped stage's screws are probed again with it in place); flagged when
    a screw has no tool path at any stage"""
    A = model["A"]; names = A.get("stages", []); nF = len(plan["seq"])
    gl_of = {}
    for j, g in enumerate(gl):
        for k in g["steps"]:
            gl_of.setdefault(k + 1, j + 1)
    last_gl = len(gl)
    PP = model.get("probe_parts", [])
    screws_all = {r["name"]: r for r in sc}
    src = {s["name"]: s for s in A.get("screws", [])}
    out = []
    for st in range(1, len(names)):
        items = [q["name"] for q in model["parts"] if q.get("stage") == st]
        S = [r for r in sc if r["at"] == DOMES + st]
        L = [x for x in sl if x.get("stage") == DOMES + st]
        bad = [r for r in S if not r["result"].startswith("pass")]
        early = [r["latest_step"] for r in bad if r.get("latest_step")]
        own = [r["name"] for r in bad if r.get("own_stage_blocked")]
        nopath = [r["name"] for r in bad if not r.get("latest_step") and not r.get("own_stage_blocked")]
        row = dict(stage=st, what=names[st], items=items,
                   screws=f"{len(S) - len(bad)} of {len(S)} pass after the frame",
                   screws_early=[dict(name=r["name"], latest=r["latest_step"],
                                      goes_in=when_words(r["latest_step"], nF, DOMES, names, gl_of)) for r in bad if r.get("latest_step")],
                   screws_no_tool_path=nopath, screws_blocked_by_own_item=own,
                   blocked_by=sorted({b for r in bad for b in list(r.get("head_blocked_by", {})) + list(r.get("tool_blocked_by", {}))}),
                   slides=[dict(name=x["name"], result=x["result"], way_in=x.get("way_in")) for x in L])
        if early:
            k = min(early)
            row["goes_in"] = when_words(k, nF, DOMES, names, gl_of)
            if k + 1 > DOMES:                                      # jumps ahead of electronics stages k + 1 - DOMES .. st - 1
                jumped = list(range(k + 1 - DOMES, st))
                pp = [dict(q, stage=(k + 0.5 if q.get("stage") == DOMES + st else q["stage"])) for q in PP]
                clash = []
                for r in sc:
                    js = r["at"] - DOMES
                    if js in jumped:
                        s0 = dict(src.get(r["name"], {}), stage=r["at"]) if r["name"] in src else None
                        if s0 is None:
                            continue
                        r2 = SC.probe_screw(s0, pp)
                        if not r2["result"].startswith("pass"):
                            clash.append(dict(name=r["name"], stage=js, blocked_by=sorted(set(r2["tool_blocked_by"]) | set(r2["head_blocked_by"]))))
                row["jumps_ahead_of"] = [names[j] for j in jumped]
                row["then_fail"] = clash
                if clash:
                    row["goes_in"] += (f"; but with it in, {len(clash)} screws of the stage it jumps lose their path "
                                       f"({', '.join(sorted({c['name'] for c in clash}))}): no order works, the mount needs a fix")
                    row["deadlock"] = True
        elif nopath or own:
            row["goes_in"] = f"after the frame (glue-up {last_gl} cured); some screws have no path (see the list)"
        else:
            row["goes_in"] = f"after the frame (glue-up {last_gl} cured) and the domes"
        out.append(row)
    return out


# ------------------------------------------------------------------------------------------------------------ fixes
def _bore_clear(model, i, k, ext):
    """the bore of end k of rod i carried ext past its floor: clear of the part's other bores by 1.0 of wall (C)"""
    rods = model["rods"]; e = rods[i]["ends"][k]
    p0, p1 = e["F"], e["F"] - e["u"] * ext
    rr = e["bore"] / 2
    ts = np.linspace(0, 1, 25)
    A_ = p0[None, :] + ts[:, None] * (p1 - p0)[None, :]
    for j, q in enumerate(rods):
        for kk, f in enumerate(q["ends"]):
            if f["part"] != e["part"] or (j == i and kk == k):
                continue
            B_ = f["F"][None, :] + ts[:, None] * (f["mouth"] - f["F"])[None, :]
            dmin = float(np.min(np.linalg.norm(A_[:, None, :] - B_[None, :, :], axis=2)))
            if dmin < rr + f["bore"] / 2 + 1.0:
                return False, f"meets the {q['name']} bore (wall {dmin - rr - f['bore'] / 2:.1f})"
    return True, ""


def _present(model, plan, i):
    """parts and finished rods in place when rod i's second part is in (its fix goes in then)"""
    rods = model["rods"]; seq = plan["seq"]
    st = max(seq.index(e["part"]) for e in rods[i]["ends"])
    parts = set(seq[:st + 1])
    done = [j for j, r in enumerate(rods) if j != i and all(e["part"] in parts for e in r["ends"])]
    return parts, done


def through_ok(model, plan, i, k):
    """a through-socket at end k of rod i: the bore runs on through the part and out of its back; the rod is fed in from behind
    along its own axis, through the part and across the gap into the other end's socket. Needs: the bore through the part clear of
    its other bores (1.0 of wall, C), and the rod's whole length clear behind the part's back face (parts and rods in place then, M)"""
    rods = model["rods"]; r = rods[i]; e = r["ends"][k]
    t = model["P"][e["part"]]["t"]
    loc, _, _ = t.ray.intersects_location([e["F"] - e["u"] * 0.2], [-e["u"]])
    back = float(max(np.dot(loc - e["F"], -e["u"]))) + 0.5 if len(loc) else 0.5
    ok, why = _bore_clear(model, i, k, back)
    if not ok:
        return False, why
    p0 = e["F"] - e["u"] * back
    reg = cyl_mf(p0, p0 - e["u"] * (r["L"] + 5.0), r["d_out"] / 2 + 1.0)
    parts, done = _present(model, plan, i)
    P = model["P"]
    obst = [P[q] for q in parts if q != e["part"]] + [dict(name="rod " + rods[j]["name"], m=rod_mf(rods[j])) for j in done]
    for q in obst:
        if "lo" not in q:
            q["lo"], q["hi"] = bbox(q["m"])
    h = hits(reg, obst)
    if h:
        return False, "the feed line behind it hits " + ", ".join(sorted(h)[:3])
    return True, f"bore {back:.0f} through {e['part']}, the rod fed {r['L']:.0f} from behind"


def open_side_ok(model, i, k):
    """an open-side socket with a printed cap at end k: the rod's far end goes fully home first while this end is bent aside, then
    springs into the open side. Its end must clear the node's hub while the far end slides in: a side throw of the collar's radius +
    the rod's + 1 (E) as a cantilever (strain 3 d r / S^2, force 3 E I d / S^3)"""
    r = model["rods"][i]; e = r["ends"][k]
    need = e["bore"] / 2 + 3.0 + r["d_out"] / 2 + 1.0
    S = r["S"] + e["d"]
    ro = r["d_out"] / 2
    d_strain = r["eps"] * S ** 2 / (3 * ro); d_force = ASSUME["hand_N"] * S ** 3 / (3 * r["E"] * r["I"])
    have = min(d_strain, d_force)
    return have >= need, need, have


def open_slot_ok(model, i, k):
    """an open-side slot at end k run on past its floor by the other end's depth + 1: the rod drops in from the side, slides back
    into the other socket, a printed plug sets its depth and a cap closes the slot. The slot's run past the floor must clear the
    part's other bores (C)"""
    r = model["rods"][i]; o = r["ends"][1 - k]
    return _bore_clear(model, i, k, o["d"] + 1.0)


def propose(model, plan):
    rods = model["rods"]; out = []
    for i in plan["problem_rods"]:
        r = rods[i]; a, b = r["ends"]
        why = plan["why"][i]
        fixes = []
        if a["part"] == b["part"]:
            fixes.append(dict(fix="print it into the part", owner=a["part"],
                              note="both ends in one rigid part: the carbon cannot go in between two fixed sockets of one print"))
        for k in (0, 1):
            e = r["ends"][k]
            ok, note = through_ok(model, plan, i, k)
            if ok:
                fixes.append(dict(fix=f"through-socket at {e['node']} ({e['part']})", owner=e["part"], note=note + "; a depth mark "
                                  "sets it; epoxy or a printed plug closes the back"))
        for k in (0, 1):
            e = r["ends"][k]
            ok, need, have = open_side_ok(model, i, k)
            if ok:
                fixes.append(dict(fix=f"open-side socket and a printed cap at {e['node']} ({e['part']})", owner=e["part"],
                                  note=f"far end home first, this end swung in from the side: throw {need:.1f} needed, {have:.1f} at a safe "
                                       f"bend (E); the cap glued over"))
        if not any(f["fix"].startswith("open-side socket") for f in fixes):
            for k in (0, 1):
                e = r["ends"][k]
                ok, note = open_slot_ok(model, i, k)
                if ok:
                    fixes.append(dict(fix=f"open-side slot at {e['node']} ({e['part']}), run {r['ends'][1 - k]['d'] + 1:.0f} past the floor",
                                      owner=e["part"], note="the rod drops in from the side, slides into the other socket; a printed "
                                      "plug sets the depth, a printed cap closes the slot"))
        if r["L"] < 60.0 and a["part"] != b["part"]:
            fixes.append(dict(fix=f"print it into {a['part']} or {b['part']} (merge the two prints)", owner=f"{a['part']}, {b['part']}",
                              note=f"cut {r['L']:.1f} mm"))
        if not fixes:
            fixes.append(dict(fix="split the part or change the layout", owner=f"{a['part']}, {b['part']}",
                              note="no through-socket or open-side socket fits (bores in the way, rod too stiff to swing)"))
        out.append(dict(rod=r["name"], section=r["section"], parts=[a["part"], b["part"]], redesign=r["redesign"], why=why, fixes=fixes))
    return out


# ------------------------------------------------------------------------------------------------------------ run
def dir_words(m):
    if m is None:
        return "first part (on the bench)"
    names = [("+x (nose)", [1, 0, 0]), ("-x (aft)", [-1, 0, 0]), ("+y (left)", [0, 1, 0]), ("-y (right)", [0, -1, 0]),
             ("up", [0, 0, 1]), ("down", [0, 0, -1])]
    best = max(names, key=lambda n: float(np.dot(m, n[1])))
    return f"{best[0]} {ang(m, np.asarray(best[1], float)):.0f} deg off"


def run(frame_path=FRAME, asm_path=ASSEMBLY, redesign=REDESIGN, beam=40, anneal_iters=40000, log=print):
    t0 = time.time()
    model = load(frame_path, asm_path, redesign, log=log)
    log(f"  {len(model['rods'])} rods on {len({e['part'] for r in model['rods'] for e in r['ends']})} parts")
    measure_sockets(model, log=log)
    allowances(model)
    plan = search(model, beam=beam, anneal_iters=anneal_iters, log=log)
    rods = model["rods"]
    prob, why = [], {}
    for i in plan["same_part"]:
        prob.append(i); why[i] = "both ends in one rigid part"
    for si, ev in enumerate(plan["steps"]):
        for i in ev["fail"]:
            prob.append(i)
            k = [kk for ii, kk in ev["eng"] if ii == i][0]
            e = rods[i]["ends"][k]
            th = ang(ev["m"], e["u"])
            o = rods[i]["ends"][1 - k]
            g = e if e["alpha"] >= o["alpha"] else o
            why[i] = (f"{ev['part']} slides on along {dir_words(ev['m'])}; this rod is {th:.1f} deg off that move and gives "
                      f"{math.degrees(g['alpha']):.1f} at most (its {g['node']} socket, depth {g['d']:g}, allowance {g['allow_mm']:.2f} "
                      f"mm E), the part's other rods pull the move their way")
    plan["problem_rods"] = prob; plan["why"] = why
    gl, cap = glueups(model, plan)
    log(f"  {len(gl)} glue-ups (cap {cap} joints each, E)")
    acc = access(model, plan, log=log)
    sc, sl, DOMES = screw_check(model, plan, log=log)
    fixes = propose(model, plan)
    res = assemble_result(model, plan, gl, cap, acc, sc, sl, DOMES, fixes)
    res["seconds"] = round(time.time() - t0, 1)
    return res, model, plan


def assemble_result(model, plan, gl, cap, acc, sc, sl, DOMES, fixes):
    rods = model["rods"]; seq = plan["seq"]
    step_of = {p: k + 1 for k, p in enumerate(seq)}
    rrows = []
    for i, r in enumerate(rods):
        st = max(step_of[e["part"]] for e in r["ends"])
        ev = plan["steps"][st - 1]
        status = "problem" if i in plan["problem_rods"] else ("bend" if i in ev["bend"] else "clean")
        rrows.append(dict(
            rod=r["name"], section=r["section"], role=r["role"], cut_mm=round(r["L"], 1), free_span_mm=round(r["S"], 1),
            redesign=r["redesign"], status=status, seated_at_step=st, ratio=ev["ratio"].get(i),
            bend_mm=r["bend_mm"], bend_by=r["bend_by"],
            ends=[dict(node=e["node"], part=e["part"], depth_C=e["d"], depth_M=e["d_M"], wall_min_M=e["d_M_min"], bore_C=e["bore"],
                       floor_M=e["floor_M"], bore_clear_M=e["bore_clear_M"], play_mm=e["play_mm"], allow_mm=e["allow_mm"],
                       cone_deg=round(math.degrees(e["alpha"]), 2), axis=[round(float(c), 4) for c in e["u"]],
                       floor=[round(float(c), 2) for c in e["F"]]) for e in r["ends"]]))
    steps = []
    for k, ev in enumerate(plan["steps"]):
        a = acc[k]
        g = next(j for j, x in enumerate(gl) if k in x["steps"])
        steps.append(dict(
            step=k + 1, glueup=g + 1, part=ev["part"], move=None if ev["m"] is None else [round(float(c), 4) for c in ev["m"]],
            move_words=dir_words(ev["m"]),
            seats=[rods[i]["name"] for i in ev["seat"]], bends=[rods[i]["name"] for i in ev["bend"]],
            ride_in=[rods[i]["name"] for i in ev["seat"] if ev["rides"].get(i)],
            fails=[rods[i]["name"] for i in ev["fail"]],
            fixed_here=[rods[i]["name"] for i in plan["problem_rods"] if i not in ev["fail"] and step_of[ev["part"]] ==
                        max(step_of[e["part"]] for e in rods[i]["ends"])] + [rods[i]["name"] for i in ev["fail"]],
            ratios={rods[i]["name"]: v for i, v in ev["ratio"].items()},
            sweep=a.get("sweep"), push=a.get("push"), rod_paths_blocked=a.get("rod_paths_blocked", {}), swab_blocked=a["swab_blocked"]))
    n = len(rods); npb = len(plan["problem_rods"])
    nb = sum(1 for r in rrows if r["status"] == "bend")
    out = dict(
        check="rod assembly (Spark 6 Dec, relayed)", frame=model["frame"], assembly=model["assembly"], assumptions=ASSUME,
        redesign_area=model["redesign"],
        summary=dict(rods=n, clean=n - npb - nb, bend=nb, problems=npb,
                     problems_outside_redesign=sum(1 for i in plan["problem_rods"] if not rods[i]["redesign"]),
                     parts=len(seq), glueups=len(gl), set_waits=sum(1 for g in gl if g["wait"]), joints_per_glueup_cap=cap,
                     joints=sum(g["joints"] for g in gl),
                     sweeps_blocked=[s["part"] for s in steps if s["sweep"] and not s["sweep"]["clear"]],
                     push_blocked=[s["part"] for s in steps if s["push"] and not s["push"]["clear"]],
                     swabs_blocked=sum(len(s["swab_blocked"]) for s in steps),
                     rod_paths_blocked=sum(len(s["rod_paths_blocked"]) for s in steps),
                     screws=f"{sum(r['result'].startswith('pass') for r in sc)} of {len(sc)} at their stage",
                     screws_no_path=[r["name"] for r in sc if not r["result"].startswith("pass") and r.get("latest_step") is None],
                     screws_own_item=[dict(name=r["name"], blocked_by=r["own_stage_blocked"]) for r in sc
                                      if not r["result"].startswith("pass") and r.get("own_stage_blocked")],
                     screws_early=[dict(name=r["name"], goes_in=when_words(r["latest_step"], len(seq), DOMES, model["A"].get("stages", []),
                                                                         {k + 1: j + 1 for j, g in enumerate(gl) for k in g["steps"]}))
                                   for r in sc if not r["result"].startswith("pass") and r.get("latest_step")],
                     slides=[dict(name=s["name"], result=s["result"]) for s in sl]),
        order=seq, steps=steps,
        glueups=[dict(glueup=j + 1, kind=g["kind"], steps=[k + 1 for k in g["steps"]], parts=[seq[k] for k in g["steps"]],
                      joints=g["joints"], wait_to_set_first=g["wait"], why=g["why"],
                      bench=[dict(rod=rods[i]["name"], into=P_) for i, P_ in g["bench"]])
                 for j, g in enumerate(gl)],
        pending=PENDING,
        domes_step=DOMES, electronics=electronics(model, plan, gl, sc, sl, DOMES), rods=rrows, problems=fixes, screws=sc, slides=sl)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frame", default=FRAME)
    ap.add_argument("--assembly", default=ASSEMBLY)
    ap.add_argument("--out", default=os.path.join(HERE, "rod_assembly.json"))
    ap.add_argument("--html", default=os.path.join(HERE, "assembly_order", "index.html"))
    ap.add_argument("--redesign", default=",".join(REDESIGN))
    ap.add_argument("--beam", type=int, default=40)
    ap.add_argument("--anneal", type=int, default=40000)
    a = ap.parse_args()
    res, model, plan = run(a.frame, a.assembly, tuple(x.strip() for x in a.redesign.split(",") if x.strip()), a.beam, a.anneal)
    json.dump(res, open(a.out, "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    print(json.dumps(res["summary"], indent=1))
    if a.html:
        from duet.overseer import rod_assembly_page as RP
        os.makedirs(os.path.dirname(a.html), exist_ok=True)
        RP.write(res, model, plan, a.html)


if __name__ == "__main__":
    main()
