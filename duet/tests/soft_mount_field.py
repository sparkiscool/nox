"""Soft core mount field (REDO item 3): the candidates, the screen and the finalists' full runs on the V2 frames.

Spark 4 Dec (re-aim): "We will not keep ve faster than 1.5 not really worried about flight collisions since we have avoidance
software more just landing". So the landing cases drive the study. Target (DEFAULT, the coordinator's, Spark gave none): no
damage from a 30 cm drop (2.43 m/s vertical) at any tilt up to 30 deg. In-flight hits: a 1.5 m/s frontal and side hit,
pass or fail. Vibration, prop clearance (cage first, with the isolator's travel) and box fit kept.

  python3 duet/tests/soft_mount_field.py screen scout      -> duet/results/soft_mount_scout_screen.json
  python3 duet/tests/soft_mount_field.py final scout S06 S17 ...  -> duet/results/soft_mount_scout_final.json

The isolator families (TYPES) carry their sources; every number is tagged: P measured, M mesh, C CAD, E estimate, F frame
model. The isolator's own law (k, ratio, damping) is E from the sources; every result is F.
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, math, time, copy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import soft_mount as SM            # noqa: E402
import landing_model as LM         # noqa: E402
import frame as F                  # noqa: E402

H_TARGET = 30.0                    # cm, DEFAULT (coordinator, 4 Dec): no damage from a 30 cm drop at any tilt up to 30 deg
V_WALL = 1.5                       # m/s, Spark 4 Dec: "We will not keep ve faster than 1.5"
G0 = 9.81

# ------------------------------------------------------------------------------------------------- isolator families (E)
# ratio = k_lat / k_ax (lateral: across the member; axial: along it, cage toward core). zeta: the elastomer's loss factor / 2
# at the mount's own frequency. rot_L2: k_rot = k_lat x rot_L2 (mm^2; a sleeve of length L tilting: k_lat L^2 / 12, L 12 to
# 18 mm). mass: per joint size (bore 3.2 / 6.2): (g on the sleeve, moving with the cage member; g on the housing, the core
# side), from the part volumes (TPU 1.21, PCTG 1.27 g/cc). stroke: travel to the hard stop (axial, lateral) mm.
TYPES = {
    "tpu_sleeve": dict(label="TPU 95A sleeve bushing printed into the socket (tube in shear along it, radial across)",
                       ratio=4.0, zeta=0.07, rot_L2=20.0, mass={3: (0.6, 0.9), 6: (1.5, 2.6)}, stroke=(6.0, 3.0),
                       src="TPU 95A E 9.2 MPa (repo materials; Platek et al. 2020 Polymers 12:2120, 9.4 MPa); bonded bushing "
                           "radial/axial 3 to 5 (E); TPU loss factor 0.1 to 0.2 (E)"),
    "tpu_flex": dict(label="TPU 95A printed flexure spring (paired S beams round the socket, same rate along and across)",
                     ratio=1.0, zeta=0.05, rot_L2=30.0, mass={3: (0.8, 1.0), 6: (1.6, 2.6)}, stroke=(6.0, 6.0),
                     src="printed TPU 95A flexible joints k 0.25 to 2.1 N/mm per beam, low damping (Rodriguez-Flores et al. "
                         "2025 PLOS ONE); TPU 95A E 9.2 MPa (repo)"),
    "flyability": dict(label="high-loss TPE radial studs, Elios style (stiff in compression, 3x softer in shear and tension)",
                       ratio=1 / 3.0, zeta=0.5, rot_L2=20.0, mass={3: (0.8, 1.0), 6: (1.8, 2.6)}, stroke=(6.0, 6.0),
                       src="Flyability US 11,661,188 suspension (elastomer studs or radial beams, 80 to 200 % elongation); "
                           "cage_and_crash.md rule 13 (damping ratio 0.4 to 0.6, shear and tension compliance 2 to 5x "
                           "compression); Elios 3 spec 'thermoplastic elastomer suspensions'"),
    "sorbothane": dict(label="Sorbothane 50 to 70 duro bushing (bought sheet, cut)", ratio=1 / 3.0, zeta=0.25, rot_L2=15.0,
                       mass={3: (0.9, 1.2), 6: (2.2, 3.0)}, stroke=(4.0, 2.5),
                       src="Sorbothane material data (30 to 70 Shore 00, dynamic strain < 40 % for > 1e6 cycles, 40 to 60 % "
                           "for > 1000; tensile 107 to 191 psi); loss factor ~0.5 (E)"),
    "silicone": dict(label="silicone rubber grommet (bought, M3 or M6 size)", ratio=1.0, zeta=0.15, rot_L2=15.0,
                     mass={3: (0.4, 1.0), 6: (0.7, 2.6)}, stroke=(3.0, 3.0),
                     src="silicone loss factor 0.13 (filled) to 0.6 (NPTEL Module 3); grommet travel ~ its wall (E)"),
    "balls": dict(label="silicone gimbal damper balls (bought, 1 per 3 mm joint, 2 per 6 mm joint)", ratio=0.5, zeta=0.15,
                  rot_L2=40.0, mass={3: (0.5, 1.2), 6: (1.0, 2.6)}, stroke=(4.0, 4.0),
                  src="FlyingTech mini ball 65 g rating, 0.5 g; ShokiTech 120 to 180 g, 1.5 g (sellers' data, no rate "
                      "published: k E)"),
    "shear": dict(label="shear sandwich: elastomer pads sheared by motion along the member, compressed across", ratio=6.0,
                  zeta=0.2, rot_L2=25.0, mass={3: (1.0, 1.2), 6: (2.0, 3.0)}, stroke=(6.0, 1.5),
                  src="compression/shear stiffness of a bonded pad 5 to 10 at shape factor ~1 (E)"),
    "wire": dict(label="miniature helical wire rope isolator", ratio=0.5, zeta=0.12, rot_L2=40.0, mass={3: (3.0, 1.5), 6: (5.0, 3.0)},
                 stroke=(6.0, 6.0),
                 src="wire rope isolators: shear/roll 103 to 351, tension/compression 59 to 552 N/mm, energy dissipation "
                     "0.13 to 0.27 at 3 mm (Leblouba, Balaji, Muhammad 2022, Heliyon 8(10) e10944)"),
}


def joint_size(m, e):
    sk = m.get(f"socket_{e}") or {}
    return 6 if float(sk.get("bore_mm", 3.2)) > 4.5 else 3


def spec_fn(t, k_ax, stroke=None, preload=0.0, stage=None, k2=None, zeta=None, rot_L2=None):
    """the isolator spec per joint for family t at axial rate k_ax (N/mm)"""
    T = TYPES[t]

    def f(m, e):
        sz = joint_size(m, e); sl, hs = T["mass"][sz]
        sa, sl_ = (stroke if stroke is not None else T["stroke"])
        k_lat = k_ax * T["ratio"]
        p = dict(k_ax=k_ax, k_lat=k_lat, k_rot=k_lat * (rot_L2 or T["rot_L2"]), stroke_ax=sa, stroke_lat=sl_,
                 zeta=T["zeta"] if zeta is None else zeta,
                 mass_g=sl, housing_g=hs)
        if preload:
            p["preload"] = preload
        if stage:
            p.update(stage=stage, k2_ax=k2, k2_lat=k2 * T["ratio"])
        return p
    return f


def foot_spec(k, stroke=6.0, t="tpu_flex"):
    """a series isolator under a foot (between the floor node and its bumper): a TPU column or spring, stroke = lift"""
    T = TYPES[t]
    return dict(k_ax=k, k_lat=k * T["ratio"], k_rot=k * T["ratio"] * T["rot_L2"], stroke_ax=stroke, stroke_lat=stroke,
                zeta=T["zeta"], mass_g=2.0, lift_mm=stroke)


def pack_spec(k, stroke=5.0, t="tpu_flex"):
    T = TYPES[t]
    return dict(k_ax=k, k_lat=k * T["ratio"], k_rot=k * T["ratio"] * 200.0, stroke_ax=stroke, stroke_lat=stroke,
                zeta=T["zeta"], mass_g=6.0)


# ------------------------------------------------------------------------------------------------- placements
HEAD = {"scout": ["HB", "HL", "HR"], "overseer": ["HU+", "HL+", "HU-", "HL-"]}
CARRIER = {"overseer": ["KF+", "KL+", "KM+", "KB+", "KF-", "KL-", "KM-", "KB-", "SEAT", "PACK"]}


def placement(data, drone, place):
    """(members, group) for a placement name"""
    nn = data["node_names"]
    full = [data["members"][k]["name"] for k, e in SM.crossing(data, drone)]
    if place == "full":
        return full, None
    if place == "pods":                 # partial: the pod-to-cage rods only (the core ties stay rigid)
        return [m for m in full if m.startswith("P")], None
    if place == "ties":                 # partial: the core's own ties only (the pods' rods stay rigid)
        return [m for m in full if not m.startswith("P")], None
    if place == "lower":                # partial: every tie to the bottom ring (B nodes); the top ties stay rigid
        out = []
        for k, e in SM.crossing(data, drone):
            m = data["members"][k]; cage = m["j"] if e == "i" else m["i"]
            if nn[int(cage)].startswith("B"):
                out.append(m["name"])
        return out, None
    if place == "head":
        return SM.crossing_group(data, HEAD[drone]), HEAD[drone]
    if place == "carrier":
        return SM.crossing_group(data, CARRIER[drone]), CARRIER[drone]
    if place in ("feet", "pack", "none"):
        return [], None
    raise KeyError(place)


def feet_of(data):
    nn = data["node_names"]; L = set(int(i) for i in data["landing_nodes"])
    return [nn[int(s["i"])] for s in data["springs"] if s.get("role") == "bumper" and int(s["j"]) in L]


# ------------------------------------------------------------------------------------------------- the field
def candidates(drone):
    """>= 20 per drone: families x placements x rates x travel, preloaded and two-stage forms, partial cuts, combinations.
    k is per joint (N/mm, axial); the joint count n is the placement's"""
    C = []

    def add(cid, place, t=None, k=None, **kw):
        C.append(dict(id=cid, place=place, type=t, k=k, **kw))
    if drone == "scout":
        add("S00", "none")
        for i, k in enumerate((2.5, 5, 10, 20)):
            add(f"S0{i + 1}", "full", "tpu_sleeve", k)
        for i, k in enumerate((5, 10, 20)):
            add(f"S0{i + 5}", "full", "tpu_flex", k)
        for i, k in enumerate((10, 20, 40)):
            add(f"S{i + 8:02d}", "full", "flyability", k)
        add("S11", "full", "sorbothane", 10); add("S12", "full", "sorbothane", 20)
        add("S13", "full", "silicone", 10); add("S14", "full", "balls", 10)
        add("S15", "full", "shear", 5); add("S16", "full", "wire", 20)
        add("S17", "full", "tpu_flex", 10, preload=5.0); add("S18", "full", "tpu_flex", 10, preload=10.0)
        add("S19", "full", "tpu_flex", 4, stage=8.0, k2=20)
        add("S20", "full", "tpu_flex", 10, stroke=(3.0, 3.0)); add("S21", "full", "tpu_flex", 10, stroke=(9.0, 9.0))
        add("S22", "pods", "tpu_flex", 10); add("S23", "ties", "tpu_flex", 10)
        add("S24", "head", "tpu_flex", 20)
        add("S25", "feet", feet_k=10); add("S26", "feet", feet_k=30)
        add("S27", "pack", pack_k=20)
        add("S28", "full", "tpu_flex", 10, feet_k=30); add("S29", "full", "flyability", 20, feet_k=30)
        # round 2 (after the first screen: damping is the lever, the cage loses the core's bracing)
        add("S30", "full", "flyability", 5); add("S31", "full", "flyability", 10, stroke=(4.0, 4.0))
        add("S32", "full", "flyability", 10, stroke=(9.0, 9.0)); add("S33", "full", "flyability", 10, feet_k=30)
        add("S34", "head", "flyability", 20); add("S35", "full", "flyability", 10, preload=5.0)
        add("S36", "full", "flyability", 10, zeta=0.25); add("S37", "full", "flyability", 10, zeta=0.1)
        add("S38", "full", "flyability", 10, rot_L2=200.0); add("S39", "full", "tpu_flex", 10, zeta=0.5)
        # the head alone (S24: 51 cm for 8 g, but the camera rides it at 33 Hz): a preload keeps it rigid in flight
        add("S40", "head", "tpu_flex", 20, preload=5.0); add("S41", "head", "flyability", 20, preload=5.0)
        add("S42", "head", "tpu_flex", 10, preload=5.0)
    else:
        add("O00", "none")
        for i, k in enumerate((2, 4, 8)):
            add(f"O0{i + 1}", "full", "tpu_sleeve", k)
        for i, k in enumerate((4, 8, 16, 32)):
            add(f"O0{i + 4}", "full", "tpu_flex", k)
        for i, k in enumerate((8, 16, 32)):
            add(f"O{i + 8:02d}", "full", "flyability", k)
        add("O11", "full", "sorbothane", 16); add("O12", "full", "silicone", 8); add("O13", "full", "balls", 8)
        add("O14", "full", "shear", 4); add("O15", "full", "wire", 16)
        add("O16", "full", "tpu_flex", 8, preload=15.0); add("O17", "full", "tpu_flex", 8, preload=30.0)
        add("O18", "full", "tpu_flex", 3, stage=9.0, k2=16)
        add("O19", "full", "tpu_flex", 8, stroke=(5.0, 5.0)); add("O20", "full", "tpu_flex", 8, stroke=(12.0, 12.0))
        add("O21", "lower", "tpu_flex", 8)
        add("O22", "head", "tpu_flex", 16); add("O23", "carrier", "tpu_flex", 16)
        add("O24", "feet", feet_k=15); add("O25", "feet", feet_k=40)
        add("O26", "pack", pack_k=30)
        add("O27", "full", "tpu_flex", 8, feet_k=40); add("O28", "head", "tpu_flex", 16, feet_k=40)
        # round 2 (after the first screen: a full cut puts the side cameras and the L2 on the cage's mode, 33 to 77 Hz;
        # a preload keeps them rigid in flight, damping and a stiffer rate move the mode up)
        add("O29", "full", "flyability", 16, preload=15.0); add("O30", "full", "flyability", 32, preload=15.0)
        add("O31", "full", "tpu_sleeve", 8, preload=15.0); add("O32", "full", "sorbothane", 32)
        add("O33", "full", "flyability", 64); add("O34", "lower", "flyability", 16)
        add("O35", "feet", feet_k=25); add("O36", "full", "flyability", 16, feet_k=40)
        add("O37", "full", "flyability", 16, preload=15.0, feet_k=40)
    return C


def build(drone, c, data=None):
    """(frame dict with the candidate's isolators, info)"""
    data = data or SM.load_data(drone)
    members, group = placement(data, drone, c["place"])
    p = spec_fn(c["type"], c["k"], c.get("stroke"), c.get("preload", 0.0), c.get("stage"), c.get("k2"), c.get("zeta"),
                c.get("rot_L2")) if c.get("type") else None
    feet = feet_of(data) if c.get("feet_k") else ()
    pf = foot_spec(c["feet_k"]) if c.get("feet_k") else None
    pk = pack_spec(c["pack_k"]) if c.get("pack_k") else None
    if not members and not feet and pk is None:
        d = copy.deepcopy(data); d["isolators"] = []
    else:
        d = SM.with_isolators(data, drone, members=members, feet=feet, pack=pk, p=p, p_feet=pf, tag=c["id"], group=group)
    return d, info(data, d, drone, c, members, group)


def info(d0, d, drone, c, members, group):
    """mass added (g), joint count, the core side's static sag on its isolators (mm, 1 g down: hover and in the box), CG
    shift (mm), the summed rates"""
    tot0 = sum(m["mass_g"] for m in d0["masses"]) + sum(b["mass_g"] for b in d0["rigid_bodies"])
    tot1 = sum(m["mass_g"] for m in d["masses"]) + sum(b["mass_g"] for b in d["rigid_bodies"])
    out = dict(n_iso=len(d.get("isolators", [])), n_joints=len(members), added_g=round(tot1 - tot0, 1),
               mass_g=round(tot1, 1))
    nn = d["node_names"]
    if members:
        s = SM.side_nodes(d0, drone) if group is None else {nn.index(g) for g in group}
        m_in = SM.group_mass(d0, s)
        kz = kx = ky = 0.0
        for q in d["isolators"]:
            sp = d["springs"][q]
            if not str(sp.get("name", "")).startswith("isolator"):
                continue
            a = np.asarray(sp["axis"], float); a /= np.linalg.norm(a)
            ka = sp["k_after"] if sp.get("preload_N") and sp["k_axial"] >= F.K_RIGID_ISO * 0.99 else sp["k_axial"]
            kl = sp["k_after_lateral"] if sp.get("preload_lateral_N") and sp["k_lateral"] >= F.K_RIGID_ISO * 0.99 else sp["k_lateral"]
            for comp, nm in ((2, "z"), (0, "x"), (1, "y")):
                kk = ka * a[comp] ** 2 + kl * (1 - a[comp] ** 2)
                if nm == "z":
                    kz += kk
                elif nm == "x":
                    kx += kk
                else:
                    ky += kk
        pre = c.get("preload", 0.0)
        sag = 0.0 if pre and pre * len(members) > m_in * G0e() else m_in * G0e() / max(kz, 1e-9)
        out.update(inside_g=round(m_in, 1), K_dir_N_mm=dict(x=round(kx, 1), y=round(ky, 1), z=round(kz, 1)),
                   sag_1g_mm=round(sag, 3), f_rigid_body_hz=dict({a: round(math.sqrt(k / max(m_in * (tot1 - m_in) / tot1, 1e-9)) * 1e3
                                                                       / (2 * math.pi), 1) for a, k in (("x", kx), ("y", ky), ("z", kz))}))
    if drone not in _CG0:
        _CG0[drone] = np.asarray(SM.model_of(d0, drone).cg, float)
    M1 = SM.model_of(d, drone)
    out["cg_shift_mm"] = [round(float(x), 2) for x in (np.asarray(M1.cg) - _CG0[drone])]
    return out


_CG0 = {}


def G0e():
    return G0 * 1e-3            # N per g


# ------------------------------------------------------------------------------------------------- cases
def case_set_30(model):
    """the landing cases up to 30 deg: run_v2's set (flat, eight 20 deg tilts, corners, one foot first at 30 deg) plus eight
    30 deg tilts (the slap at the target's largest tilt)"""
    base = _CASE_SET(model)
    t30 = _CASE_SET(model, tilt=30.0, corners=False, flat=False, foot_tilt=0)
    return base + t30


_CASE_SET = LM.case_set


def mirror_key(name):
    """one of each mirror pair (+y and -y) for the screen pick"""
    return name


# ------------------------------------------------------------------------------------------------- one candidate
def drops(model, drone, cases, h, D=None):
    caps1, caps100 = SM.caps_pair(model)
    out = []
    for c in cases:
        (r1, r100), H, D = SM.drop(model, drone, c, h, [caps1, caps100], D=D)
        out.append(dict(case=c["name"], u=round(r1[0], 3), check=r1[1], where=r1[2][:50], u100=round(r100[0], 3),
                        h_est_cm=round(h / max(r1[0], 1e-3) ** 2, 1), clr_min_mm=clr_min(H), **gaps(H), iso=iso_sum(model, H)))
    return out, D


def walls(model, drone, v=V_WALL, dirs=(("front", (1, 0, 0)), ("side", (0, 1, 0)))):
    caps1, caps100 = SM.caps_pair(model)
    out = []; D = None
    for nm, dvec in dirs:
        (r1, r100), H, D = SM.wall_hit(model, drone, dvec, v, [caps1, caps100], D=D)
        out.append(dict(dir=nm, v=v, u=round(r1[0], 3), check=r1[1], where=r1[2][:50], u100=round(r100[0], 3),
                        clr_min_mm=clr_min(H), **gaps(H), iso=iso_sum(model, H)))
    return out


def clr_min(H):
    c = np.asarray(H.get("clr", []), float)
    if c.size == 0:
        return None
    return round(float(np.nanmin(c)), 2)


def gaps(H):
    """cage first through the hit: the props' leading points and the head's nodes against the obstacle plane, at the start
    and at their closest (mm, F); the drop is the travel of the stiff side into the cage's lead"""
    out = {}
    for k, nm in (("pgap", "prop"), ("hgap", "head")):
        g = np.asarray(H.get(k, []), float)
        if g.size and np.isfinite(g).any():
            out[f"{nm}_gap0_mm"] = round(float(g[0]), 1); out[f"{nm}_gap_min_mm"] = round(float(np.nanmin(g)), 1)
    return out


def iso_sum(model, H):
    pk = SM.iso_peaks(model, H)
    if not pk:
        return None
    tr = max(max(x["travel_mm"]) for x in pk)
    return dict(travel_max_mm=round(tr, 2), F_max_N=round(max(x["F_N"] for x in pk), 1), stop=any(x["stop"] for x in pk),
                n_stop=sum(1 for x in pk if x["stop"]))


def vib(model, drone):
    """the isolation modes (free-free modes with >= 30 % of their strain energy in the isolators), the first elastic mode and
    the sensor mounts (frame.t5, core held)"""
    out = {}
    try:
        im = SM.iso_modes(model, n=14)
        iso = [m for m in im if m["iso_energy"] >= 0.3]
        out["iso_modes_hz"] = [m["hz"] for m in iso][:8]
        out["first_elastic_hz"] = im[0]["hz"] if im else None
        out["modes"] = im[:10]
    except Exception as ex:                          # noqa: BLE001
        out["iso_modes_err"] = str(ex)[:120]
    try:
        t = F.t5(model, base_body="core")
        out["core_mode_hz"] = t.get("core_mode", {}).get("hz")
        out["sensors"] = [dict(name=s["name"], hz=s.get("first_mode_hz"), ok=s.get("pass")) for s in t.get("sensors", [])]
    except Exception as ex:                          # noqa: BLE001
        out["t5_err"] = str(ex)[:120]
    return out


# ------------------------------------------------------------------------------------------------- the screen
def screen(drone, ids=None, log=print):
    LM.case_set = case_set_30
    data = SM.load_data(drone)
    res_path = os.path.join(ROOT, f"duet/results/soft_mount_{drone}_screen.json")
    prev = json.load(open(res_path)) if os.path.exists(res_path) else {}
    out = dict(drone=drone, h_target_cm=H_TARGET, v_wall=V_WALL, tag="F", types={k: {q: v for q, v in t.items()} for k, t in TYPES.items()},
               rigid_all=prev.get("rigid_all"), cases=prev.get("cases"), rows=prev.get("rows", []))
    done = {r["id"] for r in out["rows"]}

    def save():
        json.dump(out, open(res_path, "w"), indent=1, default=float)
    # the rigid frame on every case at the target height: picks the screen's cases
    if not out["rigid_all"]:
        M0 = SM.model_of(data, drone); t = time.time()
        allc = LM.case_set(M0)
        rows, _ = drops(M0, drone, allc, H_TARGET)
        out["rigid_all"] = sorted(rows, key=lambda r: -r["u"])
        log(f"{drone} rigid at {H_TARGET} cm: " + ", ".join(f"{r['case'][:20]} {r['u']:.2f}" for r in out["rigid_all"][:6])
            + f"  ({time.time() - t:.0f} s)")
        save()
    if not out["cases"]:
        # the worst of each kind (20 and 30 deg tilt: the slap; one foot first; a corner; flat), the four highest of those
        worst = []
        for pref in ("tilt20", "tilt30", "one foot", "corner", "flat"):
            w = next((r for r in out["rigid_all"] if r["case"].startswith(pref)), None)
            if w:
                worst.append(w)
        worst.sort(key=lambda r: -r["u"])
        out["cases"] = [r["case"] for r in worst[:4]]
        save()
    log(f"{drone} screen cases: {out['cases']}")
    for c in candidates(drone):
        if ids and c["id"] not in ids or c["id"] in done:
            continue
        t = time.time()
        try:
            d, inf = build(drone, c, data)
            M = SM.model_of(d, drone)
            cs = SM.cases_by_name(M, out["cases"])
            dr, D = drops(M, drone, cs, H_TARGET)
            wl = walls(M, drone)
            vb = vib(M, drone)
            row = dict(c, **inf, drops=dr, walls=wl, vib=vb)
            u = max(x["u"] for x in dr)
            row["u_worst"] = u; row["u100_worst"] = max(x["u100"] for x in dr)
            row["h_est_cm"] = round(H_TARGET / max(u, 1e-3) ** 2, 1)
            row["wall_pass"] = all(x["u"] < 1.0 for x in wl)
            row["secs"] = round(time.time() - t, 1)
        except Exception as ex:                      # noqa: BLE001
            import traceback
            row = dict(c, error=traceback.format_exc()[-600:])
        out["rows"].append(row); save()
        if "error" in row:
            log(f"{c['id']} ERROR {row['error'][-200:]}")
        else:
            log(f"{c['id']} {c['place']:7s} {str(c.get('type')):10s} k {c.get('k')} +{row['added_g']} g  u30 "
                + " ".join(f"{x['u']:.2f}" for x in row["drops"]) + f"  h~{row['h_est_cm']} cm  wall "
                + " ".join(f"{x['u']:.2f}" for x in row["walls"]) + f"  clr {min(x['clr_min_mm'] or 99 for x in row['drops'] + row['walls'])}"
                + f"  iso {row['vib'].get('iso_modes_hz', [])[:3]}  ({row['secs']} s)")
    return out


# ------------------------------------------------------------------------------------------------- the finalists
def final(drone, ids, log=print, rigid=True):
    """the full landing model v2 (run_v2 with the 30 deg tilts added, both capacity sets), the 1.5 m/s hits in six
    directions, the modes; the rigid frame first when asked"""
    LM.case_set = case_set_30
    data = SM.load_data(drone)
    res_path = os.path.join(ROOT, f"duet/results/soft_mount_{drone}_final.json")
    out = json.load(open(res_path)) if os.path.exists(res_path) else dict(drone=drone, h_target_cm=H_TARGET, tag="F", rows=[])
    done = {r["id"] for r in out["rows"]}
    cands = {c["id"]: c for c in candidates(drone)}
    for cid in ids:
        if cid in done:
            continue
        c = cands[cid]; t = time.time()
        d, inf = build(drone, c, data)
        M = SM.model_of(d, drone)
        SM.rigid_w1(drone)
        SM.install(drone)
        r = LM.run_v2(M, log=lambda s: log(f"  {cid}: {s}"))
        lv = dict(one_hit=dict(summary=r["summary"], cases=r["cases"], screen=r["screen"], confirm=r["confirm"]))
        # 100 landings (CAP_V2 x knock 0.7): the one-hit run's three lowest cases solved again on the knocked capacities
        caps100 = SM.caps_pair(M)[1]; cs = {x["name"]: x for x in LM.case_set(M)}; rows100 = []
        for x in sorted(r["cases"], key=lambda q: q["h_cm"])[:3]:
            h, runs = LM.dyn_adaptive(M, cs[x["case"]], caps100, max(4.0, 0.49 * x["h_cm"]), n_max=4, dt=0.05)
            last = min(runs, key=lambda q: abs(q[1] - 1.0))
            rows100.append(dict(case=x["case"], h_cm=round(h, 1), check=last[2], where=last[3][:60]))
            log(f"  {cid} 100 landings: {x['case'][:40]} {h:.1f} cm {last[2]} {last[3][:30]}")
        w100 = min(rows100, key=lambda q: q["h_cm"])
        lv["100_landings"] = dict(cases=rows100, worst_cm=w100["h_cm"], worst_case=w100["case"])
        hits = walls(M, drone, V_WALL, dirs=SM.WALLS)
        vb = vib(M, drone)
        w = lv["one_hit"]["summary"]["worst_cm"]
        row = dict(c, **inf, landing=lv, hits=hits, vib=vb, worst_cm=w, worst_ms=round(math.sqrt(2 * G0 * w / 100), 2),
                   worst100_cm=w100["h_cm"], worst100_ms=round(math.sqrt(2 * G0 * w100["h_cm"] / 100), 2),
                   secs=round(time.time() - t))
        out["rows"].append(row)
        json.dump(out, open(res_path, "w"), indent=1, default=float)
        log(f"{cid} worst {w} cm ({row['worst_ms']} m/s) {lv['one_hit']['summary']['worst_case']}; 100 landings "
            f"{row['worst100_cm']} cm; hits " + " ".join(f"{x['dir']} {x['u']:.2f}" for x in hits) + f" ({row['secs']} s)")
    return out


if __name__ == "__main__":
    what, drone = sys.argv[1], sys.argv[2]
    ids = sys.argv[3:] or None
    lg = open(os.path.join(os.environ.get("SM_LOG_DIR", "."), f"soft_mount_{what}_{drone}.log"), "a")

    def log(s):
        print(s, flush=True); lg.write(s + "\n"); lg.flush()
    if what == "screen":
        screen(drone, ids, log)
    else:
        final(drone, ids, log)
