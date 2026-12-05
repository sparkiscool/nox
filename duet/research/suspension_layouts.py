"""Suspension layouts for the floating cage sections (Spark 5 Dec, "bouncy armor").

Two cases:
  bottom: the bottom cage section, for landings (straight 30 cm drops and 30 deg corner-first landings with a little drift)
  side:   a separate side section on its own springs, for a sideways hit up to 1.5 m/s
Writes duet/research/suspension_layouts.json and duet/research/suspension_layouts.png. Reasons and sources:
duet/research/suspension_layouts.md. Spring numbers: duet/research/springs_candidates.json.
Scores are E (judgement on the sources), weights DEFAULT. Run: python3 duet/research/suspension_layouts.py
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# Criteria and weights (DEFAULT, E). Score 1 (poor) to 5 (best) per case.
WEIGHTS = {"mass": 3, "motion": 3, "damping": 2, "simplicity": 2, "buildable": 2, "centring": 1}
CRITERIA = {
    "mass": "springs plus joints and guides at our scale (springs_candidates.json, E for hardware)",
    "motion": "bottom: strokes a 30 deg corner-first hit with drift (load 30 deg off normal, friction 0.6 x normal in shear) without binding, corners independent; side: strokes an off-centre or glancing hit",
    "damping": "own damping toward zeta 0.2-0.4 without an added damper",
    "simplicity": "joints and parts per mount",
    "buildable": "PETG nodes, 3 mm / 6 mm carbon, small stock coils, TPU strips; no machining; inside the repo rules",
    "centring": "holds its place under weight, prop wash and in the box funnel, and comes back to it (no friction parking, no free mechanism mode)",
}

S = "https://"
SRC = {
    "flyability_patent": S + "image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11661188",
    "elios3": S + "nexxis.com/wp-content/uploads/sites/3/2022/06/20220519_E3_Tech_Spec_web_version.pdf",
    "gimball": S + "infoscience.epfl.ch/record/190790/files/collision_resilient_flying_robots_LIS2014.pdf",
    "klaptocz": S + "infoscience.epfl.ch/record/187769/files/cage-IROS.pdf?version=1",
    "tensegrity": S + "ar5iv.labs.arxiv.org/html/2211.12045",
    "cognifly": S + "ar5iv.arxiv.org/html/2107.11090",
    "liu_karydis": S + "ar5iv.labs.arxiv.org/html/2011.02061",
    "ni2022": S + "www.mdpi.com/2226-4310/9/12/776/html",
    "dinc2025": S + "mdpi.com/2226-4310/12/2/127",
    "bell_1973": S + "patents.google.com/patent/US3716208",
    "bell_2020": S + "patents.google.com/patent/US10858091",
    "bingelis": S + "www.eaa.org/eaa/aircraft-building/BuilderResources/while-youre-building/building-articles/landing-gear-wheels-and-brakes/spring-steel-landing-gears",
    "trailing_link": S + "www.flyingmag.com/how-it-works-trailing-link-landing-gear/",
    "sliding_pillar": S + "en.wikipedia.org/wiki/Sliding_pillar",
    "double_wishbone": S + "en.wikipedia.org/wiki/Double_wishbone_suspension",
    "hexapod": S + "moog.com/content/dam/moog/literature/sdg/space/white-papers/vibration-isolation-white-paper.pdf",
    "wire_rope_damping": S + "core.ac.uk/download/288471321.pdf",
    "wire_rope_roll": S + "pmc.ncbi.nlm.nih.gov/articles/PMC9557911",
    "wire_rope_rs": S + "docs.rs-online.com/1c7f/A700000014727688.pdf",
    "injora": S + "toytooth.com/products/injora-53mm-6g-each-shocks-absorber-oil-threaded-damper-for-trx4m-trx4mt-1-18-rc-crawler-upgradered",
    "tarot": S + "zbotic.in/product/tarot-landing-gear-carbon-fiber-shock-landing-gear-metal-reinforced-25-to-16mm-tl8x027/",
    "hobbyking": S + "hobbyking.com/en_us/shock-resistant-crab-leg-deluxe-landing-gear-set-black.html",
    "irobot": S + "patents.google.com/patent/US11213181",
    "corner_shape": S + "patents.google.com/patent/US7147258",
    "corner_sabic": S + "patents.google.com/patent/US8505990",
}

L = []


def add(**kw):
    L.append(kw)


add(id="elastomer_pads", name="Elastomer pads / studs at the attach nodes", family="all-axis isolator",
    cases=["bottom", "side"],
    how="each attach node of the section sits on a TPU 95A pad (honeycomb, or solid ring) clamped between a PETG cup on the core and the section node; a loose captive pin is the travel stop",
    strokes={"normal": "pad compression; progressive (honeycomb hardens near densification)",
             "shear": "pad shear; a block about as tall as wide is 3-5 x softer in shear than in compression (E: E = 3G plus bulge restraint, M rule 34)",
             "corner": "near pad takes the corner, the others barely move; independent corners",
             "twist": "pads in shear, soft; set by pad spacing"},
    joints="none moving; 2 bonded or clamped faces a pad", parts_per_mount=3,
    mass_g="Scout bottom about 14 (7.5 TPU + 4 cups and pins); Overseer about 35; side section Scout about 4, Overseer about 9 (E)",
    failure="TPU tear at a sharp cup edge; compression set if hot; pad pulls out of its cup on rebound without the pin; heat near motors",
    used_in="Flyability Elios 2 and 3 (thermoplastic-elastomer suspensions, modular cage), cage patent's elastomer studs, rubber gimbal and FC dampers, engine mounts",
    our_scale="TPU 95A printed pads 30 mm tall for 15 mm (honeycomb, crush to half); 8.5 mm square a Scout corner, 15 mm Overseer (C, springs_candidates.json); cups and pins PETG; the TPU rule ('feet, skids and strips') needs Spark's reading",
    scores={"bottom": dict(mass=5, motion=5, damping=4, simplicity=5, buildable=4, centring=3),
            "side": dict(mass=5, motion=5, damping=4, simplicity=5, buildable=4, centring=4)},
    sources=["flyability_patent", "elios3"])
add(id="tension_bands", name="Prestressed tension bands (tensegrity style)", family="all-axis isolator",
    cases=["bottom", "side"],
    how="the section hangs on latex or TPU straps from core anchors, each band preloaded; tension-only, so full hold needs at least 7 bands (n + 1 for 6 freedoms, C) or bands plus a guide",
    strokes={"normal": "bands in that direction stretch, opposite ones relax",
             "shear": "set by band angles; can be made equal to normal",
             "corner": "the bands round that corner take it; a band that goes slack stops working",
             "twist": "set by band spread"},
    joints="none moving; 2 anchors a band", parts_per_mount=2,
    mass_g="Scout bottom about 10 (4.5 latex or 7.4 TPU + anchors); Overseer about 30 (E)",
    failure="latex ages (UV, ozone, about 5 year bungee life P); a band breaks or comes off its hook; slack band lets the section rattle; preload creeps",
    used_in="Piper-type bungee gear, Zha et al. tensegrity drone (6 struts on nylon strings), seat and bed suspensions",
    our_scale="latex tubing or TPU straps 60 mm long for 15 mm (C); 7-8 bands a section; preload above flight loads",
    scores={"bottom": dict(mass=5, motion=4, damping=3, simplicity=3, buildable=3, centring=3),
            "side": dict(mass=5, motion=4, damping=3, simplicity=3, buildable=3, centring=3)},
    sources=["tensegrity"])
add(id="flexure_rods", name="Flexure legs: carbon rods or leaves in bending", family="flexure / leaf",
    cases=["bottom", "side"],
    how="3 mm carbon rods (or tapered carbon strips) cantilever from the core's nodes to the section's nodes and bend; the leg is spring and guide in one",
    strokes={"normal": "rod bending", "shear": "round rod bends the same way in both lateral axes; stiff along its own axis",
             "corner": "each corner leg on its own; combined bend", "twist": "set by leg layout; stiff if legs are splayed"},
    joints="none moving; 2 epoxied sockets a rod", parts_per_mount=2,
    mass_g="Scout bottom 13-27 (strip 9.3 or rod 23 + clamps); Overseer 33-75; side Scout 3-6, Overseer 7-16 (C + E)",
    failure="rod breaks at the socket mouth (moment there); epoxy fatigue; strip splits if clamped hard; bounces without damping",
    used_in="Cessna / Wittman spring-steel gear, composite gear legs, Lynxmotion bend legs, CogniFly rods",
    our_scale="3 mm rod 95 mm long, 27 N a rod at 15 mm tip travel and 0.75 % strain, about 5.5 rods a Scout corner (C); or a 1 mm tapered strip 45 mm long; socket mouth filleted and moment-checked; add a TPU stop for damping",
    scores={"bottom": dict(mass=4, motion=4, damping=1, simplicity=5, buildable=5, centring=4),
            "side": dict(mass=4, motion=4, damping=1, simplicity=5, buildable=5, centring=4)},
    sources=["bingelis", "cognifly"])
add(id="cross_tube_skid", name="Cross-tube skid (bowed cross rods)", family="flexure / leaf",
    cases=["bottom"],
    how="two or more rods run across under the core and carry the bottom section at their ends; they bow on landing",
    strokes={"normal": "cross rods bow", "shear": "stiff across, the section slides on the ground",
             "corner": "one side lands first: the rods bow on that side only (roll compliant)", "twist": "soft (rods twist the section)"},
    joints="none moving; 2 clamps a rod", parts_per_mount=2,
    mass_g="Scout about 25, Overseer about 75 (as rod bending, C + E)",
    failure="elastic bow is bouncy (Bell 1973); rods crack at clamps; fore-aft drift loads the rods sideways",
    used_in="helicopter skid gear (Bell: elastic cross tubes, liquid spring, then plastic yield for crashes)",
    our_scale="3 mm rods spanning about 190 mm bow 15 mm at 0.75 % strain (two 95 mm cantilevers, C); add TPU at the clamps for damping; bottom only",
    scores={"bottom": dict(mass=4, motion=4, damping=1, simplicity=5, buildable=5, centring=3),
            "side": None},
    sources=["bell_1973", "bell_2020"])
add(id="four_bar", name="Four-bar / parallelogram (links or two-rod flexure)", family="linkage",
    cases=["bottom", "side"],
    how="the section rides on two parallel links (or two parallel rods clamped at both ends), so it translates without rotating; a spring sets the rate",
    strokes={"normal": "along the link arc only", "shear": "rigid in the plane of the links (drift goes straight through)",
             "corner": "keeps the section level: a corner hit moves the whole section", "twist": "rigid"},
    joints="4 pins (or 4 clamps for the flexure) a mount", parts_per_mount=5,
    mass_g="Scout bottom about 30, Overseer about 75 (E)", failure="pin wear and play; flexure rods crack at clamps; binds if out of square",
    used_in="parallel-guided flexures in instruments, Watt and four-bar suspensions",
    our_scale="good for a side section: an off-centre hit moves it parallel instead of tipping it into the props",
    scores={"bottom": dict(mass=3, motion=2, damping=1, simplicity=3, buildable=4, centring=5),
            "side": dict(mass=3, motion=4, damping=1, simplicity=3, buildable=4, centring=5)},
    sources=[])
add(id="euler_tripod", name="Euler-rod tripods (tetrahedral mount)", family="buckling strut",
    cases=["bottom", "side"],
    how="three pinned 3 mm rods run from each section node to the core (a tetrahedron); a hit along a rod buckles it at a flat force",
    strokes={"normal": "rods near the hit buckle at a plateau (62 N at 287 mm, C)",
             "shear": "stiff until the rod in that direction buckles; off-axis rods bend and stop working as springs (Klaptocz thesis)",
             "corner": "works within the tripod's cone", "twist": "rigid"},
    joints="6 pinned rod ends a tripod", parts_per_mount=4,
    mass_g="Scout bottom about 21 (15.3 rods + pinned ends), Overseer about 53 (C + E)",
    failure="rod buckles the wrong way and kinks; pinned ends wear; with epoxied ends it is fixed-fixed (4 x load) and loads the node",
    used_in="Klaptocz Euler-spring cage (24 rods, 40 g on 282 g)",
    our_scale="needs 287 mm rods for 15 mm at 0.75 % (C), so it only fits on long cage members; plateau gives the lowest peak g (v^2 / x); no sag under weight",
    scores={"bottom": dict(mass=4, motion=3, damping=1, simplicity=2, buildable=3, centring=5),
            "side": dict(mass=4, motion=3, damping=1, simplicity=2, buildable=3, centring=5)},
    sources=["klaptocz"])
add(id="trailing_link", name="Trailing / leading link", family="linkage",
    cases=["bottom", "side"],
    how="each corner hangs on a short arm pivoted on the core with a spring (coil, TPU or rod) between arm and core; leading link points the other way",
    strokes={"normal": "arm swings in an arc", "shear": "trailing: a drift along the arm swings it up (turns drift into stroke); leading: digs in; lateral drift loads the pivot",
             "corner": "independent corners", "twist": "pivot bending"},
    joints="1 pin and 2 spring ends a corner", parts_per_mount=4,
    mass_g="Scout bottom 18-42, Overseer 40-110 (arm, pin, TPU or coil, E)",
    failure="pin play and wear; pivot boss cracks under side load; arm breaks at the pin",
    used_in="trailing-link aircraft gear (softer landings, more parts and weight), motorcycle swingarms, car trailing arms",
    our_scale="3 mm carbon pin in a PETG boss (wall >= 3 per rule); arm along the usual drift; leading link dropped",
    scores={"bottom": dict(mass=3, motion=3, damping=2, simplicity=3, buildable=4, centring=4),
            "side": dict(mass=3, motion=2, damping=2, simplicity=3, buildable=4, centring=4)},
    sources=["trailing_link"])
add(id="telescopic", name="Telescopic leg / sliding pillar / oleo", family="slider",
    cases=["bottom", "side"],
    how="a carbon rod slides in a PETG bushing on the core with a coil round it (or a small RC oil shock); one straight stroke",
    strokes={"normal": "along the slide only", "shear": "taken in bending by the slide; side load adds friction",
             "corner": "a 30 deg load has a side share of half the axial load (sin 30): binds a short bushing", "twist": "rigid"},
    joints="1 slide a leg", parts_per_mount=3,
    mass_g="Scout bottom about 42 (32 coil + rods and bushings) or 24 with four 6 g RC shocks; Overseer about 108 (E)",
    failure="stiction and binding under side load; bushing wear; dirt; RC shock springs far too soft for 2.4 m/s (E)",
    used_in="aircraft oleo legs (vertical dynamics only), Morgan sliding pillar since 1909, RC shocks, Liu and Karydis arm joint",
    our_scale="bushing at least 3 x rod diameter long and the overhang short (E); friction damping is a bonus; best where the hit is along the leg",
    scores={"bottom": dict(mass=3, motion=2, damping=4, simplicity=4, buildable=4, centring=4),
            "side": dict(mass=3, motion=2, damping=4, simplicity=4, buildable=4, centring=4)},
    sources=["sliding_pillar", "dinc2025", "injora", "liu_karydis"])
add(id="angled_coilovers", name="Angled coilovers with ball ends (corner struts)", family="strut",
    cases=["bottom", "side"],
    how="four spring-damper struts with ball joints at both ends, splayed between core and section corners",
    strokes={"normal": "all struts share", "shear": "struts at an angle take shear in their own axis",
             "corner": "near strut takes most", "twist": "4 ball-ended struts leave 2 freedoms with no stiffness (C), so the section needs a guide"},
    joints="2 ball joints a strut", parts_per_mount=4,
    mass_g="Scout bottom about 48, Overseer about 114 (coils + 8 ball ends + bodies, E)",
    failure="free mechanism modes rattle; ball joints wear; strut bends if a ball seizes",
    used_in="RC cars and crawlers, car coilovers, Ni et al. slanted ankle shocks",
    our_scale="RC ball ends and 1/18 shocks fit by size but their springs are soft; a 5th and 6th link turns it into a hexapod",
    scores={"bottom": dict(mass=2, motion=3, damping=4, simplicity=2, buildable=3, centring=2),
            "side": dict(mass=2, motion=3, damping=4, simplicity=2, buildable=3, centring=2)},
    sources=["ni2022", "injora"])
add(id="hexapod", name="Hexapod (Stewart platform of spring struts)", family="strut",
    cases=["bottom", "side"],
    how="six ball-ended spring struts in three V pairs; the only all-ball-joint layout that holds all 6 freedoms elastically",
    strokes={"normal": "k_z = 6 k cos^2(a), a = strut angle from the normal (C)",
             "shear": "k_x = k_y = 3 k sin^2(a) (C): shear 1/5 to 1/2 of normal (Flyability's 2-5 x compliance) at a = 32-45 deg",
             "corner": "all struts share", "twist": "set by the V spread"},
    joints="12 ball joints", parts_per_mount=18,
    mass_g="Scout section about 31 with TPU straps, 56 with coils; Overseer 46-122 (E)",
    failure="12 joints to wear and loosen; a strut that slips off its ball frees the section",
    used_in="space and lab vibration isolation (CSA / Moog hexapod), flight simulators",
    our_scale="full control of every stiffness, but the joint count; worth it only if one section must take hits from every side",
    scores={"bottom": dict(mass=1, motion=5, damping=4, simplicity=1, buildable=2, centring=4),
            "side": dict(mass=1, motion=5, damping=4, simplicity=1, buildable=2, centring=4)},
    sources=["hexapod"])
add(id="rocker_pushrod", name="Rocker / pushrod with inboard coil", family="linkage",
    cases=["bottom", "side"],
    how="the section node pushes a rod that turns a rocker on the core; the coil sits inboard, at a chosen motion ratio",
    strokes={"normal": "along the pushrod", "shear": "needs arms to locate the section (pushrod carries only its own axis)",
             "corner": "independent rockers; rockers can be coupled (heave and roll springs)", "twist": "set by the locating arms"},
    joints="3-4 pins a corner plus the locating arms", parts_per_mount=6,
    mass_g="Scout bottom about 48, Overseer about 114 (E)",
    failure="rocker pivot wear; pushrod buckles; locating arms needed anyway",
    used_in="racing cars (inboard springs on double wishbones)",
    our_scale="moves the coil into the core, out of the hit; worth it only with a wishbone-type locator",
    scores={"bottom": dict(mass=2, motion=2, damping=3, simplicity=2, buildable=3, centring=4),
            "side": dict(mass=2, motion=2, damping=3, simplicity=2, buildable=3, centring=4)},
    sources=["double_wishbone"])
add(id="double_wishbone", name="Double wishbone", family="linkage",
    cases=["bottom", "side"],
    how="two A-arms and an upright locate each corner; a coilover springs it",
    strokes={"normal": "one controlled arc", "shear": "arms take it rigidly", "corner": "independent", "twist": "rigid"},
    joints="6 joints a corner", parts_per_mount=5,
    mass_g="Scout bottom about 66, Overseer about 140 (E)",
    failure="many joints; play; the hit goes into the arms in shear",
    used_in="sports and racing cars (camber control for tyres)",
    our_scale="built to keep a tyre upright, which a cage section does not need",
    scores={"bottom": dict(mass=1, motion=2, damping=3, simplicity=1, buildable=2, centring=4),
            "side": dict(mass=1, motion=2, damping=3, simplicity=1, buildable=2, centring=4)},
    sources=["double_wishbone"])
add(id="multilink", name="Multi-link", family="linkage", cases=["bottom", "side"],
    how="five single links locate each corner", strokes={"normal": "one arc", "shear": "links take it", "corner": "independent", "twist": "rigid"},
    joints="10 ball joints a corner", parts_per_mount=7, mass_g="Scout bottom about 75, Overseer about 160 (E)",
    failure="many joints", used_in="cars", our_scale="no gain over a double wishbone here",
    scores={"bottom": dict(mass=1, motion=2, damping=3, simplicity=1, buildable=1, centring=4),
            "side": dict(mass=1, motion=2, damping=3, simplicity=1, buildable=1, centring=4)},
    sources=[])
add(id="macpherson", name="MacPherson strut", family="slider", cases=["bottom", "side"],
    how="a sliding strut locates the corner and springs it; one lower arm",
    strokes={"normal": "along the strut", "shear": "strut takes it in bending: friction and binding",
             "corner": "binds under the side share", "twist": "rigid"},
    joints="1 slide, 3 pins a corner", parts_per_mount=4, mass_g="Scout bottom about 52, Overseer about 118 (E)",
    failure="stiction and binding, strut bending", used_in="most small cars",
    our_scale="the telescopic leg's binding plus an arm",
    scores={"bottom": dict(mass=2, motion=1, damping=3, simplicity=3, buildable=3, centring=3),
            "side": dict(mass=2, motion=1, damping=3, simplicity=3, buildable=3, centring=3)},
    sources=[])
add(id="wire_rope", name="Wire rope isolators", family="all-axis isolator", cases=["bottom", "side"],
    how="a helix of stranded steel cable between two bars; friction between strands damps it",
    strokes={"normal": "compression and tension (hardens in tension)", "shear": "shear and roll restoring forces close to each other (P)",
             "corner": "all axes", "twist": "roll mode"},
    joints="none moving", parts_per_mount=1,
    mass_g="smallest catalog part found 370 g (P), 4 x for a section: out of scale; home-made loops of 0.5-1 mm cable untested (E)",
    failure="strands fret and break; damping drops when unloaded (zeta 0.05-0.09)",
    used_in="military and shipboard electronics, galley equipment",
    our_scale="best damping of all (zeta 0.21-0.43 loaded, P) but nothing small enough is sold",
    scores={"bottom": dict(mass=1, motion=5, damping=5, simplicity=4, buildable=1, centring=3),
            "side": dict(mass=1, motion=5, damping=5, simplicity=4, buildable=1, centring=3)},
    sources=["wire_rope_damping", "wire_rope_roll", "wire_rope_rs"])


def score(s):
    return None if s is None else sum(WEIGHTS[k] * v for k, v in s.items())


def main():
    for x in L:
        x["total"] = {c: score(x["scores"][c]) for c in ("bottom", "side")}
    rank = {}
    for c in ("bottom", "side"):
        ok = [x for x in L if x["total"][c] is not None]
        ok.sort(key=lambda x: (-x["total"][c], -x["scores"][c]["mass"]))
        for i, x in enumerate(ok):
            x.setdefault("rank", {})[c] = i + 1
        rank[c] = [x["id"] for x in ok]
    for x in L:
        x.setdefault("rank", {}).setdefault("side", None)
        x["sources"] = [SRC[s] for s in x["sources"]]
    out = {
        "what": "suspension layouts for a floating rod-and-node cage section; reasons in suspension_layouts.md",
        "cases": {"bottom": "bottom cage section for landings: 30 cm drop (2.43 m/s), straight and 30 deg corner-first with a little drift (Spark DEFAULT)",
                  "side": "separate side section on its own springs: sideways hit up to 1.5 m/s (the speed cap)"},
        "energy_J": {"bottom_total": {"scout": 2.269, "overseer": 6.929}, "bottom_corner_design": {"scout": 1.131, "overseer": 3.453},
                     "side_section": {"scout": 0.865, "overseer": 2.640}, "tag": "C (springs_candidates.json)"},
        "weights": WEIGHTS, "criteria": CRITERIA, "score_tag": "E (judgement on the sources); weights DEFAULT",
        "ranking": rank,
        "layouts": L,
    }
    with open(os.path.join(HERE, "suspension_layouts.json"), "w") as f:
        json.dump(out, f, indent=1)
    for c in ("bottom", "side"):
        print(c, [(i, next(x for x in L if x["id"] == i)["total"][c]) for i in rank[c]])
    draw(L)


# ---------------------------------------------------------------- drawing
LBL = None
SHORT = {"elastomer_pads": "Elastomer pads at the nodes", "tension_bands": "Prestressed tension bands",
         "flexure_rods": "Flexure legs (carbon bending)", "cross_tube_skid": "Cross-tube skid",
         "four_bar": "Four-bar / parallelogram", "euler_tripod": "Euler-rod tripods", "trailing_link": "Trailing / leading link",
         "telescopic": "Telescopic / sliding pillar", "angled_coilovers": "Angled coilovers, ball ends",
         "hexapod": "Hexapod (Stewart)", "rocker_pushrod": "Rocker / pushrod, inboard coil",
         "double_wishbone": "Double wishbone", "multilink": "Multi-link", "macpherson": "MacPherson strut",
         "wire_rope": "Wire rope isolators"}
GREY, BLUE, RED, INK, ORANGE, LGREY = (150, 150, 155), (44, 103, 172), (205, 70, 55), (35, 35, 35), (230, 140, 40), (205, 205, 205)


def draw(layouts):
    from PIL import Image, ImageDraw, ImageFont
    fdir = "/usr/share/fonts/truetype/dejavu/"
    ft = ImageFont.truetype(fdir + "DejaVuSans-Bold.ttf", 26)
    fp = ImageFont.truetype(fdir + "DejaVuSans-Bold.ttf", 16)
    fs = ImageFont.truetype(fdir + "DejaVuSans.ttf", 14)
    global LBL
    LBL = fs
    PW, PH, top, cols = 400, 330, 70, 4
    panels = [x["id"] for x in sorted(layouts, key=lambda x: x["rank"]["bottom"])] + ["corner_seam"]
    rows = math.ceil(len(panels) / cols)
    im = Image.new("RGB", (PW * cols, top + PH * rows), "white")
    d = ImageDraw.Draw(im)
    d.text((24, 20), "Floating cage section layouts, side views: grey = rigid core, blue = floating cage section, red = spring",
           font=ft, fill=INK)
    byid = {x["id"]: x for x in layouts}
    for k, pid in enumerate(panels):
        ox, oy = (k % cols) * PW, top + (k // cols) * PH
        d.rectangle([ox + 6, oy + 6, ox + PW - 6, oy + PH - 6], outline=LGREY, width=2)
        if pid == "corner_seam":
            title, sub = "Corner seam: bottom meets side", "bottom owns 0-58 deg, side 58-90 (chamfer)"
        else:
            x = byid[pid]
            title = SHORT[pid]
            rb, rs = x["rank"]["bottom"], x["rank"]["side"]
            sub = "bottom #%d (%d)   side %s" % (rb, x["total"]["bottom"], "#%d (%d)" % (rs, x["total"]["side"]) if rs else "n/a")
        d.text((ox + 16, oy + 14), title, font=fp, fill=INK)
        d.text((ox + 16, oy + 36), sub, font=fs, fill=(90, 90, 90))
        P = lambda u, v: (ox + u, oy + v)
        PANELS[pid](d, P)
    im.save(os.path.join(HERE, "suspension_layouts.png"))


def tx(d, p, t, c):
    d.text(p, t, font=LBL, fill=c)


def ln(d, a, b, c=INK, w=3):
    d.line([a, b], fill=c, width=w)


def circ(d, p, r=6, fill=None, c=INK, w=2):
    d.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], fill=fill, outline=c, width=w)


def node(d, p):
    circ(d, p, 7, fill=BLUE, c=BLUE)


def pivot(d, p):
    circ(d, p, 6, fill="white", c=INK, w=3)


def ball(d, p):
    circ(d, p, 6, fill=INK, c=INK)


def core(d, P, x0=130, y0=75, x1=270, y1=130):
    d.rectangle([P(x0, y0), P(x1, y1)], fill=GREY)


def ground(d, P, y=295, x0=40, x1=360):
    ln(d, P(x0, y), P(x1, y), INK, 2)
    for x in range(x0, x1, 16):
        ln(d, P(x, y), P(x - 10, y + 10), INK, 1)


def rod(d, pts, w=5):
    d.line(pts, fill=BLUE, width=w)
    for p in pts:
        node(d, p)


def zig(d, a, b, n=7, amp=8, c=RED, w=3):
    ax, ay = a
    bx, by = b
    L_ = math.hypot(bx - ax, by - ay)
    ux, uy = (bx - ax) / L_, (by - ay) / L_
    nx, ny = -uy, ux
    pts = [a]
    seg = L_ * 0.15
    pts.append((ax + ux * seg, ay + uy * seg))
    for i in range(n):
        t = seg + (L_ - 2 * seg) * (i + 0.5) / n
        s = amp if i % 2 == 0 else -amp
        pts.append((ax + ux * t + nx * s, ay + uy * t + ny * s))
    pts.append((bx - ux * seg, by - uy * seg))
    pts.append(b)
    d.line(pts, fill=c, width=w)


def damper(d, a, b, c=INK):
    ax, ay = a
    bx, by = b
    mx, my = (ax + bx) / 2, (ay + by) / 2
    L_ = math.hypot(bx - ax, by - ay)
    ux, uy = (bx - ax) / L_, (by - ay) / L_
    nx, ny = -uy * 6, ux * 6
    h = 14
    poly = [(mx - ux * h + nx, my - uy * h + ny), (mx + ux * h + nx, my + uy * h + ny),
            (mx + ux * h - nx, my + uy * h - ny), (mx - ux * h - nx, my - uy * h - ny)]
    d.polygon(poly, outline=c, fill=(240, 240, 240))


def arrow(d, a, b, c=(60, 140, 60), w=3):
    ln(d, a, b, c, w)
    ang = math.atan2(b[1] - a[1], b[0] - a[0])
    for s in (2.6, -2.6):
        ln(d, b, (b[0] + 12 * math.cos(ang + s), b[1] + 12 * math.sin(ang + s)), c, w)


def pad(d, a, b):
    d.rounded_rectangle([a, b], radius=5, fill=ORANGE, outline=RED, width=2)


def p_elastomer(d, P):
    core(d, P)
    pad(d, P(140, 130), P(166, 205))
    pad(d, P(234, 130), P(260, 205))
    rod(d, [P(90, 215), P(153, 215), P(247, 215), P(310, 215)])
    ground(d, P)
    arrow(d, P(330, 250), P(330, 222))
    arrow(d, P(330, 250), P(358, 250))
    tx(d, P(270, 260), "all axes", (60, 140, 60))


def p_bands(d, P):
    core(d, P)
    rod(d, [P(90, 225), P(310, 225)])
    for a, b in [((130, 130), (310, 225)), ((270, 130), (90, 225)), ((130, 100), (90, 225)), ((270, 100), (310, 225)),
                 ((200, 130), (200, 225))]:
        ln(d, P(*a), P(*b), RED, 3)
    node(d, P(200, 225))
    ground(d, P)


def p_flexure(d, P):
    core(d, P)
    ln(d, P(140, 130), P(100, 225), BLUE, 5)
    ln(d, P(260, 130), P(300, 225), BLUE, 5)
    d.line([P(140, 130), P(118, 180), P(108, 210)], fill=(140, 170, 215), width=3)
    rod(d, [P(100, 225), P(300, 225)])
    ground(d, P)
    tx(d, P(150, 160), "rod bends", BLUE)


def p_skid(d, P):
    core(d, P, 160, 70, 240, 120)
    d.arc([P(70, 120), P(330, 260)], 180, 360, fill=BLUE, width=5)
    rod(d, [P(70, 190), P(70, 245)])
    rod(d, [P(330, 190), P(330, 245)])
    ln(d, P(180, 120), P(180, 125), INK, 2)
    ground(d, P, 255)
    tx(d, P(120, 270), "front view: cross rods bow", BLUE)


def p_fourbar(d, P):
    core(d, P, 60, 80, 150, 260)
    for y in (120, 210):
        pivot(d, P(150, y))
        ln(d, P(150, y), P(260, y + 20), INK, 4)
        pivot(d, P(260, y + 20))
    rod(d, [P(260, 140), P(260, 230), P(330, 230)])
    zig(d, P(150, 165), P(260, 185))
    arrow(d, P(350, 150), P(350, 120))
    tx(d, P(270, 260), "stays level", (60, 140, 60))


def p_euler(d, P):
    core(d, P)
    ln(d, P(135, 130), P(200, 245), BLUE, 4)
    d.line([P(265, 130), P(250, 190), P(200, 245)], fill=BLUE, width=4)
    d.line([P(200, 130), P(200, 245)], fill=(140, 170, 215), width=3)
    pivot(d, P(135, 130))
    pivot(d, P(265, 130))
    node(d, P(200, 245))
    ground(d, P, 260)
    tx(d, P(262, 190), "buckles", BLUE)


def p_trailing(d, P):
    core(d, P)
    pivot(d, P(140, 135))
    ln(d, P(140, 135), P(260, 220), INK, 5)
    zig(d, P(220, 130), P(205, 180))
    rod(d, [P(260, 220), P(330, 220)])
    ground(d, P)
    arrow(d, P(80, 265), P(140, 265))
    tx(d, P(60, 240), "drift", (60, 140, 60))


def p_tele(d, P):
    core(d, P)
    d.rectangle([P(188, 130), P(212, 185)], outline=INK, width=3, fill=(240, 240, 240))
    ln(d, P(200, 160), P(200, 235), BLUE, 5)
    zig(d, P(200, 188), P(200, 228), n=6, amp=12)
    rod(d, [P(110, 235), P(200, 235), P(290, 235)])
    ground(d, P, 265)
    arrow(d, P(320, 245), P(290, 190), (200, 60, 60))
    tx(d, P(250, 270), "30 deg load binds", (200, 60, 60))


def p_coilover(d, P):
    core(d, P)
    for a, b in [((145, 130), (95, 225)), ((255, 130), (305, 225))]:
        zig(d, P(*a), P(*b))
        damper(d, P(*a), P(*b))
        ball(d, P(*a))
        ball(d, P(*b))
    rod(d, [P(95, 225), P(305, 225)])
    ground(d, P)


def p_hexapod(d, P):
    d.rectangle([P(90, 80), P(310, 100)], fill=GREY)
    rod(d, [P(90, 225), P(310, 225)])
    tops = [P(120, 100), P(200, 100), P(280, 100)]
    bots = [P(100, 225), P(160, 225), P(240, 225), P(300, 225)]
    for a, b in [(0, 0), (0, 1), (1, 1), (1, 2), (2, 2), (2, 3)]:
        zig(d, tops[a], bots[b], n=5, amp=5, w=2)
        ball(d, tops[a])
        ball(d, bots[b])
    ground(d, P)


def p_rocker(d, P):
    core(d, P, 110, 75, 290, 150)
    pivot(d, P(240, 150))
    d.polygon([P(240, 150), P(285, 135), P(262, 185)], outline=INK, width=3)
    ln(d, P(262, 185), P(300, 240), INK, 4)
    zig(d, P(285, 135), P(330, 95))
    ln(d, P(110, 150), P(300, 240), INK, 3)
    pivot(d, P(110, 150))
    rod(d, [P(300, 240), P(360, 240)])
    ground(d, P, 270)
    tx(d, P(120, 95), "coil inboard", RED)


def p_wishbone(d, P):
    core(d, P, 70, 80, 160, 260)
    for y0, y1 in ((120, 130), (215, 220)):
        pivot(d, P(160, y0))
        ln(d, P(160, y0), P(270, y1), INK, 4)
        pivot(d, P(270, y1))
    ln(d, P(270, 130), P(270, 220), INK, 5)
    zig(d, P(160, 95), P(240, 215))
    rod(d, [P(270, 220), P(345, 220)])
    ground(d, P, 275, 180, 370)


def p_multilink(d, P):
    core(d, P, 70, 80, 160, 260)
    for y0, y1 in ((110, 125), (140, 135), (190, 205), (220, 215), (245, 225)):
        ln(d, P(160, y0), P(270, y1), INK, 2)
        ball(d, P(160, y0))
        ball(d, P(270, y1))
    ln(d, P(270, 125), P(270, 225), INK, 5)
    rod(d, [P(270, 225), P(345, 225)])
    ground(d, P, 275, 180, 370)


def p_macpherson(d, P):
    core(d, P, 70, 70, 160, 260)
    ball(d, P(240, 80))
    ln(d, P(160, 80), P(240, 80), INK, 2)
    d.rectangle([P(250, 150), P(272, 225)], outline=INK, width=3, fill=(240, 240, 240))
    ln(d, P(240, 80), P(261, 160), INK, 4)
    zig(d, P(243, 90), P(258, 148), n=5, amp=11)
    pivot(d, P(160, 235))
    ln(d, P(160, 235), P(261, 230), INK, 4)
    rod(d, [P(272, 230), P(345, 230)])
    ground(d, P, 275, 180, 370)


def p_wire(d, P):
    core(d, P)
    d.rectangle([P(120, 130), P(280, 142)], fill=INK)
    d.rectangle([P(120, 198), P(280, 210)], fill=INK)
    for x in range(135, 280, 22):
        d.ellipse([P(x - 14, 136), P(x + 14, 204)], outline=RED, width=3)
    rod(d, [P(90, 220), P(310, 220)])
    ground(d, P)


def p_seam(d, P):
    core(d, P, 170, 70, 300, 150)
    rod(d, [P(120, 232), P(320, 232)])           # bottom section, owns the lower corner
    rod(d, [P(95, 80), P(95, 195)])              # side section
    zig(d, P(175, 150), P(160, 224), n=5, amp=6)
    zig(d, P(170, 100), P(103, 100), n=5, amp=6)
    d.line([P(40, 186), P(255, 310)], fill=(110, 110, 110), width=2)   # 30 deg ground under the bottom corner
    for t in range(0, 10):                                            # the chamfer: side edge to bottom edge, open gap
        if t % 2 == 0:
            d.line([P(95 + 2.5 * t, 195 + 3.7 * t), P(95 + 2.5 * (t + 1), 195 + 3.7 * (t + 1))], fill=INK, width=2)
    arrow(d, P(340, 292), P(340, 250))
    arrow(d, P(40, 140), P(80, 140))
    tx(d, P(262, 296), "bottom up", (60, 140, 60))
    tx(d, P(18, 112), "side in", (60, 140, 60))
    tx(d, P(186, 160), "chamfer a 18, b 29 mm", INK)
    tx(d, P(20, 290), "30 deg ground", (110, 110, 110))


PANELS = {"elastomer_pads": p_elastomer, "tension_bands": p_bands, "flexure_rods": p_flexure, "cross_tube_skid": p_skid,
          "four_bar": p_fourbar, "euler_tripod": p_euler, "trailing_link": p_trailing, "telescopic": p_tele,
          "angled_coilovers": p_coilover, "hexapod": p_hexapod, "rocker_pushrod": p_rocker,
          "double_wishbone": p_wishbone, "multilink": p_multilink, "macpherson": p_macpherson, "wire_rope": p_wire,
          "corner_seam": p_seam}

if __name__ == "__main__":
    main()
