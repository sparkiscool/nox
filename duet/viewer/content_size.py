"""fill the page's "Could they be smaller?" block of duet/viewer/content.json (a feasibility check: nothing rebuilt).

Today's sizes are the assemblies' extents (system_check, duet/results/<drone>_duet.mesh.json t6, E); yours from the same check on
scout_v5 and the current Overseer. The Overseer's two shrink steps from the 2 Dec check (prop gap 0.05 D, thinner domes) are both in
its build now (round 4 and the v6 weight pass). The Scout's 4 in step is an estimate from the earlier check (60 mm off each way,
hover power up about 27 % on an ideal rotor at the same thrust), not a build.
"""
import json
P = "/home/user/nox/duet/viewer/content.json"
C = json.load(open(P))
R = "/home/user/nox/duet/results"
ext = lambda f: json.load(open(f"{R}/{f}.mesh.json"))["t6"]["t6"]["extents_mm"]["value"]
S, SV, O, OV = ext("scout_duet"), ext("scout_v5"), ext("overseer_duet"), ext("overseer")
sh = json.load(open(f"{R}/scout_duet.json"))["T2"]["hover_time_min"]
sh = sh["value"] if isinstance(sh, dict) else sh
dims = lambda e: f"{e[0]:.0f} x {e[1]:.0f} x {e[2]:.0f}"
C["size"] = dict(
    lede=("Whether the drones can shrink, from today's assemblies. Sizes are length x width x height in mm, props and domes "
          "included (E)."),
    items=[
        dict(name="Scout", answer="as wide as these props allow; a smaller one needs 4 in props",
             now=dict(l=round(S[0]), w=round(S[1]), h=round(S[2])), now_note=f"Yours {dims(SV)}. 5.1 in props.",
             props=dict(c=72.0, r=64.7),
             steps=[
                 dict(label="4 in props (upgrade)", short="4 in", kind="upgrade", l=round(S[0]) - 60, w=round(S[1]) - 60, h=round(S[2]),
                      props=dict(c=55.8, r=50.8),
                      what="Pods 16 mm in on each axis at the same tip gap; the cage follows. Height not re-estimated.",
                      cost=f"About 30 % less hull, shorter (stiffer, lighter) rods. Hover power up about 27 %, so about "
                           f"{sh / 1.27:.1f} min instead of {sh:.1f} (E). No maker thrust table for 4 in on this motor: a thrust test first."),
             ],
             floor=("Width: the 5.1 in props at the tip gap plus the 12 mm body rule. Height: the roof hub stands 40 mm over the "
                    "top ring (short, stiff spokes for a top hit) and the domes sit top and bottom, which is most of the gap to "
                    "your v5's height.")),
        dict(name="Overseer", answer="already smaller than yours; both shrink steps are in this build",
             now=dict(l=round(O[0]), w=round(O[1]), h=round(O[2]), x0=28), now_note=f"Yours {dims(OV)}. 10 in props.",
             props=dict(c=133.35, r=127.0),
             steps=[],
             floor=("The props are already at a 0.05 D tip gap and the domes down from R 31 to R 26. The 10 in props lift it at "
                    "half throttle, so nothing smaller carries it on these motors; the L2 out front sets the length.")),
    ],
    recommendation=("Overseer: nothing more to take on parts on hand. Scout: a real footprint cut needs 4 in props and a thrust "
                    "test, for about a fifth of the hover time. Nothing is rebuilt smaller until you say go."),
)
if not any(u.get("part", "").startswith("4 in props") for u in C["upgrades"]):
    C["upgrades"].append(dict(part="4 in props for the Scout", replaces="Gemfan 5125 (5.1 in)",
                              why="The only way to a much smaller Scout: the props set its width.",
                              gain="About 60 mm narrower each way (about 30 % less hull), for about a fifth less hover time (estimate; needs a thrust test on the 2004 motor).",
                              price_note="price not checked"))
json.dump(C, open(P, "w"), indent=1)
print("size block written")
