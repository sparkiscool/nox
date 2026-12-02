"""fill the page's "Could they be smaller?" block of duet/viewer/content.json (a feasibility check, 2 Dec: nothing rebuilt).

Every size here is an estimate (E) from the assemblies' envelopes and the rules the designs already meet; none is a run.
    Scout today 326 x 326 x 132 (system_check extents), props 5.1 in at +-72 (tip gap 14.6 mm, 0.11 D), FC 12.05 mm off the
    swept band (Spark's 12 mm body rule), T-ring nodes at z 43 with 12.5 mm domes (top 55.5), keel nodes at z -64 (bottom 76.5
    below), pack cartridge bottom at z -57.
    Overseer today 689 x 633 x 219, props 10 in at +-139.5 (tip gap 25 mm, 0.1 D), hover throttle 59 %, pack bottom 28.6 mm
    over the lowest dome, domes 20 mm stroke.
"""
import json
P = "/home/user/nox/duet/viewer/content.json"
C = json.load(open(P))
C["size"] = dict(
    lede=("Spark asked whether the drones can shrink. This is a check on paper from today's assemblies and the rules they meet, "
          "nothing rebuilt or rerun. The props are not too close: the gap between tips is 0.11 of a prop diameter on the Scout and "
          "0.1 on the Overseer, where the research measured no thrust loss (0.05 to 0.25 D)."),
    items=[
        dict(name="Scout", answer="a little taller than it needs to be, as wide as these props allow",
             now=dict(l=326, w=326, h=132), now_note="5.1 in props, 14.6 mm between tips.",
             props=dict(c=72.0, r=64.7),
             steps=[
                 dict(label="Height trim, parts on hand", short="trim", kind="hand", l=326, w=326, h=122,
                      what="Keel nodes up 7 mm (the pack still sits 12.5 mm above the lowest dome, rule 3) and the top ring down "
                           "3 mm (its rods still 12 mm over the props).",
                      cost="Expected to hold every test: same parts and domes, a few grams of rod less. Hull about 8 % smaller."),
                 dict(label="4 in props (upgrade)", short="4 in", kind="upgrade", l=266, w=266, h=140,
                      props=dict(c=55.8, r=50.8),
                      what="With the height trim: pods 16 mm in on each axis at the same 0.1 D gap; the core then sits under "
                           "the smaller discs and has to stay 12 mm below them, so the pods grow about 17 mm, and the camera "
                           "head moves back about 15 mm.",
                      cost="Hull about 30 % smaller and the cage rods shorter (stiffer, lighter). Hover power up about 27 % "
                           "(ideal rotor, same thrust), so about 4 min hover instead of 5.2; thrust to weight about 3.9. No "
                           "maker table for 4 in on this motor: a thrust test first."),
             ],
             floor=("Width: the 5.1 in props at the research gap plus your 12 mm body rule, which the flight controller already "
                    "sits on (12.05 mm). Closing the gap to 0.05 D saves 7 mm of width but moves the props over the core, which "
                    "then drops 7 mm: no net gain. Height: the 12.5 mm crush domes top and bottom (v5 has none, which is most of "
                    "its 102 mm against 132) and the pack's swap opening under the core.")),
        dict(name="Overseer", answer="a little now, more once the domes are thinner",
             now=dict(l=689, w=633, h=219, x0=28), now_note="10 in props, 25 mm between tips.",
             props=dict(c=139.5, r=127.0),
             steps=[
                 dict(label="Prop gap 0.05 D, parts on hand", short="gap", kind="hand", l=677, w=621, h=214, x0=28,
                      props=dict(c=133.5, r=127.0),
                      what="Pods 6 mm in on each axis (25 to 13 mm between tips), the cage follows; bottom ring up 5 mm (the "
                           "pack stays 23 mm over the lowest dome: the 20 mm stroke plus 3).",
                      cost="No thrust loss measured down to 0.05 D. About 2 % off length and width, a few grams of tube."),
                 dict(label="Plus domes 10 mm thinner", short="domes", kind="hand", l=657, w=601, h=204, x0=28,
                      what="Each 10 mm off the dome stack takes 20 mm off length and width and about 10 mm off the height.",
                      cost="Survivable speed falls roughly with the square root of the stroke at the same force: 20 to 10 mm "
                           "takes the worst direction from 2.7 to about 1.9 m/s (the current Overseer: 0.8)."),
             ],
             floor=("The 10 in props: it already hovers at 59 % throttle, so nothing smaller lifts it on these motors. The L2 "
                    "out front sets the length, the 5200 pack under the core the height, and the domes' 20 mm stroke about "
                    "30 mm on every side.")),
    ],
    recommendation=("Scout: the height trim (132 to about 122 mm) is the free step; a real footprint cut needs 4 in props and a "
                    "thrust test, and costs about a fifth of the hover time. Overseer: close the prop gap together with the new "
                    "domes, since the domes are the bigger lever. Nothing is rebuilt smaller until you say go."),
)
if not any(u.get("part", "").startswith("4 in props") for u in C["upgrades"]):
    C["upgrades"].append(dict(part="4 in props for the Scout", replaces="Gemfan 5125 (5.1 in)",
                              why="The only way to a much smaller Scout: the props set its width.",
                              gain="About 266 mm wide instead of 326 (about 30 % less hull), for about a fifth less hover time (estimate; needs a thrust test on the 2004 motor).",
                              price_note="price not checked"))
json.dump(C, open(P, "w"), indent=1)
print("size block written")
