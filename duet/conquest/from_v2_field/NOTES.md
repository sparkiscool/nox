# From the V2 armor field (stopped 5 Dec, V2-based)

Spark kept V2 as it is (TPU bumpers). The armor field stopped at its smoke; nothing here is an optimised result. These notes carry what a coil-sprung Conquest can reuse. Tags: F frame model, C calculated, E estimate.

## Code (V2-based, reusable)
- `duet/tests/armor_split.py`: reduced multi-body suspension model (F, calibrated on the frame model).
  - Rigid part plus floating rod-and-node pieces.
  - Strut kinds: guides with bushing friction and a key, ball-ended coilovers, four-bar arms with pivot side stiffness, hinges, pads.
  - Every strut ends on a rubber bump stop (Gent rate from Shore A).
  - Grommets in series (Kelvin-Voigt, implicit step).
  - Dual-rate coils; spring grams from the research's energy per gram.
  - Mode check, prop-wash blockage, clearance and clash.
- `duet/tests/armor_field.py`: the drone reduction, calibration and spring sizing.
- `smoke_scout_v2.log`: the only runs, few and unoptimised parameters.

## Findings so far
- Capacities, Scout V2 with joint picks (F): 262 N at one foot, 75.8 g core deceleration; 188 N without the pick.
- A rigid-body reduction overstates flat-drop deceleration (106 g at 20 cm, against a frame pass to 52.9 cm). Model the cage's own compliance, or calibrate the deceleration per case family.
- Bare-node side hits need the cage's local stiffness, not a hard contact. `k_local` does this.
- One central keyed guide under a 92 g bottom ring: tilt modes 51 to 56 Hz, below the Scout's 180 to 225 Hz hover band. Use two or more guides, or bushings well apart (C).
- Four-bar (boat seat), bottom, Scout (C):
  - 12 mm knuckles on 3 mm pins carry the 30 deg corner side load at 20 MPa.
  - Side stiffness about 1800 N/mm.
  - Arc shift 0.4 mm at 12 mm travel on 42 mm arms.
  - 3 struts.
- Eight bonded pads (the research pick): modes 71 to 135 Hz, below the hover band.
- Grommets, Shore 50A, 7 x 3.2 x 2 mm (C):
  - About 54 N/mm each, 27 N/mm as an end pair.
  - In series with a 13.5 N/mm coil they take about a third of the stroke energy.
  - That adds about 0.03 damping ratio.
  - They also soften the seat and the end stop, lowering the piece's modes.
- Geometry: on both V2s the prop ring is outermost sideways. Side pieces must stand out by stroke + 3 mm past it, about 30 mm more width for 12 to 15 mm strokes.

## Unfinished
Not done:
- the optimised field;
- the split comparison;
- the soft core on the same field;
- the resize;
- the loads file;
- the grommet study;
- the pictures, the coupon and the SOFT_MOUNT.md rewrite.
