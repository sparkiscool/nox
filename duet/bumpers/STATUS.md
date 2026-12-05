# Bumpers: status (4 Dec)

## v2 (Scout S2, Overseer OS1): ready to print, coupons first
`print_v2/README.md` (picks, numbers, files, print settings, coupons, slicing prompt); `v2pick.py` -> `print_v2/choice.json`,
`v2build.py` -> print files, pictures, `print_v2/results.json`. All 20 STLs PASS `nox/solid_check.py`. F frame model, E
estimate, C drawn.
- **Scout:** foot DEFAULT flat hex-core dome R32 H12 hex 30 %, 3.24 g fitted, proud 9.3: worst landing 102.7 cm (today
  93.5), flat 203.7, tilt 130.5 (today 143.4), 1.5 m drop whole (F). Alternative hex column r14 H11, 3.31 g. Top hex column
  r13 H13 28 %, 3.45 g: crash worst 199.3 (today 174.2), top 206.4, corner 157.1. Set 5.1 g under the plainest that meets.
- **Overseer:** foot DEFAULT dual-rate hex column r14 H21 (core 20 %, top 5 mm 15 %), 6.30 g, proud 19: worst 36.1 (today
  35.3), flat 64.3, tilt 58.0 (today 60.3), 0.5 m drop whole (today breaks), 1.0 m breaks the rim. Alternative one-rate
  hex column r13 H23 22 %, 6.49 g. Top hex column r13 H19 20 %, 5.72 g: crash worst 39.1 (today 36.5), top 99.2 (today
  106.5), corner 16.4. Set 6.9 g under plain domes, which do not meet.
- Whole drone against today: Scout +2.8 g, Overseer +29.4 g (F), mostly the research's retention (M3, plate).
- **Next:** print the pull and drop coupons; record peaks and crushes here; the foaming-TPU foot only if the drop coupon
  says so. Rerun `v2land.py` / `v2crash.py` on the Overseer V2 frame when it lands (these runs use the frame in this
  branch). The drones' assemblies still carry today's domes ("dome {k}"): their workers place the ring files at z_f.

## Coupon results
(none yet)

## Earlier (paused 4 Dec, kept)

The notes below were written when the study paused for the whole-cage baseline research.

### Done
- **Today's domes and their cuts** (`study2/slot_volume.py`: as-built mesh volume vs the same dome with no slots, M;
  `study2/collars_in_domes.py`: which socket collars enter each dome). All 24 domes are slotted. Volume lost:
  Overseer T0/T7 1.8 %, T3/T4 3.8 %, B0/B6 6.2 %, B1/B5 9.3 %, B2/B4 5.2 %, B3 7.2 %, B7 6.5 %;
  Scout T 1.0 %, B0/B2/B4/B6 3.5 to 3.6 %, B1/B5 5.1 %, B3 5.0 %, B7 4.5 % (M). The cutting collars leave the node
  90 to 125 deg off the dome axis and cross the dome's base at r 6.6 to 12 (M). A dome clear of every collar must stand
  about 4 to 5 mm prouder (E). The crush laws in both assemblies already count the collar tops as hard floors, but the
  dome then bottoms on the socket collars: on a hard landing the bottom domes push straight down on socket walls (E, a
  likely path for the broken nodes; not yet checked in the frame model).
- **Retention flaw (Spark's "rip it out")**: today's M2 washer (8 x 0.6, r 4.0) overlaps the TPU by 0.1 mm (TPU hole r 3.9 =
  boss face 3.6 + 0.3, C): it pulls through at about 50 N (E: 0.2 mm lip in shear at 10 MPa). The boss wall round the
  M2 pilot is 2.0 (C), under the 3.0 rule.
- **Screw pick: M3** (E). Target: hand pull 300 N x 1.5 = 450 N (E, grip and pinch norms), and the dome must let go before
  the insert pulls out of the node (insert / 1.2). M2 insert 480 to 630 N (research/materials_and_joints.md 5, other
  plastics) gives a window 450 to 400 N: empty. M3 Ruthex 5.7 long (on hand, parts-list) 810 to 1304 N gives 450 to 675 N.
- **Retention design ("chimney", E, not yet drawn)**: M3 x 12 x 1 washer lands metal on PCTG on the boss cone cut flat at
  r_top 4.2; the TPU shelf under the washer rim stands 0.2 proud and is h = 0.2 + (6.0 - 4.2) = 2.0 thick at the rim, its
  underside the 45 deg cone (no supports); shelf printed solid (a modifier ring) and two walls round the Ø13 counterbore up
  to the crown. Pull-through tau x 2 pi r_w h: at h 2.0 it is 600 to 900 N (tau 8 to 12 MPa, E), over the window's top;
  **h 1.5 gives 450 to 670 N, inside 450 to 675** (pick). Insert top 0.8 under the face so the cone gives it a 3.0 wall.

### Half done (not run, superseded by v2)
- The wider shape comparison (S0 today, S1 sunk + chimney, L lifted clean, F flattened, E elongated, RG ringed, BW
  bellows, CW cup on the node) on T4, landing and mass: concepts and checks defined, script not written.
- Hard landings as a load case (0.3 / 0.5 / 1.0 / 1.5 m flat and one foot first, per-node socket use, first node to
  crack): method set (a copy of `tests/impact.py run_case` that keeps the member forces at each drop energy and maps
  `frame.member_utils` ends to nodes), not written.
- M3 fit: pilot 4.0 x 6.7 + 3.0 wall against every socket bore (BU.sockets cutters) not checked; it may reach the Scout
  T sockets.
- Side-swipe and snag loads on the retention (mu x the dome's peak crush force x crown height / foot ring radius): needs
  the T4 spring forces.

### Resume (superseded by v2)
Run from the repo root: `python3 duet/bumpers/study2/slot_volume.py`, `python3 duet/bumpers/study2/collars_in_domes.py`.
Then write `study2/study2.py` as above (BU.columns for S0/S1/L/CW, own column model for the others, DR.frame_with + FR.Model
for T4 and the landings), on the baseline research's pick.

### Kept whatever the baseline picks
The cut audit, the retention targets and breaking order, the M3 pick and the chimney shelf sizing (any screwed bumper),
and the landing load case method.
