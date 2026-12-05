# Soft core mount (REDO item 3, 4 Dec)

Spark, 4 Dec: "It Dosent look like we referenced the Elios at all is there a reason for that"; "Yes how should we do that soft
core mount we need to have good crash ratings"; then "We will not keep ve faster than 1.5 not really worried about flight
collisions since we have avoidance software more just landing". So landings drive this study; in-flight hits are a pass or fail
check at 1.5 m/s.

Tags: P published or measured, M mesh, C CAD, E estimate, F frame model. Every height and frequency here is F unless tagged.

<!-- RESULTS -->

## 1. Why the Elios has one and the V2 frames do not

- Elios 2 and 3 hang a fixed carbon cage on "thermoplastic elastomer suspensions", with a soft coating on the cage (P, Elios 3
  spec sheet [1]; Elios 2 [2]). Elios 1 used a rotating cage, which Flyability dropped (research rule 27,
  `duet/research/cage_and_crash.md`). The cage patent (US 11,661,188 [3]) describes the suspension: elastomer studs or radial
  beams between cage and drone, softer in shear and tension than in compression (research rule 13: 2 to 5 x, damping ratio
  0.4 to 0.6, about K = 50 N/mm on a 200 mm cage, all as read from the patent).
- Elios 3 ratings (P [1]): at least 100 hits at under 2 m/s frontal and under 2.4 m/s any direction with no damage, no
  structural damage under 3 m/s; 1.9 to 2.35 kg, 48 x 38 cm, 5 in props.
- Both V2 frames glue every cage-to-core joint rigid (C, `duet/scout/scout_duet.frame.json`,
  `duet/overseer/overseer_duet_topo.frame.json`). The soft mount was REDO item 3 and was never modelled, because the landing
  model before 4 Dec was quasi-static and cannot see what a spring does in an impact (`duet/LANDING_MODEL.md` section 3).

## 2. What the cage and the core carry, and where an isolator can go

<!-- CARRY -->

## 3. Method

- Model: `duet/tests/soft_mount.py` (DynIso, a subclass of the landing model's dynamic solve) puts an isolator into a V2 frame
  as a 6-dof spring between the member's socket and the stiff side: a rate along the member and across it (k_ax, k_lat =
  ratio x k_ax), a preload (rigid below it) or a second stage, a hard stop at the travel (the stop is 1e6 N/mm, F), a conical
  rate for tilt, and a dashpot per axis (c = 2 zeta sqrt(k m), zeta the material's, E). The members keep the rigid frame's
  damping (5 % at its first mode), so a spring never adds damping to the carbon. The solve is the landing model v2 (`--model
  v2`: dynamic, glue 6 MPa, rate 1.2, friction 0.6, bumpers give back half the crush). The shared frame scripts are unchanged:
  `soft_mount.install()` swaps the solve in for a run.
- Placements: every crossing joint (full), the pod rods or the core ties only, the bottom ring only (Overseer), the head alone,
  the carrier alone (Overseer), springs under the feet' bumpers, a soft pack seat, and combinations.
- Families (`duet/tests/soft_mount_field.py` TYPES; ratio = across / along, zeta, the source of each): printed TPU 95A sleeve
  in the socket (4, 0.07), printed TPU spoke ring (1, 0.05), Elios-style high-loss elastomer studs (1/3, 0.5, the patent),
  Sorbothane bushing (1/3, 0.25), silicone grommet (1, 0.15), gimbal damper balls (0.5, 0.15), shear sandwich (6, 0.2),
  wire rope (0.5, 0.12). Masses are E from each form's drawn size; the coupon's mesh (M) replaces them for the pick.
- Cases: the landing model's governing cases plus tilts of 30 deg (target, Spark's re-aim, DEFAULT: no damage from a 30 cm
  drop, 2.4 m/s, at any tilt up to 30 deg). Screen: each form dropped from 30 cm on each drone's four (Scout) or three
  (Overseer) worst cases of the rigid frame, the height it survives estimated as 30 / u^2 (u the peak utilisation, F), and the
  1.5 m/s frontal and side hits. Finals: the full `run_v2` (every case, the three lowest solved to the breaking height and
  confirmed), the same three on the 100-landing strengths (x 0.7, `duet/LANDING_MODEL.md`), hits at 1.5 m/s in six
  directions, the modes.
- Vibration (E, `docs/propulsion_and_parts.md`): Scout 1P 180 to 225 Hz in hover (up to about 500 Hz at full), blade pass 540
  to 670 Hz; Overseer 1P 100 to 125 Hz in hover (about 170 Hz at full), blade pass 205 to 250 Hz. FC, camera and lidar mounts
  >= 100 Hz (DEFAULT). The isolation modes must sit below hover 1P and above the attitude loop (crossover 2 to 3 Hz, gyro
  filter 30 to 80 Hz in PX4 [9][10]); they never carry the thrust to the FC (the motors sit on the core side).
- Cage first: the prop discs' leading points and the head's nodes against the obstacle plane through each hit, isolator
  travel included (>= 3 mm left, DEFAULT).

## 4. The field

<!-- FIELD -->

## 5. The finals and the pick (DEFAULT)

<!-- FINALS -->

## 6. The isolator as drawn, and its coupon

<!-- COUPON -->

## 7. With stiffer joints (the other worker)

<!-- STIFF -->

## Sources

1. Flyability, Elios 3 specifications (2022 sheet; 2026 sheet: 1960 / 2450 g, MTOW 3300 g, 48 x 38 cm).
   https://www.flyability.com/elios-3
2. Flyability, Elios 2 specifications. https://www.flyability.com/elios-2
3. US 11,661,188, "Unmanned aerial vehicle and protective outer cage therefor". https://patents.google.com/patent/US11661188B2
4. Sorbothane material properties (Shore 00 30 to 70; dynamic strain limits; loss factor about 0.5).
   https://www.sorbothane.com/technical-data/materials-properties
5. Leblouba, Balaji, Muhammad 2022, "Wire rope isolators...", Heliyon 8(10) e10944.
6. Platek et al. 2020, Polymers 12:2120 (TPU 95A, E 9.4 MPa).
7. Rodriguez-Flores et al. 2025, PLOS ONE (printed TPU flexible joints, 0.25 to 2.1 N/mm a beam, low damping).
8. NPTEL, Vibration control, Module 3 (loss factors of rubbers and silicone).
9. Gong et al. 2023, Vertical Flight Society (multirotor attitude loop crossover).
10. PX4 user guide, filter and control latency tuning (gyro low-pass 30 Hz default, 80 Hz for larger vehicles).
11. Liu and Karydis 2020, arXiv 2011.02061 (soft, collision-resilient quadrotor frames).
12. DART, ICRA 2025 (impact-resilient aerial robot, compliant frame).
13. `duet/research/cage_and_crash.md` rules 8, 13, 26, 27 and sources 14, 17, 18 there.
