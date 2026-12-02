# Propulsion, cage losses, vibration and parts: research for the Duet redesign

Date: 2 Dec 2026. Tags as in the repo: P measured, M mesh, C CAD, E estimate. Maker numbers are tagged [n] to the source list at the end. Every hover number below is E (built from maker test tables with the corrections stated in section 1.0).

## Key numbers

1. ECO II 2004 comes in 1600, 2000, 2400 and 3000 KV (not 1700). Only the 3000 KV has a published table with the Gemfan SL5125 on 4S [1][8].
2. ECO II 2004 3000 KV + SL5125 at 16 V (maker): 370 g at 6.5 A / 104 W (3.56 g/W, 40 %); 598 g at 12.0 A (60 %); 1010 g at 29.6 A (90 %); 1090 g at 30.2 A max. Motor rating 32 A peak [1].
3. 3000 KV on 4S with 5 in props is at its limit at full throttle (30 A vs 32 A peak motor rating, 35 A ESC channel "requires good cooling", about 120 A total = 80 C from a 1500 pack) but loafs in hover (2.5 to 3.5 A a motor). Fine for indoor flight if full throttle is capped [1][36].
4. Scout hover (E, incl. 4 % cage loss and 7 W avionics): 550 g 116 W, 7.8 A, 9.2 min; 650 g 146 W, 9.9 A, 7.3 min; 750 g 179 W, 12.1 A, 5.9 min; 850 g 214 W, 14.5 A, 5.0 min on the 4S 1500 (80 % usable).
5. Scout max thrust on 4S per KV (E, plus or minus 20 %): 1600 KV about 1.5 kg total; 2000 KV about 2.1 kg; 2400 KV about 2.8 kg; 3000 KV about 3.9 kg. Max AUW for T/W 2.0 / 2.5 (with cage loss): 1600: 720 / 580 g; 2000: 1020 / 820 g; 2400: 1350 / 1080 g; 3000: 1870 / 1500 g.
6. Overseer hover, X2216 880 KV + 1045 on 4S (E, incl. 3 % cage loss and 24 W avionics): 2.0 kg 329 W, 22 A; 2.3 kg 397 W, 27 A; 2.6 kg 469 W, 32 A; 3.0 kg 570 W, 39 A. Hover time 5200 / 6000 pack: 11.2 / 13.0, 9.3 / 10.7, 7.9 / 9.1, 6.5 / 7.5 min [2].
7. Overseer max thrust about 1.4 kg a motor (E, 1.3 to 1.5): max AUW about 2.7 kg at T/W 2.0 and 2.2 kg at T/W 2.5. The current 2.9 to 3.4 kg design is below T/W 2. The 2.1 to 2.4 kg goal is right [2][13].
8. Best single upgrade: Li-ion. Overseer 4S2P Molicel P45B (about 600 g, 130 Wh) gives about 16 min at 2.4 kg vs 10 min on the 4S 6000 at 2.45 kg. Scout 4S1P P30B (196.5 g, 43 Wh) gives about 15 min vs 8 min on the 1500 LiPo at the same dry mass [41][44][45].
9. Cage rods in the prop wash cost thrust roughly 0.3 to 1.2 times the fraction of disk area they cover (E). One rod across a full prop diameter covers about 3 % of the disk on both drones (3 mm rod on 5.1 in, 6 mm tube on 10 in), so about 1 to 3.5 % of that rotor. Rods above the prop cost less than rods below (2 to 4 % better arm-upstream layout in tests) [14].
10. Big obstructions above a prop stop mattering at about 0.5 prop diameter (65 mm Scout, 127 mm Overseer) [17]. Prop to prop tip gap of 0.05 to 0.25 D shows no measurable loss at normal Reynolds numbers; keep about 0.1 D [16][15].
11. Rotor excitation bands (E): Scout 1P 180 to 225 Hz in hover, up to about 480 Hz at full throttle; blade pass (3 blades) 540 to 670 Hz hover. Overseer 1P 100 to 125 Hz hover, up to about 170 Hz; blade pass (2 blades) 205 to 250 Hz hover, up to about 340 Hz. The repo's "sensor mounts at least 100 Hz" target sits inside the Overseer's hover 1P band.
12. Unitree L2: 230 g, 12 V, 10 W typical, 13 W peak while self-heating; no vibration spec; body takes no load; base must stay at or under 85 C; IMU samples 1 kHz, reports 500 Hz [26]. 85 C is above PETG's softening range, so the L2 base needs a metal spreader or airflow (E).
13. Pi 5: 2.7 W idle, 7 W stress. Heatsink only it hit 85.6 C and throttled; with the official active cooler 59.3 C [30]. Active cooler 29 g (listing) [31]. Keep the cooler unless the Pi sits in direct prop wash and passes a 10 min stress test there.
14. Masses: ECO II 2004 16.4 g bare [1]; SL5125 2.78 g [10]; MicoAir743v2 AIO 10 g [36]; XR2 0.8 g [35]; SG90 9 g [39]; X2216 II 880 68 g + 13 g hardware [4]; MicoAir743-Lite 10 g [37]; MicoAir 55A 4-in-1 14 g [38]; L2 230 g [26]; T1045 prop 13 g [13]; 4S 1500 165 g (P, repo).

## 1. Thrust, current and efficiency

### 1.0 Method (how the hover numbers were made)

- Scout: the EMAX 3000 KV table with the Gemfan SL5125 at 16 V [1] fits power = a x thrust^1.48 per motor (6 points, 370 to 1010 g). Hover thrusts are 140 to 220 g a motor, below the table, so the fit is extrapolated down and multiplied by 1.10 for low-throttle motor and ESC losses and maker optimism (E). Thrust is multiplied by 1.04 for cage rods in the wash (E, section 2). Avionics 7 W (FC, RX, flow 1.5 W; Radxa about 2.5 W; USB camera 1.75 W max [40]; servo hold and BEC loss).
- Hover power at a given thrust is close to the same for every KV of the same motor and prop (the prop needs the same rpm and torque; a lower KV just draws less current at higher throttle), so the hover table holds for all four KVs. Max thrust is what changes.
- Overseer: no X2216 II table with a 1045 was found. The SunnySky X2216 880 KV (V3) table with an APC 10x4.7 at 14.8 V [2] is used as the proxy, fit power = a x thrust^1.44, times 1.05 for a generic 1045 vs the APC (E), thrust times 1.03 for the cage (E). Cross-check: T-Motor AIR2216 II 920 KV + T1045 at 16 V gives 628 g at 90 W (7.0 g/W) [13], the proxy gives 600 g at 89 W (6.8 g/W). They agree within about 5 %. Avionics 24 W: L2 10 W [26], Pi 5 about 6 W [30], 3 cameras about 4.5 W, FC, flow, RX about 1.5 W, regulator losses about 2 W (E).
- Hover time = 0.8 x pack Wh / total W (LiPo), 0.85 for Li-ion run to about 3.0 V a cell [46]. Pack Wh at 3.7 V a cell nominal for LiPo, 3.6 V for Li-ion [41][42][43].

### 1.1 EMAX ECO II 2004 (Scout)

KV options: 1600, 2000, 2400, 3000 [8]. Sellers pair them as: 3000 for 4S, 2400 for 4S or 5S, 2000 and 1600 for 6S [7]. 4 to 6S rated (1600, 2400 listings) [6]. 16.4 g without wires [1][5], 16.6 g [6]. Shaft 1.5 mm T-mount, 12 x 12 M2 base, 12N14P.

Maker table, 3000 KV, Gemfan SL5125, 16 V [1]:

| Throttle | Current A | Thrust g | Power W | g/W | rpm |
|---|---|---|---|---|---|
| 40 % | 6.5 | 370 | 104 | 3.56 | 17,800 |
| 50 % | 9.5 | 476 | 152 | 3.13 | 19,800 |
| 60 % | 12.0 | 598 | 192 | 3.11 | 22,200 |
| 70 % | 17.8 | 764 | 285 | 2.68 | 24,600 |
| 80 % | 24.7 | 920 | 395 | 2.33 | 26,400 |
| 90 % | 29.6 | 1010 | 474 | 2.13 | 28,680 |
| 100 % | 30.2 | 1090 | 483 | 2.26 | n/a |

(The same sheet has the EMAX Avan 5120: 1170 g at 31.6 A max, very close.) Max current 32 A peak, 810 W on 6S, props 3 to 5 in [1].

Scout hover, all KVs (E):

| AUW | Per motor | rpm | W a motor | g/W | Pack W | Pack A | Hover min (4S 1500) | Throttle 1600 / 2000 / 2400 / 3000 KV |
|---|---|---|---|---|---|---|---|---|
| 550 g | 143 g | 10,800 | 27 | 5.3 | 116 | 7.8 | 9.2 | 48 / 38 / 32 / 26 % |
| 650 g | 169 g | 11,700 | 35 | 4.9 | 146 | 9.9 | 7.3 | 52 / 42 / 35 / 28 % |
| 750 g | 195 g | 12,600 | 43 | 4.5 | 179 | 12.1 | 5.9 | 56 / 45 / 37 / 30 % |
| 850 g | 221 g | 13,400 | 52 | 4.3 | 214 | 14.5 | 5.0 | 59 / 48 / 40 / 32 % |

Throttle is rpm over 0.95 x KV x 14.8 V (E, light-load estimate).

Max thrust on 4S (E): loaded rpm from the 3000 KV data (about 62 % of no-load rpm at full throttle) and a resistive droop that scales with KV; thrust from the measured thrust-rpm curve. Plus or minus 20 %.

| KV | Max rpm (14.8 V loaded) | Max thrust a motor | Total | Max AUW T/W 2.0 | Max AUW T/W 2.5 |
|---|---|---|---|---|---|
| 1600 | about 17,400 | about 375 g | 1.5 kg | 720 g | 580 g |
| 2000 | about 20,700 | about 530 g | 2.1 kg | 1020 g | 820 g |
| 2400 | about 23,800 | about 700 g | 2.8 kg | 1350 g | 1080 g |
| 3000 | about 28,100 | about 975 g (maker 1090 at 16 V) | 3.9 kg | 1870 g | 1500 g |

Overload flag, 3000 KV on 4S with 5 in: yes at full throttle, no in normal flight.
- Full throttle: 30.2 A a motor against a 32 A peak rating [1]; the AIO's ESC is 35 A a channel and "requires good cooling" [36]; four motors pull about 120 A, 80 C from a 1500 mAh pack, with heavy sag. About 480 W into a 16 g motor heats it fast; a few seconds is fine, sustained full throttle is not.
- Hover: about 2.5 to 3.5 A a motor at 26 to 32 % throttle. Cool.
- Fix in firmware, not hardware: cap total current (ArduPilot MOT_BAT_CURR_MAX about 60 A) or the top of the throttle range (MOT_SPIN_MAX about 0.85). Indoors in a cage a T/W of 3 is plenty.
- If the motors are 1600 KV, the Scout must stay under about 720 g for T/W 2 on 4S; 2000 KV under about 1 kg.

Gemfan Hurricane SL 5125: 5.1 x 2.5 in, 3 blades, 2.78 g, polycarbonate, 1.5 mm T-mount hub 5.5 thick [10].

### 1.2 SunnySky X2216 880 KV (Overseer)

Specs (V3 short shaft, same KV and stator): 22 x 16 stator, 12N14P, 67.5 g, 89 mOhm, 0.5 A no-load at 10 V, 32 A for 30 s, 450 W, 3 to 4S, 50 A ESC suggested [2][3]. The II version (what Spark has): motor 68 g plus 13 g hardware [4]. No maker table for the II with a 1045 was found.

Proxy table, X2216 880 KV + APC 10x4.7, 14.8 V [2]:

| Thrust g | Current A | Power W | g/W |
|---|---|---|---|
| 300 | 2.3 | 34 | 8.8 |
| 500 | 4.7 | 70 | 7.2 |
| 600 | 6.0 | 89 | 6.8 |
| 700 | 7.6 | 112 | 6.2 |
| 800 | 9.05 | 134 | 6.0 |
| 1000 | 12.8 | 189 | 5.3 |
| 1200 | 16.95 | 251 | 4.8 |
| 1400 | 22.1 | 327 | 4.3 |
| 1650 | 27.2 | 403 | 4.1 |

Cross-check with a 1045: T-Motor AIR2216 II 920 KV + T1045 at 16 V: 447 g 58 W (50 %), 628 g 90 W (60 %), 814 g 126 W (70 %), 1332 g 260 W, 16.4 A at 100 %, 9,857 rpm [13].

Overseer hover (E):

| AUW | Per motor | rpm (1045) | W a motor | g/W | Pack W | Pack A | Zeee 4S 5200 | 4S 6000 |
|---|---|---|---|---|---|---|---|---|
| 2.0 kg | 515 g | 6,150 | 76 | 6.8 | 329 | 22 | 11.2 min | 13.0 min |
| 2.3 kg | 592 g | 6,600 | 93 | 6.4 | 397 | 27 | 9.3 min | 10.7 min |
| 2.6 kg | 670 g | 7,000 | 111 | 6.0 | 469 | 32 | 7.9 min | 9.1 min |
| 3.0 kg | 772 g | 7,550 | 137 | 5.7 | 570 | 39 | 6.5 min | 7.5 min |

The table holds AUW fixed. With the pack's own mass counted (dry = everything but the pack):

| Dry mass | Zeee 5200 (475 g) | 4S 6000 (650 g E) | 4S1P P50B (about 310 g) | 4S2P P45B (about 600 g) |
|---|---|---|---|---|
| 1.6 kg | 2.08 kg, 10.7 min | 2.25 kg, 11.1 min | 1.91 kg, 11.9 min | 2.20 kg, 17.7 min |
| 1.8 kg | 2.28 kg, 9.5 min | 2.45 kg, 9.9 min | 2.11 kg, 10.4 min | 2.40 kg, 15.7 min |
| 2.0 kg | 2.48 kg, 8.4 min | 2.65 kg, 8.9 min | 2.31 kg, 9.2 min | 2.60 kg, 14.1 min |

Max thrust a motor with a 1045 on 4S: about 1.4 kg (E, 1.3 to 1.5: T1045 reaches 1332 g at 9,857 rpm on 16 V [13]; the 880 KV on a loaded 14.8 V pack runs about 10,000 to 10,400 rpm). Max AUW: T/W 2.0 about 2.7 kg, T/W 2.5 about 2.2 kg (with 3 % cage loss). At 3.0 kg the T/W is about 1.8 and hover throttle is about 55 to 60 %: poor margin for gusts, ground effect and a pack near empty.

Scout pack comparison at fixed dry mass (E):

| Dry mass | 4S 1500 LiPo (165 g) | 4S1P P30B Li-ion (196.5 g) | 4S1P P45 21700 (294 g) |
|---|---|---|---|
| 400 g | 565 g, 8.9 min | 597 g, 17.0 min | 694 g, 20.6 min |
| 450 g | 615 g, 7.9 min | 647 g, 15.2 min | 744 g, 18.7 min |
| 550 g | 715 g, 6.4 min | 747 g, 12.4 min | 844 g, 15.6 min |

## 2. What a cage near the props costs

- Physics (E): a body in the slipstream feels drag 0.5 x rho x v^2 x Cd x A. In hover the wake right under the disk moves at about the induced velocity (about 7 m/s for both drones at their target masses: Scout 650 g 7.1 m/s, Overseer 2.3 kg 6.8 m/s), and about twice that a diameter below. Thrust loss is then about 0.25 x k^2 x Cd x (blocked area / disk area), k = local wake speed over induced speed (1 near the disk, up to 2 far below). For a round rod (Cd about 1.2): loss about 0.3 to 1.2 times the blocked area fraction.
- Disk areas: Scout 5.1 in, 13,200 mm2; Overseer 10 in, 50,700 mm2.
- One rod across a whole diameter: Scout 3 mm x 130 = 390 mm2 = 3.0 %; Overseer 6 mm x 254 = 1,520 mm2 = 3.0 %. Cost about 1 to 3.5 % of that rotor's thrust, plus the same in hover power.
- Above beats below: Theys et al. (9 in props) found the arm-upstream layout (prop under the arm, arm in the inflow) 2 to 4 % more efficient than prop above the arm; a 10 mm square arm beat a 25 mm round tube by 4 to 8 %; a streamlined nacelle did worse than the thin arm [14]. Run cage members over the props where they must cross, never under, and keep them thin.
- Large flat or dense obstructions above a prop (a cage top plate, a mesh, a ceiling): the effect is "significant" close in and negligible from about half a prop diameter [17]: 65 mm on the Scout, 127 mm on the Overseer. Open triangulated rods are not a large obstruction.
- Guard at the tip: 3D-printed tubes round the props of sub-250 g drones, compared at equal mass, used 3 to 17 % less hover power (the duct helps); compared with the same drone without the extra tube mass they used 18 to 37 % more. A 1.5 mm tip gap was clearly better than 1.0 mm [18]. So a ring at the tip is not an aero penalty; its mass is.
- Cage mass fraction for reference: RMF-Owl 1.45 kg all-up with a 145 g airframe (10 %), T/W 2 [20]; caged designs in the survey run 10 to 29 % frame mass [19]. Repo: Scout v13 cage 298 g of 912 g (33 %, E).
- Prop to prop: Theys: overlap and spacing changed efficiency only a few percent [14]. Brazinskas et al. (16 in): at a separation ratio 0.95 to 1 (near touching, small overlap) the smallest loss was 3 % [15]. Shukla and Komerath: tip gaps from about 0.05 D to 0.25 D showed no noticeable figure of merit change at Re 80k, a small dip only at the closest gap and low Re [16]. Keep a tip gap of about 0.1 D (13 mm Scout, 25 mm Overseer, E) and nothing is lost.
- Practical cage rules from this (E): no rod under a disk if it can be avoided; rods over a disk cross it once, as close to the motor axis as possible (the hub area makes little thrust); a top skin or dense pattern sits at least 0.5 D above the props; ring members at the tip can be close (1.5 mm and up) if stiff enough not to touch.

## 3. Vibration

### 3.1 Excitation bands (E)

| | Hover 1P | Max 1P | Hover blade pass | Max blade pass |
|---|---|---|---|---|
| Scout (3 blades, 550 to 850 g) | 180 to 225 Hz | about 470 to 500 Hz | 540 to 670 Hz | about 1.4 to 1.5 kHz |
| Overseer (2 blades, 2.0 to 3.0 kg) | 100 to 125 Hz | about 165 to 175 Hz | 205 to 250 Hz | about 330 to 350 Hz |

### 3.2 What the autopilots want

- ArduPilot: VIBE under 30 m/s2 is acceptable, over 30 may cause trouble, over 60 nearly always breaks position or altitude hold; accelerometer clipping (16 g) ideally zero [22].
- ArduPilot damping guide: make arms as rigid as possible (arm flex is a major cause of vibration), never shock-mount the arms, balance props and motors, isolate the FC with foam, gel, O-rings or bulb dampers; off-the-shelf mounts are sized for 5 to 10 times an FC's mass, so add mass on the isolated plate (FC + RX together); about 20 % pad compression; high-flex wires with strain relief [21].
- PX4: a well designed airframe damps resonances at the FC mount; isolate the FC; balanced props; filter tuning only as the last step [24].
- ArduPilot harmonic notch: "virtually all vibrations originate from the motor's rotational frequency"; the best source is ESC RPM telemetry with one notch per motor; static notches exist for frame resonances but are not recommended unless needed [23]. The Scout AIO ESC runs Bluejay with bidirectional DShot [36]; the Overseer ESC runs AM32 [38] (AM32 also supports bidirectional DShot, E). Turn on the RPM notch on both drones.

### 3.3 Frequency targets for the structure (E, from 3.1 and 3.2)

- Arms and frame: no sourced multirotor number was found that ties arm first bending to 1P. The engineering rule (E): keep any mode that sits in a load path 15 % or more away from the 1P band (hover to max) and its blade-pass band. Overseer windows: below about 85 Hz (but above about 3 to 5 times the rate loop bandwidth, so roughly 50 Hz and up) or above about 400 Hz. Scout windows: under about 150 Hz or between max 1P and hover blade pass only if very narrow; in practice the Scout frame sits below 1P and the FC is soft-mounted.
- The repo rule "FC, camera and lidar mounts at least 100 Hz" (DEFAULT) lands inside the Overseer hover 1P band (100 to 125 Hz) and the Scout band (180 to 225 Hz) for a mount between 100 and 250 Hz. Suggested replacement (E): Overseer sensor mounts either at or above 400 Hz (stiff, clears every rotor band) or isolated with a mount natural frequency at or below about 40 to 50 Hz (isolation starts at 1.41 x fn, so everything from 70 Hz up is attenuated). Scout camera and FC: isolated (fn at or below about 80 Hz) because a stiff printed mount above 1.5 kHz is not realistic.
- Scout frame model v4 in the repo has a first mode of 34 Hz (repo, frame model). That is close to the attitude-loop band (E: a few tens of Hz) and worth raising.
- Field note: on a 1.8 kg Mid-360 quad the largest IMU noise was on the vertical axis, motor harmonics at 100 to 300 Hz aliasing into a 200 Hz IMU; the authors fixed it by filtering [29]. Same band as the Overseer.

### 3.4 Lidar mounting

- Unitree L2 manual: 4 x M3, 6 deep, any orientation, locating slots; the body cannot carry other loads; nothing in the field of view, not even clear glass; airflow room on all four sides; base at or under 85 C (over-temperature warning, then shutdown); IP54; no vibration or shock number; "performance decreases slightly under strong vibration"; nothing on drones [26].
- Livox Mid-360 (closest documented peer): mount on a flat metal plate at least 3 mm thick with at least 10,000 mm2 exposed to air for heat; 10 mm clearance; meets ISO 16750-3 random vibration; nothing drone specific [27].
- LIO under vibration: scans are distorted because the sensor moves during the scan and IMU-based undistortion degrades under hard vibration; a vibration-aware LIO cut error vs FAST-LIO (for example 0.097 to 0.066 m APE on one dataset), and the authors note isolation or better IMUs as the hardware fix [28].
- What this means for the Overseer (E):
  - The L2 has its own IMU and laser in one housing, so a LIO run on the L2's own IMU (Unitree's Point-LIO fork) sees the lidar's true motion. The mount does not need to be stiff for the SLAM math; it needs to keep vibration amplitude low and the L2-to-body offset steady (the FC uses the pose).
  - Recommended: rigid mount with its first mode at or above about 400 Hz, props and motors balanced, RPM notch on. If 400 Hz cannot be reached in the design room, a soft isolator at about 40 Hz is the fallback (check that the L2 cannot hit anything at the isolator's full travel).
  - Heat: the L2 base may reach 85 C, which is at or above PETG's glass transition (about 80 C, E). Put a thin aluminium spreader plate (2 to 3 mm, roughly 20 to 30 g, E) between the L2 and the printed head, or keep clear air under the base, as Livox does with a metal plate [27].

## 4. Mass of every bought part

| Part | Mass | Source / tag |
|---|---|---|
| **Scout** | | |
| EMAX ECO II 2004 (x4) | 16.4 g bare, 16.6 g listing; about 18 g with leads (E); x4 = 66 to 72 g | [1][5][6] |
| Gemfan Hurricane SL 5125 (x4) | 2.78 g; x4 = 11.1 g | [10] |
| 4S 1500 LiPo | 165 g | P (repo) |
| MicoAir743v2 AIO 35A | 10 g | [36] |
| RadioMaster XR2 | 0.8 g | [35] |
| MicoAir MTF-02P | 1.5 g | spec (repo) |
| Radxa Zero 3W | not published; about 12 g (E, Pi Zero class board) | [33] has no mass |
| Arducam 12MP AF USB, metal case | about 45 g (brief; Arducam lists no mass) | [40] |
| SG90 servo | 9 g (10.6 g with lead and plug) | [39] |
| DECXIN 2633V2 global shutter USB | no maker data; 10 to 15 g (E, repo) | repo |
| 5 V 5 A UBEC | 11 to 21 g across makers | repo Q4 |
| XT60, power and signal wiring | about 15 to 20 g (E) | E |
| **Scout bought total, no structure** | about 360 g with the Arducam + SG90; about 320 g with the DECXIN fixed | E |
| **Overseer** | | |
| SunnySky X2216 II 880 KV (x4) | 68 g + 13 g hardware (cross mount, prop adapter); x4 = 272 g + up to 52 g | [4] |
| 1045 props (x4) | 7 to 13 g (T1045 13 g); x4 about 44 g | [13], repo Q8 |
| Zeee 4S 5200 | about 475 g (brief) | brief |
| 4S 6000 (x3 on hand) | about 590 g listings, 650 g E (repo envelope) | repo Q9 |
| MicoAir743-Lite FC | 10 g | [37] |
| 55 A 4-in-1 ESC (MicoAir AM32) | 14 g | [38] |
| Matek FCHUB-12S V2 | 21 g | spec (repo) |
| Raspberry Pi 5 | about 46 g (commonly quoted, not confirmed by a maker page this pass) | E |
| Pi 5 active cooler | 29 g (listing) | [31] |
| Unitree L2 | 230 g | [26] |
| DECXIN 2633V2 (2 to 3) | 15 g each (E, repo) | repo |
| MTF-02P | 1.5 g | repo |
| S500 PCB plates | about 70 g for top + bottom (E, from the plate geometry in the repo: FR4, 120.5 sq x 1.6 and 196 x 118 x 2.0, about 60 % solid) | E |
| Wiring, XT60, 12 V feed | about 40 g (E) | E |
| **Overseer bought total, no pack, no cage or arms** | about 850 g (E). With the 5200 pack about 1.33 kg, leaving about 0.8 to 1.1 kg for frame arms, cage and mounts at a 2.1 to 2.4 kg target | E |

Pi 5 and the active cooler in rotor wash:
- Without a cooler the Pi 5 reached 86.7 C under stress and dropped from 2.4 GHz to about 1.5 GHz (throttle starts about 80 to 82 C); generic stick-on heatsinks: 85.6 C and throttling; official active cooler: 59.3 C, fan starts at about 50 C [30].
- Throttling is a clock drop, not a crash, but SLAM on the Pi needs the clock.
- The Pi sits at the centre, between the four disks, so it gets little of the wash (E). The wash only helps if a duct or the layout puts the heatsink in a disk's shadow, and the drone sits on the ground (no wash) during start-up and SLAM init.
- Recommendation (E): keep the active cooler (29 g). Drop it only after a 10 minute stress test (stress-ng or the SLAM stack) with the props spinning on the bench shows the Pi under 80 C with a passive heatsink.

## 5. Recommended upgrades (separate from the build; the build uses parts on hand)

| # | Upgrade | Why | Mass / benefit | Rough price | Link |
|---|---|---|---|---|---|
| 1 | Overseer pack: 4S2P Molicel P45B (8 cells), or 4S1P P50B for a light build | Li-ion 21700 cells are about 230 Wh/kg (P45B 16.2 Wh, 70 g; P50B 18.0 Wh, 71 g) vs about 160 Wh/kg for the 5200 LiPo | 4S2P P45B about 600 g, 130 Wh: about 16 min at 2.4 kg vs 10 min on the 6000 LiPo; 4S1P P50B about 310 g, 72 Wh: same time as the 5200 at 165 g less. P45B 45 A, P50B 60 A continuous a cell: 4S2P has 90 A, ample; 4S1P P50B is near its limit at T/W 2 (about 56 A) | cells about 8 to 12 USD each (E); pack build needs a spot welder, or a ready 4S2P pack | [41] [42] https://www.getfpv.com/molicel-p50b-21700-5000mah-60a-3-6v-li-ion-battery-2pcs.html (not opened) |
| 2 | Scout pack: Flywoo Explorer 4S1P 18650 P30B (3000 mAh, 196.5 g) | 43 Wh vs 22 Wh for 31 g more | Hover about 15 min vs 8 min at the same dry mass; current limit about 35 A total, so cap throttle (T/W about 3 at 650 g is still fine) | about 40 USD | [45] |
| 2b | Scout pack, max endurance: 4S1P 21700 (4500 mAh, 294 g) | 65 Wh | About 19 min at 450 g dry, but AUW goes to about 745 g | about 40 USD | [44] |
| 3 | Scout camera: drop the metal-cased Arducam (about 45 g) and the SG90 (9 g); use the DECXIN 2633V2 (on hand, global shutter, better for motion and visual odometry) fixed, or a bare-board camera; the Radxa Zero 3W has a 4-lane MIPI CSI port for a CSI module | About 35 to 45 g saved, plus no servo in the vibration path | Same as left | 0 (on hand) | [33][34][40] |
| 4 | Scout motors, only if the on-hand KV is 1600 or 2000: ECO II 2004 2400 KV | Same size and mount; on 4S with 5 in gives about 2.8 kg total thrust at about 17 to 20 A a motor (inside the 32 A motor and 35 A ESC ratings); T/W about 4 at 650 g | 0 g | 16.49 USD each | [9] |
| 5 | Overseer props: T-Motor T1045 or APC 10x4.5 MR instead of generic 1045 | Proxy data suggests 5 % or so better than a generic 1045 (E) | About 0.5 min more at 2.3 kg; T1045 is 13 g, check vs current props | about 10 to 20 USD a set (E) | [13] |
| 6 | Overseer motors (only when replacing): T-Motor AIR2216 II 920 KV + T1045 | 7.1 g/W at 575 g vs 6.4 g/W for the X2216 + 1045 estimate; 64 g vs 68 g | About 8 to 10 % less hover power, about 1 min | not checked | [13] |
| 7 | Overseer bigger props (needs a wider frame than the S500 and a bigger box) | Ideal hover power scales with 1 / prop diameter at the same thrust: 11 in about 9 % less, 12 in about 17 % less (momentum theory, E). MN3110 470 KV + 13 to 15 in props reach 10 to 13 g/W at 300 to 500 g [11] | Large endurance gain but changes the box and cage | not checked | [11] |
| 8 | Overseer computer: Raspberry Pi CM5 on an ARK Just a Pi carrier (19.5 g, plugs into the autopilot, Ethernet switch) | Same CPU class as the Pi 5 | Estimated 30 to 50 g saved vs Pi 5 + active cooler (CM5 module mass not checked) and cleaner wiring | not checked | [32] |
| 9 | Overseer cage tubes larger than 6 x 4 | Bending stiffness (and Euler buckling load) per gram rises with diameter. Relative to 6 x 4: 8 x 6 has 2.7 x the stiffness for 1.4 to 1.5 x the mass (listings 23.5 vs 36 g a metre); 10 x 8 5.7 x for 1.8 x; thin wall 8 x 7 1.6 x for 0.75 x; 10 x 9 3.3 x for 0.95 x | Same or less mass for far fewer buckling failures; thin walls (0.5 mm) dent and split at nodes and on impact, so they need longer sockets or sleeves (E). Needs a Spark rule change (only 6 and 3 mm tubes now) | 8 x 6 about the same price as 6 x 4 a metre (E) | [47][48] |
| 10 | Scout 5 V supply: measure the 5 V load first | The UBEC is 11 to 21 g. Lighter boards: HobbyKing micro UBEC 3 A at 7.3 g (discontinued; a reviewer says 1.5 A continuous); Matek micro BEC 1 g but only 1.5 A continuous | 5 to 15 g if the Radxa + camera + servo stay under the rating | 5 to 12 USD | [49][50] |

Not recommended (E): LiHV packs (about 4 to 5 % more energy, needs LiHV charging; small next to Li-ion); smaller or lighter FCs (the MicoAir boards are already 10 g).

## Sources

All opened in this pass unless marked.

1. EMAX ECO II 2004 3000KV manual (thrust table incl. Gemfan SL5125 on 16 V): https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf
2. SunnySky X2216 (V3) specs and thrust tables, BuddyRC: https://www.buddyrc.com/products/sunnysky-x2216
3. SunnySky X2216 V3 880KV, ReadyMadeRC: https://www.readymaderc.com/products/details/sunny-sky-x2216-brushless-motor-short-shaft-880kv
4. SunnySky X2216 KV880 II long shaft, BuddyRC (68 g + 13 g): https://www.buddyrc.com/products/sunnysky-x2216-kv880-ii-brushless-motor-long-shaft-on-sale
5. EMAX ECO II 2004 1600KV, Rotorama: https://rotorama.com/product/emax-eco-ii-2004-1600kv
6. EMAX ECO II 2004 1600KV, Pyrodrone: https://pyrodrone.com/products/emax-eco-ii-2004-brushless-motor-1600kv (and 2400KV: https://pyrodrone.com/products/emax-eco-ii-2004-brushless-motor-2400kv)
7. EMAX ECO II 2004, MyFPVStore (KV vs cells): https://www.myfpvstore.com/o5b3
8. EMAX ECO II 2004 KV options, KiwiQuads: https://www.kiwiquads.co.nz/product/emax-eco-ii-series-2004-motor-1600kv-2000kv-2400kv-3000kv
9. EMAX ECO II 2004 2400KV, RaceDayQuads (price): https://www.racedayquads.com/products/emax-eco-ii-2004-2400kv-motor
10. Gemfan Hurricane SL 5125, Pyrodrone (2.78 g): https://www.pyrodrone.com/collections/5-inch/products/gemfan-hurricane-sl-5125-3-tri-blade-1-5mm-t-mount-5-inch-ultralite-racing-prop
11. T-Motor MN3110 test data: https://store.tmotor.com/goods.php?id=334
12. T-Motor Air Gear 355 (AIR2213 + MF9545): https://uav-en.tmotor.com/2023/Air-Gear_0328/858.html
13. T-Motor AIR2216 II KV920 + T1045 test data (Ligpower): https://www.ligpower.com/product/air-gear-450II-combo-set-no-esc.html
14. Theys, Dimitriadis, Hendrick, De Schutter, "Influence of propeller configuration on propulsion system efficiency of multi-rotor UAVs", ICUAS 2016: https://scispace.com/pdf/influence-of-propeller-configuration-on-propulsion-system-2t38teti9q.pdf
15. Brazinskas, Prior, Scanlan, "An empirical study of overlapping rotor interference for a small unmanned aircraft propulsion system", Aerospace 2016 (abstract): https://eprints.soton.ac.uk/401416
16. Shukla, Komerath, "Multirotor Drone Aerodynamic Interaction Investigation", Drones 2018: https://mdpi.com/2504-446X/2/4/43
17. Tang, Chung, "Experimental Model of Effects of Large Upstream Obstructions on Drone Scale Propellers", AIAA SciTech 2021 (abstract): https://authors.library.caltech.edu/records/zqdwv-3c566
18. Kierzkowski et al., propeller tubes on sub-250 g quadcopters, Aerospace 2026, 13(2), 182: https://www.mdpi.com/2226-4310/13/2/182
19. "Collision-tolerant Aerial Robots: A Survey": https://arxiv.org/pdf/2212.03196
20. RMF-Owl collision-tolerant flying robot: https://ar5iv.labs.arxiv.org/html/2202.11055
21. ArduPilot, Vibration damping: https://ardupilot.org/copter/docs/common-vibration-damping.html
22. ArduPilot, Measuring vibration: https://ardupilot.org/copter/docs/common-measuring-vibration.html
23. ArduPilot, IMU notch filtering: https://ardupilot.org/copter/docs/common-imu-notch-filtering.html
24. PX4, Vibration isolation (v1.14): https://docs.px4.io/v1.14/en/assembly/vibration_isolation.html
25. Model Aviation, "Engineering behind multicopters" (arm vibration vs rpm, qualitative): https://library.modelaviation.com/article/engineering-behind-multicopters
26. Unitree 4D LiDAR L2 user manual: https://oss-global-cdn.unitree.com/static/Unitree%204D%20LiDAR%20L2%20User%20Manual.pdf
27. Livox Mid-360 user manual (mirror): https://wiki.aifitlab.com/livox-lidar-docs/livox-mid-360-user-manual
28. Dong et al., "Vibration-aware Lidar-Inertial Odometry based on Point-wise Post-Undistortion Uncertainty": https://arxiv.org/html/2507.04311v1
29. Gaona et al., "Flight-Ready LiDAR-Inertial Odometry for Embedded Drone Platforms": https://arxiv.org/pdf/2607.22145
30. Tom's Hardware, Raspberry Pi 5 review (power, thermals with and without cooler): https://www.tomshardware.com/reviews/raspberry-pi-5
31. Raspberry Pi Active Cooler listing, ThinkRobotics (0.029 kg): https://thinkrobotics.com/products/official-raspberry-pi-active-cooler-for-raspberry-pi-5
32. ARK Just a Pi (CM5 carrier, 19.5 g): https://www.unmannedsystemstechnology.com/company/ark-electronics/ark-just-a-pi/
33. Radxa ZERO 3W product page: https://radxa.com/products/zeros/zero3w
34. Radxa ZERO 3 docs (4-lane MIPI CSI): https://docs.radxa.com/en/zero/zero3
35. RadioMaster XR2 Nano: https://radiomasterrc.com/collections/elrs-receivers/products/xr2-nano-2-4ghz-expresslrs-receiver
36. MicoAir H743 v2 AIO 35A, Pyrodrone: https://pyrodrone.com/collections/in-stock-items-only/products/micoair-h743-v2-aio-flight-controller-35a-2-6s-4in1-esc-25-25mm
37. MicoAir743-Lite: https://micoair.com/flightcontroller_micoair743lite/
38. MicoAir 55A AM32 4-in-1 ESC, Pyrodrone: https://pyrodrone.com/products/micoair-55a-am32-2-6s-4in1-esc-20x20mm-30x30mm
39. SG90 datasheet: https://bit.nkust.edu.tw/~csshieh/teach/111A/mc/datasheet/SG90.pdf
40. Arducam 12MP A708 USB camera: https://www.arducam.com/12mp-hdr-usb-uvc-fixed-focus-camera-module-with-metal-housing-a708.html
41. Molicel INR-21700-P45B datasheet: https://www.imrbatteries.com/content/molicel_p45b.pdf
42. Molicel INR-21700-P50B datasheet: https://www.fsaeonline.com/content/Molicel-TDS--INR-21700-P50B-80122.pdf
43. Molicel INR-18650-P28A datasheet: https://www.rosebatteries.com/hubfs/INR18650P28A-V2-80093.pdf
44. Flywoo Explorer 21700 4S1P 4500 mAh pack (294 g): https://www.flywoo.net/products/flywoo-explorer-molicell-p45b-21700-4s1p-4500mah-lionpack-battery
45. Flywoo Explorer P30B 18650 4S1P 3000 mAh pack (196.5 g): https://flywoo.net/products/flywoo-explorer-molicell-p30b-18650-4s1p-3000mah-lionpack-battery
46. Oscar Liang, Li-ion batteries for long range: https://oscarliang.com/li-ion-battery-long-range
47. Easy Composites 6 mm pultruded carbon tube (6 x 4, 23.5 g a metre gross): https://easycomposites.co.uk/6mm-pultruded-carbon-fibre-tube
48. Easy Composites 8 mm pultruded carbon tube (8 x 6, 36 g a metre gross): https://www.easycomposites.co.uk/8mm-pultruded-carbon-fibre-tube
49. Matek Micro BEC, Pyrodrone: https://pyrodrone.com/collections/in-stock-items-only/products/matek-micro-bec-6-30v-to-5v-9v-adj
50. HobbyKing Micro UBEC 3A 5V: https://hobbyking.com/hobbykingtm-micro-ubec-3a-5v.html
51. Repo `nox/dimensions.md` section M and the Scout rows (measured pack 165 g, MTF-02P, FCHUB-12S, open questions Q3, Q4, Q8, Q9; Scout v13 mass and frame model): internal.
