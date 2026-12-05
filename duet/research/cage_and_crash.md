# Cage and crash research: rules for the Scout and Overseer (Duet version)

Written 2 Dec 2026 for the overnight Duet redesign. Scope: caged quads built from printed PCTG nodes (Bambu A1 mini) and carbon (3.0 mm pultruded rod, 6 x 4 roll-wrapped tube), epoxied in sockets (bores 3.2 and 6.2), TPU 95A for soft parts.

Tags: numbers from a source carry [n]. Numbers I worked out carry (calc) and the inputs are in section 8. "E" means an estimate, not measured.

---

## Design rules (top list)

1. Close the cage as a convex, fully triangulated shell: it is then rigid even with pin joints, so members carry axial load only and nodes need no moment strength [26]; triangulated (stretch-dominated) frames scale stiffness with density, bending-dominated ones with density squared, about 3x stronger at 10 % density [27].
2. Root cause of the cracked feet: an epoxied tube is far stronger in bending than the printed socket around it. 6 x 4 tube carries about 10 N·m before breaking, a 3 mm-wall PETG-class boss around a 6.2 bore only 3.8 N·m when the layers take the tension (5.7 N·m in-plane); a 3 mm rod carries 4.8 N·m vs 1.7 N·m for a 3 mm-wall boss in Z (calc, [32]). Rule: never let a member put its full bending moment into a printed node.
3. Two ways out of rule 2, pick per node: (a) moment release at the node (rod end can rotate a few degrees; Klaptocz used rotating joints, CogniFly used TPU 95A joints and survived 7 m/s) [1][11], or (b) a boss strong enough: wall >= 5 mm round a 6.2 bore (OD 16, 9.4 N·m in Z, 13.9 in XY) and >= 5 mm round a 3.2 bore (calc).
4. Socket depth: bearing at the socket lip limits the moment a socket can hold to about p·d·L²/6. At 15 MPa allowable: 3 mm rod needs L >= 20 mm to hold 3 N·m; 6 mm tube needs L >= 25 mm for 9.4 N·m, 30 mm for 13.5 N·m (calc). Pull-out is never the limit (L = 12 holds about 560 N on a 3 mm rod at 5 MPa bond, calc).
5. Make the long Scout rods Euler springs: a 3 mm pultruded rod, pinned ends, buckles at 128 N (L 200) and stores about 1.7 J by 13 mm of end shortening before 1.2 % strain; 2 to 3 rods share a hit, so 3.4 to 5 J per contact (calc from [1]). Fixed ends quadruple the buckling load (510 N) and put the buckling moment into the sockets.
6. The 6 x 4 tube is too stiff to be a spring at cage lengths (buckles at 880 N at L 200, 390 N at L 300, calc): on the Overseer the energy must go into soft elements (TPU bumpers at exposed nodes, TPU feet), not into the tubes or nodes.
7. Cap the contact force at a node below what the node survives, with factor 1.5 [28]; RMF-Owl's 1.45 kg collision frame parts broke at 285 to 520 N in a press [7], a useful scale for a printed node rating.
8. Design impact speeds: Scout 3 m/s any direction (3.6 J at 0.8 kg); Overseer 2 m/s (6 J at 3 kg). Elios 3 (1.9 to 2.35 kg): 100 hits at 2 m/s frontal and 2.4 m/s any direction with no damage, no structural damage below 3 m/s [17]; Elios 2: 3 m/s on flat, 1.5 m/s on sharp objects [18]; Gimball 3 m/s [3].
9. Stroke sets peak force: peak a = v²/s for a linear spring, v²/(2·s·0.66) for a TPU crusher (calc, crush efficiency [39]). At 2 m/s you need 20 mm of give for 15 to 20 g; 5 mm of give means 60 to 80 g.
10. Cage mass budget: 9 % (Mintchev) to 36 % (Gimball cage plus gimbal) in research; 14 % Klaptocz, 15 % EPFL cargo drone, 20 % Zha tensegrity [4][1][20][5][3]; target Scout cage <= 15 %, Overseer cage <= 15 % (E).
11. Soft coating on members: thickness 5 to 15 % of member diameter, modulus <= 10 % of the core, claimed +95 to +300 % strain energy to failure [14]: 0.15 to 0.45 mm on 3 mm rods, 0.3 to 0.9 mm on 6 mm tubes (heat-shrink fits this).
12. Break-away order: Flyability's cage connectors are designed to release at 70 to 90 % of the beam's rupture strain, so the joint lets go before the beam snaps [14]; on our cage the cheap part to lose is a TPU bumper or foot, then a node, never a motor arm.
13. Cage suspension (if the cage is decoupled from the core): shear and tension compliance 2 to 5x the compression compliance, damping ratio 0.4 to 0.6, sized for 1 to 10 J on 100 to 500 mm cages; example stiffness K = 50 N/mm on a 200 mm radius cage [14].
14. Rigid core, soft cage: Gimball found the inner frame should be as stiff as possible and the protective frame softer [3]; electronics shock limit about 50 g (PCB, solder) [12].
15. Cell size vs obstacle: an object of radius R pushes into an opening of inradius r by h = R - sqrt(R² - r²), and goes straight through if R <= r. A triangle of side s has r = s/3.46. Side 200 mm lets anything under Ø116 straight in; a Ø100 pipe enters 18 mm (calc).
16. Clearance from props to any cage member >= penetration depth (rule 15) + member deflection under the contact load + 5 mm. A 3 mm rod, 200 mm span, deflects 16 mm at mid-span under 50 N with pinned ends, 4 mm fixed; a 6 x 4 tube, 250 mm span, 100 N: 9 mm pinned, 2.3 mm fixed (calc). EPFL used 35 mm tip-to-cage on a 2 kg drone [20]; Klaptocz left 7 cm and used 5 to 6 cm of it [2].
17. Put grid density upstream (above) the props, not below: a fine grid below a prop cost 6.3 % lift, the same grid above only 0.6 % [20]; a large plate below costs far more than one above [21]; large obstructions stop mattering at about 0.5 D (above) [22], about one prop radius in [21].
18. A single member crossing a prop disk below the prop costs about 1 to 3.5 % of that prop's thrust (6 mm tube under a 10 in prop, or 3 mm rod under a 5.1 in prop, calc); route members under the disks along the arms, or keep them >= 0.5 D away.
19. Do not build a duct by accident: a shroud only helps with tip gap <= about 1 % of D; at 3.6 % the gain is gone and it is just weight [24][25]. A cage ring at the prop plane is a guard, not a duct; keep it well clear (rule 16).
20. Landing cases: normal touchdown 0.5 m/s (ArduPilot default) [30]; hard landing 2.5 m/s (the 13 in rotorcraft limit drop, 14 CFR 27.725) [29]; accident drop 1 m (4.4 m/s) must only cost a foot or a node.
21. Feet: Overseer needs >= 20 mm of TPU stroke per foot (2.5 m/s at 20 mm with a crusher: 24 g, about 700 N if one foot takes it, calc); Scout >= 15 mm. TPU 95A honeycomb absorbs about 0.9 J/g at about 1.5 MPa and springs back after 3 cycles [39]: 6 J (Overseer at 2 m/s) needs only about 7 g of TPU in total (calc).
22. Keep printed material in compression: PETG-class Z tensile is 23 vs 34 MPa in plane, Z impact 10.6 vs 31.5 kJ/m², notched in-plane impact 6.2 kJ/m² [32]; across-layer compression is about 4.6x the across-layer tension in a PETG study (70.9 vs 15.3 MPa) [34]. Landing force must push layers together, never peel them apart.
23. Notches only hurt under impact: printed polymers are nearly notch-insensitive in slow loading [37], but the notched impact value is 5x lower than unnotched [32]. Every inside corner between sockets gets a fillet (>= 2 mm, E), no sharp re-entrant corners, no thin ligaments between bores.
24. Node layout: all member axes meet at one point (no eccentric moment); bores never intersect (ligament >= 3 mm, E); tube ends bear on a solid socket floor so axial compression goes through bearing, not glue.
25. Pultruded rods split easily and crush poorly; roll-wrapped tubes resist crushing and splitting [40]. Never clamp a pultruded rod with a set screw or a tight split clamp; bond it.
26. Sensor outside the cage: Flyability's patent holds the outside sensor with a load-limited release and a spring that lets it retract into the cage on a hit [16]; the L2 (230 g [43]) should sit on a break-away or spring-back mount with a tether, not a rigid stalk.
27. Prefer a fixed cage with soft elements over a rotating (gimbal) cage: Flyability moved from the rotating Elios 1 cage [19] to fixed cages with elastomer suspensions, soft coating and reversing motors on Elios 2 and 3 [17][18]; a gimbal costs about 15 % of mass (56 g of 385 g) and its joints broke first [3].

---

## 1. Collision-resilient cages: mechanisms and numbers

### 1.1 Euler springs (Klaptocz et al. 2013, EPFL) [1][2]
- Mechanism: long pultruded carbon rods loaded along their axis until they buckle. After buckling the force stays nearly flat while the rod shortens, so a long stroke absorbs energy at a low, almost constant force. That is the best force profile for the least peak force per joule.
- Build: 8 tetrahedra round the platform, 3 rods each, 24 rods. Rod ends on rotating joints (laser-sintered ABS / nylon end pieces, nylon fishing line), so the rods see only axial load.
- Sizing: optimal rod length y = sqrt(8/3)·x for a platform radius x (12 cm radius gave 20 cm rods). Rod 2 mm diameter. One rod stores 1.5 J at compression ratio 0.34.
- Formulas: Pcr = π²EI/L²; force after buckling F = (EI/L²)(π² + k·c) with k = 8.09 for pultruded rod; energy U = (EI·c/L)(π² + ½k·c), where c = end shortening / L.
- Measured pultruded rod: E 113 GPa, strength 2992 MPa, density 1.47 g/cm³.
- Mass: 40 g protection on a 282 g robot (14 %).
- Results: 50 wall hits from hover, 4 damage events (2 soft props touching each other, 2 nylon strings). Foam of the same 40 g passed much more force at high drop heights. A bare stiff frame showed high force even from 10 cm. Higher first peak on base hits (4 rods buckling at once), then a flat plateau.
- Thesis lessons [2]: rods too short bend inward, too long bend outward; in both cases the hit is no longer along the rod and it stops working as a spring. Avoid pre-bent circular cages from straight rods (stored strain, fail at inflection points). Spread a hit over several springs. Put props inside the stiff inner frame, never where a spring can be pushed into them (the winged robot failed that way). On the AR.Drone hull, 6 N pushed the foam into the prop.
- For us: the Scout's 3 mm rods at 150 to 250 mm are in the Euler-spring range (128 N buckling at 200 mm pinned, 1.7 J each before 1.2 % strain, calc). They only work as springs if their ends can rotate; epoxied rigid sockets make them fixed-fixed (4x the buckling load) and dump the buckling moment into the node. The 6 x 4 tube is too stiff at cage lengths to buckle before a printed node fails.

### 1.2 Gimball, rotating cage (Briod et al. 2014, EPFL) [3]
- Spherical polyhedron cage, radius 17 cm, pultruded carbon rods with 3D-printed ABS connectors; carbon sandwich gimbal rings on ball bearings.
- Mass: 385 g total, cage 84 g (22 %), gimbal 56 g (15 %), inner frame 245 g.
- Survived many hits up to 3 m/s (about a 50 cm fall). Faster hits broke printed cage parts or gimbal joints: the printed connectors were the weak link, the same story as our nodes.
- Impact lasts about 50 ms; gimbal deformed by centimetres during hits.
- Lessons: make the gimbal and inner frame as stiff as possible and the protective frame softer; inner frame CG within 2.6 mm of the gimbal axes crossing.
- Field: 24 collisions in 6 forest runs, 470 m in about 5 min.

### 1.3 Dual-stiffness frame (Mintchev et al. 2017, EPFL) [4]
- Arms are a 0.3 mm fibreglass star held to the core by magnetic joints (N35 Ø3 spheres, N48 Ø2 x 2 cylinders). Stiff in flight (0.2° deflection at full thrust, 1 % efficiency loss); the joint lets go at 1.3 N design (0.4 N measured) and the frame folds on a hit. 3 mm PORON foam on case and arms.
- Mass 51 g, protection 4.66 g (9 %). About 50 collisions, no permanent damage; props bent twice.
- Drops 0.5 m and 1 m, 10 each, two orientations; the rigid-arm twin absorbed almost nothing (same acceleration on side and arm hits).
- Scaling note from the authors: magnet holding force scales badly with size, so larger drones should use snap-fit locks or elastic instability (buckling), and foam mass grows linearly with drone mass.
- For us: the "stiff until a threshold, then soft" idea maps to a snap or break-away node joint, not magnets, at our 0.8 to 3 kg.

### 1.4 Tensegrity shells (Zha et al. 2020, 2022, Berkeley HiPeR Lab) [5][6]
- Icosahedron tensegrity: 6 carbon rods (6 mm OD), braided fishing line / nylon strings, 12 nodes, 20 faces. Rods are not rigidly joined to each other.
- 2020: 252 g total, shell 50 g (20 %), survived 6.5 m/s.
- 2022 version: 300 g total, shell 95 g (32 %); wall hit at 7.8 m/s survived; 7 m drop (11.7 m/s) survived; 10.5 m drop (14.4 m/s) snapped a string. A 250 g commercial guarded quad broke from 3.25 m (8 m/s).
- Simulated 5 m/s wall hit: 34 MPa mean peak stress in the tensegrity vs 100 MPa in a prop guard.
- Lessons: strings fail first (cheap, replaceable); hits saturate the IMU; rods that carry the quad nodes take the most stress head-on.
- For us: the principle that survives is "members joined so they can rotate, tension elements as the fuse". Pure tensegrity conflicts with a geodesic tube cage and the box swap opening, so use the principle, not the layout.

### 1.5 RMF-Owl (De Petris et al. 2022, NTNU) [7]
- Rigid collision-tolerant frame of carbon-foam sandwich (10 mm, 0.75 mm carbon skins); 1.45 kg total, airframe 145 g (10 %); 38 x 38 x 24 cm; front and back open for the camera.
- Hydraulic press to failure: bottom part 285 N, lateral protection 520 N, older thinner frame 285 N upright and 128 N rolled 90°.
- For us: a 1.45 kg rigid-frame robot used in the DARPA SubT finals has parts that fail at 130 to 520 N. That is a sane target band for our printed node ratings, and it shows that orientation (rolled 90°) can halve strength.

### 1.6 Passive rotating shells (Salaan et al., Tohoku) [9]
- Spherical shell drone for bridge inspection, 950 mm shell, 2.3 kg, 500 g payload, shell kept under 1.1 m to pass between girders.
- Compared 2V geodesic, fullerene and fullerene with members removed: the switch from 2V geodesic to fullerene cut weight significantly with a small drag gain. Cutting the shell into hemispheres for contact work needed added trusses against deflection.
- For us: fewer, longer members (fullerene) save mass but its pentagon and hexagon cells are not triangles, so they need moment-stiff joints (bad for printed nodes, rule 1). Spark's "no small triangles, merge to one node" is the triangulated version of the same mass saving.

### 1.7 Rotorigami (Sareh et al. 2018, Imperial / Liverpool) [10]
- A passively rotating ring with a Miura-ori origami cushion (0.2 mm polypropylene) round a Crazyflie; ABS frame, steel bearing, aluminium shaft.
- Mass 53.0 g vs 48.5 g bare (+4.5 g, about 8.5 %).
- Peak force cut about 30 % at 90°, 38 % at 60°, 20 % at 30°; post-impact spin cut about 10x (814 to 57 deg/s at 30° on rough surface). Tested at 1.2 to 2 m/s.
- For us: a free-spinning outer ring is the cheapest way to stop a glancing hit spinning the drone, but it fights the fixed cage the box funnel needs. The cheaper half of the lesson: a smooth, low-friction outer surface (soft coating, rounded nodes) lets glancing hits slide instead of grab.

### 1.8 Flexible exoskeleton, CogniFly (de Azambuja et al. 2022) [11]
- Carbon fibre rods joined by 3D-printed flexible TPU 95A joints, rigid printed centre; 210 x 210 x 120 mm; frame 241 g, under 250 g total.
- Drops of 50, 100, 150 cm, up to 262 cm (about 7 m/s) with no damage. The rigid ABS twin had to be limited to 30 cm; its median peak acceleration at 30 cm was higher than CogniFly's at 150 cm (about 5x).
- Model: m 0.241 kg, k 7040 N/m, c 46 N·s/m.
- For us: this is the closest published build to ours (carbon rods plus printed joints) and the joints that made it survive were TPU 95A, i.e. moment release at the joint. It is the strongest evidence that our rigid PCTG nodes are the wrong place to be stiff.

### 1.9 FlexiQuad (Girardi, Maquignaz, Mintchev 2025, ETH) [12]
- Soft ring frame of FR-4 glass strips, 405 g. Frontal hits at 3, 4.5 and 5 m/s with no damage; 25.2 g at the control unit at 3 m/s. Impact lasts about 10x longer than with a rigid frame. Glancing hits at 5 m/s: peak load down up to 39x, destabilising torque down 15x vs a rigid 4 mm carbon frame.
- Uses 50 g as the electronics survival threshold (PCB and solder).
- The best frame stiffness rises with impact speed (a frame can be too soft for fast hits).

### 1.10 HoLoArm (2026 preprint) [13]
- 9 in class quad, 970 g, arms with TPU ligaments and a soft neck joint (PLA stiff parts, carbon/PLA prop guards).
- Survived collisions up to 7.6 m/s; drop tests 1, 1.5, 3 m gave about 30 % lower peak force than the rigid twin; the rigid frame broke on its first 3 m drop.

### 1.11 Flyability commercial practice and patents [14][15][16][17][18][19]
- Elios 1 had a cage that rotates independently of the drone (gimbal) [19]. Elios 2 and 3 use a carbon fibre cage "with soft coating, modular subcomponents" and "thermoplastic elastomer suspensions", plus reversing motors and active collision handling [17][18].
- Elios 2: inside a 400 mm sphere, under 1450 g, 5 in props, 3 m/s on flat and 1.5 m/s on sharp objects [18].
- Elios 3: 48 cm wide, 38 cm high, 1900 g base, 2350 g with lidar, MTOW 2500 g, 5 in props; at least 100 hits at < 2 m/s frontal and < 2.4 m/s any direction without damage, no structural damage below 3 m/s; full-speed hits in ATTI or SPORT "will kill the drone" [17].
- Cage patent (US 11,661,188, "Unmanned aerial vehicle and protective outer cage therefor"; assignee not named in the text I read, it appears in Flyability's patent listing) [14]:
  - Beams: unidirectional carbon core, optionally hollow or tapered thicker at mid-span against buckling.
  - Soft stress-distribution layer: thickness 3 to 30 % of core diameter (preferred 5 to 15 %), modulus under 10 to 20 % of the core (preferred 2 to 0.1 %); TPE, TPO, PU, toughened epoxy, rubber, EPP, PA, PP, silicone. Can cover only the outward-facing side. Claimed 95 % to over 300 % more strain energy to failure and over 50 % more specific strain energy than bare beams.
  - Modules (pentagons, squares, hexagons, with radial beams giving triangles) snap together at corner connectors; connectors designed to unplug at 70 to 90 % of the beam's rupture strain (or a frangible tie at the same threshold).
  - Suspension between cage and inner gimbal or frame: radial suspension beams of a softer material (100 to 400 MPa modulus, 80 to 200 % elongation) vs 2 to 4 GPa structural beams; or elastomer studs to an inner geodesic.
  - Targets: compression, compression/traction and shear compliances with Pf < Cf < 10 Pf and Pf < Sf < 10 Pf (preferred 2 to 5x); test force 50 to 90 % of beam buckling force; damping ratio > 0.3, preferably 0.4 to 0.6; for cages 100 to 500 mm diameter absorbing 1 to 10 J. Example: 200 mm radius cage, K = 50 N/mm.
- Outer-cage patent (US 11,708,160) [15]: ovoid cage with a large port ring for sensors; passive clutch between cage and inner frame slips at 1/4 to 1/2 of the maximum torque the propulsion can make; parts mounted outside the cage get flexibly mounted guard beams that can deform on a hit.
- Sensor patent (US 12,325,542, Flyability SA) [16]: elastically deformable outer cage; the sensor projects through a cage frame member on a passive spring-biased mount that lets it retract into the cage on a collision, plus a load-limited rigid coupling that holds it in place until a threshold force and then releases. This is exactly the L2-outside-the-cage problem.

### 1.12 Other data points [8][20]
- Survey of collision-tolerant aerial robots [8]: protection mass 9 to 36 % of total in published designs; Mulgaonkar mini rigid cage 25 g with 3 g frame, 4 m/s; compliant arm quad (Liu) 5.9 m/s; torsion-spring foldable arms 2.5 m/s. Rigid designs keep their control model after a hit; compliant ones absorb more but disturb IMU and camera.
- EPFL morphing cargo drone [20]: about 2 kg, cage 377 g (15 %), Dyneema string grid (0.3 mm) on PLA frames on a 1 mm carbon truss; prop tip to cage 35 mm; grid opening 8 x 8 mm (child fingertip 9 to 10 mm minus 1). Grid module failed at 297 N (frame cracked 3 times, glue failed 2 times).

---

## 2. Cage geometry

### 2.1 Pattern: triangulate and close it
- A convex polyhedral surface triangulated with vertices only at its natural corners or along its natural edges is infinitesimally rigid as a bar framework; any triangulated convex surface is at least second-order rigid [26]. Practical reading: a closed, convex, all-triangle cage is rigid with pinned joints. Members then carry tension or compression only.
- Maxwell: a pin-jointed frame needs b >= 3j - 6 members for rigidity; a closed triangulated sphere has exactly b = 3j - 6 (Euler's formula). Stretch-dominated frames (meeting Maxwell) scale stiffness and strength about linearly with relative density; bending-dominated ones scale with density squared (stiffness) and density to 1.5 (strength); at 10 % density the stretch frame is about 3x stronger [27].
- Consequences for us:
  - Any quad, pentagon or hexagon cell, or any missing member that leaves a non-triangle, turns its nodes into moment joints. Printed nodes are bad moment joints (rule 2). So: no open quads in the cage; the swap opening must be framed by a stiff ring (a closed loop of members) so the shell stays rigid round it.
  - With all-triangle cells, rod count follows from node count: b = 3j - 6, faces = 2j - 4. Scout at <= 62 rods: j <= 22, 40 faces (calc). This is a hard link between Spark's 62-rod cap and node count.
  - Non-convex dents (concave regions) lose the guarantee; keep the shell convex everywhere it can be (a disk/lens is fine).
- Fullerene (hex/pent) shells are lighter for the same envelope [9] but only because they rely on stiff joints; not for printed nodes.

### 2.2 Member slenderness
- 3 mm pultruded rod (E 130 to 134 GPa [42], strength about 1.8 to 2.3 GPa [42], 11 g/m calc): buckling load pinned 510 N at 100 mm, 227 N at 150, 128 N at 200, 82 N at 250, 57 N at 300 (calc). Mid-span deflection under 50 N at 200 mm: 16 mm pinned, 4 mm fixed (calc).
- 6 x 4 roll-wrapped tube (E about 70 GPa assumed, a [0/90] roll-wrap spec lists 90 GPa and 600 MPa compression [41]; 24 g/m calc): buckling load pinned 3.5 kN at 100 mm, 880 N at 200, 560 N at 250, 390 N at 300 (calc). Deflection under 100 N at 250 mm: 9 mm pinned, 2.3 mm fixed (calc).
- Break-even vs a printed strut: Spark's 33 mm rule (repo) stays; research adds the other end: for Euler-spring action the rod wants L/d of roughly 50 to 100 (3 mm rod at 150 to 300 mm); much shorter and it never buckles before the node fails.

### 2.3 How big cells can be
- Penetration of an obstacle of radius R into an opening of inradius r: h = R - sqrt(R² - r²); if R <= r it passes. Triangle of side s: r = s/(2·sqrt 3) = 0.289 s (calc).

| Triangle side s | inradius | Ø20 rail | Ø50 pipe | Ø80 | Ø120 | Ø200 |
|---|---|---|---|---|---|---|
| 60 mm | 17 | through | 7 mm in | 4 | 3 | 1.5 |
| 100 mm | 29 | through | through | 12 | 7 | 4 |
| 150 mm | 43 | through | through | through | 18.5 | 10 |
| 200 mm | 58 | through | through | through | 44 | 18 |
| 250 mm | 72 | through | through | through | through | 31 |

(calc; for a long pipe lying across two parallel members, use r = half the member spacing.)
- Reading: a frequency-2 cage with 150 to 250 mm cells stops walls, floors, ceilings, columns and big ducts, but rails, cables, conduit and branches reach straight through. That matches Elios 2's split rating (3 m/s flat, 1.5 m/s sharp) [18].
- Rule: put the props behind the cage by the penetration depth of the smallest obstacle you want to survive, plus member deflection, plus 5 mm. Spend extra members only where the prop disks face out (the prop-plane band and directly above the disks), not uniformly.
- Fingertip-safe needs openings of about 8 mm [20]; not a goal for these drones.

### 2.4 Prop clearance (radial and vertical)
- Published spacing: 35 mm prop tip to cage on a 2 kg drone [20]; 7 cm in Klaptocz's winged robot, 5 to 6 cm used in a 2 m drop [2]. Klaptocz's main lesson: props must sit inside the stiff frame where no protective element can be pushed into them [2].
- Radial (prop plane): >= member mid-span deflection under the design contact load + 5 mm. Examples (calc): a 3 mm rod, 200 mm span, 50 N, pinned ends needs about 21 mm; fixed ends about 9 mm. A 6 x 4 tube, 250 mm span, 100 N, pinned needs about 14 mm; fixed about 8 mm.
- Vertical (above / below the disk): >= penetration of the design obstacle through the cell above or below the disk (table 2.3) + deflection + 5 mm.
- Prop blade flex and wobble add a few mm; no source gave a number, treat 3 to 5 mm as E.

### 2.5 Thrust cost of guards and members
- Upstream (above the prop): large obstructions stop mattering at about 0.5 D [22]; a 60 x 60 cm plate 10 cm above a single 8 in prop cost about 6 %, and lift recovers to within 10 % beyond about one prop radius [21]. A thin string grid above cost only 0.6 % [20].
- Downstream (below the prop): far worse. Same grid below: 6.3 % [20]. A plate below a quad cost up to 96 % of lift [21].
- Occlusion right under the prop (Foldable Drone): thrust falls about linearly with the occluded sector, about 90 % of nominal left at a 45° sector, 25 % at 270°; overlap under 25 % gives under 5 % loss [23].
- Thin members: drag of one member across the full disk in the slipstream, Cd 1.2 (calc):
  - Overseer (3 kg, 10 in, v_hover about 7.7 m/s): one 6 mm tube = 0.9 % (in the disk plane) to 3.6 % (in the contracted far wake) of that prop's thrust.
  - Scout (0.8 kg, 5.1 in, v_hover about 7.8 m/s): one 3 mm rod = 0.9 to 3.5 %.
  - So two crossing members under each Overseer prop cost up to about 7 % hover power (E). Run members under the disks along the arm direction, or move them >= 0.5 D below.
- Ducts: a cambered shroud with tip gap 0.6 to 1.1 % of D gave up to 2.8x thrust of the open 5 in prop in hover; at 3.6 % the gain was gone [24]; NASA's 10 in ducted rotor lost duct thrust "dramatically" as tip gap grew from 1 % R [25]. A cage ring is not a duct; do not try to get duct benefit from a printed ring.

---

## 3. Landing and drop loads

### 3.1 What speeds to design for
- Normal autoland: ArduPilot final descent defaults to 0.5 m/s below 10 m [30].
- Hard landing: certified rotorcraft landing gear is drop-tested from 13 in (0.33 m), or not less than 8 in if that matches the worst probable sink speed [29]. 13 in is about 2.5 m/s (calc).
- Accident drop: 1 m (4.4 m/s, calc). Klaptocz drop-tested from 1 m and Mintchev from 0.5 and 1 m [1][4]; CogniFly survived 2.62 m [11].
- Small-UAS structure standard: ultimate load = limit load x 1.5; landing gear must take landing loads without structural damage, except parts designed to be frangible; energy-absorbing structure "should be used where practical" [28].
- Proposed for Duet (E): normal 0.5 to 1 m/s with no part loaded above 50 % of its rating; hard landing 2.5 m/s with no damage; 1 m drop with damage only to TPU feet or one printed foot node.

### 3.2 Stroke and peak force
- Energy: KE = ½mv². Overseer 3 kg: 1.5 J at 1 m/s, 6 J at 2 m/s, 9.4 J at 2.5 m/s, 29 J from 1 m. Scout 0.8 kg: 0.4, 1.6, 2.5, 7.9 J (calc).
- Peak deceleration for a stroke s (calc): linear spring a_peak = v²/s; a constant-force crusher with crush efficiency 0.66 [39], a_peak = v²/(2·s·0.66).

| v | 5 mm | 10 mm | 20 mm | 30 mm | 50 mm |
|---|---|---|---|---|---|
| 1.0 m/s (crusher) | 15 g | 8 g | 4 g | 3 g | 2 g |
| 2.0 m/s | 62 g | 31 g | 15 g | 10 g | 6 g |
| 2.5 m/s | 97 g | 48 g | 24 g | 16 g | 10 g |
| 4.4 m/s (1 m) | 303 g | 152 g | 76 g | 51 g | 30 g |

- A hard PCTG foot gives maybe 1 to 3 mm of local give, so a 2 m/s landing on one foot is a 60 to 150 g event: for 3 kg that is 1.8 to 4.4 kN into one node. That explains "snaps everywhere" without any defect in the prints.
- With 20 mm of TPU stroke, Overseer at 2.5 m/s on one foot: about 24 g, 3 x 9.81 x 24 = about 700 N; x 1.5 = 1050 N design for the foot node in compression (calc). On four feet at once, about 260 N each.
- Scout with 15 mm of stroke at 2.5 m/s: about 32 g, 250 N on one foot (calc).
- The Pitt IARC team's printed flexible cantilever legs could not absorb a 2 m drop without becoming too heavy; they recommended a spring/damper or a lower design drop (0.5 m) [31]. Cantilever bending legs are a poor absorber per gram; a crushing TPU cell or a buckling rod is better.

### 3.3 TPU 95A as the absorber
- Bambu TPU 95A: 29.6 MPa tensile in plane, 23.2 MPa in Z; elongation > 700 % in plane, > 500 % Z; impact 125 (XY) and 89 (Z) kJ/m²; do not anneal [33].
- Printed TPU 95A hexagonal honeycomb (0.5 mm walls): specific energy about 0.91 J/g, energy-absorbing stress about 1.5 MPa, crush load efficiency about 66 %, no visible damage and full recovery after 3 compressions; circular cells cracked at thin spots [39]. Quasi-static data only.
- Sizing (calc): Overseer at 2 m/s, 6 J, about 7 g of TPU honeycomb in total; at 2.5 m/s about 10 g. At 1.5 MPa a 300 N foot load needs about 200 mm² of cell area (Ø16) and about 8 to 10 mm of height per 1.5 J. Scout at 2.5 m/s: about 3 g total.
- TPU bumpers on exposed cage nodes (the outermost corners of the disk) are the cheapest way to give the stiff Overseer cage the stroke it lacks.

---

## 4. Why printed nodes crack, and how to stop it

### 4.1 Material facts
- Bambu PETG HF (closest Bambu data to PCTG): tensile 34 (XY) vs 23 (Z) MPa; bending 64 vs 48 MPa; modulus 2050 vs 1810 MPa; impact 31.5 (XY) vs 10.6 (Z) kJ/m², notched XY 6.2 kJ/m²; elongation 8.6 vs 5.1 % [32].
- PETG study: Z tensile 15.3 MPa vs 31.3 XY untreated (49 %); after a 15 min heat treatment 37.4 vs 44.2 (85 %); Z compression 70.9 MPa untreated, 101.9 treated. Untreated vertical specimens failed cleanly along layers [34].
- PCTG vendor sheets disagree: 3D-Fuel Pro PCTG lists Izod 860 J/m and claims 15 to 35x the impact toughness of PETG, Tg 84 °C [35]; Push Plastic PCTG lists Izod (D256) 66.8 J/m and 32 MPa [36]. Treat PCTG as "tougher than PETG, amount unknown"; the Z numbers will be lower than these flat-printed values.
- Printed ABS is nearly notch-insensitive under slow loading (critical distance about 4 mm) and nominal stress works for design [37]; but under impact, the notched value is about 5x lower than unnotched (PETG HF, 6.2 vs 31.5) [32]. Crash design must treat corners as notches.
- Epoxy to printed plastic: bonds fail at the interface or cohesively; abrade (320 grit) and clean (acetone) before bonding; 0.2 mm bond line; joggle or wavy overlaps raised lap joint strength 55 to 66 % in printed ABS [44]. CFRP-aluminium tube joints: strength rises with overlap up to a limit (about 47 mm there) then stops; bond-line thickness 0.1 to 0.4 mm barely matters; failure starts at the loaded end of the overlap [38].

### 4.2 The mechanism in our nodes
1. A cage member is a cantilever out of its socket when the hit is off-axis (most real hits). The socket must react the member's bending moment with a couple: high bearing pressure at the socket mouth and at the socket floor, opposite sides.
2. The member is much stronger than the socket: 6 x 4 tube about 10 N·m, 3 mm rod 4.8 N·m at failure (calc). A boss with 3 mm wall round the bore holds only 3.8 N·m (6.2 bore) or 1.7 N·m (3.2 bore) when the bending opens the layers (calc). So the node breaks first, every time the member is loaded near its own capacity.
3. Where the bending opens layers depends on the socket's angle to the build plate. A node with sockets in many directions always has some socket whose bending tension crosses layers at 23 MPa and 10.6 kJ/m² impact [32]. That is the "crack in the node body between sockets".
4. Between two sockets the remaining material is a thin web with re-entrant corners: a notch under impact (6.2 kJ/m² notched [32]). One crack there separates two sockets: "broke in three".
5. A rigid foot has almost no stroke, so peak force is 60 to 150 g on a 2 m/s one-foot landing (section 3.2): far above anything a printed foot node survives.

### 4.3 Node rules (with numbers)
- Moment budget first. For every socket, compare the member's ultimate moment (3 mm rod 4.8 N·m, 6 x 4 tube about 10 N·m) with the socket's two limits:
  - boss bending: M = σ·Z, Z = π(D⁴ - d⁴)/(32 D), σ = 23 MPa (Z) or 34 MPa (XY) [32]. Wall 3 / 4 / 5 / 6 mm round a 6.2 bore: 3.8 / 6.2 / 9.4 / 13.4 N·m in Z; round a 3.2 bore: 1.7 / 3.2 / 5.2 / 7.9 N·m (calc).
  - lip bearing: M ≈ p·d·L²/6 at p = 15 MPa (E, below the 23 MPa Z tensile): 3 mm rod 1.1 N·m at L 12, 3.0 at L 20; 6 mm tube 4.9 N·m at L 18, 9.4 at L 25, 13.5 at L 30 (calc).
  - If both limits beat the member: the member breaks first (fine for a 3 mm rod, cheap). If not: release the moment (next point) or accept the node as the fuse and make it replaceable.
- Moment release options, any one per socket:
  1. TPU joint or TPU sleeve at the socket mouth (CogniFly, rule 3) [11]. Conflicts with the current repo rule "TPU only for feet, skids and strips" (Spark 27 Oct); decision for Spark.
  2. Rod end epoxied into a small PCTG ball or barrel that sits in a spherical or slotted seat in the node (a pin joint), held by a snap: rotates a few degrees, releases at a set force (Flyability 70 to 90 % rule [14]).
  3. A printed PCTG flexure neck between socket and node (repo allows flexures under 2 mm): bends before the node body cracks. Fatigue untested, E.
- Socket geometry: depth >= 20 mm for 3 mm rods where a rod can be bent hard (>= 12 mm where moment is released); >= 25 mm for 6 x 4 tubes (>= 15 mm released) (calc). Socket floor solid so the member end bears on plastic. Mouth chamfer or bell (0.5 to 1 mm, E) so the rod bends over a radius, not an edge.
- Boss wall: >= 4 mm round the 6.2 bore and >= 3 mm round the 3.2 bore on every impact-facing or foot node; repo minimum (boss wall >= 3) stays for the rest (calc).
- Node body: all member axes meet at one point; bores never touch (ligament >= 3 mm, E); where bores crowd, merge them into one solid hub (sphere or lens) rather than a cluster of bosses with webs; fillet every boss-to-hub corner >= 2 mm (E, rule 23).
- Print: largest load case (landing on a foot, the main hit direction for a side node) must load the layers in compression or in plane, never peel them; foot nodes print with the ground contact face down so landing compresses across layers (70.9 MPa Z compression vs 15.3 MPa Z tension [34]); sockets that see the most bending lie in the XY plane; 100 % solid round sockets.
- Material: PCTG over PETG for toughness [35][36]. Heat treatment raised PETG Z strength from 49 % to 85 % of XY [34]; worth a coupon test on PCTG (dimension change is the risk).
- Coating: heat-shrink over rods near nodes and on outer members gives the soft layer of rule 11 and stops pultruded rods splitting [14][40].

### 4.4 The motor-arm failure
- A printed arm snapped at the motor mount: the same moment problem, plus prop strike torque. Make arms carbon (6 x 4 tube) with the motor on a printed clamp loaded in compression and in plane; never a printed cantilever arm. The cage, not the arm, must touch first (Klaptocz's lesson: props inside the stiff frame) [2]. Compliant arms (HoLoArm, TPU ligaments) cut peak drop force about 30 % and survived what broke the rigid arm [13], but a soft motor arm hurts control stiffness; keep the arm stiff and protect it.

---

## 5. Commercial caged drones and guards
- Flyability Elios 3: carbon fibre-Kevlar composites, magnesium, aluminium, thermoplastics; carbon cage with soft coating, modular subcomponents, thermoplastic elastomer suspensions; bottom opening for battery, front opening for payload; Ouster OS0 lidar payload; 1.9 to 2.35 kg, 48 x 38 cm, 5 in props; collision ratings in rule 8 [17]. Sensor retract and load-limited coupling patent [16].
- Flyability Elios 2: inside a 400 mm sphere, under 1450 g, 5 in props, 10 min; carbon cage with soft coating, modular parts, elastomer suspensions; payload has a load-limiting mechanism against frontal shocks; 3 m/s flat, 1.5 m/s sharp [18].
- Flyability Elios 1: rotating cage independent of the drone [19]; replaced by a fixed cage in Elios 2.
- Liberaware IBIS2: 243 g, about 20 cm, protected props for tight indoor spaces; no structural data published (opened, little detail).
- Voliro T: 3.7 kg without batteries, MTOW 6 kg, 118 x 109 x 34 cm, bumpers mentioned only in a dimension note (opened, no guard data).
- DJI Avata, cinewhoops, Skydio: I could not open a primary page with guard mass or member sizes (the DJI store redirected). Known only qualitatively: Avata and cinewhoops use integrated ducts at small tip gaps; Skydio uses no cage. Not used for numbers.
- Generic prop guards: a ring at the prop plane does nothing for hits from above or below and lets objects in between the rings [L1] (Parallax, opened, no numbers).
- Cheap add-on cages: a Mavic 2 cage reportedly halves flight time (30 to 15 min) and the drone inside was never designed for repeated hits (vendor article, not neutral) [C1].

---

## 6. What this means for each drone (summary of implications)

### Scout (0.6 to 0.85 kg, 5.1 in, about 330 x 330 x 100)
- Design hit: 3 m/s any direction, 3.6 J at 0.8 kg. Target cage <= 15 % (about 110 to 120 g) (E).
- All-triangle shell, <= 62 rods means <= 22 nodes (calc). Long rods (150 to 250 mm) as Euler springs only if their ends can rotate; 2 to 3 rods buckling together give 3.4 to 5 J (calc), enough for the design hit.
- Peak contact force then caps near the pinned buckling load times rods sharing: about 250 to 400 N (calc); size every node for that x 1.5.
- Prop clearance to the nearest rod: radial >= about 20 mm if pinned rods, about 10 mm if fixed (calc); above and below the disks: penetration of the smallest obstacle through the cell (table 2.3) + deflection + 5 mm.
- Feet: >= 15 mm TPU stroke; 2.5 to 4 g of TPU honeycomb in total covers 2.5 to 3 m/s.

### Overseer (2.2 to 3.0 kg, 10 in, about 650 x 650 x 210)
- Design hit: 2 m/s, 6 J at 3 kg (Elios 3 class) [17]. Target cage <= 15 % (330 to 450 g) (E).
- 6 x 4 tubes will not act as springs at 200 to 300 mm (390 to 880 N buckling, calc). Energy goes into TPU bumpers on the outermost nodes (>= 15 to 20 mm crush) and TPU feet (>= 20 mm).
- Node moment: 6 x 4 tube about 10 N·m vs 3.8 N·m for the current 3 mm boss in Z; impact and foot nodes need 5 mm walls (9.4 N·m Z) and 25 mm sockets, or a moment-released joint (calc).
- Foot node design load: about 1050 N in compression (one foot, 2.5 m/s, 20 mm stroke, x 1.5) (calc).
- L2 at the nose (230 g [43]): spring-back or break-away mount with a tether, release threshold above flight loads and below the mount's own failure load (Flyability practice [16]).
- Members under the four 10 in disks: each costs about 1 to 3.5 % of that prop's thrust; keep them along the arms or >= 125 mm below the disks (calc, [22]).

---

## 7. Open questions and conflicts to settle
- Repo rule "PETG rigid, cage nodes included; TPU only for feet, skids and strips" vs the strongest research result (moment release at joints: Klaptocz rotating joints, CogniFly TPU 95A joints, Flyability elastomer suspensions and break-away connectors). Options inside the current rule: PCTG ball-and-seat pin joints, PCTG flexure necks, much thicker bosses. Spark's call.
- PCTG Z-direction and impact data are not published by the vendors I found; one coupon set (socket boss bent to failure, printed in the two orientations, with and without heat treatment) would replace the PETG HF stand-in values used here.
- No source gave Elios cage cell size, member diameter or cage mass; the commercial numbers above are ratings, not construction details.

---

## 8. Calculation inputs (for reruns)
- 3 mm pultruded rod: E 130 GPa (TAP lists 134 to 138 [42]; Klaptocz measured 113 [1]), strength 1800 MPa used for bending, density 1.55 g/cm³, strain limit 1.2 % for spring sizing (failure about 1.7 to 2.6 % [1][42]). I = 3.98 mm⁴, EI = 0.517 N·m², M_ult = 4.8 N·m.
- 6 x 4 roll-wrapped tube: E 70 GPa (E; one [0/90] roll-wrap spec lists 90 GPa [41]), strength 600 MPa (compression of that spec [41]), strain limit 0.8 %. I = 51.05 mm⁴, EI = 3.57 N·m², M_ult = 10.2 N·m. Real 6 x 4 tubes vary by layup: measure one.
- Euler spring: k = 8.09, c from ε = π·d·sqrt(c)/L (sinusoidal buckled shape), U = (EI·c/L)(π² + ½k·c) [1].
- Boss bending: σ·π(D⁴ - d⁴)/(32 D), σ = 23 MPa Z / 34 MPa XY [32]. Socket lip: M = p·d·L²/6, p = 15 MPa (E).
- Landing: a = v²/s (linear), v²/(2·s·η) with η = 0.66 [39].
- Slipstream drag: q = ½ρ(f·v_h)², f = 1 to 2, Cd 1.2, member spanning the full disk; v_h = sqrt(T/(2ρA)).
- Script: scratchpad calc.py (not kept in the repo); every number marked (calc) comes from these formulas.

---

## Sources
1. Klaptocz, Briod, Daler, Zufferey, Floreano, "Euler Spring Collision Protection for Flying Robots", IROS 2013. https://infoscience.epfl.ch/record/187769/files/cage-IROS.pdf?version=1
2. EPFL thesis TH5438 (Klaptocz), collision protection for flying robots. https://infoscience.epfl.ch/record/180234/files/EPFL_TH5438.pdf?version=3 (read the first 100k characters)
3. Briod, Kornatowski, Zufferey, Floreano, "A Collision-resilient Flying Robot" (Gimball), J. Field Robotics 2014. https://infoscience.epfl.ch/record/190790/files/collision_resilient_flying_robots_LIS2014.pdf
4. Mintchev, de Rivaz, Floreano, "Insect-Inspired Mechanical Resilience for Multicopters", RA-L 2017. https://infoscience.epfl.ch/record/225943/files/Insect_inspired_resilinet_multicopters.pdf?version=1
5. Zha, Wu, Mueller et al., "A collision-resilient aerial vehicle with icosahedron tensegrity structure", 2020. https://ar5iv.labs.arxiv.org/html/2003.03417
6. Zha et al., "Design and control of a collision-resilient aerial vehicle with an icosahedron tensegrity structure", 2022. https://arxiv.org/pdf/2211.12045
7. De Petris et al., "RMF-Owl: A Collision-Tolerant Flying Robot for Autonomous Subterranean Exploration", 2022. https://ar5iv.labs.arxiv.org/html/2202.11055
8. "Collision-tolerant Aerial Robots: A Survey", 2022. https://arxiv.org/pdf/2212.03196
9. Salaan, Tohoku University dissertation, passive rotating spherical shell UAV for bridge inspection (core.ac.uk copy). https://core.ac.uk/download/236171996.pdf
10. Sareh, Chermprayong, Emmanuelli, Nadeem, Kovac, "Rotorigami: A rotary origami protective system for robotic rotorcraft", Science Robotics 2018 (core.ac.uk copy). https://core.ac.uk/download/189839052.pdf
11. de Azambuja et al., "When Being Soft Makes You Tough: A Collision-Resilient Quadcopter Inspired by Arthropods' Exoskeletons" (A Flexible Exoskeleton for Collision Resilience). https://ar5iv.arxiv.org/html/2107.11090
12. Girardi, Maquignaz, Mintchev, "Bioinspired Soft Quadrotors Jointly Unlock Agility, Squeezability, and Collision Resilience" (FlexiQuad), 2025 preprint. https://arxiv.org/pdf/2511.05426v1
13. "HoLoArm: Deformable Arms for Collision-Tolerant Quadrotor Flight", 2026 preprint. https://arxiv.org/pdf/2605.25790
14. US 11,661,188, "Unmanned aerial vehicle and protective outer cage therefor" (assignee not in the text read; listed among Flyability patents). https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11661188
15. US 11,708,160, "Unmanned aerial vehicle with protective outer cage". https://patents.google.com/patent/US11708160 (read the first 100k characters)
16. US 12,325,542 B2, "UAV with protective outer cage", Flyability SA (gazette entry, claim 1 only). https://patentsgazette.uspto.gov/week23/OG/html/1535-2/US12325542-20250610.html
17. Flyability Elios 3 technical specifications (reseller copy, May 2022). https://nexxis.com/wp-content/uploads/sites/3/2022/06/20220519_E3_Tech_Spec_web_version.pdf
18. MFE Rentals, Elios 2 specification sheet. https://mfe-is.com/wp-content/uploads/2024/09/MFE-Rentals-Elios-2.pdf
19. Dronelife, "Have a Ball: Flyability Elios industrial inspection drone", 2017. https://dronelife.com/2017/06/27/have-a-ball-flyability-elios-industrial-inspection-drone/
20. Kornatowski, Feroskhan, Stewart, Floreano, "A Morphing Cargo Drone for Safe Flight in Proximity of Humans", RA-L 2020. https://infoscience.epfl.ch/record/277795/files/A%20morphing%20cargo%20drone_paper.pdf?version=1
21. Kornatowski, Bhaskaran, Heitz, Mintchev, Floreano, "Downside Up: Rethinking Parcel Position for Aerial Delivery", RA-L 2020. https://infoscience.epfl.ch/record/277796/files/Downside%20Up_RA_L_PMKornatowski_paper.pdf?version=1
22. Caltech, "Experimental Model of Effects of Large Upstream Obstructions on Drone Scale Propellers" (abstract page only). https://authors.library.caltech.edu/records/zqdwv-3c566
23. "Geometry-aware Compensation Scheme for Morphing Drones" (Foldable Drone occlusion tests), 2020. https://arxiv.org/pdf/2003.03929
24. University of Glasgow, propeller shroud study (NACA 7312 shroud, tip clearance). https://eprints.gla.ac.uk/227960/2/227960.pdf
25. Martin and Tung, ducted fan tip-gap study, NASA Ames rotorcraft, 2004. https://rotorcraft.arc.nasa.gov/Publications/files/Martin_2004.pdf
26. Connelly, rigidity of triangulated convex surfaces (Cornell). https://pi.math.cornell.edu/~connelly/triangulated.pdf
27. Deshpande, Fleck, Ashby, "Effective properties of the octet-truss lattice material", 2001 (DTIC copy). https://apps.dtic.mil/sti/pdfs/ADA411734.pdf
28. ASTM F3298-19, design of light UAS (preview sample). https://cdn.standards.iteh.ai/samples/102606/1efc8a6cc1c646a5bd9ad4d8e58eb106/ASTM-F3298-19.pdf
29. 14 CFR 27.725, limit drop test (rotorcraft). https://www.law.cornell.edu/cfr/text/14/27.725
30. ArduPilot Copter, Land mode. https://ardupilot.org/copter/docs/land-mode.html
31. Pitt RAS, IARC7 landing gear design update, 2016. https://pitt-ras.github.io/projects/iarc/2016/11/27/update-11-27-iarc-landing-gear.html
32. Bambu Lab PETG HF technical data sheet V1.0 (retailer copy). https://botland.com.pl/img/art/inne/25540_karta_produktu.pdf
33. Bambu Lab TPU 95A technical data sheet. https://cdn.shopify.com/s/files/1/0645/5876/0155/files/Bambu_TPU_95A_Technical_Data_Sheet.pdf
34. PETG FDM anisotropy and heat treatment study (PMC7918060). https://pmc.ncbi.nlm.nih.gov/articles/PMC7918060
35. 3D-Fuel Pro PCTG TDS (Wevolver). https://www.wevolver.com/specs/3d-fuel-pro-pctg-tds
36. Push Plastic PCTG TDS. https://cdn.shopify.com/s/files/1/0260/7421/files/Push_Plastic_PCTG_TDS.pdf
37. Notch sensitivity of FFF-printed ABS, Theory of Critical Distances (White Rose eprint). https://eprints.whiterose.ac.uk/160440/1/ADDMA_2019_2196_Accepted%20Manuscript.pdf
38. Lavalette, Bergsma, Zarouchas, Benedictus, CFRP-aluminium tubular adhesive joints, Composite Structures 2020 (TU Delft). https://repository.tudelft.nl/file/File_5924eb9e-9b2f-4678-ae94-a14a2ca5542e?preview=1
39. Bustihan et al., "Reusable 3D-Printed Thermoplastic Polyurethane Honeycombs for Mechanical Energy Absorption", Polymers 2025. https://pmc.ncbi.nlm.nih.gov/articles/PMC12656569/
40. Easy Composites, "Carbon fibre tubes explained" (pultruded vs roll-wrapped tests). https://www.easycomposites.co.uk/learning/carbon-fibre-tubes-explained
41. Easy Composites, 50 mm roll-wrapped carbon tube specification ([0/90] T700 layup properties). https://www.easycomposites.co.uk/50-3mm-roll-wrapped-carbon-fibre-tube
42. TAP Plastics, pultruded carbon rods and tubes data. https://www.tapplastics.com/image/pdf/Pultruded_Carbon_Rods__Tubes.pdf
43. Unitree L2 product page. https://www.unitree.com/L2
44. Adhesively bonded 3D-printed ABS lap joints (single, joggle, wavy), J. Braz. Soc. Mech. Sci. Eng. 2024. https://link.springer.com/article/10.1007/s40430-024-04995-8

Opened but little or no usable data: Voliro T spec sheet https://cdn.voliro.com/wp-content/uploads/2025/06/Voliro-T-Spec-sheet-v3.2.pdf ; IBIS2 article https://japan.co.jp/e/reports/liberaware-ibis2-small-inspection-drone-japan-2026.html ; Robots guide Elios https://robotsguide.com/robots/elios ; [L1] Parallax prop guard lesson https://learn.parallax.com/courses/elev-8-v3-prop-guard-kit/lessons/what-propeller-guards-cannot-do ; [C1] Coptrz "Cage Match" (vendor) https://coptrz.com/blog/cage-match-the-cheap-fix-vs-elios-2/ ; ERAU FDM stress concentration poster https://commons.erau.edu/pr-discovery-day/2024/presentations/50 ; Hsiao and Chirarattananon ceiling effect https://arxiv.org/pdf/1905.04632 (no guard data).

Could not open: carbon tube bonding gap study PMC8071265 (browser check page) https://pmc.ncbi.nlm.nih.gov/articles/PMC8071265 ; Elios 3 manual on manualshive (access denied); DJI Avata propeller guard store page (redirected to store home); PX4 land mode pages (no default value shown).
