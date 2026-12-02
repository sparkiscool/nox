# Cage structure: lightest protective cage, least thrust blocked

Tags: [spec] maker's published figure, [meas] measured in a paper or test, [calc] computed here from sourced or given numbers, [est] estimate or judgement. Only pages opened are cited. Numbers marked "given" come from the owner's brief. Gaps are stated, not filled.

## Design rules

1. Set a mass budget for the whole cage: proven caged builds sit at 14 % (Euler-spring cage, 40 g of 282 g [meas], S8), 14.5 % (origami cage, 150 g of 1034 g [meas], S9), 22 % (Gimball hull, 84 g of 385 g [meas], S7). Scout is 29 % [calc], Overseer 44 % [calc]. Target 20 % Scout (about 145 g) and 25 % Overseer (about 675 g) [est].
2. Count nodes first, not tubes. A flat f2 shell has about 42 nodes [calc]; at 23 g each the Overseer nodes alone are about 970 g, about 80 % of its 1.2 kg cage [calc, node count assumed]. Cut node mass (hollow, thinner sockets, fewer nodes) before thinning tubes.
3. Use fewer, larger cells. Members and nodes scale with f squared (f1 30 edges 12 nodes, f2 120 and 42, f3 270 and 92 for a full icosphere [calc]). Stay at f1 to f2 on the shell and let a member run long, not add nodes.
4. One tube across a prop disc is about 3.2 % of disc area on Scout (3.175 mm x 127 mm) and 3.3 % on Overseer (6.5 mm x 254 mm) [calc]. Count tubes crossing each disc in top view; the given 4 % and 8 % losses equal roughly one and two diametral tubes in the wash [est].
5. Keep every member out of the column 0.5 D above each disc: upstream obstruction effect is "negligible at roughly one-half of a propeller diameter" [meas], S14. Rods above the disc at 0.5 D or more cost little in the inflow [est].
6. Below the disc a member sees higher dynamic pressure: about 0.25 DL at the disc, about 1.0 DL in the fully developed wake (DL = disc loading) [calc, actuator disc]. A round tube at Cd about 1.2 loses about 0.3 % of thrust per 1 % disc area at the disc and about 1.2 % per 1 % in the far wake [calc, Cd assumed]. Put the bottom members out of the disc footprint first, top second.
7. Hide members behind the hub: the rotor in S17 has a root cutout of 0.33 R [spec], so a rod over or under the motor hub (radius up to about 0.33 R) blocks a nearly dead part of the disc [est].
8. Solid occlusion near the disc is costly: about 0.8 to 1.0 % thrust per 1 % disc area covered (45 degree sector 10 % loss, 270 degree sector 75 % loss, 5 in prop) [calc from meas], S16. Never use plates or webbing over a disc; tubes only.
9. Blunt bodies up to D/3 across in the wash cost little in efficiency; half-diameter bodies cost at high slip [meas, 1924 test], S15. Nodes and domes should be small and sit between discs or beyond the tip circle.
10. Do not add a decoupling gimbal: Gimball's gimbal weighs 56 g, 14.5 % of take-off mass on top of its 84 g hull [meas], S7. A fixed cage with elastic suspensions is what Elios 2 and 3 use, S4.
11. Absorb energy in a few elastic members, not in the whole cage: one 1 mm radius carbon Euler rod takes 1.5 J at 0.34 compression [meas], S8. Impact energy is 1.4 J for Scout at 2 m/s and 1.35 J for Overseer at 1 m/s [calc]. Size domes and spring rods to that.
12. Ducts and tip rings only pay with a tip gap near 1 % R: a 10 in ducted rotor at 1 % R gap carried 38 % of total thrust on the duct, and a wider gap lowered figure of merit [meas], S17. A loose guard ring with a big gap only adds drag and mass [est].

## 1. How proven caged drones build the cage

Elios 3 (Flyability). Cage mass is not published in any page opened (spec sheet, knowledge-base spec, patent, blogs). Published: base 1900 g +-10 g with battery, payload and cage; 2350 g with LiDAR; max take-off 2500 g; 48 cm wide, 38 cm high; four 5 in props; battery 620 g; flight time over 12.5 min base [spec] (S1, S2). Cage is carbon fibre with a soft coating, modular subcomponents, thermoplastic elastomer suspensions, a bottom opening for the battery and a front opening for payload [spec]. Rated: 100 or more frontal collisions below 2 m/s, all-direction below 2.4 m/s [spec] (S2). Fixed cage, collision-resilient flight control, flat-wall hits to 3 m/s [spec] (S4). Not found in opened pages: member count, tube size, node design, geodesic frequency, cage mass, how it was lightened from Elios 2. The Elios 3 cage is a fixed shell with elastic mounts, so there is no decoupled gimbal to weigh. Flyability states Elios 1 had a cage "decoupled on three axes" with a gimbal and modular interchangeable pentagons; Elios 2 and 3 are fixed [spec] (S4). Elios 1 was 0.75 kg, 40 cm class, about 10 min [spec] (S6). The patent describes a beam cage on a gimbal with a clutch that slips at 1/4 to 1/2 of motor torque, and beams that can be mounted flexibly to deform on impact; no beam count or geodesic claim (S5).

| Drone | Cage g | Take-off g | Share | Members and section | Protects by | Src |
|---|---|---|---|---|---|---|
| Elios 3 | n/p | 1900 base | n/p | n/p; carbon, soft coat | fixed cage, TPE suspensions | S1 S2 |
| Gimball (EPFL) | 84 (+56 gimbal) | 385 | 22 % (36 % with gimbal) | carbon beams, polyhedron r 17 cm, count not stated | gimbal decouples cage | S7 |
| Euler-spring (EPFL) | 40 | 282 | 14 % | 24 rods, 1 mm radius carbon, 8 tetrahedra | rods buckle elastically, 1.5 J each | S8 |
| Origami cage (EPFL) | 150 | 1034 | 14.5 % | 16 segments, 1.5 mm carbon tubes 0.5 mm wall | rigid to 1.2 kg load, folds 92 % | S9 |
| Tensegrity (icosahedron) | 95 | 300 | 32 % | 6 carbon rods 6 mm OD + nylon strings | tension and compression, 7.8 m/s wall hit survived | S10 |
| ASIO (Flybotix) | n/p | 1000 | n/p | n/p | cage, spare cage sold | S12 |
| Dronut X1 | n/p | 425 | n/p | composite duct body | ducted body | S13 |
| Scout (given) | 210 | 720 | 29 % | 68 members 3.175 x 1.83 mm | cage plus 56 g TPU domes | brief |
| Overseer (given) | 1200 | 2700 | 44 % | 6 to 7 mm tubes | cage plus domes | brief |

Not documented from opened pages: Voliro, Skygauge, DJI Avata or FPV guards, rotating-cage and ETH cages with masses. The survey (S11) gives only: Gimball frame 84 g of 385 g and gimbal 56 g; dual-stiffness frame 9 %; origami quadrotor 14.9 g of 51.2 g (29 %); and says cages cost weight, flight time and drag, with no thrust-loss figure.

Read across: the lightest builds (14 %) use thin tubes or rods with few joints and let members flex elastically. Our two cages are 2 to 3 times that share.

## 2. Shape: what gives protection per gram on a flat, wide drone

No opened source ranks layouts by protection per gram; the column below is [est] from member counts and load-path logic, not a measured result.

| Layout | Members, nodes | Protection per gram [est] | Notes |
|---|---|---|---|
| Icosahedral f1 (full sphere) | 30 edges, 12 nodes [calc] | Low coverage, long members buckle first | Too big to wrap a flat drone |
| Icosahedral f2 | 120, 42 [calc] | Good: triangulated, 6 mm tube at 100 mm cell | Scout and Overseer are near this |
| Icosahedral f3 | 270, 92 [calc] | Short members are strong but nodes dominate mass | Worse per gram on small cages |
| Two rings and spokes | about 3 per prop plus rings | Protects the tips well, weak top and bottom | Fewest members over discs |
| Box truss | 12 edges plus diagonals | Heavy for the volume, flat faces | Many members cross discs |
| Disk with top and bottom rings | 2 rings plus verticals and diagonals | Best fit to flat drones | Verticals sit between discs |
| Bumper ring only | 1 ring plus few struts | Lightest; side hits only | Fails top and bottom hits |
| Tensegrity | 6 rods plus strings | 7.8 m/s survived at 300 g [meas] (S10) | 32 % share; hard to wrap props |

Scaling [calc]: edges 30 f^2, nodes 10 f^2 + 2, faces 20 f^2 (full icosphere). Nodes are about 0.35 per member. Scout tube mass: wall (3.175 mm OD, 1.83 mm bore) gives 5.3 mm2, about 8 g/m at 1.55 g/cc; at 80 mm average a tube is about 0.65 g, so 68 tubes weigh about 45 g [calc, density assumed]. Given cage 210 g, nodes 100 g and domes 56 g, tubes are about 54 g, about 26 % of the cage, nodes 48 %, domes 27 %. Nodes outweigh tubes, as expected. Overseer: nodes dominate even more (see rule 2).

Recommendation [est]: a disk shell with top and bottom rings of f1 to f2 cells, vertical members placed between props, a few elastic domes or spring members at outer nodes. This matches the "disk with rings" row.

## 3. Thrust lost to structure in the wash

Measured or modelled data found is thin; no source gives members above against below as a function of distance for round tubes.

| Position | Distance / D | Blocked area | Thrust loss | Src |
|---|---|---|---|---|
| Above, solid sector | near disc | 12.5 % (45 deg) | about 10 % [meas] | S16 |
| Above, solid sector | near disc | 75 % (270 deg) | about 75 % [meas] | S16 |
| Above, overlap below 25 % | near disc | under 25 % | under 5 % [assumed in paper] | S16 |
| Above, large obstruction | 0.5 and more | any | negligible [meas, abstract] | S14 |
| Above, blunt body D/3 | 0.08 to 0.33 | about 11 % | small efficiency loss [meas] | S15 |
| Above, half-D body | 0.08 to 0.33 | 25 % | efficiency loss at high slip [meas] | S15 |
| Below, cross-arm in wake | n/p | n/p | 1.65 % of thrust (CFD download) [calc] | S18 |
| Ring (tip gap 1 % R) | at disc | 0 | duct gives 38 % of thrust [meas] | S17 |

Rule of thumb [calc from meas, S16]: solid occlusion near the disc costs 0.8 to 1.0 % thrust per 1 % disc area. For thin tubes use drag: loss/T = Cd x (A_proj/A_disc) x (q/DL), with q/DL 0.25 at the disc and 1.0 in the far wake [calc, actuator disc]. Above the disc, bodies 0.5 D or more upstream are negligible [meas]. Below, a member sits in the contracted slipstream and keeps high dynamic pressure at any distance, so per area below costs more than above; above costs only inside about 0.5 D [est].

Two caveats from opened pages: NACA 177 reports an apparent efficiency rise (about 1.15) for a large disc close to the prop that the authors blame on how thrust was measured, so do not count on gains from close discs [meas]. The Euler/ceiling studies, the NASA quadrotor-variations report and the downwash papers (S18 aside) gave no member-blockage figures.

Prop guards and ducts: a ring gains only when the tip gap is very small (about 1 % R) and a diffuser is added (best hover duct 10 degrees diffuser, 0.31 D long, tip gap 0.001 D [meas, cited in S17]); at a larger gap the figure of merit falls toward the open rotor (0.44) and at low RPM duct drag exceeds duct thrust [meas, S17]. A hand-built carbon ring at 3 to 5 mm gap on a 5 in prop is 5 to 8 % R, so expect no gain [est].

## 4. Fewest members in the wash

- Top view first: draw each prop disc with hub circle; place no member in the annulus 0.33 R to 1.0 R above or below [est from S17 hub, S14].
- If a member must cross a disc, cross over the hub or motor, and pass it radially, not tangentially (shorter length inside the annulus) [est].
- Route verticals and diagonals between discs, in the gaps between neighbouring prop circles; use ring members at or outside the tip circle [est].
- Above the disc a member stops mattering at 0.5 D [meas, S14]. Below, no distance is safe in the slipstream; keep bottom members out of the footprint or accept q/DL near 1 [calc].
- Move the thrust-blocking count to numbers: each tube across a disc is 3.2 to 3.3 % area [calc]; at Cd 1.2 in the wake that is about 3.9 % thrust, near the given 4 % (Scout) and 8 % (Overseer, two tubes) [calc].
- Hover time follows weight and thrust loss together; 4 % thrust loss costs about 4 % to 6 % more power at the same lift, a cage weight cut of 10 % of take-off mass saves about as much [est, momentum theory P proportional to T^1.5]. Cut mass first, then blockage.

## Open items

- Elios 3 cage mass and member count: not in public pages opened; a teardown or a Flyability spec request would settle it.
- A bench test would answer the main uncertainty: hover a 5 in prop on a thrust stand with one 3.175 mm tube across at 0.1, 0.25, 0.5 D above and 0.25, 1 D below.
- Voliro, Skygauge, Avata and rotating-cage masses not documented here.

## Sources

S1 Elios 3 technical specifications (Flyability) https://nexxis.com/wp-content/uploads/sites/3/2022/06/20220519_E3_Tech_Spec_web_version.pdf
S2 ELIOS 3 Technical Specifications v1 https://2602167.fs1.hubspotusercontent-na1.net/hubfs/2602167/Knowledge%20Base%20Files/Documents/Technical%20specifications/ELIOS%203%20Technical%20Specifications%20v1.pdf
S3 Kopterflug Elios 3 specs https://kopterflug.de/en/knowledge-base/elios-3-technische-daten
S4 Flyability, Ultimate guide to drone cages https://www.flyability.com/blog/drone-cage
S5 Flyability patent US11708160B2 https://patents.google.com/patent/US11708160
S6 Robots guide, Elios https://robotsguide.com/robots/elios
S7 Briod et al., A collision resilient flying robot (Gimball) https://infoscience.epfl.ch/record/190790/files/collision_resilient_flying_robots_LIS2014.pdf
S8 Klaptocz et al., Euler spring collision protection https://infoscience.epfl.ch/record/187769/files/cage-IROS.pdf?version=1
S9 Mintchev et al., foldable origami cage drone https://core.ac.uk/download/148032952.pdf
S10 Design and control of a collision-resilient aerial vehicle with an icosahedron tensegrity structure https://arxiv.org/pdf/2211.12045
S11 Collision-tolerant aerial robots: a survey https://arxiv.org/pdf/2212.03196
S12 Flybotix ASIO Pro flyer https://cdn.shopify.com/s/files/1/0037/6635/3966/files/00000-Flybotix-Asio-Pro_flyer_int.pdf
S13 New Atlas, Dronut X1 https://newatlas.com/drones/dronut-x1-drone
S14 Tang and Chung, large upstream obstructions on drone-scale propellers (abstract) https://authors.library.caltech.edu/records/zqdwv-3c566
S15 NACA Report 177, obstructions in the slipstream https://ntrs.nasa.gov/api/citations/19930091242/downloads/19930091242.pdf
S16 Geometry-aware compensation scheme for morphing drones https://arxiv.org/pdf/2003.03929
S17 Wind tunnel investigation of duct and cross-flow on small propellers (Alberta) https://era.library.ualberta.ca/items/6b2fbd37-b8f7-48aa-9907-e76cb5952bc4/download/dc43d776-3eed-41e9-b9f5-e0b42f24298e
S18 NASA, Conceptual design aspects (rotor download) https://rotorcraft.arc.nasa.gov/Publications/files/Young_1079_TN20401_16055_Conceptual_Design_Aspects.pdf
