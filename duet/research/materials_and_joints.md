# Materials and joints for the Duet Scout and Overseer

Research worker, 2 Dec 2026. Scope: what the open-frame Bambu A1 mini can print well (PCTG, PETG, PLA, TPU 95A, TPU 68D, nylon checked and ruled out), the 3.0 mm pultruded carbon rod and the 6 x 4 mm roll-wrapped tube, bonding carbon into printed sockets, printed nodes that survive drops, and heat-set inserts.

Tags on every number: **[DS]** maker's datasheet, **[T]** independent test (paper, lab or CNC Kitchen), **E** my estimate or my calculation from the cited inputs. Datasheet numbers are on ideal bars; real nodes come out weaker. Nothing here is a PCTG-bonding or PCTG-insert test, because none exists in public: those rows are carried over from PETG, PC, ABS, PLA and PA12 data and marked E.

---

## Design rules

Materials
1. PCTG for every rigid node, pad and bracket that can take a hit; PETG only where nothing ever hits; no PLA; no nylon or PA-CF on the open A1 mini (Bambu lists PA and CF/GF as not recommended on it) [6][8][17][22][23].
2. Design PCTG at 44 MPa tensile and 1.8 GPa modulus in-plane (XY), and at 33 MPa and 1.6 GPa across layers (Z) [6][7][17] E.
3. Never route a crash load across layers: printed impact strength across layers is 6 to 30 % of in-plane (PCTG notched 1.5 vs 24 kJ/m² [T], PETG unnotched 13.6 vs 52.7 kJ/m² [DS]) [17][1].
4. Plan Z tensile = 0.75 x XY at good settings and 0.5 x XY as the floor for weak prints [17][18][1].
5. Printed PCTG is about 1.5 x tougher than printed PETG in the same lab (Izod 66.8 vs 44.4 J/m [DS]); the "8 to 20 x" claims are resin numbers (860 vs 100 J/m) and do not survive printing [8][9][11][16].
6. Heat: PCTG HDT 74 to 76 C and Tg 76 to 84 C; Bambu PETG HDT 69 C and Tg 68 C; keep printed parts at or under 60 C in use (motor pads included) [1][6][11] E.
7. Fatigue: flat PETG bars last about 1e5 cycles at 58 % of UTS and 1.9e5 at 38 %; an hour of motor vibration is about 1e6 cycles, so keep alternating stress in printed parts at or under 10 % of UTS (about 4 MPa) [21] E.
8. Keep sustained (creep) stress in PETG/PCTG at or under 10 MPa (about 25 % of UTS) at room temperature and half that near 50 C; no datasheet gives creep data, so this is E.

Printing PCTG on the A1 mini
9. Dry 65 C for 6 h; nozzle 270 C (265 to 280); bed 80 C on textured PEI; fan 10 to 30 % (30 % max on an open frame), 50 % only for bridges; max 10 mm³/s; outer walls at or under 60 mm/s [12][13][17][23].
10. Layer 0.16 to 0.20 mm; line width 0.45 to 0.50 mm; nodes solid: 6 or more wall loops, then 100 % infill, 5 or more top and bottom layers [6][19][20] E.
11. Hotter is stronger between layers up to a peak: PETG layer strength rose 78 % from 200 to 245 C and fell 25 % at 260 C; for PCTG stay at 265 to 275 C [18][17].
12. Print in a warm room with no draft; low ambient air weakens layer bonding on open printers [22].

Carbon
13. 3.0 mm pultruded rod: 10.6 to 11.4 g/m, modulus 131 to 138 GPa, flexural strength 1.8 GPa, failure strain 1.3 to 1.5 %, breaks in bending at about 4.8 N·m [24][26][27] E.
14. 6 x 4 roll-wrapped tube: 24 to 28 g/m, modulus 64 GPa (up to about 100 GPa for wraps rich in 0 degree plies), tensile 650 MPa, breaks in bending at about 10 N·m; 6.3 x the rod's bending stiffness for 2.3 x its mass [29][30][31] E.
15. Euler buckling, pinned ends: 3 mm rod 514 N at 100 mm, 228 N at 150 mm, 129 N at 200 mm; 6 x 4 tube 1430 N at 150 mm, 806 N at 200 mm E.
16. Bent rods: a 3 mm rod snaps at R = 100 to 115 mm; held bent for life keep strain at or under 0.5 % (R at least 300 mm); CFRP sustained plus cyclic limit is 0.55 x ultimate [24][33] E.
17. A 3 mm rod bent to R = 300 mm pushes 1.7 N·m on each end socket for ever; printed nodes creep under it, so use straight members (the geodesic layout already does) E.
18. Never pre-bend the 6 x 4 tube: it snaps near R = 300 mm and a safe R of 600 mm still locks 5.4 N·m into each node [30] E.
19. Never drill the 3 mm rod (a 1 mm hole removes a third of its width and splits the unidirectional fibres); the 6 x 4 tube may take one cross pin, only in the deep end of a socket [32] E.

Bonding
20. Adhesive, best first: MMA structural acrylic (Plexus MA300, 3M DP8005 or DP8010, Loctite AA H8000), then a toughened slow epoxy (3M Scotch-Weld 2216 class); never CA or 5-minute epoxy in a load path [37][38][35][36][42].
21. Prep the carbon: sand 120 to 180 grit to matte, wipe with IPA, let it flash off; prep alone gave 4 x bond strength in carbon-tube pull tests [39][35][42].
22. Prep the printed bore: run a hand-held drill bit of bore size through it, blow out, IPA wipe; no acetone soak, no flame on PETG/PCTG [43][44] E.
23. Radial bond gap 0.10 to 0.20 mm, kept even by 3 small centring ribs; 0.08 to 0.13 mm gives peak shear, thicker gives more peel toughness [35][39][40][42].
24. Socket depth at least 5 d for the 3 mm rod (15 mm) and at least 4 d for the 6 mm tube (24 mm), and check mouth pressure p = 6M / (d L²) at or under 20 MPa at the system's crash moment E.
25. In pure pull the bond's shear peaks within 3 to 8 mm of the socket ends, so length beyond about 3 d adds little; bury the socket in the node body rather than on a thin sleeve E.
26. Expect 4 to 8 MPa average shear for sanded carbon in a printed PETG/PCTG socket; design at 4 MPa: 3 mm rod at 15 mm deep about 570 N, 6 mm tube at 24 mm deep about 1.8 kN [35][46] E.
27. Cure at room temperature (2216 needs 7 days for full strength, MMA a few hours); never heat-cure above 50 C with rods in PETG/PCTG nodes [35][36][1] E.
28. Make pull-out gentle: tough adhesive plus a resin rivet in a port at the deep end; on 6 mm tubes a 2 mm cross pin at 0.7 L or deeper gives a second load path after the bond lets go [40][49] E.

Printed nodes
29. Orient each node so no layer plane passes through two socket bores, and crash-loaded sockets point within 45 degrees of Z, so the hoop stress round each bore runs along the extrusion lines [17][1] E.
30. Socket wall at least 2.0 mm and at least 0.5 x bore everywhere; 0.75 to 1.0 x bore at the mouth of crash-loaded sockets; past 1 x bore the hoop stress barely falls (1.25 p at 1 x bore, 1.08 p at 2 x bore) E.
31. Ligament between neighbouring bores at least 1 x the larger bore and at least 3 mm; fillet of at least 1.5 mm at every socket root; 0.5 mm chamfer at each mouth [49] E.
32. Arms and motor pads print flat with bending in XY; make the arm carbon and print only the pad; solid round the bolt circle [1] E.
33. Any TPU joint or cage-to-core decoupler must deflect less than the 3 mm cage clearance at the design hit load E.

TPU
34. TPU 95A: modulus 26 to 67 MPa (use 40), shear modulus about E/3 = 13 MPa; linear to about 30 % strain in compression and 75 to 100 % in shear; shear pad k = G·A/t, compression pad k = E·(1 + 2k·S²)·A/t [50][51][52][56] E.
35. A 1.4 g block of TPU 95A (8 x 8 x 17 mm) stores 2 J (a 450 g Scout at 3 m/s) over 5 mm with an 800 N peak, and gives most of it back E.
36. Never clamp a screw through TPU without a rigid sleeve: TPU compression set is 30 to 55 % [54][55].
37. TPU 68D (TPU for AMS) is semi-rigid, modulus 1190 MPa XY and 600 MPa Z, impact 124 kJ/m² XY vs 9.6 Z: in-plane loads only [4].

Heat-set inserts
38. Sizes (CNC Kitchen inserts): M2 hole 3.2 mm, 4.0 mm deep (insert 3.0 long); M3 hole 4.0 mm, 6.7 mm deep (insert 5.7 long); boss OD 2 x insert OD (M2 7.2, M3 9.2), all perimeters, insert axis along Z [57][58][61].
39. Install at 280 to 290 C (10 to 20 C over the print temperature), sink 90 % with the iron, press the rest flush with a flat tool, hold until cool [57] E.
40. Pull-out in printed plastics: M2 480 to 630 N, M3 810 to 1300 N, torque-out about 4.8 N·m; design at a third: M2 150 N, M3 300 N [59][60] E.

---

## 1. Printable materials

### 1.1 What the A1 mini can run
- Hotend max 300 C, all-metal, stainless nozzle; bed max 80 C; 180 mm cube; 28 mm³/s max flow (ABS test) [DS][23].
- Bambu's A1 mini sheet lists PLA, PETG, TPU and PVA as recommended and ABS, ASA, PC, PA, PET and every carbon or glass filled polymer as not recommended [23]. Bambu's material table says the same for PA, PA-CF, PAHT-CF, PA6-GF and PET-CF (enclosure and hardened nozzle needed; PA beds 100 to 120 C) [22].
- PCTG is not on Bambu's lists, but several makers ship A1 mini profiles (3D-Fuel, Fiberlogy, Filalab) [12][13][14], and it runs inside the A1 mini's limits (265 to 280 C nozzle, 80 C bed).
- Nylon / PA-CF verdict: out. Bambu PAHT-CF would be excellent per gram (92 / 47 MPa XY / Z, 3.86 / 2.18 GPa, 1.06 g/cm³ [DS][5]) but needs 80 to 100 C bed, 45 to 60 C chamber, a hardened nozzle and 80 C drying for 8 to 12 h [5][22]. None of that fits an open A1 mini with a stainless nozzle.

### 1.2 Property table (printed bars unless noted)

| Material | Density g/cm³ | Modulus XY / Z GPa | Tensile XY / Z MPa | Elongation XY / Z % | Impact | Tg / HDT 0.45 MPa C | Source |
|---|---|---|---|---|---|---|---|
| Bambu PETG Basic | 1.25 | 1.46 / 1.12 | 48 / 39 | 11.2 / 5.7 | unnotched Charpy 52.7 / 13.6, notched Charpy 21.6 XY kJ/m² | 68 / 69 | [DS][1] |
| Push Plastic PETG (XY only) | 1.27 | flex 1.93 | 34 to 35 | 3.1 | Izod 44.4 J/m | HDT 65.5 | [DS][9] |
| PETG resin (COEX, molded or unstated) | 1.27 | 2.1 | 50 yield | 130 | notched Izod 100 J/m | 80 / 70 | [DS][16] |
| Essentium PCTG | 1.23 | 1.81 / 1.86 (ZX) | 44.0 / 45.0 (ZX) | 130 / 3.9 | notched Izod 7.5 / 4.7 kJ/m² | 76 / 76 | [DS][6] |
| Essentium PCTG-Z (ESD) | 1.23 | 1.81 / 1.67 | 45.0 / 33.3 | 150 / 2.2 | notched Izod 7.0 / 2.1 kJ/m² | 76 / 76 | [DS][7] |
| Push Plastic PCTG (XY only) | 1.21 | flex 1.72 | 32 to 36 | 4.8 | Izod 66.8 J/m | HDT 108 (looks like resin data) | [DS][8] |
| AzureFilm PCTG (Bambu printer, 240 C) | 1.26 | 1.93 | 44.9 yield | 320 nominal | n/a | n/a | [DS][15] |
| PCTG resin (Spectrum, 3D-Fuel, Filalab) | 1.23 | flex 1.6 | 44 yield / 46 break | 220 | notched Izod 93 kJ/m² (860 J/m) | 84 / 74 to 76 | [DS][10][11][13] |
| CNC Kitchen, Essentium PCTG | n/a | flex 1.6 | 48 to 51 / 38 to 40 | necks heavily | notched 24 flat / 1.5 upright kJ/m² | softens at 80 C | [T][17] |
| Bambu PLA Basic | 1.24 | 2.68 / 2.16 | 39 / 35 | 12.2 / 7.5 | unnotched 26.6, notched 7.9 XY, 13.8 Z kJ/m² | 60 / 57 | [DS][2] |
| Bambu TPU 95A HF | 1.22 | 0.0098 / 0.0074 (method unclear, see 1.6) | 27.3 / 22.3 | >650 / >480 | 123 / 86 kJ/m² | Tg below 0 | [DS][3] |
| UltiMaker TPU 95A | 1.22 | 0.067 / 0.056 | 23.7 / 6.4 | >560 / 82 | notched Charpy 36 kJ/m² | n/a | [DS][51] |
| Bambu TPU for AMS (68D) | 1.26 | 1.19 / 0.60 | 22.4 / 11.2 | >650 / 31 | 124 / 9.6 kJ/m² | n/a | [DS][4] |
| Bambu PAHT-CF (not printable here) | 1.06 | 3.86 / 2.18 | 92 / 47 | 8.4 / 4.1 | unnotched 57.5, notched 22.8, Z 13.3 kJ/m² | HDT 194 | [DS][5] |

Notes on the table
- Izod and Charpy numbers from different makers do not compare; only compare inside one source. The two clean same-lab pairs are Push Plastic (PCTG 66.8 vs PETG 44.4 J/m, both printed XY [8][9]) and CNC Kitchen (PCTG flat vs upright [17]).
- Resin vs printed: PCTG resin notched Izod is 860 J/m against PETG resin 100 J/m [11][16], which is where the "8 to 20 x tougher" marketing comes from [11][12][14]. Printed XY bars show about 1.5 x [8][9], and across layers PCTG is brittle (2.2 to 3.9 % strain at break [6][7], notched 1.5 kJ/m² upright [17]).
- Essentium's ZX tensile of 45 MPa came from their own high-speed extrusion process with IR pre-heat [6]; their ESD grade on the same tests gives 33 MPa [7], and CNC Kitchen got 38 to 40 MPa upright on a desktop printer [17]. 33 MPa is the honest Z design value E.

### 1.3 How much you lose across layers (Z / XY)

| Material | Tensile | Elongation | Impact | Source |
|---|---|---|---|---|
| Bambu PETG Basic | 0.81 | 0.51 | 0.26 (unnotched) | [1] |
| PETG, CNC Kitchen, best temperature 245 C | 0.58 | n/a | n/a | [18] |
| PETG, CNC Kitchen, 200 C | 0.33 | n/a | n/a | [18] |
| PETG, Ender 3, 235 C, as printed | 0.49 | n/a | n/a | [63] |
| PCTG, CNC Kitchen, 10 % fan | 0.75 to 0.80 | n/a | 0.06 (notched) | [17] |
| Essentium PCTG / PCTG-Z | 1.02 / 0.74 | 0.03 / 0.01 | 0.63 / 0.30 (notched Izod) | [6][7] |
| Bambu PLA Basic | 0.90 | 0.61 | n/a | [2] |
| Bambu TPU 95A HF | 0.82 | n/a | 0.70 | [3] |
| UltiMaker TPU 95A | 0.27 | 0.15 | n/a | [51] |
| Bambu TPU for AMS 68D | 0.50 | 0.05 | 0.08 | [4] |

Take-away: in slow tension, good PCTG keeps 75 to 80 % across layers; in a crash it keeps 6 to 30 %. A node that cracks "between sockets on a drop" is almost always a layer plane opening under impact, not the material's in-plane strength running out E.

### 1.4 Best settings for strong PCTG on the A1 mini

| Setting | Value | Why and source |
|---|---|---|
| Drying | 65 C, 6 h, in a dryer; print from a dry box | Makers give 55 to 75 C for 4 to 12 h [13][14]; CNC Kitchen dried before and during printing [17]. Wet PETG-family filament bubbles and loses layer strength at high temperature [18]. |
| Nozzle | 270 C (265 to 280) | 3D-Fuel 250 to 280 C, "below 250 C it may not melt fully" [12]; Filalab 270 C for Bambu [13]; CNC Kitchen 270 C [17]. A1 mini max is 300 C [23]. |
| Bed | 80 C, textured PEI | 3D-Fuel: 80 C on clean textured PEI, no glue [12]. Fiberlogy warns PCTG can bond too hard to smooth PEI or glass [14]. 80 C is the A1 mini's max [23]. |
| Part fan | 10 to 30 %; 50 % only on bridges | 3D-Fuel caps open-frame printers at 30 % and says less fan makes stronger parts [12]; CNC Kitchen got its best Z (40 MPa) at 10 % [17]; Essentium 25 to 50 % [6]. |
| Flow | 10 mm³/s max, outer walls 50 to 60 mm/s, accel at or under 2000 mm/s² | 3D-Fuel [12]. The A1 mini can push 28 mm³/s [23], but less melt time means weaker layers E. |
| Flow ratio | 0.98, tune pressure advance for PCTG | [12] |
| Layer height | 0.16 to 0.20 mm | Essentium window 0.15 to 0.25 [6]; Spirol found 0.16 to 0.20 best for insert bosses [61]; a PETG study found layer height drove stiffness more than strength [64]. |
| Line width | 0.45 to 0.50 mm on the 0.4 nozzle | Wider lines press layers together: CNC Kitchen's layer adhesion peaked near 150 % width in PLA and 2 walls at 200 % width beat 4 walls at 100 % [19]. Stay at 110 to 125 % for clean sockets E. |
| Walls vs infill | Small nodes and pads fully solid: 6 or more wall loops, 100 % infill, 5 or more top and bottom layers | Walls help most at low infill: PETG bending went 37.1 to 41.5 MPa (2 to 4 walls) at 25 % infill but only 42.3 to 42.9 MPa at 50 % [20]. A node is small, so solid costs little mass E. |
| Room | Warm, no draft; consider a light draft shield | Bambu: low ambient temperature weakens layer bonding on open printers [22]; 3D-Fuel: 40 to 45 C chamber helps on enclosed printers [12]. Do not enclose the A1 mini's electronics without checking temperatures E. |
| AMS lite | PCTG and PETG through the AMS lite; TPU 95A HF fed by hand | Per the repo's earlier note `claude/bambu-materials-research.md` (Bambu compatibility page, not reopened here). |

Expected outcome with these settings: XY about 44 MPa, Z about 33 to 40 MPa, Z impact still poor E.

### 1.5 Fatigue and creep
- Fatigue (PETG, flat, 8 perimeters, R = 0.4, 5 Hz) [T][21]: 77 % of UTS lasts about 4.3e4 cycles, 58 % about 1e5, 38 % (20 MPa) about 1.9e5. No endurance limit was found. The Scout's 2004 motors spin at roughly 330 to 500 Hz and the Overseer's X2216 at roughly 150 to 220 Hz, so one flight hour is 0.5e6 to 1.8e6 cycles E. Rule 7 follows: keep alternating stress at or under about 4 MPa in printed parts. A printed arm that "snapped off at the motor mount" fits this picture: a stress raiser at the pad plus vibration plus a crash E.
- PCTG fatigue: no data found.
- Creep: no datasheet or paper found with usable PETG or PCTG creep numbers (one MDPI paper modelled PETG creep up to 50 to 70 % of strength but its numbers were not readable [68]). Rule 8 is an engineering estimate. What matters for this build: a screw clamped through printed plastic loses preload, a bent rod's moment relaxes into the node, and both get worse near Tg E.
- Heat: Bambu PETG Tg 68 C, HDT 69 C [1]; PCTG Tg 76 to 84 C, HDT 74 to 76 C [6][11]; CNC Kitchen saw PCTG and PETG both soften at 80 C [17]. Motor bells and stators run hot after hard flying (no datasheet number found), so keep printed pads off the stator and in the prop wash E.

### 1.6 TPU stiffness (for fuses, feet and decouplers)
- Measured small-strain modulus of 95A filaments: 26 MPa (NinjaTek Cheetah [52]), 28.6 MPa (PolyFlex 95A) and 31.4 MPa (Filaflex 95A) [53], 56 to 67 MPa (UltiMaker TPU 95A [51]). Gent's formula from Shore A gives 44 MPa at 95A [50] E. Bambu's 9.8 MPa for TPU 95A HF [3] does not match the rest; treat it as a different method. Use 40 MPa E.
- Shear modulus about E/3 (Poisson's ratio about 0.49) [56]; shear stays linear to 75 to 100 % strain, compression to about 30 % [56].
- Compression stiffness rises with shape factor S (loaded area / free bulge area) [56]: k = Ec·A/t with Ec about E·(1 + 2k·S²), k about 0.5 to 0.6 for hard elastomers E. A thin pad (high S) is much stiffer than a cube.
- Damping: TPU is springy; no reliable room-temperature tan delta was found in the sources opened [53][55]. A printed TPU block returns most of the energy it stores E. Real energy loss in a crash comes from yielding or breaking something.
- Compression set: 36 % after 24 h at 100 C, 10 % squeeze (cast 94A TPU [54]); 45 to 55 % for standard ester TPU at 70 C [55]. Clamped TPU loses preload.

Worked example E (rule 35): Scout about 450 g at 3 m/s holds 2.0 J. A TPU block linear to 30 % strain at 40 MPa reaches 12 MPa. To stop it over 5 mm: peak force 2 x 2.0 J / 5 mm = 800 N, area 800 / 12 = 67 mm², thickness 5 / 0.3 = 17 mm, volume 1.1 cm³, mass 1.4 g. That is about 180 g of deceleration, and the TPU springs back. For a softer stop, use infill: 95A at 20 % honeycomb plateaus at about 0.3 MPa and absorbs best at 20 to 50 % infill [T][53].

Fuse idea E: put the TPU in series with the rigid node (a TPU collar where a cage member meets the core) so the force it can pass is capped at F = k·x. Size k from rule 34 so F at full stroke is under the node's capacity, and stroke under the 3 mm cage clearance (rule 33). Otherwise TPU belongs in feet, skids and bumpers.

---

## 2. Carbon rod and tube

### 2.1 Numbers

| Property | 3.0 mm pultruded rod | 6 x 4 mm roll-wrapped tube |
|---|---|---|
| Construction | 100 % unidirectional, epoxy or vinyl ester, 62 to 67 % fibre (T700 class) [24][26] | Prepreg wrapped on a mandrel, 0 and 90 degree plies, 3K twill outer [29] |
| Density | 1.5 g/cm³ [DS][24][26]; DragonPlate 1.55 [27] | about 1.5 to 1.6 E |
| Mass per metre | 10.6 g/m at 1.5 g/cm³ E; DragonPlate 3 mm x 48 in weighs 13.9 g = 11.4 g/m [DS][27]; Rock West 3.18 mm 12.05 g/m scales to 10.8 g/m [26] | 24.3 g/m at 1.55 E; Easy Composites lists 28 g gross for 1 m [29] |
| Tensile modulus | 134 to 138 GPa [24][26] | 64 GPa [DS][30]; Rock West UD-rich roll-wraps 94 to 115 GPa [31] |
| Flexural modulus | 131 GPa [24][26] | n/a |
| Tensile strength | 1.72 to 2.34 GPa [24][26] | 650 MPa [30]; Rock West UD wrap 965 MPa [31] |
| Flexural strength | 1.83 GPa [24][26] | 593 MPa (Rock West UD wrap) [31] |
| Compressive strength | 1.90 GPa [24] | 593 MPa (Rock West) [31] |
| Failure strain | 1.3 to 1.5 % [24][25][26] | about 1.0 % E (650 MPa / 64 GPa) |
| Transverse / shear strength | 41 MPa ultimate shear [24][26] | better hoop and crush than pultruded [32] |
| Tg / max service | 100 C (some sheets 120) [24][26]; DragonPlate 93 C max [27] | 120 C (lacquer 50 C) [29][30] |
| EI | 0.52 N·m² E | 3.27 N·m² at 64 GPa, 5.1 at 100 GPa E |
| Bending moment to break | 4.8 N·m E | 10 N·m E |
| Axial tension to break | 12 to 16 kN E | 10 kN E |
| Diameter tolerance | ±5 % (TAP) [24]; ±0.18 mm (Rock West) [26] | OD ±0.1, ID ±0.2 mm [29][30] |

Caution: Easy Composites' generic pultrusion sheet lists 400 to 500 MPa and 28 to 40 GPa [28], a third of the rod-specific sheets. Unbranded rods can be anywhere in between. A 2-minute check settles it (P): clamp 200 mm of rod as a cantilever, hang 100 g at the tip, measure tip drop δ, then E = W·L³ / (3·I·δ) with I = 3.98 mm⁴. At 131 GPa the drop is about 5.0 mm.

Pultruded vs roll-wrapped [32]: pultruded is stiffest along its length but weakest in hoop, splits easily and crushes in a clamp; roll-wrapped trades a little stiffness for hoop and crush strength and resists splitting. In 10 x 8 mm 3-point bending, roll-wrapped took about 200 kg against 140 kg for pultruded. That is why the rod should never be clamped or pinned through and why the tube tolerates a pin.

### 2.2 Bending a rod into a curve
- Strain in a bent rod: ε = d / (2R). So R = d / (2ε).
- 3 mm rod: snaps at R = 115 mm (1.3 %) to 100 mm (1.5 %) E.
- Sustained limit: ACI 440.1R limits sustained stress in CFRP to 0.55 of ultimate (glass 0.20, aramid 0.30) [33]; ACI 440 also caps sustained plus cyclic stress for FRP bars in general [34]. 0.55 x 1.3 % = 0.72 % gives R at least 210 mm. Leave room for a crash on top: at 0.5 % prestrain (R = 300 mm) the rod still has 0.8 to 1.0 % left E. Rule 16.
- The cost in the node: the rod pushes M = EI / R on each end for its whole life: 1.74 N·m at R = 300 mm, 1.04 at 500, 0.52 at 1000 E. 1.74 N·m is 36 % of what the rod itself can carry, sitting permanently on a printed socket that creeps (1.5). Rule 17.
- 6 x 4 tube: snaps near R = 300 mm; even R = 600 mm (0.5 %) locks 5.4 N·m into each node E. Rule 18.
- Compression side of a bent pultruded rod is the side that fails first in a hit (1.90 vs 2.34 GPa [24]) E.

---

## 3. Bonding carbon into printed sockets

### 3.1 Which adhesive

| Adhesive type | On PETG / PCTG | On carbon | Toughness and peel | Notes | Verdict |
|---|---|---|---|---|---|
| MMA structural acrylic (Plexus MA300, 3M DP8005 / DP8010, Loctite AA H8000) | Best in two independent PETG comparisons: Cosel's PETG pull tests (via Hackaday) ranked MMA highest [T][37]; a 2025 study of PU, epoxy, acrylic and MMA on printed PLA, PETG, ABS and ASA found PETG + MMA the strongest of all combinations [T][38] | H8000: 10 MPa on FRP [DS][36] | 12 to 13 % elongation, 23 J impact (H8000) [36] | Fixture 25 to 30 min, strong smell, Tg 71 C (H8000) [36]; polyester thermoplastics need minimal prep [44] | First choice |
| Toughened slow epoxy (3M 2216, DP420 / DP460) | 2216 on PC 8.1 MPa and ABS 6.8 MPa, both with the plastic breaking first [DS][35] | DragonPlate says its rods bond readily with 2216 [27] | 2216 peel 25 piw (4.4 N/mm) [35] | Work life 90 min, 7 days at room temperature or 2 h at 66 C [35] (66 C is too hot for PETG nodes, rule 27) | Second choice; easy to buy |
| Rigid fast epoxy (5 min) | Epoxy and CA made the PETG itself break in Cosel's test [37], but a stiff adhesive peaks at the joint ends; on printed ABS a flexible hybrid beat a stiff epoxy [T][45] | ok | Brittle | Short work life, poor gap fill E | Tack and jigs only |
| CA (superglue) | Results varied by brand and some seemed to weaken PETG [37]; brittle; poor gap fill | about 6.9 MPa (1000 psi) [42] | Poor peel and impact | Stress-cracking risk on some plastics [43] | Never in a load path |

Why the adhesive's flexibility matters here: the printed socket (1.8 GPa) is 70 x softer than the rod (131 GPa), so a stiff adhesive puts sharp stress peaks at the socket ends. A tougher, softer adhesive spreads them (Spaggiari: hybrid adhesive joints beat the monolithic ABS part and failed in the substrate; a stiff epoxy did not [45]) E.

### 3.2 Surface prep
- Carbon: sand to matte with 120 to 180 grit, wipe with IPA or acetone, let it dry [35][41][42]. In carbon-tube pull tests, prepared surfaces averaged 2383 psi (16.4 MPa) against 624 psi (4.3 MPa) unprepared: about 4 x [T][39].
- Printed bore: the 3M plastics procedure is IPA wipe, abrade 180 grit, IPA wipe [35]. In a 3.2 mm blind bore, the practical version is a 3.2 mm drill bit turned by hand (cleans, trues and roughens), then blow out and IPA E. Keep acetone off PETG/PCTG: harsh solvents open plastics to stress cracking [43].
- Do not flame-treat: printed PETG/PCTG softens near 70 to 80 C [1][6] E. Plasma would help (sanded plus plasma gave 1.3 to 2.7 x the strength of sanded alone on printed ABS and PLA [T][47]) but is not available. No primer is needed on polyester thermoplastics [44].
- Interface failure is the usual mode on printed polymers (PA12 joints with four adhesives all failed cleanly at the interface at 3.7 to 5.0 MPa [T][66]); that is why the sockets' resin pockets and ribs, which key the adhesive mechanically into the plastic, are worth keeping E.

### 3.3 Bond gap

| Source | Recommended or best gap | Context |
|---|---|---|
| 3M 2216 [35] | 0.08 to 0.13 mm for max shear; 0.43 to 0.64 mm for max peel | bond line thickness |
| Rock West [42] | 0.20 to 0.33 mm, glass-bead bond-line control | carbon tubes |
| UW robotics team [41] | 0.13 to 0.25 mm per side | carbon tubes, DP420 |
| MIT thesis [39] | 0.17 to 0.20 mm strongest | carbon tube, aluminium insert, Hysol E-120HP |
| MDPI Materials 14(8):1977 [40] | 0.2 mm with 0.2 mm glass beads at 2 % by mass; beads gave higher and more consistent strength than geometric centring | carbon tube into aluminium |
| Arcan tests [48] | strength falls as bond line thickens past a few tenths of a mm, most in tension | epoxy |

Rule 23: 0.10 to 0.20 mm radial, even all round. The current 3.2 and 6.2 bores give 0.10 mm radial if they print true; printed holes usually come out undersized, so the real gap is likely 0.05 mm or less on one side once the rod sits off-centre E. Add three 0.1 mm centring ribs along each bore (top and bottom) so the rod sits centred, and coupon-test a 3.4 / 6.4 bore with ribs as the impact-tough option E. Rod diameter itself varies ±0.15 to 0.18 mm [24][26]: measure a batch.

### 3.4 Bond length and what actually loads the joint
Pure pull (shear-lag, Volkersen) E: characteristic length 1/λ with λ² = (G_a / t_a)·p·(1/(E_r·A_r) + 1/(E_s·A_s)).
- 3 mm rod in a PCTG socket with a 2 mm wall: rigid epoxy (G 1 GPa, 0.1 mm) gives 3/λ = 2.3 mm; tough adhesive (G 0.3 GPa, 0.2 mm) gives 5.9 mm. With a 3 mm wall: 3.0 and 7.8 mm.
- So almost all the load moves through the first 3 to 8 mm at each end of the bond. Beyond about 3 d, extra depth adds little elastic pull-out strength (the MIT thesis cites the same asymptote [39]); ductile adhesive spreads the peak.
- The rod is 9 to 16 x stiffer axially than a socket wall (E·A ratio), so in pull the bigger peak sits where the socket wall carries the full load, at the deep end of a socket that sticks out from the node like a thin sleeve. Bury sockets in the node body, or thicken the sleeve toward its root E.

Bending (what a cage hit really does) E: a rod pushed sideways levers on the socket mouth. With the rod rotating about mid-depth and a linear pressure profile, the mouth pressure is p = 6M / (d·L²).

| Joint | Moment | L = 3 d | L = 4 d | L = 5 d | L = 6 d | L = 8 d |
|---|---|---|---|---|---|---|
| 3 mm rod at its own breaking moment, 4.8 N·m | p, MPa | 119 | 67 | 43 | 30 | 17 |
| 3 mm rod at 1.5 N·m (about a third) | p, MPa | 37 | 21 | 13 | 9 | 5 |
| 6 mm tube at its breaking moment, 10 N·m | p, MPa | 31 (18 mm) | 17 (24 mm) | 11 (30 mm) | 8 (36 mm) | n/a |
| 6 mm tube at 3 N·m | p, MPa | 9 | 5 | 3 | 2 | n/a |

The hoop stress round the bore is 1.25 to 1.7 x that pressure (section 4). PCTG gives 44 MPa along lines and 33 across (rule 2). So:
- No practical printed socket survives the 3 mm rod's full moment; the rod always wins. The node is the fuse, which is what the cage rules want (a cheap node breaks first). Design for the moment the system model says a hit puts on the joint, and keep p at or under 20 MPa there (rule 24).
- Depth helps bending with the square of L, so it is the cheapest strength you can add to a socket E.

Expected pull-out strength E (rule 26): average shear 4 to 8 MPa, based on 2216 on PC and ABS (6.8 to 8.1 MPa, plastic breaks first [35]), Araldite on printed PLA (about 8.6 to 10.8 MPa) and ABS (4.4 to 5.6 MPa) from the reported loads and bond areas [46], and CA on composites about 6.9 MPa [42]. At 4 MPa: 3 mm rod, 15 mm deep: 570 N; 6 mm tube, 24 mm deep: 1.8 kN. At 8 MPa: 1.13 kN and 3.6 kN. Both are far below the carbon's own tensile strength (12 to 16 kN and 10 kN), so the joint, not the carbon, sets the limit.

### 3.5 Keying, so pull-out is gentle instead of a bang
- Keep the resin port and the three 0.3 mm pockets: they make resin rivets that lock the adhesive into the plastic, the weak interface E. Put the port at the deep end and on the joint's bending neutral plane, never at the mouth where the hoop stress peaks E.
- 3 mm rod: no cross hole (rule 19). Options: (a) pass the rod right through a node and bond both sides; (b) a short sanded rough zone on the deep end; (c) the resin rivets. A shallow scratched groove on the deep 3 mm of the rod is acceptable because the bending stress there is small E.
- 6 x 4 tube: one 2 mm cross pin (carbon rod, steel dowel or an M2 screw) through socket and tube at 0.7 L or deeper. After the bond lets go the pin still holds, so failure is a slip, not a release E. Pin bearing on printed plastic fails by net tension or cleavage below e/D = 3 and by bearing above it (ASTM D5961 minimums: W/D at least 6, e/D at least 3) [T][49], so keep at least 6 mm of socket beyond the pin.
- Glass beads (0.2 mm) or the centring ribs give a repeatable bond line [40][42].
- Fill the tube end with a short printed or epoxy plug where it sits in a socket, so a crush at the mouth does not ovalise it E.

### 3.6 Cure
- 2216: 7 days at room temperature, 2 h at 66 C [35]. MMA: fixtures in about 30 min, full strength in about 24 h [36]. Room-temperature cure only: 66 C is at the Bambu PETG HDT (69 C) and close to PCTG's [1][6], and a warm node under a clamped rod will set crooked E.

---

## 4. Printed nodes that survive impact

### 4.1 Orientation
- Hoop stress round a vertical bore runs along the extrusion lines (strong, ductile). Round a horizontal bore it crosses layers at the top and bottom of the hole, which is where a node splits E.
- A layer plane that passes through two horizontal bores is a perforated line: the layer's own area between the bores carries the hit with 6 to 30 % of the in-plane toughness (section 1.3). This matches "cracked between sockets on drops" E.
- Rule 29: orient so the most loaded sockets are within 45 degrees of Z and no single layer plane contains two bores. Where a node has several socket directions, rank them by the crash moment from the system model and favour the worst one.
- Arms and pads: print flat, largest face down, so bending stress runs along lines [1] E.

### 4.2 Walls round a socket
Lamé thick-ring factor (hoop stress / internal pressure) E:

| Bore | Wall 2.0 mm | Wall 0.5 x bore | Wall 0.75 x bore | Wall 1.0 x bore | Wall 2.0 x bore |
|---|---|---|---|---|---|
| 3.2 mm | 1.49 | 1.67 (1.6 mm) | 1.38 (2.4 mm) | 1.25 (3.2 mm) | 1.08 (6.4 mm) |
| 6.2 mm | 2.17 | 1.67 (3.1 mm) | 1.38 (4.65 mm) | 1.25 (6.2 mm) | 1.08 (12.4 mm) |

- Rule 30: at least 2.0 mm (the project floor) and at least 0.5 x bore everywhere; 0.75 to 1.0 x bore at the mouth of a crash-loaded socket; past 1 x bore you add mass and get little (1.25 to 1.08).
- In flat printed plates loaded by a pin, small edge distances failed by net tension and cleavage at e/D = 1.5, and by bearing (the gentle mode) only from e/D = 3 to 4.5 [T][49]. A socket mouth loaded sideways behaves similarly, so a thicker wall on the side that takes the hit is worth it E.
- Ligament between two bores at least 1 x the larger bore and at least 3 mm (rule 31) E.
- Sockets fully in perimeters: with 6 loops at 0.45 mm a 2.7 mm wall is all walls, so the bore is wrapped in continuous rings E.

### 4.3 Shape
- Fillet every socket root and every internal corner at 1.5 mm or more (at least 0.5 x wall); a sharp corner where a socket joins the hub multiplies stress roughly 2 to 3 x E.
- Chamfer or round the mouth 0.5 mm and taper the outside of the socket toward the mouth so stiffness steps down gently, which lowers the bond-end peak and the bearing peak E.
- Stagger socket depths so bore bottoms do not meet in a point E.
- Solid nodes (rule 10). Walls matter most when infill is sparse [20]; in a small node solid is cheap.

### 4.4 Motor pads
- Arm in carbon, printed pad only (rule 32). Solid round the bolt circle, 1.5 mm or larger fillets, bolt holes away from the highest bending section, pad printed flat E.
- Fatigue limit for vibration about 4 MPa alternating (rule 7); keep pads out of the stator's heat (section 1.5).

### 4.5 TPU as a deliberate weak link or decoupler
- Where to use: feet, skids, bumpers, crush caps on cage corners, a collar between cage and core if the system model wants the cage isolated E.
- Sizing: rules 33 to 36 and the worked example in 1.6.
- 95A for absorbers (strong across layers: Z impact 86 kJ/m² [3]). 68D only where it is loaded in-plane (Z impact 9.6 kJ/m² [4]).
- Always put a rigid sleeve or a compression limiter under any screw that passes through TPU (rule 36).

---

## 5. Heat-set inserts in PCTG

No PCTG insert test was found. Numbers below are from PLA, PETG, PA12 and Onyx and are carried over as E.

| Item | M2 | M3 | Source |
|---|---|---|---|
| Insert length, OD (CNC Kitchen standard) | 3.0 mm, 3.6 mm | 5.7 mm, 4.6 mm | [DS][58] |
| Hole diameter | 3.2 mm | 4.0 mm | [58]; 4.0 mm is the usual M3 hole in PLA, PETG and ABS [67] |
| Hole depth (blind) | 4.0 mm | 6.7 mm | insert length + 1 mm [57] |
| Minimum wall (maker) | 1.3 mm | 1.6 mm | [58] |
| Boss OD, good / best | 5.4 / 7.2 mm | 6.9 / 9.2 mm | 1.5 x knurl OD good, 2 x for full performance [61][62] |
| Wall loops | at least 2, prefer all perimeters | at least 3, prefer all perimeters | loops at least the metric size [61] |
| Pull-out, PA12 MJF | 477 N (short) to 572 N (long) | 813 N (short) to 1258 N (long) | [T][59] |
| Pull-out, mean of PA12, PLA, Onyx, PETG | 629 N | 1304 N | [T][60] |
| After 20 cycles at 80 % of failure | -1.4 % | -1.4 % | [T][60] |
| Torque-out (mean, all sizes) | 4.76 N·m | 4.76 N·m | [T][60] |
| Design load at 1/3 | 150 N | 300 N | E, Sculpteo suggests 2 to 3 x for non-critical, 3 to 5 x for structural [59] |

Rules from the tests
- Installation quality is up to 70 % of insert performance; performance rises with infill (over 50 % recommended) and is best at 0.16 to 0.20 mm layers; printed parts reach about 70 to 80 % of molded performance [61].
- Iron at 10 to 20 C over the print temperature, sink 90 %, press flush with a flat tool, hold until it sets (inserts creep back out) [57]. For PCTG printed at 270 C that is 280 to 290 C E.
- Straight holes, no taper, no chamfer needed; printed holes come out undersized, so print a hole-size coupon first [57].
- Longer inserts hold much more (M3 long 1258 N vs short 813 N [59]); cutting an insert shorter weakens it [57].
- Insert axis along Z: the boss's hoop stress then runs along the lines and the pull-out shear surface crosses many layers E.
- Keep inserts off hot parts; brass carries motor heat straight into the boss E.

---

## 6. Coupons worth printing before the full build (all E)
1. PCTG socket pull and side-load coupon: 3.2 and 3.4 bores with ribs, 15 mm deep, MMA vs 2216, sanded rod; hang weights or use a luggage scale. Confirms rule 26 for this filament.
2. Same for the 6.2 / 6.4 bore, 24 mm deep, with and without the 2 mm cross pin.
3. A two-socket node printed in the planned orientation and in the worst orientation, dropped from the same height. Confirms rule 29.
4. M3 insert pull-out in a 9.2 mm PCTG boss.
5. Rod stiffness cantilever check (2.1).

---

## Sources
Every source below was opened during this research except where marked.

1. Bambu Lab PETG Basic technical data sheet V2.0. https://www.additive-x.com/shop/mpattachments/file/viewonline/id/580/product_id/2330
2. Bambu Lab PLA Basic technical data sheet. https://www.additive-x.com/shop/mpattachments/file/viewonline/id/494/product_id/2236
3. Bambu Lab TPU 95A HF technical data sheet. https://www.additive-x.com/shop/mpattachments/file/viewonline/id/823/product_id/2584
4. Bambu Lab TPU for AMS (68D) technical data sheet. https://cdn.shopify.com/s/files/1/1339/4265/files/Bambu_TPU_for_AMS_Technical_Data_Sheet.pdf
5. Bambu Lab PAHT-CF technical data sheet V2. https://uwaterloo.ca/rapid-prototyping-centre/sites/default/files/uploads/documents/bambu_paht-cf_technical_data_sheet_v2.pdf
6. Essentium PCTG technical data sheet. https://nexa3d.com/wp-content/uploads/2024/07/TDS-Essentium-PCTG.pdf
7. Essentium PCTG-Z technical data sheet. https://nexa3d.com/wp-content/uploads/2024/07/TDS-Essentium-PCTG-Z.pdf
8. Push Plastic PCTG TDS. https://cdn.shopify.com/s/files/1/0260/7421/files/Push_Plastic_PCTG_TDS.pdf
9. Push Plastic PETG TDS. https://cdn.shopify.com/s/files/1/0260/7421/files/Push_Plastic_PETG_Technical_Data_sheet.pdf
10. Spectrum PCTG Premium TDS. https://123-3d.nl/pdf/Spectrum_PCTG_Premium_TDS_EN.pdf
11. 3D-Fuel Pro PCTG TDS (Wevolver). https://www.wevolver.com/specs/3d-fuel-pro-pctg-tds
12. 3D-Fuel, Pro PCTG profile for Bambu printers. https://www.3dfuel.com/blogs/news/new-pro-pctg-filament-profile-for-bambu-3d-printers-available
13. Filalab PCTG technical data sheet. https://filalab.shop/wp-content/uploads/2023/06/Filalab-PCTG-Technical-Data-Sheet.pdf
14. Fiberlogy PCTG product page. https://fiberlogy.com/en/fiberlogy-filaments/pctg/
15. AzureFilm PCTG TDS. https://azurefilm.com/wp-content/uploads/2026/03/PCTG_TDS.pdf
16. COEX CX13 PETG TDS. https://cdn.shopify.com/s/files/1/0603/1795/8327/files/COEX_TDS_CX13-PETG_03-11-20_REV_2.0.pdf
17. CNC Kitchen, Essentium PCTG review. https://www.cnckitchen.com/blog/essentium-pctg-review
18. CNC Kitchen, The influence of extrusion temperature on layer adhesion. https://www.cnckitchen.com/blog/the-influence-of-extrusion-temperature-on-layer-adhesion
19. CNC Kitchen, The effect of extrusion width on strength and quality. https://cnckitchen.com/blog/the-effect-of-extrusion-width-on-strength-and-quality-of-3d-prints?format=amp
20. UW-Madison additive manufacturing lab, FFF part bending tests (PETG). https://additive-mfg.me.wisc.edu/?p=2774
21. Fatigue of FFF PETG, J. Compos. Sci. 5(3):76 (MDPI). https://www.mdpi.com/2504-477X/5/3/76
22. Bambu Lab wiki, filament guide material table. https://wiki.bambulab.com/en/general/filament-guide-material-table
23. Bambu Lab A1 mini technical data sheet. https://www.3dprintergear.com.au/assets/files/A1%20Mini%20TDS.pdf
24. TAP Plastics, pultruded carbon rods and tubes. https://www.tapplastics.com/image/pdf/Pultruded_Carbon_Rods__Tubes.pdf
25. Goodwinds rods and tubes specs (Aircraft Spruce). https://www.aircraftspruce.com/catalog/pdf/Goodwinds%20RodsTubes%20Specs.pdf
26. Rock West Composites, pultruded rod 0.125 in, 47316-L96. https://www.rockwestcomposites.com/47316-l96.html
27. DragonPlate carbon rod 3 mm x 48 in. https://dragonplate.com/dragonplate-carbon-rod-3mm-x-48
28. Easy Composites, carbon fibre pultrusions TDS. https://media.easycomposites.eu/datasheets/EC-TDS-Carbon-Fibre-Pultrusions.pdf
29. Easy Composites, 6 mm (4 mm) woven finish roll-wrapped tube. https://www.easycomposites.eu/6mm-woven-finish-carbon-fibre-tube
30. Easy Composites, woven finish tube TDS. https://media.easycomposites.eu/datasheets/EC-TDS-Carbon-Fibre-Woven-Finish-Tube.pdf
31. Rock West Composites, unidirectional roll-wrapped tube 46319. https://www.rockwestcomposites.com/46319
32. Easy Composites, carbon fibre tubes explained. https://www.easycomposites.co.uk/learning/carbon-fibre-tubes-explained
33. Engineering Mechanics 2017 paper citing ACI 440.1R-03 creep-rupture limits (CFRP 0.55, AFRP 0.30, GFRP 0.20). https://engmechx.it.cas.cz/improc/2017/0322.pdf
34. FDOT FRP workshop, infrastructure endurance limits (ACI 440, CSA, AASHTO factors). https://fdotwww.blob.core.windows.net/sitefinity/docs/default-source/content/structures/innovation/fdot-2018-winter-frp-rc-workshop/6-infrastructure-endurance-limits.pdf?sfvrsn=c552aeb_0
35. 3M Scotch-Weld 2216 B/A technical data sheet. https://multimedia.3m.com/mws/media/153955O/3m-tm-scotch-weld-tm-epoxy-adhesive-2216-b-a.pdf
36. Loctite AA H8000 technical data sheet. https://datasheets.tdx.henkel.com/LOCTITE-AA-H8000-en_GL.pdf
37. Hackaday, Comparing adhesives for gluing PETG prints (Cosel's tests). https://hackaday.com/2025/01/30/comparing-adhesives-for-gluing-petg-prints
38. Welding in the World 2025, adhesively bonded joints of printed PLA, PETG, ABS and ASA with PU, epoxy, acrylic and MMA. https://link.springer.com/article/10.1007/s40194-025-02048-9
39. MIT thesis, bonded carbon tube to aluminium insert joints. https://dspace.mit.edu/bitstream/handle/1721.1/74433/813136157-MIT.pdf
40. Materials 14(8):1977, bonding gap control for carbon tube and aluminium insert joints. https://www.mdpi.com/1996-1944/14/8/1977/htm
41. University of Waterloo Robotics Team wiki, Connecting CF tubes. https://uwaterloo.atlassian.net/wiki/spaces/UWRT/pages/33964069714/Connecting+CF+Tubes
42. Rock West Composites, bond prep and simple composite bonding instructions. https://www.rockwestcomposites.com/shop/materials-tools/resins-adhesives/bond-prep
43. Permabond, how to prevent stress cracking. https://permabond.com/prevent-stress-cracking
44. ITW Plexus guide to bonding (Curbell). https://www.curbellplastics.com/wp-content/uploads/2022/11/ITW-Polymers-Adhesives-Plexus-Adhesives-Guide-to-Bonding.pdf
45. Spaggiari and Denti 2019, adhesively bonded joints with polymeric AM (ABS, Hysol 3422 vs Hybrid 4090). https://iris.unimore.it/retrieve/4b8ebaab-dc53-4dd3-ab45-97603a84a55b/spaggiari-denti-2019-mechanical-strength-of-adhesively-bonded-joints-using-polymeric-additive-manufacturing.pdf
46. Polymers 17(6):768, Araldite epoxies on printed ABS and PLA. https://www.mdpi.com/2073-4360/17/6/768
47. PMC8069302, sanding and plasma treatment of printed ABS and PLA for bonding. https://pmc.ncbi.nlm.nih.gov/articles/PMC8069302
48. Ifremer, adhesive joint thickness effects (Arcan tests). https://archimer.ifremer.fr/doc/00000/6638/5835.pdf
49. Polymers 15(7):1660, pin-bearing strength of AM polymer parts. https://www.mdpi.com/2073-4360/15/7/1660/htm
50. Wikipedia, Shore durometer (Gent formula). https://en.wikipedia.org/wiki/Shore_durometer
51. UltiMaker TPU 95A TDS. https://um-support-files.ultimaker.com/materials/2.85mm/tds/TPU-95A/TDS-TPU95A-V2.01-250915.pdf
52. NinjaTek Cheetah 95A data sheet (mirror). https://plahunter.pages.dev/data-sheets/ninjatek/tpu-cheetah
53. PMC8540301, printed TPU infill, damping and energy absorption. https://pmc.ncbi.nlm.nih.gov/articles/PMC8540301
54. Freudenberg FST 95 AU V149 TPU data sheet. https://products.fst.com/medialibrary/materialdatasheets/95%20AU%20V149_en.pdf
55. Covestro, mechanical properties of TPU. https://solutions.covestro.com/it/highlights/articles/theme/product-technology/mechanical-properties-tpu
56. University of Arizona optomechanics tutorial, elastomer isolators (shape factor, linear limits, G about E/3). https://wp.optics.arizona.edu/optomech/wp-content/uploads/sites/53/2016/10/521_Tutoral_Hopkins.pdf
57. CNC Kitchen, tips and tricks for heat-set inserts. https://www.cnckitchen.com/blog/tipps-amp-tricks-fr-gewindeeinstze-im-3d-druck-3awey
58. CNC Kitchen threaded inserts M3 standard, dimension table (3DJake). https://3djake.com/cnc-kitchen/threaded-inserts-m3-standard
59. Sculpteo, pull-out resistance of threaded inserts. https://www.sculpteo.com/en/3d-learning-hub/design-guidelines/pull-out-resistance-of-threaded-inserts-testing-and-results/
60. Threaded inserts white paper V1 (pull, cyclic and torque tests in PA12, PLA, Onyx, PETG). https://felix-manley-n4jm.squarespace.com/s/Threaded-Inserts-White-Paper-V1.pdf
61. SPIROL, how to select a threaded insert for your 3D printed assembly. https://www.spirol.com/resources/white-papers/how-to-select-a-threaded-insert-for-your-3d-printed-assembly/
62. SPIROL, inserts for 3D printed assemblies (PDF). https://www.spirol.com/assets/files/inserts-for-3d-printed-assemblies-us.pdf
63. PMC7918060, PETG horizontal vs vertical strength and heat treatment. https://pmc.ncbi.nlm.nih.gov/articles/PMC7918060
64. Polymers 16(14):2020, PETG print parameters vs flexural properties. https://www.mdpi.com/2073-4360/16/14/2020
65. Repo note (internal, not reopened for this file): `claude/bambu-materials-research.md`, Bambu A1 mini filament and AMS lite compatibility.
66. Polymers 17(22):3020, adhesives on MJF PA12 (interface failure). https://www.mdpi.com/2073-4360/17/22/3020
67. Accu, threaded insert hole size charts for PLA, PETG and resin. https://accu-components.com/us/p/488-threaded-insert-hole-size-charts-for-3d-printing-pla-petg-resin
68. Polymers 17(15):2075, creep of FFF PETG (abstract only readable). https://www.mdpi.com/2073-4360/17/15/2075
