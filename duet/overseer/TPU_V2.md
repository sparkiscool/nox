# Overseer V2: the best TPU shock absorption (5 Dec)

Spark, 4 Dec: "the overseer v2 is the one with the tpu shock absorbtion so keep working on that one with the most optimal
design", with the bumpers kept, every design choice researched and tested ("We need to stop comparing one or two structures"),
and durability scored ("those rubber and bungee stuff are going to degrade"). Spark, 5 Dec: "we don't need bumpers on the none
bottom nodes I mainly worry about landing" and "A bit sticking out is okay I am not expecting much collision outside landing".
So the top ring is bare (`v2.py` TOP_RING) and the eight feet B0 to B7 are the TPU landing gear this study optimises.

Tags: P published, M mesh, C CAD, E estimate, F frame model (landing model v2). Grams are E unless tagged.

## 1. The answer

**The pick: Y01, crown 33, 15 % one rate; front corners stop under 16; sides 20 % one rate** (TPU 95A honeycomb columns on today's faces, plates and screws; the top ring bare). On the screen the four crown 33 options tie at 63.7 cm (F), twice today's 32.7. In the full model all of them stop first at the velcro pack strap on a rear 30 deg landing, 51.0 cm for Y01 (F): the pack carrier's strap, not the feet. On its own joints Y01 holds to 63.6 cm with every case dropped and bracketed, the only finalist whose full run left nothing open. The screen's 3 % rule named Y05 (0.2 g lighter, its stop 2 mm taller); its feet stop at 58.3 cm in the full model with cases still open, so Y01 takes the pick (DEFAULT).

| | Today's feet | The pick |
|---|---|---|
| Safe landing height, screen (F) | 32.7 cm (20 deg tilt) | 63.7 cm (one rear corner foot) |
| Safe landing height, full model with the eight 30 deg tilts (F) | 32.6 cm | 51.0 cm (the velcro pack strap) |
| The feet's own limit, full model (joints, F) | 32.6 cm | 63.6 cm (every case resolved) |
| Flat landing (F) | 53.8 cm | 128.3 cm |
| Side hit, safe speed (F) | 2.19 m/s | 1.78 m/s |
| Skid onto one foot, safe speed (F) | 3.33 m/s | 1.71 m/s |
| Bounce from 30 cm (F) | 9.2 cm | 7.0 cm |
| Whole drone (F model; drawn 2283.1 g with today's feet, M) | 2276.9 g | 2291.3 g (+14.4) |
| Durability (E) | | densifying: 3000 landings, 5 % a year, pass |
| Ride height (C) | | +11.6 mm |

Against V2 as drawn with its top domes (2353.9 g, M): the top ring bare saves 70.8 g (M: eight domes with their PCTG plates, 16 M3 x 12 and 16 Ruthex M3 inserts, 50.6 g; the eight T nodes without seats, 21.1 g; the rods 0.9 g longer), and the pick's feet add +14.4 g (E), so the drone ends 56.4 g lighter.

**Runners-up.**
- Y06, crown 33, 15 % one rate; front corners and sides 20 % one rate: screen 63.7 cm (30 deg tilt), flat 123.4, 2291.6 g, life plateau; full model 63.3 cm, the feet's own 63.3 cm with 11 failing cases left unladdered. It lost on proof, not on height: the same crown and sides without the stop, plateau life (1e4 landings, E) and 0.3 g heavier; its full run stopped at 63.3 cm on a side tie's socket but left eleven cases that failed its 78.3 cm confirm drop (the strap among them) undropped, so its number is not proven. The best open candidate if the coupons favour the plateau foot.
- Y04, crown 29, 5 mm at 15 % over 17 %; sides 22 % one rate: screen 59.5 cm (30 deg tilt), flat 108.8, 2286.6 g, life plateau; full model 50.9 cm, the feet's own 50.9 cm with 7 failing cases left unladdered. It lost on margin: 4.7 g lighter and 4 mm shorter, but its full run stops at 50.9 cm on the joint HL+-B0 at the front corner node (its own joints, no headroom over the strap) with seven cases open, and its side hit (1.68 m/s) and skid (1.59 m/s) margins are the thinnest of the finalists.

## 2. How every option was tested

**The drone.** V2 with the joint study's pick (`overseer+j`) and the top ring bare: 2276.9 g with today's feet (F; the drawn V2
reads 2283.1 g, M). The landing model is landing model v2 (`duet/tests/landing_model.py`, dynamic, Newmark) with the soft mount
tooling (`duet/tests/soft_mount.py`, `soft_mount_field.py`): every member, joint and the velcro pack strap is checked against its
capacity at every step; a foot is a force curve along its axis (its law). A bare top node meets the ground or a wall itself, 5.5
out along its old dome axis (C).

**The layer rule.** A printed socket loaded across its layers keeps 0.585 of its in-plane capacity (frame.Model's layer rule,
from each part's print direction). The field pins those directions (`duet/results/tpu2/print_dirs.json`, the assembly and
meshes the first rows ran on), since the V2 rebuild left the landing assembly naming a node mesh that is gone and the rule then
switches itself off. The first GitHub batch (run 47503147212) ran with it off, so its numbers read the joints up to 1.7 x too
strong; they are kept in `duet/results/tpu2/gh_layers_off/` as a record and are not used.

**The laws.** Each foot is a part spec (`tpu2.py`): footprint, crown height, pattern and a stack of infill layers from the crown
down, plus an optional stiff stop (a slicer modifier cylinder low in the column) or a stepped top. Its force curve comes from
the 4 Dec bumper study's column model (`duet/bumpers/v3.py`: every column crushed as layers in series, the honeycomb's
first-crush peak 1.5 x the plateau, a column over air capped), generalised to n layers, stops and steps (E). Today's foot
through the general rule gives 2.05 / 2.32 / 2.58 J below 300 / 600 / 1000 N, the same as v3's own (E: the new rule is the old
one). Grams: TPU skin, the solid zone under the plate and each layer's core at its infill, plus the PCTG plate, two M3 x 12 and
two Ruthex M3 (E). A per-node foot (`feet_at`) is a second spec on a mirror pair of nodes, with the same crown so the rim stays
level.

**The cases.** Five governing landings, each from 30 cm first, then real drops until the safe height is bracketed (the lowest
case always, every case within 1.3 x the lowest, up to four drops): a 20 deg and a 30 deg tilted landing on the corner foot
(az 135), the two one-foot landings at 30 deg (XB2, XB1), and the flat landing on all eight feet. The safe landing height is the
lowest of the five (F). The leading rows were then refined: a bracket wider than 1.2 x got a drop inside it, and every case
not yet dropped that high was dropped once at the row's governing height (a stop that engages makes a one-drop estimate read
high, so no row keeps one). Side hits: front and side walls at
1.5 m/s, safe speed = 1.5 / u (F). A soft mount adds its modes.

**The skid.** The landing model's one-node corners are a hit mostly sideways onto one foot (72 deg off vertical): a landing
while drifting. With the top domes on, the top ring took them; with the top ring bare the side feet B1 and B5 touch first,
and a taller foot is a longer lever on the side tie's socket in the cage node (B1-CS+). X06's full run found it: 13.3 cm,
1.62 m/s, where the five landings above read 69.6 cm. So every option is also dropped onto each one-node corner at 1.5 m/s
(11.5 cm, Spark's speed cap, the same as the walls; `tpu2_field.py skid1`), safe speed = 1.5 / u (F), and fails above u 1.

**The finalists** go through the full landing model v2 run (`run_v2`: a quasi-static pass, a dynamic screen of every case with
the eight 30 deg tilts, the worst three confirmed), the rebound from 30 cm and five wall directions (`tpu2_field.py final`).
The finals run after the skid probe (Y01's and later) leave the corners to the skid above, so their height is the landings
up to 30 deg on every azimuth; F00 and X06 ran with them, and F00's corners do not govern, so today's full number compares.

**The score.** Safe landing height per kg of drone (cm / kg, F): a landing carries m g h, so height per mass ranks hit tolerance
per gram. Gates: durability (section 3), both side hits and the skid at 1.5 m/s. Within 3 % of the best score the lightest wins
(DEFAULT). The runners-up are the best of two other designs (a different stop, step, per-node layout or form, not the pick a
few mm taller), each the lightest within 3 % of its design's best.

**The full model decides.** The screen names the finalists; their full runs pick. Every tall foot stops first at the velcro
pack strap on a rear 30 deg landing near 51 cm (F), a part of the pack carrier and the same for each of them, so the feet are
rated on their own limit: the lowest dropped case that is not the strap, per kg. A full run drops its worst three cases until
they are bracketed; a case that failed the confirm drop but was not dropped again has no height, so a final that leaves one
open is unproven and never outranks a resolved one (DEFAULT). Within 3 % the lightest.

**Not tested, and why.**
- Top domes (T01 to T04 in the first screen: tops at 15 %, crown 15, four tops, bellows): gone with the top ring (Spark 5 Dec).
- The limit strap: a strap stops a sprung section from extending (rebound); a pad has nothing to extend. The rebound is
  reported per finalist instead (TPU's hysteresis, eta 0.5 in the model, E).
- Rubber, bungee and elastomers other than TPU: Spark's TPU rule (feet, skids, strips and bumpers only) and his 4 Dec
  "rubber and bungee stuff are going to degrade". The one non-TPU soft mount (I07) is a reference only.

## 3. Durability: what the sources say, and the rule used

Spark, 4 Dec: "but those rubber and bungee stuff are going to degrade and not withstand". So every option carries a durability
verdict next to its landing number, and a fail greys it out of the pick. Sources first (P), then the rule (E).

| Source | What it tested | What it found (P) | Used for |
|---|---|---|---|
| Bates, Farrow, Trask 2016, Materials & Design 112: [Bath portal](https://researchportal.bath.ac.uk/en/publications/3d-printed-polyurethane-honeycombs-for-repeated-tailored-energy-a/) | FFF TPU hexagonal honeycombs, relative density 0.18 to 0.49, out of plane | repeated compressions to densification without failure; elastic recovery; efficiency up to 0.36 | the plateau and densifying classes: a honeycomb pad survives repeated full crushes |
| Bates et al. 2019, graded TPU honeycombs: [Bristol PDF](https://research-information.bris.ac.uk/ws/files/183973872/1_s2.0_S0264127518308256_main.pdf) | 50 cycles at 10 to 50 % peak strain; 10 rising impacts on a drop tower | TPU strain-softening makes samples softer over repeated cycles; graded beat uniform up to densification; no failures reported | graded and two-step options behave the same as one-rate ones for life |
| Gavazzoni, Foletti, Pasini 2021, JMPS: [PoliMi PDF](https://re.public.polimi.it/bitstream/11311/1206194/4/MPS-D-21-00462_R1.pdf) | TPU 90A (MJF) triangular and hexagonal honeycombs, 50 compression cycles | hexagonal response stabilises after 15 to 20 cycles; minimum stress about 30 % under the first plateau; base material permanent set about 0.05 strain | softening: the first crushes cost 10 to 40 %, then stable; pre-crush every pad |
| Bustihan, Hirian, Botiz 2025, Polymers 17(22) 3035: [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC12656569/) | TPU 95A, 85A, 70A printed honeycombs, 20 mm tall, 3 out-of-plane compressions | 95A hexagonal returned to its shape after 3 cycles; peak and plateau stress fell each cycle (no figures given); circular 95A cells broke walls | the same softening; hexagonal (honeycomb) over round cells |
| Hatamleh et al. 2021, MRS Communications: [NSF PAR](https://par.nsf.gov/servlets/purl/10291876) | printed rubber (polyurethane-like, DLP) BCC lattices, 40 % strain at 1 Hz | every lattice intact after 1e4 cycles (one design after 1e5, by X-ray CT); peak stress down 37 to 63 % by 1e4 | the life floor: 1e4 full-strain cycles without breaking, with a large softening |
| Rigotti, Dorigato, Pegoretti 2021, J Appl Polym Sci 138 e49704: [UniTN PDF](https://pegoretti.dii.unitn.it/resources/Untitled-Folder/Papers/254-Rigotti-Low-cylcle-fatigue-PU_JAPS-2021.pdf) | FDM-printed TPU (Desmopan), tensile low-cycle fatigue at 0.3 to 0.9 of the break stress | broke after 70 cycles at 0.9; no failure in 1000 cycles at 0.7 and under; most of the hysteresis is in the first cycle | the densifying class: a wall loaded near its limit still makes 1000 cycles |
| Wang, Tang, He, Wang 2023, Polymers 15(4) 899: [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC9958809/) | moulded TPU 80A, tension-tension R 0.1, 1e3 to 1e7 cycles | fatigue strength 23 MPa at 1e3, 10 MPa at 1e7 cycles; cyclic creep over 250 % at 1e5 | the screw-head pinch: a wall over a head runs at local strains past this, so a bottomed pad gets under 1e3 |
| Miske, Emery, Brown, Lipton 2025, SFF: [UT PDF](https://utw10945.utweb.utexas.edu/sites/default/files/2025/9%20Compression%2C%20Shear%2C%20and%20Flexural%20Durability%20of%20V.pdf) | printed TPU 85A foams, 220 N cyclic compression, to 1e5 cycles | modulus reported after 1e5 cycles; low-density samples stiffened as they set; no failures reported | soft printed TPU survives 1e5 load cycles |
| Bruere, Lion, Holtmannspoetter et al. 2023, Prog Addit Manuf 8: [Springer](https://link.springer.com/article/10.1007/s40964-023-00418-7) | printed TPU 70A held at 70 % stretch for 6 h | half the stress relaxed in 52 to 92 s | a preload held by TPU does not stay: the preloaded soft mount fails |
| BASF Elastollan range chart: [BASF PDF](https://download.basf.com/p1/8a8082587fd4b608017fd6411cdd6d63/en/Elastollan%3Csup%3E%C2%AE%3Csup%3E_%E2%80%93_Thermoplastic_Polyurethane_Elastomers_%28TPU%29_-_Product_Range_Range_Chart_English.pdf) | moulded 95A grades, ISO 815-1 | compression set 25 to 30 % at 23 C / 72 h, 45 to 50 % at 70 C / 24 h; UV-stabilised grades exist | a part that carries load all the time (an isolator) sags; feet carry 0.005 MPa at rest, so they do not |
| Covestro, TPU mechanical properties: [Covestro](https://solutions.covestro.com/it/highlights/articles/theme/product-technology/mechanical-properties-tpu) | ester TPUs | compression set 45 to 55 % at 70 C / 24 h, special grades 30 to 35 % | the same, a second maker |
| Birmingham, compression set of TPU: [Birmingham](https://research.birmingham.ac.uk/en/publications/compression-set-of-thermoplastic-polyurethane-under-different-the/) | TPU at 20 to 80 C, 10 and 25 % strain, up to 10 weeks, dry and wet | temperature drives the set (a jump between 70 and 80 C); water adds set; 70 C for 10 weeks alone changed nothing but the drying | keep the drone out of a hot car; heat, not strain, sets TPU |
| ETPU ageing study, Polymers 2025: [PMC](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC12030128/) | expanded TPU, 80 C oven, xenon lamp, outdoor exposure to 671 days | tensile strength -9 % after 28 d at 80 C, -42 % after 28 d xenon, -59 % after 671 d outdoors; modulus up slightly; life about two years outdoors | UV is the real ager: the feet live in a box and fly a few hours; the wall shades the core |
| ETPU over temperature, 2024: [Springer](https://link.springer.com/article/10.1186/s40712-024-00149-9) | expanded TPU, -50 to 120 C | modulus 0.87 MPa at 23 C, 0.82 at 40 C, 1.19 at -20 C; plateau flat from -20 to 40 C, falls above 80 C | a cold morning makes the pads about a third stiffer (land lower), a hot day changes little |
| Bambu TPU 95A data sheet: [Bambu PDF](https://cdn.shopify.com/s/files/1/0645/5876/0155/files/Bambu_TPU_95A_Technical_Data_Sheet.pdf) | the filament | 95A; modulus 9.2 MPa XY, 7.8 Z; no UV or ageing data; ether or ester not stated; do not anneal | the material every option prints in |

**The rule (E, from the rows above).**
- **Life class at the design landing (30 cm, the deepest foot crush of the five landings, F):**
  - plateau (the crush stays before the densification knee): 1e4 landings (Bates 2016, Hatamleh 2021);
  - densifying (past the knee, short of the screw heads): 3e3 (Bates 2016; Rigotti 2021: 1000 cycles at 0.7 of break, no failure);
  - bottomed (onto the screw heads): 5e2 (the wall pinched over a head, local strain past the fatigue data).
- **Stiffness lost in a year:** 5 % for a walled pad (the wall shades the core; Mullins softening is taken out by pre-crushing);
  12 % for an open lattice (no wall, every strut in the light); 8 % for a TPU isolator that carries the core all the time
  (compression set, BASF, Covestro); 50 % for an isolator held preloaded (Bruere 2023).
- **Fail (DEFAULT):** under 1000 full-energy landings, or over 10 % stiffness lost in a year.
- **Everything new:** pre-crush every pad 30 times by hand before fitting (the first 15 to 30 crushes take the 10 to 40 %
  softening; the model's laws are the stable ones). Keep the drone under 70 C (a closed car in summer goes past it).

## 4. The field (bare top ring, F; grams E)

Every option on the same drone, safe landing height first (the lowest of the five landings), its governing landing, the flat landing, the side hit's safe speed, grams of the whole drone, the life class, and the score (cm per kg). A grey row in the picture fails durability or a gate. The first screen ran on V2 with its top domes (`duet/results/tpu2/screen_topped/`, 11 options, today's foot 30.1 cm there); the bare top ring changes the order (R11, a stop in every foot, led there at 71.0 cm and lands 45.1 bare), so every number here is the bare drone's. A c after a landing height: every case was dropped at that height (the refined, confirmed rows); the others carry the screen's estimate.

| Id | Family | Option | Landing cm | Governs | Flat cm | Side m/s | Skid m/s | g | Life | Score |
|---|---|---|---|---|---|---|---|---|---|---|
| I07 | soft mount | full flyability k8 | 69.8 c | 20 deg tilt | 71.0 | 4.27 | 4.60 m/s | 2354.5 | plateau | 29.6 |
| Y01 | per node | crown 33, 15 % one rate; front corners stop under 16; sides 20 % one rate | 63.7 c | one rear corner foot | 128.3 | 1.78 | 1.71 m/s | 2291.3 | densifying | 27.8 |
| Y05 | per node | crown 33, 15 % one rate; front corners stop under 18; sides 20 % one rate | 63.7 c | 30 deg tilt | 128.3 | 1.78 | 1.71 m/s | 2291.1 | densifying | 27.8 |
| Y06 | per node | crown 33, 15 % one rate; front corners and sides 20 % one rate | 63.7 c | 30 deg tilt | 123.4 | 1.78 | 1.71 m/s | 2291.6 | plateau | 27.8 |
| Y02 | per node | crown 33, 15 % one rate; front corners stop under 16; sides 22 % one rate | 63.7 c | 30 deg tilt | 106.3 | 1.48 | not run | 2292.0 | densifying | 27.8 |
| Y04 | per node | crown 29, 5 mm at 15 % over 17 %; sides 22 % one rate | 59.5 c | 30 deg tilt | 108.8 | 1.68 | 1.59 m/s | 2286.6 | plateau | 26.0 |
| R04 | height | crown 33, 5 mm at 15 % over 20 % | 57.6 | one side foot | 59.8 | 2.34 | not run | 2293.9 | plateau | 25.1 |
| R05 | footprint | crown 29, footprint 12 | 57.1 | 20 deg tilt | 106.7 | 2.25 | not run | 2278.9 | plateau | 25.1 |
| Y03 | per node | crown 29, 5 mm at 15 % over 17 %; sides 20 % one rate | 56.4 c | 30 deg tilt | 91.2 | 2.01 | 1.95 m/s | 2286.1 | plateau | 24.7 |
| I06 | soft mount | full tpu flex k8 preload 15 | 55.6 c | one side foot | 55.7 | 3.72 | 3.91 m/s | 2351.3 | plateau (fail) | 23.6 |
| F21 | height | crown 29 | 53.5 | flat | 53.5 | 2.36 | not run | 2287.9 | plateau | 23.4 |
| X03 | per node | crown 29, stop under 14; sides 15 % one rate | 53.0 | 30 deg tilt | 85.3 | 2.34 | not run | 2286.9 | densifying | 23.2 |
| R14 | height | crown 33, 15 % one rate | 51.2 | one side foot | 150.0 | 2.41 | not run | 2288.2 | plateau | 22.4 |
| R10 | two-step | crown 29, 15 %, stop 30 % under 12 mm | 50.9 | one side foot | 76.1 | 2.24 | not run | 2288.9 | densifying | 22.2 |
| X04 | per node | crown 29, stop 35 % under 15; sides 15 % one rate | 50.2 | 30 deg tilt | 68.2 | 2.33 | not run | 2287.7 | densifying | 21.9 |
| R03 | height | crown 33, 5 mm at 15 % over 18 % | 48.0 | one side foot | 129.8 | 2.37 | not run | 2291.6 | plateau | 20.9 |
| F20 | height | crown 25 | 47.4 | 20 deg tilt | 57.2 | 2.26 | not run | 2282.3 | plateau | 20.8 |
| R09 | two-step | crown 29, 15 %, stop 30 % under 14 mm | 46.6 | one side foot | 75.3 | 2.24 | not run | 2288.1 | densifying | 20.4 |
| I01 | soft mount | full tpu flex k8 | 47.0 c | flat | 47.0 | 4.40 | 4.69 m/s | 2351.3 | plateau | 20.0 |
| R13 | height | crown 29, 15 % one rate | 45.6 | 30 deg tilt | 63.8 | 2.34 | not run | 2283.2 | plateau | 20.0 |
| I02 | soft mount | full tpu flex k16 | 46.3 c | flat | 46.3 | 3.72 | 3.85 m/s | 2351.3 | plateau | 19.7 |
| R11 | two-step | crown 33, 15 %, stop 30 % under 16 mm | 45.1 | one side foot | 79.8 | 2.29 | not run | 2293.9 | densifying | 19.7 |
| I03 | soft mount | full tpu sleeve k8 | 46.0 c | flat | 46.0 | 4.00 | 3.84 m/s | 2348.5 | plateau | 19.6 |
| F24 | height | crown 25, 5 mm at 15 % over 22 % | 44.2 c | 20 deg tilt | 50.0 | 2.28 | 3.33 m/s | 2283.8 | plateau | 19.4 |
| X10 | per node | crown 37, stop 30 % under 20; sides 15 % one rate | 44.2 c | one side foot | 111.2 | 2.48 | 2.81 m/s | 2297.6 | plateau | 19.2 |
| R08 | two-step | crown 29, 15 / 17 %, stop 30 % under 17 mm | 44.0 c | one side foot | 80.6 | 2.29 | 1.78 m/s | 2288.4 | plateau | 19.2 |
| R02 | height | crown 29, 8 mm at 15 % over 18 % | 41.2 c | one side foot | 127.9 | 2.28 | 3.12 m/s | 2285.6 | plateau | 18.0 |
| F26 | footprint | footprint 16 on a face r 13.2 | 40.4 c | 20 deg tilt | 45.0 | 2.29 | 3.33 m/s | 2286.2 | plateau | 17.7 |
| R12 | two-step | crown 33, 15 %, stop 30 % under 18 mm | 40.2 | one side foot | 79.6 | 2.29 | not run | 2293.2 | densifying | 17.5 |
| X15 | per node | crown 33, 15 % one rate; front corners stop 35 % under 16 | 40.1 c | one side foot | 105.3 | 2.40 | 2.53 m/s | 2290.1 | densifying | 17.5 |
| X01 | per node | crown 33, stop under 18; sides 15 % one rate | 40.0 c | one side foot | 100.1 | 2.40 | 2.52 m/s | 2292.0 | densifying | 17.4 |
| R01 | height | crown 29, 5 mm at 15 % over 17 % | 39.8 c | one side foot | 129.4 | 2.29 | 2.65 m/s | 2285.1 | plateau | 17.4 |
| X07 | per node | crown 33, 15 % one rate; front corners stop under 16 | 39.7 c | one side foot | 150.0 | 2.40 | 2.53 m/s | 2289.7 | densifying | 17.3 |
| X02 | per node | crown 33, stop under 16; sides 15 % one rate | 39.7 c | one side foot | 89.9 | 2.40 | 2.52 m/s | 2292.5 | densifying | 17.3 |
| X08 | per node | crown 33, stop 35 % under 18; sides 15 % one rate | 39.6 c | one side foot | 89.9 | 2.40 | 2.52 m/s | 2293.2 | densifying | 17.3 |
| R15 | two-step | crown 25, 15 %, stop 30 % under 11 mm | 39.0 | 30 deg tilt | 72.6 | 2.20 | not run | 2283.0 | densifying | 17.1 |
| R07 | height | crown 29, 6 mm at 12 % over 17 % | 38.0 c | one side foot | 56.9 | 2.18 | 2.07 m/s | 2284.3 | plateau | 16.6 |
| F05 | curve | 5 mm at 15 % over 22 % | 37.5 c | 20 deg tilt | 46.9 | 2.20 | 3.33 m/s | 2278.0 | plateau | 16.5 |
| X11 | per node | crown 33, stop under 18; sides stop under 26 | 37.3 c | one side foot | 93.6 | 2.33 | 2.28 m/s | 2292.4 | densifying | 16.3 |
| F09 | two-step | two-step: 3 mm at 15 % over 20 %, stop 35 % under 9 mm | 37.1 c | flat | 37.1 | 2.25 | 3.33 m/s | 2281.0 | plateau | 16.3 |
| R06 | height | crown 25, 5 mm at 15 % over 18 % | 36.8 c | one side foot | 48.5 | 2.23 | 3.33 m/s | 2280.8 | plateau | 16.1 |
| F31 | fuse | today + crush fuse 900 N, 1.8 mm | 36.6 c | one side foot | 45.8 | 2.18 | 3.33 m/s | 2281.7 | densifying | 16.0 |
| I04 | soft mount | lower tpu flex k8 | 36.9 c | flat | 36.9 | 2.68 | 3.09 m/s | 2326.1 | plateau | 15.9 |
| F04 | curve | 3 mm at 15 % over 20 % | 35.2 c | 20 deg tilt | 37.5 | 2.25 | 3.33 m/s | 2277.3 | plateau | 15.5 |
| X13 | per node | crown 29, 15 % one rate; front corners stop 35 % under 14 | 35.2 c | one side foot | 102.0 | 2.33 | 1.92 m/s | 2284.8 | densifying | 15.4 |
| X14 | per node | crown 29, 15 % one rate; front corners stop under 11 | 35.2 c | one side foot | 102.0 | 2.33 | 1.92 m/s | 2284.7 | densifying | 15.4 |
| X06 | per node | crown 29, 15 % one rate; front corners stop under 14 | 35.1 c | one side foot | 102.0 | 2.33 | 1.92 m/s | 2284.4 | densifying | 15.4 |
| F07 | two-step | two-step: 15 / 20 %, stop 30 % under 9 mm | 34.4 c | 20 deg tilt | 43.0 | 2.19 | 3.33 m/s | 2279.4 | densifying | 15.1 |
| F22 | height | crown 25, two-step: stop 35 % under 11 mm | 34.2 c | one side foot | 42.8 | 2.26 | 3.33 m/s | 2286.8 | plateau | 15.0 |
| F23 | height | crown 29, two-step: stop 40 % under 13 mm | 34.0 c | one side foot | 42.5 | 2.36 | 1.50 m/s | 2295.0 | densifying | 14.8 |
| F27 | place | feet vertical | 33.6 c | one side foot | 42.9 | 1.88 | 3.33 m/s | 2276.9 | densifying | 14.8 |
| F00 | curve | today: 5 mm at 15 % over 20 % | 32.7 | 20 deg tilt | 53.8 | 2.19 | 3.33 m/s | 2276.9 | densifying | 14.4 |
| F29 | count | 7 feet (no XB3) | 32.5 c | 20 deg tilt | 42.1 | 2.18 | 3.33 m/s | 2270.0 | densifying | 14.3 |
| F06 | curve | 8 mm at 15 % over 25 % | 32.5 c | 20 deg tilt | 40.6 | 2.14 | 3.33 m/s | 2278.5 | plateau | 14.3 |
| F11 | graded | graded 12 / 18 / 24 % | 30.2 c | 20 deg tilt | 45.2 | 2.12 | 3.33 m/s | 2277.8 | densifying | 13.3 |
| F08 | two-step | two-step: 15 / 20 %, stop 40 % under 10 mm | 30.2 c | one side foot | 53.1 | 2.20 | 3.33 m/s | 2281.3 | densifying | 13.2 |
| F03 | curve | 7 mm at 15 % over 20 % | 28.2 c | 20 deg tilt | 72.8 | 2.14 | 3.33 m/s | 2276.5 | densifying | 12.4 |
| F10 | two-step | two-step, parallel: ring 20 %, centre 35 % 4 low | 28.2 c | one side foot | 52.5 | 2.19 | 3.33 m/s | 2279.8 | plateau | 12.4 |
| F30 | count | 6 feet (no XB1, XB5) | 27.8 c | 20 deg tilt | 67.4 | 1.66 | 3.33 m/s | 2263.2 | densifying | 12.3 |
| F12 | shape | cubic 3D infill, 15 / 20 % | 27.9 c | 20 deg tilt | 71.4 | 2.12 | 3.33 m/s | 2276.9 | densifying | 12.2 |
| R16 | two-step | crown 29, 15 %, stop 35 % under 15 mm | 27.9 | one side foot | 75.3 | 2.24 | not run | 2289.3 | densifying | 12.2 |
| F25 | footprint | footprint 12 | 27.4 c | 20 deg tilt | 59.7 | 2.10 | 3.33 m/s | 2270.8 | densifying | 12.1 |
| F13 | shape | gyroid, 15 / 20 % | 27.0 c | 20 deg tilt | 72.1 | 2.11 | 3.33 m/s | 2276.9 | densifying | 11.9 |
| F15 | shape | bellows wall 1.2 | 26.3 c | flat | 26.3 | 2.33 | 3.33 m/s | 2277.7 | plateau | 11.6 |
| F01 | curve | one rate 20 % | 26.2 c | flat | 26.2 | 2.32 | 3.33 m/s | 2277.9 | plateau | 11.5 |
| F16 | shape | frustum top 10 | 25.8 c | 20 deg tilt | 56.9 | 2.06 | 3.33 m/s | 2271.9 | densifying | 11.4 |
| F02 | curve | one rate 22 % | 25.7 c | flat | 25.7 | 2.26 | 3.33 m/s | 2279.4 | plateau | 11.3 |
| F14 | shape | concentric 30 % | 25.6 c | flat | 25.6 | 1.66 | 3.33 m/s | 2285.6 | plateau | 11.2 |
| F28 | place | feet 30 deg out | 23.8 c | one rear corner foot | 50.9 | 2.93 | 3.32 m/s | 2276.9 | densifying | 10.4 |

**What the field says (F).**
- Height wins while the frame holds: the crown 33 feet (Y01, Y05, Y06) land twice today's height on the screen; past that the side hit and the skid at 1.5 m/s set how stiff the side feet may be (Y02, sides 22 %, fails the side hit at 1.48 m/s).
- The layer rule changes the order: with the printed sockets read across their layers (0.585) the side tie's socket in the cage node and the bottom nodes' joints govern the tilted landings; the first batch without it read those joints up to 1.7 x too strong and is not used.
- A stiff stop in the front corners lands no higher than none (Y01 and Y06 both 63.7 on the screen) but moves the life class from plateau to densifying (3e3 landings, E); both pass durability.
- The first limit of every tall foot is not the foot: the velcro pack strap at about 51 cm on a rear 30 deg landing (F). Today's feet never reach it (32.6 cm).
- The soft core mounts land higher (I07, the non-TPU reference, 69.8 cm) but move the sensor mounts under 100 Hz, and the TPU ones put TPU outside the feet; none is pickable.

## 5. What the pick changes

- **foot** on B2, B3, B4, B7: `duet/overseer/print_tpu2/overseer_v2_foot_tpu2.stl`, `duet/overseer/print_tpu2/overseer_v2_foot_tpu2_solid_modifier.stl` (solid check PASS; its mirror is the same body, solid check PASS); 7.713 g with its plate and screws (E).
- **foot b0 b6** on B0, B6: `duet/overseer/print_tpu2/overseer_v2_foot_b0_b6_tpu2.stl`, `duet/overseer/print_tpu2/overseer_v2_foot_b0_b6_tpu2_solid_modifier.stl`, `duet/overseer/print_tpu2/overseer_v2_foot_b0_b6_tpu2_stop_30_modifier.stl` (solid check PASS; its mirror is the same body, solid check PASS); 8.424 g with its plate and screws (E).
- **foot b1 b5** on B1, B5: `duet/overseer/print_tpu2/overseer_v2_foot_b1_b5_tpu2.stl`, `duet/overseer/print_tpu2/overseer_v2_foot_b1_b5_tpu2_solid_modifier.stl` (solid check PASS; its mirror is the same body, solid check PASS); 8.547 g with its plate and screws (E).

**Stance (C, the drawn V2, columns stretched along their axes).** The crowns stand 11.6 mm lower, so the drone rides 11.6 mm higher: the gap under the lowest middle part (velcro strap aft) 18.7 to 30.3 mm, the CG over the ground 91.9 to 103.5 mm, the tip-over angle 65.7 to 63.4 deg.

**Swap and box (C, the pick).** The pack hangs 31.9 mm over the ground (20.3 today) and the receiver 67.9 mm (56.3): the pack drops 12.0 mm to clear its guides, so the swap path has 11.6 mm more room under it; the swap opening (the receiver + 30 a side, 198 x 107 mm) clears the nearest foot by 64.2 mm, as today. The feet keep today's 28 mm footprint under the same nodes, so V2's plan outline does not change; there is no V2 box in duet yet (nox's catch has a 320 mm mouth, V2's rim is 497 x 559 mm), so the funnel stays a V2 box question.

**In V2.** `v2.py` takes the pick's foot with `TPU2=pick` (its one hook line on RINGS, `tpu2.hook`): the drawn column, its law and grams. The hook gives every bottom foot the main foot's ring (crown 33, honeycomb 15 %). The per-node feet differ only inside: the same body with a stop modifier in B0 and B6 and 20 % in B1 and B5, a slicer setting, so the drawn shape is exact and the hook's grams read 3.1 g light (E); the per-node files are in `print_tpu2/`.

## 6. Drop coupons before the set

`duet/bumpers/print_v3/` (README: the print order, pre-crush, the rig, the expected crush per drop height and the decision). Each foot is dropped on with a 1.0 kg striker from 5 to 50 cm next to today's foot as the control; the set in `duet/overseer/print_tpu2/` is printed only when the pick's coupons crush where their laws say (E).

- pick Y01, foot (B2, B3, B4, B7): `overseer_foot_y01.stl` and 1 modifier, solid check PASS, 5.379 g TPU (E).
- pick Y01, foot b0 b6 (B0, B6): `overseer_foot_b0_b6_y01.stl` and 2 modifiers, solid check PASS, 6.09 g TPU (E).
- pick Y01, foot b1 b5 (B1, B5): `overseer_foot_b1_b5_y01.stl` and 1 modifier, solid check PASS, 6.213 g TPU (E).
- runner-up Y06, foot (B2, B3, B4, B7): `overseer_foot_y06.stl` and 1 modifier, solid check PASS, 5.379 g TPU (E).
- runner-up Y06, foot b0 b1 b5 b6 (B0, B1, B5, B6): `overseer_foot_b0_b1_b5_b6_y06.stl` and 1 modifier, solid check PASS, 6.213 g TPU (E).

## 7. The sensors with the top ring bare (M)

The top domes were the cage's outer points over the sensors. Without them each sensor's depth inside the cage hull (the hull of
the cage node centres and the feet's crown caps, as `design.self_checks` draws it) is, in mm (M, the drawn meshes, the worst
vertex of each sensor; negative is past the hull):

| Sensor | Top domes on | Top ring bare | The hull face it is nearest |
|---|---|---|---|
| Unitree L2 | 15.1 | 3.7 | T0, T7 and the nose node NA |
| Side camera (each) | 23.0 | 11.2 | T1, T2 and the side foot B1 (B5) |
| Rear camera | 5.8 | -7.6 | T3, T4 and the rear foot B3 |

Spark, 5 Dec: "A bit sticking out is okay I am not expecting much collision outside landing", so none was moved: each stays
where it works best. The L2 and the side cameras stay inside by more than the 3 mm DEFAULT; the rear camera's lens corner
stands 7.6 mm past the rear face (a wall coming square at the tail meets it before a node). The drawn bare top nodes pass the
solid check (T0 to T3; T4 to T7 are their mirrors).

## 8. The soft core mount (the alternative, not picked)

The TPU soft core mount (`duet/tests/soft_mount_field.py` forms: the core on TPU flexures or sleeves) was tested alone with today's feet. It is not picked: it puts TPU outside the feet, skids, strips and bumpers (Spark's rule) and it moves the sensor mounts under the 100 Hz rule. It stays here as the alternative.

| Id | Form | Landing cm | Flat cm | Side m/s | Added g | Sensors at 100 Hz | Life |
|---|---|---|---|---|---|---|---|
| I01 | full tpu flex k8 | 47.0 | 47.0 | 4.40 | 74.4 | no | plateau, 8 % a year, pass |
| I02 | full tpu flex k16 | 46.3 | 46.3 | 3.72 | 74.4 | no | plateau, 8 % a year, pass |
| I03 | full tpu sleeve k8 | 46.0 | 46.0 | 4.00 | 71.6 | no | plateau, 8 % a year, pass |
| I04 | lower tpu flex k8 | 36.9 | 36.9 | 2.68 | 49.2 | no | plateau, 8 % a year, pass |
| I06 | full tpu flex k8 preload 15 | 55.6 | 55.7 | 3.72 | 74.4 | yes | plateau, 50 % a year, fail |
| I07 | full flyability k8 | 69.8 | 71.0 | 4.27 | 77.6 | no | plateau, 8 % a year, pass |

## 9. Open questions and what is not verified

- The velcro pack strap limits every tall foot at about 51 cm on a rear 30 deg landing (F). The pack carrier is the other worker's part: a second strap bar or a stronger strap lets the feet reach their own 63.6 cm. For Spark.
- Y06 (no stop, plateau life) is not proven: its full run left eleven cases that failed its 78.3 cm confirm drop undropped. Drop the Y01 and Y06 coupons first (print_v3 README); if the plateau foot crushes as its law says, a final that drops every failing case settles whether it replaces Y01.

## 10. Softer feet (6 Dec)

Spark, 6 Dec: "I think the current tpu feet seems too stiff wouldn't making those softer be better", then "I mainly just don't want
the drone to crack at the nodes", "Yes" to a softer-feet test that picks the feet keeping the nodes furthest from cracking, and
"And then get a few options ready for printing". The 5 Dec field ranked by the safe drop height (the height where the first
joint or the strap reaches capacity). This round ranks by how hard the nodes work at the landings the drone makes every day.

**Why Y01 may be too stiff (our own data, F: the 5 Dec screen of Y01, 30 cm).**
- The front corner foot is already on its stop in the tilted landings: XB0 crushed 14.8 to 15.1 mm at 436 N against its 142 N
  soft plateau (E), and B7-B0 reads 0.58 on the 20 deg tilt (az 135).
- The side feet's 20 % (311 N plateau, E) puts the side tie's socket B1-CS+ at 0.66 on the one-foot landing on XB1.
- The main feet use 5.3 of their 21.6 mm on the flat landing: a quarter of the stroke, so there is room to be softer there.

**What makes a TPU foot protect the frame (research, brief).**
- A pad passes its plateau force to the node while it crushes. For a given energy and stroke the lowest peak is a flat plateau
  that just reaches densification at the design energy: the "shoulder point" of the energy absorption diagram (Gibson and Ashby,
  [MIT 3.054 lecture 16](https://ocw.mit.edu/courses/3-054-cellular-solids-structure-properties-and-applications-spring-2015/d7902e18aed019e6af0651e84a55e703_MIT3_054S15_L16_enab_trans.pdf), P).
  Softer than that and it densifies before the energy is gone, and the force jumps (bottoming); stiffer and it passes more force
  than it needs to. Packaging cushion curves show the same U shape: peak deceleration against static stress falls, bottoms, then
  rises, and C = (G + 1) h / t ties the peak to drop height over pad thickness (Sun et al. 2025, Polymers,
  [PMC12431602](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC12431602/), P).
- Crown height is stroke: at a fixed drop the least possible plateau force falls as 1 / (usable stroke) (the same h / t, P),
  so a taller crown lets the foot be softer without bottoming, at the cost of a longer lever on the node in a side hit or skid
  and a higher CG (X10, crown 37, 5 Dec: the side foot governed, F).
- Infill sets the plateau as about its square (bending-dominated cells, Gibson and Ashby; the v3 law C rho^n, E) but moves the
  densification strain only a little (about 1 - 1.5 rho for a honeycomb, GA97 in `duet/bumpers/v3.py`): halving the infill
  quarters the force and the energy the pad can hold, so softness costs stroke fast.
- Pattern: a honeycomb stacked along the axis has the highest plateau per gram and a first-crush peak (1.5 x, Bustihan 2025 and
  Beloshenko 2021 in v3's SOURCES, P); the 3D patterns (gyroid, cubic, 3D honeycomb) have no peak and a rising plateau that
  densifies a little later (Nace 2021, Leon-Calero 2021, P): a progressive curve spends the first millimetres at a lower force.
- Graded: TPU honeycombs graded soft over firm beat uniform ones up to densification in drop tests (Bates et al. 2019, section 3,
  P): the soft layer takes small landings, the firm one keeps the hard ones off the heads.
- Walls: the column model counts the outer wall and top skin as mass, not load (E); a foot with no wall loses its outer cells to
  buckling (v3's band rule, E) and ages faster in the light (12 % a year against 5 %, section 3, E). The model cannot tell one wall
  loop from two; the bellows (the whole foot a thin wall) is the wall-only end.
- Densification: past about 1 - 1.5 rho the cells touch and the force climbs exponentially (v3, E); a pad can do it many times
  (Bates 2016, P) but its life class drops to "densifying" (3e3 landings, section 3, E), and onto the screw heads to "bottomed".

**The variants (33, crown 33 and honeycomb unless named; feet B2 B3 B4 B7 / front corners B0 B6 / sides B1 B5).** Columns: plateau N
/ energy to 85 % of the stroke J (column model, E); "short" when that energy is under the foot's first share of a 30 cm one-foot
landing (m_eff g h: m_eff 570 g at a front corner, 578 g at a side, 526 g at B2, 858 g at B3, rigid-body
impact, F); TPU g of one main foot (E). The rim stays level (one crown a variant) and every pair is mirrored.

| Id | Family | Feet / front corners / sides | Feet N / J | Corners N / J | Sides N / J | TPU g |
|---|---|---|---|---|---|---|
| Y01 | per node | crown 33, 15 % one rate; front corners stop under 16; sides 20 % one rate | 175 / 3.86 | 142 / 9.38 | 311 / 9.17 | 5.4 |
| S01 | one rate | all feet 5 % | 21 / 0.46 short | 21 / 0.46 short | 21 / 0.46 short | 3.7 |
| S02 | one rate | all feet 8 % | 51 / 1.12 short | 51 / 1.12 short | 51 / 1.12 short | 4.2 |
| S03 | one rate | all feet 10 % | 79 / 1.73 | 79 / 1.73 | 79 / 1.73 | 4.5 |
| S04 | one rate | all feet 12 % | 113 / 2.48 | 113 / 2.48 | 113 / 2.48 | 4.9 |
| S05 | one rate | all feet 15 % | 175 / 3.86 | 175 / 3.86 | 175 / 3.86 | 5.4 |
| S06 | per node | 15 / 15 / 20 % (Y01 without its stop) | 175 / 3.86 | 175 / 3.86 | 311 / 9.17 | 5.4 |
| S07 | per node | 15 / 15 / 17 % | 175 / 3.86 | 175 / 3.86 | 225 / 5.06 | 5.4 |
| S08 | per node | 12 / 12 / 15 % | 113 / 2.48 | 113 / 2.48 | 175 / 3.86 | 4.9 |
| S09 | per node | 12 / 12 / 17 % | 113 / 2.48 | 113 / 2.48 | 225 / 5.06 | 4.9 |
| S10 | per node | 10 / 12 / 15 % | 79 / 1.73 | 113 / 2.48 | 175 / 3.86 | 4.5 |
| S11 | per node | 12 / 15 / 17 % | 113 / 2.48 | 175 / 3.86 | 225 / 5.06 | 4.9 |
| S12 | crown | crown 37, 12 / 12 / 15 % | 115 / 3.08 | 115 / 3.08 | 179 / 4.79 | 5.4 |
| S13 | crown | crown 37, 10 / 10 / 12 % | 80 / 2.15 | 80 / 2.15 | 115 / 3.08 | 5.1 |
| S14 | crown | crown 41, 10 / 10 / 12 % | 81 / 2.54 | 81 / 2.54 | 116 / 3.64 | 5.6 |
| S15 | crown | crown 41, 8 / 8 / 10 % | 52 / 1.64 | 52 / 1.64 short | 81 / 2.54 | 5.1 |
| S16 | pattern | gyroid 14 / 14 / 18 % | 91 / 2.18 | 91 / 2.18 | 151 / 3.63 | 5.2 |
| S17 | pattern | cubic 14 / 14 / 17 % | 95 / 2.25 | 95 / 2.25 | 140 / 3.31 | 5.2 |
| S18 | pattern | adaptive cubic 15 / 15 / 19 % | 94 / 2.25 | 94 / 2.25 | 151 / 4.07 | 5.4 |
| S19 | pattern | 3D honeycomb 14 / 14 / 17 % | 101 / 2.45 | 101 / 2.45 | 149 / 3.61 | 5.2 |
| S20 | pattern | concentric 14 / 14 / 17 % | 116 / 2.67 | 116 / 2.67 | 170 / 4.05 | 5.2 |
| S21 | pattern | grid 13 / 13 / 16 % | 116 / 2.56 | 116 / 2.56 | 176 / 3.86 | 5.0 |
| S22 | pattern | triangles 13 / 13 / 16 % | 127 / 2.79 | 127 / 2.79 | 192 / 4.21 | 5.0 |
| S23 | pattern | tri-hexagon 13 / 13 / 16 % | 121 / 2.66 | 121 / 2.66 | 183 / 4.01 | 5.0 |
| S24 | pattern | cross hatch 13 / 13 / 17 % | 97 / 2.19 | 97 / 2.19 | 165 / 3.72 | 5.0 |
| S25 | pattern | rectilinear 19 / 19 / 24 % | 98 / 2.69 | 98 / 2.69 | 166 / 7.49 | 6.0 |
| S26 | graded | 10 mm at 10 % over 15 %; sides 10 mm at 12 % over 17 % | 80 / 2.63 | 80 / 2.63 | 114 / 3.52 | 5.1 |
| S27 | graded | 8 / 12 / 16 % (0, 8, 16 mm); sides 10 / 15 / 20 % | 79 / 2.51 | 79 / 2.51 | 123 / 4.15 | 5.0 |
| S28 | stop | 12 / 12 / 15 %, each a 25 % stop under 20 | 91 / 3.54 | 91 / 3.54 | 142 / 4.69 | 5.3 |
| S29 | stop | crown 37, 10 / 10 / 12 %, each a 25 % stop under 22 | 64 / 3.90 | 64 / 3.90 | 91 / 4.76 | 5.7 |
| S30 | walls | no wall, open top: 12 / 12 / 15 % | 95 / 2.13 | 95 / 2.13 | 147 / 3.31 | 3.5 |
| S31 | walls | bellows wall 0.8 | 134 / 2.95 | 134 / 2.95 | 134 / 2.95 | 5.1 |
| S32 | walls | bellows wall 0.6 | 77 / 1.70 | 77 / 1.70 | 77 / 1.70 short | 4.5 |

The pattern infills are the honeycomb 12 / 15 % plateau on v3's law (`tpu2_soft.rho_eq`), rounded to whole percent. A layered or
stopped foot runs the general rule, which leaves the honeycomb's first-crush peak out, while a one-rate foot keeps it smeared over
its plateau, so the same infill reads about 0.8 x as stiff above a stop or in a graded foot (Y01's corner 142 N against its main
foot's 175 N, both 15 %, E). The coupon drops settle which is right.

**How each is scored (`duet/overseer/tpu2_soft.py`, landing model v2 on overseer+j with the top ring bare and the layer rule
pinned, F).**
- **The nodes (the main score):** 30 cm onto flat, 10 / 20 / 30 deg tilts at all eight azimuths, and one foot first at 30 deg on
  each of the eight feet (33 drops). For each drop the worst node or joint utilisation: every socket's glue pull-out, bearing and
  moment with the 0.585 layer rule, the printed bodies' stress and the through-bore glue, against CAP_V2. The score is the worst
  over all 33; lower is further from cracking. Y01 runs in the same set as the baseline.
- **The velcro pack strap:** its peak over the 33, scored as it is held today (the carrier worker is rethinking it).
- **Bottoming out hard (DEFAULT):** any foot in any of the 33 crushed past 85 % of its stroke to the screw heads, or its force
  over 1.5 x the force 2 mm less crushed once past 4 mm (a steep part of its curve: densifying, or a stop just reached).
- **Safe landing height:** the three worst cases (any check) and the nodes' worst case laddered until the utilisation reaches 1
  (secant in sqrt(h), up to 150 cm), then every case within 0.6 of the worst dropped once at that height and laddered if it fails:
  the height for anything (strap included) and for the nodes alone.
- **Side and front hits at 1.5 m/s, the skids onto one foot at 1.5 m/s** (must pass), **the bounce** from 30 cm, **grams** (the
  whole drone, F model masses with E foot grams), **ride height** against Y01 ((crown - 33) x cos 15 deg, C), **durability**
  (section 3's rule on the deepest crush of the 33, E).
- **The pick (DEFAULT):** gates: no hard bottoming at 30 cm, everything holds at 30 cm (strap included), side, front and skids at
  1.5 m/s, durability, the nodes' safe landing height at least 45 cm (1.5 x the design landing). Then the lowest node utilisation;
  within 3 % the higher nodes' safe height, then the lighter. Runners-up: the best of two or three other families.

**Where it runs.** On GitHub Actions: `duet/gh_runs/overseer_tpu_soft.json`, 11 jobs of three variants (`tpu2_soft.py gh 3 ...`),
workflow run 47588343860 (started 6 Dec 00:33 UTC from commit 89d255d49). Results land on this branch as `duet/results/tpu2/gh/soft-<a..k>/soft/<id>.json` (logs in `.../log/soft1_<id>.log`,
`gh_state.json` per job). The cheap screen above ran here (`tpu2_soft.py laws`: `duet/results/tpu2/soft/laws.json`).

**Collect.** `git pull` on `tpu-soft` (or `python3 duet/gh_runs/pull.py --branch tpu-soft`), then
`python3 duet/overseer/tpu2_soft.py collect`: the table, the pick and the runners-up, into `duet/results/tpu2/soft/summary.json`.

### 10.1 Result (run 47588343860, all 11 jobs, 33 variants)

**The gate rule changed (DEFAULT, 6 Dec).** Under the strict hard-bottoming rule above no variant passes, Y01 included: the force
jump test trips at the honeycomb's densification knee (78 to 83 % of the stroke) and at Y01's stop. The pick therefore uses the
fallback: hard = a foot past 85 % of its stroke only; the jumps are counted as knee hits and reported (`summary.json`
`knee_hits`, `gates.no_hard_strict`). Alternative: keep the strict rule and pick nothing until the coupons show whether the knee
hurts. `tpu2_soft.py collect` applies the strict rule first and falls back only when nothing passes it.

**Y01 on the full set (F).** The 5 Dec cases read the same: 20 deg at 135 deg, 0.599 at B7-B0 with the front corner foot on its
stop (14.8 mm, 436 N); one foot on B1 at 30 deg, 0.658 at B1-CS+. Its worst of the 33 is one foot on a front corner at 30 deg,
**0.793** at HL+-B0, that foot on its stop (13.2 mm, 393 N).

**Ranking (F; grams E; gates as above).** Node use = the worst node or joint over the 33 landings at 30 cm.

| Rank | Variant | Node use | vs Y01 | Nodes' safe height cm (worst / flat) | Bounce cm | Drone g | Past 85 % / knee hits | Gates |
|---|---|---|---|---|---|---|---|---|
| pick | **S05** all feet 15 % | 0.639 (flat, CMB-T4) | 1.24 x | 51.3 / 124.5 | 9.5 | 2280.2 | 0 / 8 | all pass |
| 2 | S07 15 / 15 / 17 % | 0.658 (tilt 10, P2-CKD-) | 1.21 x | 51.0 / 126.5 | 8.2 | 2280.9 | 0 / 8 | all pass |
| 3 | S06 15 / 15 / 20 % (Y01 without its stop) | 0.780 | 1.02 x | 51.5 / 89.0 | 6.8 | 2281.9 | 0 / 6 | all pass, within the tie of Y01 |
| - | Y01 (5 Dec) | 0.793 | 1.00 x | 66.0 / 91.9 | 6.9 | 2283.3 | 0 / 11 | all pass |
| near | S12 crown 37, 12 / 12 / 15 % | 0.619 (lowest) | 1.28 x | 37.6 / 47.0 | 11.6 | 2281.8 | 0 / 13 | safe height under 45 |
| near | S11 12 / 15 / 17 % | 0.622 | 1.27 x | 43.2 / 54.2 | 10.0 | 2278.8 | 0 / 17 | safe height under 45 |
| - | S26 graded | 0.672 | 1.18 x | 42.1 / 54.0 | 12.6 | 2278.7 | 5 / 15 | bottoms, safe height |
| - | S19 3D honeycomb | 0.696 | 1.14 x | 39.1 / 48.9 | 12.7 | 2279.8 | 2 / 19 | bottoms, safe height |

The rest (`summary.json` field): the stops (S28, S29 0.73), walls (S31 0.74, S30 0.90, S32 1.12), other patterns (S16 to S25,
0.77 to 0.88) and crowns 37 / 41 at 10 % (S13, S14 0.96, 0.99) all load the nodes more than S05 and fail the 45 cm height. Every
one-rate foot at 12 % or less (S01 to S04, S15, S32) bottoms at 30 cm and fails the skids.

**Pick: S05, all eight feet 15 % honeycomb one rate, crown 33** (Y01's main foot on every node; the front corner stops and the
20 % side feet go). Worst node 0.793 to **0.639**: 1.24 x further from cracking at 30 cm, margin to 1.0 from 0.21 to 0.36.
Case by case: the corner one-foot landing 0.793 to 0.437 (that foot 178 N, not 393), 20 deg at 135 deg 0.599 to 0.463, one
foot on B1 0.658 to 0.506. Its worst is now the flat landing (CMB-T4, the core's bottom member, 0.66 on Y01), which the feet
barely change; that is why softer than 15 % buys little more at 30 cm. Also: strap 0.863 to 0.754 (scored as held today; the
carrier worker is rethinking it), side hit passes to 2.48 m/s (was 1.76), skids to 2.58 (1.71), ride height unchanged, 3 g
lighter (E), every foot in its plateau (durability: plateau class, was densifying). S07 is within the 3 % tie (0.658); S05 has
the higher nodes' safe height.
**What it gives up:** the nodes' safe landing height falls from 66.0 to 51.3 cm (tilt 30 at 45 deg; flat 124.5), still over the
45 cm gate, and the bounce from 30 cm rises from 6.9 to 9.5 cm. The runners-up trade the same way: S12 and S11 load the nodes a
little less at 30 cm but reach their limit by 37.6 and 43.2 cm.

**Print files (nothing sent to a printer).** `duet/overseer/print/tpu_soft/` (`duet/overseer/tpu2_soft_print.py`): S05, S07, S12
and S11, each foot type a body and its solid modifier, 16 STL, every one solid_check PASS, a picture of each body in `pics/`,
`results.json` (grams, sizes, drop tables, stance) and `README.md` (print settings, files, stance, the 1 kg drop table and one
filled laptop slicing prompt per option). Coupons first, as section 6: the 15 % foot is Y01's main foot, already a coupon
(`duet/bumpers/print_v3/overseer_foot_y01.stl`).

**Viewer.** `duet/viewer/build.py` draws the Overseer V2's bottom feet as S05's print file on each node and shows it in the
bumpers panel (`duet/overseer/print/tpu_soft/viewer_feet.json`, FEET_VIEW); the assembly is not changed (the arm-tube work owns
v2.py and its model files). The 5 Dec TPU card's pictures still show Y01.

## 11. Shape first, in the foaming spool (6 Dec)

Spark, 6 Dec, on the 28 x 28 x 33 feet: "would it not make sense to choose a wider shape", "i just dont think we should be
designing around the feet but desining around whats the best for reducing the impact and then fitting it to the nodes", then
"because wouldent the best shape be a sphere". Then, relayed: "yes out sole goal here is to protect the drone i dont care about
the bumpers", "these are easy to replace ... they are meant to break so the rest of the drone dosent", and "we will just be using
the foaming so lets just make sure we have the settings right for those lets test the different settings for the spool we have
and once the bumper design is ready we can test print". So this round picks the absorber's shape and the spool's setting
together, on section 10's landing model, and fits the winner to the nodes after. TPU 95A and S05 are not candidates here; the
only material is **Siraya Tech Flex TPU Air 65A-82A**. Script: `duet/overseer/tpu2_shape.py`.

### 11.1 What the sources say

- **The best absorber is a flat plateau that just reaches densification at the design energy** (Gibson and Ashby's shoulder
  point, [MIT 3.054 lecture 16](https://ocw.mit.edu/courses/3-054-cellular-solids-structure-properties-and-applications-spring-2015/d7902e18aed019e6af0651e84a55e703_MIT3_054S15_L16_enab_trans.pdf),
  P). For a set energy the peak force falls with the pad's area times its usable stroke, so width and height buy protection;
  the outline matters through what it keeps in contact at every angle.
- **Solid domes and hollow shells are the wrong law.** A solid dome snaps through; a lattice dome (re-entrant, chiral) mostly
  does not ([Frontiers in Materials 2019](https://www.frontiersin.org/journals/materials/articles/10.3389/fmats.2019.00086/full), P).
  A thin shell pressed flat stiffens linearly (Reissner) and then softens, F about E t^2.5 d^0.5 / R (Pogorelov;
  [Nasto 2014](https://www.epfl.ch/labs/flexlab/wp-content/uploads/2017/12/43_2014_Nasto_JAM_LocalizedStructuresIndentedShells-compressed.pdf),
  [arXiv 1604.03686](https://pdf.arxiv.org/pdf/1604.03686), P): a falling stiffness, not a plateau. Printed hollow elastomer
  hemispheres peak near 20 N ([TU Delft](https://repository.tudelft.nl/record/uuid:94abbf4a-65e4-4652-a698-9afaa1586fcb), P),
  where a foot here must pass a few hundred N.
- **A sphere keeps its contact at any tilt** (rolling contact under its centre), where a flat-top column meets a tilted floor on
  its rim and loses force fast: S05's law in 95A fell from 175 N at 0 deg to 110 N at 15 and 40 N at 30 (E, this round's angle
  laws). But a sphere's contact starts as a point, so it spends stroke ramping up, and a hemisphere on a same-radius saucer has
  only 6.7 mm before the saucer rim meets the floor at 45 deg (E). A sphere crown on a skirt (the "bullet") keeps both.
- **Pattern and grading.** In TPU a honeycomb took about 42 % more energy than a gyroid, plateau 4.5 against 4.1 MPa,
  densification 79 to 84 % against 83 to 86 % ([PMC8433625](https://pmc.ncbi.nlm.nih.gov/articles/PMC8433625/), P). Harder TPU
  gives a steadier plateau, 70A the lowest peak and the most rebound (Bustihan 2025,
  [PMC12656569](https://pmc.ncbi.nlm.nih.gov/articles/PMC12656569/), P). Graded honeycombs passed lower peaks only in the most
  severe impacts (Bates 2019, [Bristol](https://research-information.bris.ac.uk/ws/files/183973872/1_s2.0_S0264127518308256_main.pdf),
  P); a 3D auxetic re-entrant lattice wins above 13.3 mJ/cm3 ([Bath](https://researchportal.bath.ac.uk/en/publications/3d-auxetic-elastomeric-cellular-structures-for-impact-protection/), P).
- **Sacrificial dampers are normal.** Ingenuity's legs pair a spring with a soft aluminium damper that yields and wears out over a
  few hundred hard landings ([NASA](https://science.nasa.gov/blog/keeping-our-feet-firmly-on-the-ground), P): the same idea as
  Spark's feet that break so the drone does not.

**The spool** ([Siraya TDS](https://siraya.tech/pages/siraya-tech-flex-tpu-air-tds), P unless tagged; filament 1.15 g/cm3,
230 to 270 C, fan 100, 30 to 60 mm/s, retraction 0, plate 30 to 45 C, dry 4 to 6 h at 70 to 80 C):

| Nozzle C | Printed density g/cm3 | Shore A | Yield / break MPa | Starting flow (guide) | Flow used |
|---|---|---|---|---|---|
| 230 | 1.00 (E) | 82 (the spool's top, P) | 7.5 / 12.0 (E) | 85 to 90 % | 90 % (DEFAULT) |
| 240 | 0.88 | 78 | 6.3 / 10.3 | 85 to 90 % | 85 % (DEFAULT) |
| 250 | 0.70 | 71 | 4.4 / 7.2 | 65 to 70 % | 68 % |
| 260 | 0.59 | 68 | 3.4 / 5.0 | 55 to 60 % | 58 % |
| 270 | 0.51 | 63 | 2.8 / 3.8 | 50 to 55 % | 53 % |

The TDS measures 240 to 270 C only; its own temperature guide reads harder (85A, 75A, 70A, 65A) than its measured table, which is
used here. No modulus is given.

### 11.2 How it is tested (F; laws E)

Section 10's landing model v2 and cases (33 landings at 30 cm, ladders to the safe height, side hits, skids, bounce), with:
- **Each foot at its real angle.** Every foot's law is taken, case by case, at the angle between its axis and the drop (the
  splayed feet meet a flat floor at 15 deg, a 30 deg tilt up to 45 deg): v3's column law with the platen tilted, the pattern's
  off-axis plateau. The ground meets the foot at its support point in that direction (a column's rim, a sphere's point under
  its centre), so the moment on the node follows the shape.
- **The saucer.** A foot wider than the node face (R 12.2, M) stands on a rigid PCTG saucer, 2.4 mm flange (DEFAULT) on the face
  with the same two M3 (4.4 mm longer screws, C); its rim is a hard stop.
- **The foam.** The solid's modulus scales by Gent's Shore relation against 95A (0.24 at 230 C to 0.09 at 270 C, E), the
  lattice's densification by printed over filament density, grams by printed density. Shells use the Reissner then Pogorelov
  law (`duet/lib/dome_model.py`), extra perimeters as a thin wall in parallel.
- **Equal landing, lowest force.** Every lattice variant's infill is the energy-best one under the lowest force cap that still
  takes a set energy along the foot's own axis: 2.5 J main (a one-foot 30 cm landing takes 1.6 to 3.8 J per foot, F), 1.7 J soft and 3.75 J
  firm for the key shapes. Shells run as drawn. All eight feet alike (DEFAULT).

**Variants: 220** (`tpu2_shape.py variants`): 34 shapes x the five settings at 2.5 J, plus the five key shapes (R 20 x 40 and
R 24 x 48 columns, pad R 28 x 22, hemisphere R 24, bullet R 22 x 44) x five settings at 1.7 and 3.75 J.
- Columns R 17 to 24, 33 to 48 tall, and R 14 x 45 on today's dish; a pad R 28 x 22; a flared frustum; a ring; square; oval.
- Gyroid and 3D honeycomb; 2 and 3 walls; an open lattice; graded (soft top) and nested two-stage.
- Spheres and domes: hemispheres R 20, 24, 28; a cap R 30 x 18; bullets R 18 x 36, R 22 x 44, R 16 x 48 (and in gyroid); an
  egg; a sphere R 16 x 30 on today's dish; hollow hemisphere (12 walls) and hollow bullet (8 walls); a 4-wall shell over a
  honeycomb core (hemisphere and bullet); and the round-3 crush dome about the node (R 31, gyroid, half-angle 61) re-tested.

**Ranking (Spark: protect the drone; the feet are sacrificial).** Gate: no foot past 85 % of its stroke in any 30 cm landing
(no bottoming). Score: the drone's worst utilisation over the 30 cm landings (every node and joint and the strap, F); within 3 %
the lighter feet. A foot's stress against its break strength (tear risk), the safe height, side hits, skids, bounce and
durability are reported, never gate. `tpu2_shape.py collect` writes `duet/results/tpu2/shape/summary.json` with the pick, the
best per setting, and per family the best flat and tilted (spheres and domes against columns).

### 11.3 Fitting a wider foot to the nodes (C; `duet/results/tpu2/shape/room.json`)

- **Rods and parts: no blocker.** Nothing of the assembly (domes left out) stands within 90 mm in front of any bottom node's face
  along its foot axis; the nearest part behind the face plane is the node itself, 0.27 to 0.78 mm behind it. A flat saucer on the
  face clears; a wider foot only needs the saucer.
- **Swap path:** the swap opening clears by 64 mm (C); feet under the bottom nodes stay outside it. V2 has no funnel yet; the box
  funnel is designed round the cage and feet, so the wider outline is its input, not a limit.
- **To check on the pick (not blockers):**
  - the saucer flange past the R 12.2 face is a cantilever: ribs or a thicker flange on the pick, strength-checked;
  - an edge-loaded wide foot puts a moment on the two M3 inserts: about 500 N per screw at 400 N 20 mm off axis (E) against
    about 910 N an insert (E);
  - hollow domes print crown down or with supports;
  - ground clearance rises with the crown (`ride_mm_vs_y01` per variant);
  - mass: about 4 to 8 g of saucer a foot (E); balance is checked on the pick (eight alike feet on mirror-placed nodes move
    the CG left-right by nothing, fore-aft by their mass times the nodes' offset).
- **No node change is needed** for any variant here (NOTES.md not touched). A wider node face would support a wider saucer
  without a cantilever; that is an option for the node worker, not a requirement.

### 11.4 DEFAULTs (and the alternative)

- Gent's Shore-to-modulus law for the foam (alternative: the dome_model density fit, which would make the hot settings stiffer).
- 230 C extrapolated (no TDS row; alternative: leave it out until a coupon measures it).
- Flow 90 / 85 % at 230 / 240 C and mid-range above (alternative: Siraya's lower bounds, a little lighter and softer).
- 2.5 J design energy (alternative: 1.7 or 3.75 J, run for the key shapes).
- All eight feet alike; saucer flange 2.4 mm.

### 11.5 Coupons (for the test print)

Five small honeycomb cubes, one per setting (230, 240, 250, 260, 270 C, Siraya's flow for each), weighed and pressed by hand or
dropped with a 1 kg mass, settle the setting faster than a full set of feet: they check the printed density and stiffness the
model takes from the TDS. Files and the slicing prompt come with the pick.

### 11.6 Run

20 GitHub jobs, `tpu-shape-a` to `tpu-shape-t` (`duet/gh_runs/overseer_tpu_shape.json`), 11 variants a job, 4 at a time;
results in `duet/results/tpu2/gh/shape-*/shape/<id>.json`, then `python3 duet/overseer/tpu2_shape.py collect`.
- Smoke (shared box, M): P013 (R 20 x 40 column, 250 C), 3 landings and a ladder step, passed in 628 s. A tail check on P123
  (bullet R 22 x 44, 250 C: ladder, side walls, a skid, bounce, save, collect) passed in 213 s.
- Measured (M): about 28 s CPU a landing, 0.8 to 0.9 GB a variant. A variant is about 60 landings (scan, ladders, confirms,
  skids), so about 30 min a core; a job 1 to 2.5 h (E), under its 240 min cap, and a timed-out job resumes on the saved ones.
- The tuned infill spreads as meant (E): at 2.5 J along the axis, R 17 x 40 takes 0.26 infill and 410 N, R 24 x 40 0.18 and
  300 N; the pad R 28 x 22 has only 18 mm of stroke and needs 1080 N.
