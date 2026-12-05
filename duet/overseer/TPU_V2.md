# Overseer V2: the best TPU shock absorption (5 Dec)

Spark, 4 Dec: "the overseer v2 is the one with the tpu shock absorbtion so keep working on that one with the most optimal
design", with the bumpers kept, every design choice researched and tested ("We need to stop comparing one or two structures"),
and durability scored ("those rubber and bungee stuff are going to degrade"). Spark, 5 Dec: "we don't need bumpers on the none
bottom nodes I mainly worry about landing" and "A bit sticking out is okay I am not expecting much collision outside landing".
So the top ring is bare (`v2.py` TOP_RING) and the eight feet B0 to B7 are the TPU landing gear this study optimises.

Tags: P published, M mesh, C CAD, E estimate, F frame model (landing model v2). Grams are E unless tagged.

## 1. The answer

@@ANSWER@@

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
high: X15's 30 deg tilt read 82 cm from one 30 cm drop and held to 64 when dropped). Side hits: front and side walls at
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

@@FIELD@@

@@CHANGES@@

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

@@SOFT@@

@@OPEN@@
