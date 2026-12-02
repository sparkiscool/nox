# Print materials research (Bambu A1 mini, hardened 0.4 nozzle)

Tags: spec = maker's TDS, meas = paper or test I opened, calc = computed here, est = judgement. "not found" = no opened source gives it. Dated 2026-12-02. Sources are numbered at the end.

## Honest summary of gaps
- No TDS found for a PCTG-CF with tensile modulus, XY/Z split or Z strength. The only PCTG-CF TDS opened (Fiberlogy PCTG+CF, [2]) has strength, elongation, impact, HDT and density, no modulus, no Z. Bambu PETG-CF [6] is used as a stiffness and Z proxy (it is PETG, not PCTG).
- No paper found with compression data on foamed (active-foaming) TPU. Plateau stress, impact factor and E at impact for the domes are est, built on solid-TPU infill data [9] and the foam hardness test [5]. Treat as unverified; test a printed dome before trusting.
- No density-vs-temperature table from any maker for LW-PLA or varioShore. varioShore density comes from a hobby test [5] (about 0.5 to 0.6, not a number per temperature).

## PCTG (plain)
| Property | Value | Tag | Src |
|---|---|---|---|
| Density | 1.21 g/cm3 | spec | [1] |
| Tensile modulus | not found (flexural 1722 MPa) | spec | [1] |
| Tensile strength, XY | 35.9 yield, 32.3 break MPa | spec | [1] |
| Z | not found (XY only) | | [1] |
| Elongation at break | 4.8 % (3.63 % at yield) | spec | [1] |
| Izod notched | 66.8 J/m | spec | [1] |
| HDT | 108 C (ASTM D648, load not given; high for PCTG, likely annealed or suspect) | spec | [1] |
| Vicat, Tg | not found | | |
Note: printed elongation 4.8 % is far below resin PCTG, which is a printed-part effect. Maker is Push Plastic (US).

## PCTG-CF
| Property | Fiberlogy PCTG+CF (10 % CF) | Tag | Src |
|---|---|---|---|
| Density | 1.28 g/cm3 | spec | [2][3] |
| Tensile strength | 70 yield, 65 break MPa (ISO 527; specimen orientation not stated) | spec | [2][3] |
| Modulus | not found | | |
| Z | not found | | |
| Elongation | 5 % | spec | [2][3] |
| Izod ISO 180/179 | 45 kJ/m2 unnotched, 4 kJ/m2 notched | spec | [2][3] |
| HDT | 64 C @1.8 MPa, 76 C @0.45 MPa [3]; Spectrum sheet of the same data says 68 / 78 C, Vicat 77 C [2] | spec | [2][3] |
| Nozzle | hardened steel or ruby required | spec | [3] |

Proxy for stiffness and Z (PETG-CF, Bambu [6]): density 1.25; E 2460 XY / 1340 Z MPa; strength 59 XY / 38 Z MPa; elongation 10.4 / 4.7 %; Charpy 41.2 XY (notched 15.7) / 10.7 Z kJ/m2; HDT 68 / 74 C. spec, proxy only. Z/XY strength ratio 0.64 (calc).

Brittleness vs plain PCTG: Fiberlogy notched impact 4 kJ/m2 and elongation 5 % vs plain PCTG elongation 4.8 % (spec, different tests, not comparable on impact: [1] is J/m). Maker claims CF raises stiffness; no head-to-head number found. est: carbon fibre costs notched toughness and Z strength, so use PCTG-CF on arms and motor mounts only, plain PCTG for crash nodes (matches the owner's choice).

US products seen (all unopened for full TDS except noted):
- 3D-Fuel Pro PCTG-CF10, 1 kg, $54.95, 260-280 C, no TDS values on page [4].
- Fiberlogy PCTG+CF, 0.75 kg, $42.51 on 3djake, DHL shipping from $31.05 [8]; Fiberlogy store also lists it [3].
- Polymaker, Siraya Tech, Bambu, eSUN, 3DXTech PCTG-CF: not found (no product page opened). Search returned only a Polymaker PETG-rCF and PET-CF.
- Best printed stiffness and Z: not determinable; no source gives it for PCTG-CF.

A1 mini with hardened 0.4 nozzle: fine for CF filament; makers require hardened or ruby [3]; Bambu sells the hardened A1 hotend (not opened, est). Print 250-280 C (est from [2] 250-270, [4] 260-280). Dry before printing.

## Foaming TPU (colorFabb varioShore TPU)
| Property | Value | Tag | Src |
|---|---|---|---|
| Base density (unfoamed) | 1.22 g/cm3 | spec | [10] |
| Printed density | about 0.5 to 0.6 g/cm3 at best foaming (expansion about 100 %, half weight) | meas | [5] |
| Best setting | 220 C nozzle, extrusion multiplier 57 % (0.44 mm single wall); 190 C needs 113 % (no foaming) | meas | [5] |
| Maker setting | foaming above about 230 C, volume x1.4-1.6, flow 60-70 %, fan lowest, speed 20-30 mm/s | spec | [10][11] |
| Density per temperature | not found (only the two points above; foaming peaks at 220 C, less above) | | [5] |
| Shore A / D by nozzle temp | 190 C: 92A (35D); 200 C: 25D; 210 C: 20D; 220 C: 65A (16D); 230 C: 19D (about 70A) | meas | [5] |
| Tensile strength, elongation (unfoamed) | 58.6 MPa, 490 % | spec | [10] |
| Tensile of foamed part | not found | | |
| Compression (10/25/50 %), energy, densification, rate effect | not found for foamed TPU | | |

What exists instead (solid TPU printed lattice, not foam): grid infill 10-20 % plateau about 0.3 MPa for 95A, 0.16 MPa for 88A; 50 % grid reaches about 0.5 MPa at 9 % (95A) or 20 % (82A) strain; tested at 10 mm/min, 4 cycles to 25 % strain, no impact rate [9]. TPU 98A lattice (relative density about 0.22 to 0.36, calc) tested at 5 mm/min only, energy reported per specimen in J, no stress numbers [12]. Neither is foam; neither has a rate effect.

Print notes: needs nozzle-to-bed room, little cooling, slow speed [11]. Mass: foaming makes walls fat, so mass depends on temperature and flow, not infill; at 57 % flow a part weighs about half the 100 % flow solid volume (calc from [5]).

## Foaming PLA (LW-PLA types)
| Property | Polymaker PolyLite LW-PLA [7] | colorFabb LW-PLA-HT [13] | Bambu PLA Aero [14] |
|---|---|---|---|
| Density | 0.9 g/cm3 printed at 210 C (spec, flow not stated) | filament 1.2; foamed density not given | filament 1.21; printed not given |
| E XY / Z MPa | 1688 / 1726 | 3000 printed solid (210 C, 100 %); 1050 foamed (230 C, 60 %) | 1350 / 1240 |
| Strength XY / Z MPa | 24.4 / 20.8 | 35 solid; 9 foamed | 24 / 18 |
| Elongation XY / Z % | 8.8 / 2.0 | 3 solid; 1.8 foamed | 2.6 / 1.2 |
| Impact | Charpy notched 2.4 kJ/m2 | not found | Charpy XY 28.8 (notched 8.2), Z 3.1 kJ/m2 |
| Heat | Tg 59 C, Vicat 60, HDT 50 @1.8 / 54 @0.45 C | HDT-B 72 C printed solid (HT grade) | Tg 55, Vicat 54, HDT 48 @1.8 / 53 @0.45 C |
| Nozzle | 190-210 C | 195-240 C; 200 C first layer then 235 C at 50-60 % flow | 210-260 C |
| Retraction | 3-6 mm, 40-60 mm/s (Polymaker) | not specified | 0.6-1.0 mm, 20-40 mm/s |
| Tag | spec | spec | spec |
Heat limit: about 50 C under load for standard LW-PLA (HDT), so keep it away from motors, ESC and sun-heated cars (est: 45 C working ceiling). A hobby test says LW-PLA at up to 250 C cuts density by almost 60 % (secondhand, [5]).
Density per nozzle temp: not found from any maker; colorFabb says foamed at 235 C with 50-60 % flow. calc: 60 % flow of 1.21 gives about 0.73 g/cm3 if fully foamed to fill (not checked).
Stringing, A1 mini notes: not found beyond the retraction settings above; foaming PLA strings more as it gets hotter (est). Dry the spool.

## Solid TPU 95A (Bambu TPU 95A [15])
| Property | Value | Tag |
|---|---|---|
| Density | 1.20 g/cm3 | spec |
| Shore | 95A | spec |
| E XY / Z | 9.2 / 7.8 MPa | spec |
| Strength XY / Z | 29.6 / 23.2 MPa | spec |
| Elongation XY / Z | >700 / >500 % | spec |
| Charpy XY / Z | 125.2 / 88.7 kJ/m2 | spec |
| HDT, Vicat, Tg | not found (N/A on sheet); melting 185 C | spec |
| Print | 220-240 C, retraction 0.8-1.4 mm @ 20-40 mm/s, speed under 80 mm/s | spec |

## Settings that change mass
- Foaming TPU / LW-PLA: nozzle temperature and flow set density (above). Do not scale with infill.
- PCTG, PCTG-CF: density is the filament density; mass set by walls and infill only. Spectrum/Fiberlogy shell guidance 0.4-2.7 mm, layer 0.05-0.3 mm [2]. No wall or infill strength study found.

## Model values (for the drone checks)
| Material | density g/cm3 | E XY MPa | strength XY MPa | strength Z MPa | elongation % | HDT C | Tags / source |
|---|---|---|---|---|---|---|---|
| pctg | 1.21 | 1722 (flexural, tensile not found) | 35.9 | 21 | 4.8 | 70 | density, XY, elong spec [1]; Z est (0.6 x XY); HDT est (sheet says 108, doubtful) |
| pctg_cf | 1.28 | 2460 | 59 | 38 | 5 | 64 | density, elong, HDT spec [2][3]; E, strength, Z proxy from PETG-CF spec [6] (Fiberlogy says 70 yield, orientation unknown; 59 chosen conservative) |
| tpu_foam | 0.55 | not found (est 5, see below) | not found | not found | not found (unfoamed 490) | not found | density meas [5] |
| pla_foam | 0.90 | 1688 | 24.4 | 20.8 | 8.8 (Z 2.0) | 50 | spec [7] |
| tpu95a | 1.20 | 9.2 | 29.6 | 23.2 | 700 | not found | spec [15] |

### Foaming TPU compressive model (domes)
| Item | Value | Tag | Source |
|---|---|---|---|
| Density chosen | 0.55 g/cm3 (220 C, 57 % flow, Shore about 65A) | meas | [5] |
| Plateau stress, quasi-static | 0.5 MPa | est (from solid 50 % grid TPU at 0.5 MPa [9]; foam is softer at 65A, so same order) | [9][5] |
| Impact-rate factor | 1.5 (range 1 to 2) | est, no rate data found for TPU lattices or foam | none |
| Densification strain | 0.4 | est (calc: Gibson-Ashby 1 - 1.4 x relative density 0.45 = 0.37) | none |
| E at impact rate | 7 MPa | est (about 5 MPa quasi-static x 1.5; the Shore A 65 hardness gives about 3 MPa, rubber rule) | none |
Use only until a printed dome is crushed on a scale. Energy absorbed to densification, calc: 0.5 MPa x 0.4 = 0.2 MJ/m3 = 0.2 J/cm3 quasi-static, 0.3 J/cm3 at the impact factor.

## Sources
1. Push Plastic PCTG TDS v1.0 - https://cdn.shopify.com/s/files/1/0260/7421/files/Push_Plastic_PCTG_TDS.pdf
2. Spectrum PCTG-CF10 TDS (Polyalkemi copy) - https://polyalkemi.no/wp-content/uploads/2023/03/en_tds_spectrum_pctg_cf10.pdf
3. Fiberlogy PCTG+CF product page - https://fiberlogy.com/en_US/c/PCTG-CF/165
4. 3D-Fuel Pro PCTG-CF10 - https://shop3duniverse.com/collections/all-filaments-no-bundles/products/pro-pctg-cf10-10-carbon-fiber-pctg-1-75mm
5. CNC Kitchen, Testing colorFabb varioShore TPU - https://www.cnckitchen.com/blog/testing-colorfabb-varioshore-tpu-foaming-3d-printing-filament
6. Bambu PETG-CF TDS - https://cdn.shopify.com/s/files/1/0380/5149/files/Bambu_PETG-CF_Technical_Data_Sheet.pdf
7. Polymaker PolyLite LW-PLA TDS v7.0 - https://polymaker.com/wp-content/uploads/TDS_PolyLite_LW-PLA_v7.0_2026-04-09.pdf
8. 3djake Fiberlogy PCTG+CF (price, shipping) - https://3djake.com/fiberlogy/fiberlogy-pctgcf-filament
9. Leon-Calero et al., Polymers 2021, printed TPU energy absorption - https://pmc.ncbi.nlm.nih.gov/articles/PMC8540301
10. colorFabb varioShore TPU TDS - https://www.3dprintergear.com.au/assets/files/TDS_E_ColorFabb_varioShore_TPU.pdf
11. colorFabb varioShore print guide - https://support.colorfabb.com/hc/en-150/articles/360003021858-VarioShore-TPU
12. Wu et al., Sci Rep 2026, TPU lattice energy absorption (solid TPU, not foam) - https://pmc.ncbi.nlm.nih.gov/articles/PMC12992627/
13. colorFabb LW-PLA-HT TDS - https://colorfabb.com/media/datasheets/tds/colorfabb/TDS_E%20ColorFabb%20LW-PLA-HT.pdf
14. Bambu PLA Aero TDS - https://cdn.shopify.com/s/files/1/0574/3116/2995/files/Bambu_PLA_Aero_Technical_Data_Sheet.pdf
15. Bambu TPU 95A TDS - https://cdn.shopify.com/s/files/1/0645/5876/0155/files/Bambu_TPU_95A_Technical_Data_Sheet.pdf
16. Miele et al., Materials & Design 265 (2026) 115852, CO2 batch foaming of TPU (not used for numbers; not a nozzle-foaming study) - https://iris.unina.it/retrieve/e5d0136f-d2bc-46eb-a36f-27b0432032f3/1-s2.0-S0264127526004259-main.pdf
