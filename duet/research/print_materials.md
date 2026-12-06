# Print materials research (Bambu A1 mini, hardened 0.4 nozzle)

Tags: spec = maker's TDS or product page, meas = paper or test I opened, calc = computed here, est = judgement. "not found" = no opened source gives it. Dated 2026-12-02; the PCTG and PCTG-CF rows rebased on Spark's own spools 2026-12-06. Sources are numbered at the end.

## The spools (Spark, 6 Dec: "make sure the rest of our material is based off the right spools")
- PCTG: 3D-Fuel Pro PCTG, translucent black, 1.75 mm. Amazon sells it as "3D-Fuel Tough Pro PCTG"; 3D-Fuel's own page and TDS call it Pro PCTG [17][18][19].
- PCTG-CF: RANKI Carbon Fiber PCTG, 1.75 mm, black [20]. RANKI publishes no TDS and no mechanical numbers that could be opened (gaps below).
- Foaming TPU and TPU 95A: owned by the feet study, not changed here.
- The split (Spark 6 Dec, relayed: "anything that would need flex we should go pctg and anything thats a mount we go cf"): PCTG for everything with sockets or nodes or that takes crash loads (the core, every node, the motor pods, the head mount); PCTG-CF only for small bolt-on mounts (the 4 motor plates, electronics adapters and stack layers, separate camera or sensor brackets such as the flow clip).

Was (to 6 Dec): PCTG = Push Plastic PCTG [1] (1.21 g/cm3, flexural 1722 MPa, XY 35.9 MPa, Z est 21, elongation 4.8 %, HDT est 70 C); PCTG-CF = Fiberlogy / Spectrum PCTG+CF [2][3] (1.28, elongation 5 %, HDT 64 C) with Bambu PETG-CF [6] as the stiffness and strength proxy (E 2460, XY 59, Z 38). The topology engine (duet/topo/material.py) had its own PCTG (E 2500, Xt 46, Zt 23, 1.23, "generic PCTG sheets 40 to 50") and PCTG-CF (E 3571, Xt 75.6, Zt 41.6, 1.28: PCTG x the proxy's ratios).

## Honest summary of gaps
- RANKI CF PCTG: no TDS; no strength, modulus, density, Z, HDT, CF content or print temperature published or reachable (the Amazon listing refused the fetch; no maker site or other listing of this product found). Every PCTG-CF model value is est, each with where it comes from (below). Settle it with a coupon from the spool.
- 3D-Fuel Pro PCTG: printed-specimen values by orientation are published [17] (XY, 45/45, YX, ZX; ISO 527-2, 178, 180/A), but not the printer, layer height, speed or temperature of those specimens (the page says only that PCTG fuses well "when you print it hot and slow"). The TDS [18] mixes injection-moulded and printed results without saying which is which and calls itself preliminary. No Vicat, no interlayer shear.
- 3D-Fuel ZX (printed standing up, the layers pulled apart) reads 45.0 MPa, as strong as XY 44.0. Not taken for the model (DEFAULT): the specimens' settings are unknown and the A1 mini profile is not "hot and slow"; Z stays 0.585 x XY (est, the repo's layer ratio) until a Z coupon from this spool. Alternative: Z 45 (the maker's printed number).
- No paper found with compression data on foamed (active-foaming) TPU. Plateau stress, impact factor and E at impact for the domes are est, built on solid-TPU infill data [9] and the foam hardness test [5]. Treat as unverified; test a printed dome before trusting.
- No density-vs-temperature table from any maker for LW-PLA or varioShore. varioShore density comes from a hobby test [5] (about 0.5 to 0.6, not a number per temperature).

## PCTG (plain): 3D-Fuel Pro PCTG ("Tough Pro PCTG")
| Property | Value | Tag | Src |
|---|---|---|---|
| Density | 1.23 g/cm3 (specific gravity, ASTM D792) | spec | [18][17] |
| Tensile modulus, printed | XY 1810, 45/45 1710, YX 1720, ZX 1860 MPa (ISO 527-2) | spec | [17] |
| Flexural modulus | printed XY 1780 (YX 1570, ZX 1720); TDS 1600 MPa (ISO 178) | spec | [17][18] |
| Tensile strength, printed | XY 44.0, 45/45 40.4, YX 43.5, ZX 45.0 MPa (ultimate, ISO 527-2) | spec | [17] |
| Tensile strength, TDS | 44 yield, 46 break MPa (ISO 527; moulded and printed mixed) | spec | [18] |
| Flexural strength | printed XY 72.7, YX 40.4, ZX 71.5; TDS 60 MPa | spec | [17][18] |
| Elongation at break | printed XY 130 %, YX 4.9 %, ZX 3.9 %, 45/45 2.6 %; TDS 220 % (ISO), 4.4 % at yield | spec | [17][18] |
| Izod notched | printed XY 7.5, ZX 4.7 kJ/m2 (ISO 180/A); TDS 93 kJ/m2 (860 J/m) | spec | [17][18] |
| HDT | 64 C @1.82 MPa; 74 (ASTM) / 76 (ISO) C @0.455 MPa | spec | [18] |
| Tg | 84 C | spec | [18] |
| Vicat, interlayer shear | not published | | |
| Print | nozzle 250 to 280 C, bed 80 C textured PEI, enclosure optional (45 C); dry 70 C 6 to 8 h (65 C 8 to 12 h) | spec | [19] |
Note: across the layers it breaks brittle even at full strength (ZX 3.9 % against XY 130 %): a crash node's layers are its weak side whatever the strength reads.

## PCTG-CF: RANKI Carbon Fiber PCTG (nothing published)
| Property | Model value | Tag | Where the estimate comes from |
|---|---|---|---|
| CF content | not published | | |
| Density | 1.28 g/cm3 | est | the CF10 PCTG sheets: Spectrum / Fiberlogy 1.28 [2][3], 3D-Fuel Pro PCTG-CF10 1.27 [21] |
| E XY | 2460 MPa | est | Bambu PETG-CF printed XY 2460 +- 230 (Z 1340) [6], the lowest printed CF-PET-family modulus found; 1.36 x the plain Pro PCTG's printed 1810 |
| Strength XY | 44.0 MPa | est | no credit for the fibre: the plain Pro PCTG's printed XY [17]. A printed test of PETG against PETG-CF read the CF one weaker on every axis [22]; the CF sheets that read higher are other brands, specimens not stated (Spectrum 70 yield [2], 3D-Fuel CF10 100 [21]) or annealed (Bambu PETG-CF 59 [6]) |
| Strength Z | 25.7 MPa | est | 0.585 x XY, as the plain PCTG; fibres do not cross the layer lines [22] (Bambu PETG-CF Z / XY 0.64 [6]) |
| Elongation | 4.0 % | est | 3D-Fuel CF10 4.0 % [21] (Spectrum 5 % [2], Bambu PETG-CF Z 4.7 % [6]) |
| HDT | 64 C @1.82 MPa | est | the plain Pro PCTG's 64 C [18]; CF10 sheets read 68 to 76 C [2][21] |
| Print | hardened nozzle (abrasive), 250 to 280 C | est | every CF PCTG sheet [2][3][21]; RANKI's listing title gives only 1.75 +- 0.03 mm, 1 kg [20] |
Alternative (not taken): the Bambu PETG-CF printed proxy as before (XY 59, Z 38): 1.34 x this strength in-layer.

Brittleness: carbon fibre costs notched toughness and Z strength (est; [22]), so PCTG-CF goes only on small bolt-on mounts, never on a node or a crash path (Spark's split, 6 Dec).

A1 mini with hardened 0.4 nozzle: fine for CF filament; makers require hardened or ruby [3][21]. Print 250-280 C (3D-Fuel [19][21]). Dry before printing (70 C 6 to 8 h, 3D-Fuel [19]).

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
- PCTG, PCTG-CF: density is the filament density; mass set by walls and infill only. Spectrum/Fiberlogy shell guidance 0.4-2.7 mm, layer 0.05-0.3 mm [2]; 3D-Fuel gives no wall or layer guidance [19]. No wall or infill strength study found.

## Model values (for the drone checks)
Was (to 6 Dec): pctg 1.21 / 1722 / 35.9 / 21 / 4.8 / 70 (Push Plastic [1]); pctg_cf 1.28 / 2460 / 59 / 38 / 5 / 64 (Fiberlogy, Spectrum [2][3] with the Bambu PETG-CF proxy [6]). Engine (duet/topo/material.py) now PCTG E 1810, Xt 44, Zt = S 22, 1.23 and PCTG-CF E 2460, Xt 44, Zt = S 22, 1.28 (was PCTG 2500 / 46 / 23 / 1.23, PCTG-CF 3571 / 75.6 / 41.6 / 1.28).

| Material | density g/cm3 | E XY MPa | strength XY MPa | strength Z MPa | elongation % | HDT C | Tags / source |
|---|---|---|---|---|---|---|---|
| pctg | 1.23 | 1810 | 44.0 | 25.7 | 3.9 (ZX; XY 130) | 64 | 3D-Fuel Pro PCTG: density, HDT spec [18]; E, XY, elongation spec printed [17]; Z est 0.585 x XY (maker ZX 45.0 not taken, DEFAULT) |
| pctg_cf | 1.28 | 2460 | 44.0 | 25.7 | 4.0 | 64 | RANKI CF PCTG, nothing published: every value est (basis in the PCTG-CF table above) |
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
17. 3D-Fuel PCTG page, printed specimens by orientation (XY, 45/45, YX, ZX) - https://3dfuel.com/pages/pctg
18. 3D-Fuel Pro PCTG TDS (9-2-25, preliminary) - https://cdn.shopify.com/s/files/1/0027/5339/6848/files/3D-Fuel_Pro_PCTG_TDS_9-2-25.pdf
19. 3D-Fuel Pro PCTG translucent black, product page (print and drying settings) - https://www.3dfuel.com/products/pro-pctg-translucent-black-1-75mm
20. RANKI Carbon Fiber PCTG, Amazon listing (the fetch was refused; title only, from search results) - https://www.amazon.com/dp/B0FQSZ2H3Z
21. 3D-Fuel Pro PCTG-CF10 TDS (20260825) - https://cdn.shopify.com/s/files/1/0027/5339/6848/files/3D-Fuel_-_Pro_PCTG-CF10_-_Technical_Data_Sheet_-_20260825.pdf
22. Fabbaloo on printed tests of PETG against PETG-CF in every axis (charts only, no numbers) - https://fabbaloo.com/news/are-carbon-fiber-filaments-really-stronger-new-testing-reveals-surprising-results
