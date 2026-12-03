# Scout bought parts against maker sizes

Generated 2026-12-03. Verdict: **matches** is within 0.3 mm of what design.py draws, **MISMATCH** changes a fit, **NOT PUBLISHED** needs a measurement. Maker drawings that are images (MicoAir, Arducam, Amass, TowerPro, Radxa) could not be read from here; where the numbers come from the repo's own earlier reading, the tag says so. Amazon and browsers were not used.

## 1. Arducam 12MP Autofocus USB Camera Module with HDR (metal case)

Identity: Arducam, 12MP IMX708 USB2 UVC camera, A708 family, autofocus + metal housing, SKU B030401 (the 'Upgraded' metal-housing SKU on the maker page; fixed-focus bare board is B0304-1, wide angle B0305). Maker URL: https://www.arducam.com/12mp-imx708-usb-uvc-fixed-focus-camera-module-3.html

The maker page text says B030401 = HDR + autofocus lens + metal enclosure, so the unit is the CASED one, not a bare board. Maker pages (arducam.com, docs.arducam.com, DigiKey, Botland, Anodas, Pi Hut) were all read: none gives a case size, holes or a drawing; the drawing/datasheet tab is not in the page text.

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| camera board (inside the case) | 32 x 32 x 1.6 | maker spec | n/a (case drawn) | n/a | info | https://www.arducam.com/12mp-imx708-usb-uvc-fixed-focus-camera-module-3.html |
| case width (y) | not published | NOT PUBLISHED | 36.0 |  | NOT PUBLISHED | https://www.arducam.com/12mp-imx708-usb-uvc-fixed-focus-camera-module-3.html |
| case height (z) | not published | NOT PUBLISHED | 36.0 |  | NOT PUBLISHED | https://www.arducam.com/12mp-imx708-usb-uvc-fixed-focus-camera-module-3.html |
| case depth (x, back face to lens-side face) | not published | NOT PUBLISHED | 19.5 |  | NOT PUBLISHED | https://www.arducam.com/12mp-imx708-usb-uvc-fixed-focus-camera-module-3.html |
| lens protrusion beyond case front | not published | NOT PUBLISHED | 0 (inside the box) |  | NOT PUBLISHED | https://www.arducam.com/12mp-imx708-usb-uvc-fixed-focus-camera-module-3.html |
| mounting holes (tripod 1/4-20, M2, M3) | not published | NOT PUBLISHED | none drawn (cradle holds the case by clamping) |  | NOT PUBLISHED | https://www.arducam.com/12mp-imx708-usb-uvc-fixed-focus-camera-module-3.html |
| USB cable / connector position | board connector is B4B-ZR (JST ZH, 4 pin) with a 1 m USB 2.0 cable included; cable exit side of the case not stated | maker spec (connector, cable); exit side NOT PUBLISHED | USB lead modelled as 8.5 g wire from the Radxa |  | NOT PUBLISHED | https://www.arducam.com/12mp-imx708-usb-uvc-fixed-focus-camera-module-3.html |
| lens optics (for the view cone) | autofocus F1.8, f 3.95 mm, focus 10 cm to infinity, FOV 75 deg D x 61 H x 50 V | maker spec | not in design.py |  | info | https://www.arducam.com/12mp-imx708-usb-uvc-fixed-focus-camera-module-3.html |
| mass | not published | NOT PUBLISHED | n/a |  | NOT PUBLISHED | https://www.arducam.com/12mp-imx708-usb-uvc-fixed-focus-camera-module-3.html |

- camera board (inside the case): Board 32 x 32 x 1.6 for B030401 (bare B0304-1 is 24 x 25).
- case width (y): Measure the case across its two flat sides (caliper, 3 places). Board 32 means the case is at least ~33; 36 is plausible but unconfirmed.
- case height (z): Measure as above; also say whether the case is square.
- case depth (x, back face to lens-side face): Caliper depth with the lens barrel NOT included, then lens protrusion past the front face separately (the design box must hold both).
- lens protrusion beyond case front: Caliper from front face to the lens front at focus infinity AND near (autofocus lens extends).
- mounting holes (tripod 1/4-20, M2, M3): Count, thread (try an M2 and M3 screw, or thread gauge) and centre positions of any holes on all 6 faces.
- USB cable / connector position: Note which face the cable leaves and its gland diameter and the bend room needed.
- lens optics (for the view cone): Use 75 deg diagonal for the field openings.
- mass: Weigh with its cable cut to 150 mm.

Mount effect: Camera cradle: every dimension that sizes the cradle (case W, H, depth, any holes) is unpublished. Measure before the cradle is final; the clamp should be sized from the caliper numbers, not 36 x 36 x 19.5.

## 2. SG90 micro servo 9 g (generic 2 pack)

Identity: TowerPro (the SG90 reference); the bought units are clones, SG90, SKU Order: DORHEA B0DFKPVRC2 (2 pack) per notes; parts list also names Miuzei 3 pack B0FGQ432JP. Maker URL: https://www.brain.rcast.u-tokyo.ac.jp/aad/wp-content/uploads/2024/12/SG90_a.pdf (datasheet copy; drawing is an image and could not be read here)

No TowerPro drawing could be read as text; the numbers below come from the datasheet copy plus third-party guides and a FreeCAD-library STEP (tagged as such). Clone units differ by up to about 0.5 mm, so none of the ear and shaft numbers is binding for the bought unit.

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| body length x width | 22.2 x 11.8 | maker spec (datasheet copy) | y 22.8 (the body-height axis, see note) and x 18.0 (includes horn clearance) | +0.6 on 22.2 | matches | https://www.brain.rcast.u-tokyo.ac.jp/aad/wp-content/uploads/2024/12/SG90_a.pdf |
| overall height of body (without shaft) | about 22.7 (listings give 22.5 to 23.5; datasheet 'approx 31' includes shaft and horn) | retailer listing / E | y 22.8 | +0.1 | matches | https://www.aliexpress.com/s/wiki-ssr/article/sg90-micro-servo-dimensions |
| tab (ear) span end to end | 32.2 | third party guide (kapycad), not maker | z 34.5 envelope | +2.3 clearance | matches | https://kapycad.com/en/academy/standards/motor-mounts |
| ear hole spacing | 27.2 (FreeCAD library STEP); 27.5 to 28 (guide) | third party CAD / guide, not maker | no ear screws drawn |  | NOT PUBLISHED | https://github.com/w1ne/kernelCAD-web/pull/984 |
| ear thickness and height above body base | ear underside about 15.9 above the base (STEP); thickness not published | third party CAD | saddle top at the box bottom (zc-22) |  | NOT PUBLISHED | https://github.com/w1ne/kernelCAD-web/pull/984 |
| output shaft position (offset from body centre along the long axis) | not published | NOT PUBLISHED | shaft 22.0 above the saddle, 12.5 below box top, i.e. 4.75 off box centre |  | NOT PUBLISHED | https://servodatabase.com/servo/towerpro/sg90 |
| spline | 21 teeth, about 4.8 to 4.9 mm shaft | retailer listing | n/a |  | info | https://servodatabase.com/servo/towerpro/sg90 |
| horn (single arm) size and horn screw | not published | NOT PUBLISHED | horn not drawn |  | NOT PUBLISHED | https://servodatabase.com/servo/towerpro/sg90 |
| ear screws | bag has 2 self-tapping screws (size not published) | retailer listing | none |  | NOT PUBLISHED | https://kapycad.com/en/academy/standards/motor-mounts |

- body length x width: Design box is 18.0 x 22.8 x 34.5. The long axis of the body appears to stand along z (34.5 = ears span 32.2 + clearance) and the 22.7 height along y, the tilt axis. Treated as matching as a clearance envelope.
- tab (ear) span end to end: Design draws no tabs; saddle is flat, so the span only has to fit inside the saddle.
- ear hole spacing: Measure the bought unit: centre to centre of the two ear holes and the hole diameter (guide says pilot 1.8 to 1.9 for the ST2.2 self-tappers). Without holes the servo is held by the saddle only.
- ear thickness and height above body base: Measure ear thickness and the distance from the ear underside to the body bottom: sets the saddle step.
- output shaft position (offset from body centre along the long axis): Caliper: shaft centre to the nearer body end, and shaft tip height above the body top. Design assumes 4.75 off centre; typical SG90 is ~5.5 to 6 (E).
- horn (single arm) size and horn screw: Measure the single-arm horn: length hub centre to last hole, hub OD, thickness, hole diameter; and the horn screw (usually M2 x 4, check). The cradle's left arm sits on this horn.
- ear screws: Measure screw OD and length.

Mount effect: Head frame saddle and cradle left arm: saddle step, shaft height and horn interface need the measurements above; the body envelope itself is fine.

## 3. MicoAir MTF-02P optical flow + lidar

Identity: MicoAir Tech, MTF-02P, SKU Order: Amazon B0DM67PB1K (not opened). Maker URL: https://micoair.com/optical_range_sensor_mtf-02p/

Maker size drawing is an image (https://micoair.com/wp-content/uploads/2024/10/MTF-02P_size-jpg.webp); the host is blocked from here, so the layout rows come from the repo's own note, which read that drawing on 30 Oct.

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| board length x width x overall height | 21.6 x 16 x 6.5 | maker spec | x 21.0 (x1+7 to x1+28), y 16.0, z 6.5 | -0.6 on length | MISMATCH | https://micoair.com/optical_range_sensor_mtf-02p/ |
| mass | 1.5 (maker); 1.8 (one retailer) | maker spec | 1.5 | 0 | matches | https://micoair.com/optical_range_sensor_mtf-02p/ |
| mounting holes | none (repo reading of the maker drawing: pocket, clamp or tape) | maker drawing, via repo note, not re-read | none drawn |  | matches | https://micoair.com/optical_range_sensor_mtf-02p/ |
| plug | SH1.0-4P socket centred on the right short edge (component face up, long edge horizontal), overhangs about 1; protocol jumper pads on the back | maker drawing, via repo note | not drawn (box is the board only) |  | NOT PUBLISHED | https://micoair.com/optical_range_sensor_mtf-02p/ |
| window positions (face) | ToF windows 5.1 and 8.5 from the left edge, 3.7 from the top edge; flow lens 6.8 from left, 10.5 from top; tallest part the ToF module 6.8 x 6 (5.5 over the board) | maker drawing, via repo note | not drawn |  | info | https://micoair.com/optical_range_sensor_mtf-02p/ |
| field of view | flow camera 42 deg; lidar 2 deg; flow works from 8 cm, ToF from 2 cm | maker spec | 20 deg cone | half angle 21 vs 20 | MISMATCH | https://www.rotorama.com/product/micoair-mtf-02p |

- board length x width x overall height: Length is 0.6 short of the maker's 21.6. Changes the tape land / pocket length under the boom root (give it 21.6 plus 0.5 clearance).
- mounting holes: Check on the unit: a clone batch can differ.
- plug: The plug is NOT in the design box: add the socket (about 3.2 high, 1 beyond the short edge) and the cable bend room on that short edge; confirm on the unit which edge and which face.
- window positions (face): Windows must look down with nothing in the cone.
- field of view: 42 deg FOV is a 21 deg half angle (23 with margin used elsewhere in the repo), not 20. Re-check the floor rods against 23 deg.

Mount effect: Flow-sensor pocket under the boom root: lengthen by 0.6, add the plug, check the cone at 21 to 23 deg half angle.

## 4. Radxa Zero 3W 2 GB, no GPIO header, + Heatsink 5519A

Identity: Radxa, ZERO 3W (hardware V1.11) and Heatsink 5519A (for ZERO 3W / 3E), SKU n/a. Maker URL: https://docs.radxa.com/en/zero/zero3?model=zero-3w

The Radxa docs and brief give only the 65 x 30 outline; the mechanical section of the brief is a drawing that is not in the text. Hole pattern, thickness and port positions below are the repo's own reading of Radxa's STEP v1.11 (section H of dimensions.md), not re-read here.

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| board outline | 65 x 30 | maker spec | x 65, y 31.0 | y +1.0 clearance | matches | https://docs.radxa.com/en/zero/zero3?model=zero-3w |
| mounting holes | 4 x O2.8 (M2.5) at 57.85 x 22.85 (corner offsets 3.55 / 3.6) | maker STEP, via repo section H | none drawn (Radxa sits on the core floor/rails) |  | matches | https://docs.radxa.com/en/zero/zero3/getting-started/download |
| thickness, no header, parts both sides | 6.31 (7.62 over the microSD slot at the X 0 end); PCB 1.6 | maker STEP, via repo section H | 7.6 | -0.02 | matches | https://docs.radxa.com/en/zero/zero3/getting-started/download |
| Heatsink 5519A footprint x height | 55 x 19 x 2 pure copper plate, with a thermal silicone sheet in the box (no fins) | retailer listing (Evelta, Think Robotics); Radxa page has no size | not drawn |  | MISMATCH | https://evelta.com/heatsink-5519a-for-radxa-zero-3w-3e |
| port positions | two USB-C (X 37.1 to 46.0 and 49.6 to 58.5) and micro HDMI (X 9.2 to 15.7) on the Y 0 long edge, overhanging 1.25 to 1.5; microSD at the X 0 end | maker STEP, via repo section H | ports out of the -y side |  | matches | https://docs.radxa.com/en/zero/zero3/getting-started/download |

- mounting holes: If the Radxa is to be screwed down use M2.5 on 57.85 x 22.85.
- thickness, no header, parts both sides: Without the heatsink.
- Heatsink 5519A footprint x height: Not in the design. On the component side it stands about 2 + sheet over the SoC; the USB-C tops are 3.16 over the PCB, so the board gets about 1 to 1.5 taller on that side (E). The component side faces up, toward the FC deck: re-check the Radxa-to-FC gap. The 55 mm length lies along the 65 side. Measure the fitted height.
- port positions: The overhang is outside the 65 x 30 outline: check plug room on the -y side.

Mount effect: Radxa seat: add the heatsink height (about +1 to +1.5, to be measured) and port overhang on the -y side.

## 5. RadioMaster XR2 Nano ELRS 2.4 GHz receiver

Identity: RadioMaster, XR2 Nano 2.4GHz ExpressLRS (LR1121 / ESP32-C3), SKU HP0157-XR2 (retailer code). Maker URL: https://radiomasterrc.com/products/xr2-nano-2-4ghz-expresslrs-receiver

Maker page gives outline and weight but no drawing.

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| outline x thickness | 16 x 12 x 6 | maker spec | x 14.0, y 4.4, z 3.0 (x0+5.5..19.5, y 9..13.4, z 2.5..5.5) | -2 on 16, -7.6 on 12, -3 on 6 | MISMATCH | https://radiomasterrc.com/products/xr2-nano-2-4ghz-expresslrs-receiver |
| antenna | integrated 2.4 GHz tower antenna on the board; no antenna lead | maker spec | 'antennas out of the rear plate's window' |  | MISMATCH | https://radiomasterrc.com/products/xr2-nano-2-4ghz-expresslrs-receiver |
| solder pads side | castellated pads (side not stated) | maker spec; side NOT PUBLISHED | not drawn |  | NOT PUBLISHED | https://radiomasterrc.com/products/xr2-nano-2-4ghz-expresslrs-receiver |
| voltage and protocol | 5 V, CRSF plus secondary UART | maker spec | n/a |  | info | https://radiomasterrc.com/products/xr2-nano-2-4ghz-expresslrs-receiver |

- outline x thickness: The drawn box is much smaller than the receiver and reads as a part with wire antennas. Real part: 16 x 12 x 6, so the pocket/tape land and the rear plate window need re-sizing (and 6 tall, not 3).
- antenna: No lead exists: the tower stands in the receiver's own 6 mm height; it must sit in a window or at least not be shadowed by carbon or metal. Window design changes.
- solder pads side: Look at the unit: which edge and face carry the pads; wires leave there. Mass 0.8 g (maker).

Mount effect: Receiver pocket and the rear plate's antenna window: resize to 16 x 12 x 6 with the tower antenna clear.

## 6. ZTW UBEC 8A G2 (2-8S)

Identity: ZTW, UBEC 8A G2, peak 15 A, adjustable output, SKU ZTW3040011 (MotionRC code). Maker URL: https://motionrc.com/products/ztw-ubec-8a-g2-peak-15a-adjustable-output-voltage-external-bec-ztw3040011

Maker page not found; the numbers are from one distributor listing (MotionRC).

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| outline and thickness | 48 x 22 x 7 | retailer listing | 17 x 61 x 8 (61 along the core floor, y 17) | length -13, width +5, height -1 | MISMATCH | https://motionrc.com/products/ztw-ubec-8a-g2-peak-15a-adjustable-output-voltage-external-bec-ztw3040011 |
| input range | 7 to 34 V (2-8S), 8 A continuous, 15 A peak, output 5 to 8.4 V adjustable | retailer listing | n/a |  | info | https://motionrc.com/products/ztw-ubec-8a-g2-peak-15a-adjustable-output-voltage-external-bec-ztw3040011 |
| mass | 14 | retailer listing | 15 (box mass) | -1 | matches | https://motionrc.com/products/ztw-ubec-8a-g2-peak-15a-adjustable-output-voltage-external-bec-ztw3040011 |
| lead length, gauge, connectors | not published | NOT PUBLISHED | n/a |  | NOT PUBLISHED | https://motionrc.com/products/ztw-ubec-8a-g2-peak-15a-adjustable-output-voltage-external-bec-ztw3040011 |

- outline and thickness: The design box is the generic v5 envelope. Real part is 48 long x 22 wide x 7: the floor pocket needs 22 across the core instead of 17, and 48 instead of 61 along it.
- lead length, gauge, connectors: Measure input and output lead lengths, gauge and the servo-plug type; they decide where the box sits relative to the XT60 and the Radxa.

Mount effect: UBEC floor pocket (and the keep-out round it): resize to 48 x 22 x 7, leads out of the short ends (to confirm).

## 7. Amass XT60W male + female pair

Identity: Amass, XT60W-M / XT60W-F (waterproof XT60), SKU Order: ELFCULB pairs (Oct 14). Maker URL: https://www.rotorama.com/assets/docs/59d1ff80d90af05a3cb808e9023cd962/48070-1/manual-xt60w-f-en.pdf

Only the female manual was read; its drawing is an image. The XT60W is a wire-to-wire plug: it has NO panel flange or mounting ears, so it cannot take the panel XT60E1-M's two-screw mount. The manual says the connector is not load-bearing.

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| XT60W-F housing | 20.2 x 15.5 x 8.1 (+-0.3) | maker spec (Amass manual) | plug box 8.1 x 15.5 x 16.0 (plain XT60 face) | length 20.2 vs 16.0 | MISMATCH | https://www.rotorama.com/assets/docs/59d1ff80d90af05a3cb808e9023cd962/48070-1/manual-xt60w-f-en.pdf |
| mated pair length XT60W-F + XT60W-M | 33.0 +-0.5 | maker spec (Amass manual) | plug 16.0 + panel body about 15.5, less 6.0 engaged = about 25.5 | about +7.5 | MISMATCH | https://www.rotorama.com/assets/docs/59d1ff80d90af05a3cb808e9023cd962/48070-1/manual-xt60w-f-en.pdf |
| XT60W-M outline, wire/solder side | not published | NOT PUBLISHED (drawing image only) | XT60E1-M drawn: flange 27.1 x 12.1 x 3.0, screws 20.5 apart |  | NOT PUBLISHED | https://www.rotorama.com/assets/docs/59d1ff80d90af05a3cb808e9023cd962/48070-1/manual-xt60w-f-en.pdf |
| flange / mounting ears | none: wire-to-wire, not for panel mount | maker spec (manual covers wires only) | flange 27.1 x 12.1 x 3.0 and two M2.5 screws at 20.5 | n/a | MISMATCH | https://www.rotorama.com/assets/docs/59d1ff80d90af05a3cb808e9023cd962/48070-1/manual-xt60w-f-en.pdf |
| pull-apart force and engaged length | not published for XT60W; repo note: plain XT60 mate and pull 1.8 to 4.5 kgf (XT60L-M.G sheet); engaged depth when the barbs click about 6 (E) | NOT PUBLISHED for XT60W | engaged 6.0 |  | NOT PUBLISHED | https://www.rotorama.com/assets/docs/59d1ff80d90af05a3cb808e9023cd962/48070-1/manual-xt60w-f-en.pdf |

- XT60W-F housing: Cross-section 15.5 x 8.1 matches. Length (the part behind the face) is 20.2, not 16.
- mated pair length XT60W-F + XT60W-M: Longer than the panel arrangement: the drone-side XT60W-M must be held (clamp, pocket) and needs 33.0 total room from the pack-side face when mated.
- XT60W-M outline, wire/solder side: Measure the male XT60W-M: length, width, height, the shroud / barb ridge, and wire exit (wires leave straight out the back).
- flange / mounting ears: The drone-side mount drawn for the XT60E1-M (panel plate, two screws) does not apply: redesign as a clamp or pocket around the XT60W-M body, or buy the panel part.
- pull-apart force and engaged length: Pull a mated XT60W pair on a spring scale and note the click depth with a caliper; the waterproof seal adds friction.

Mount effect: Drone-side XT60 mount (core floor under the front, or the swap holder): replace the panel-plate design with a clamp for the XT60W-M and a 33 mm pair length.

## 8. Zeee 4S 1500 mAh 120C LiPo, XT60

Identity: Zeee, 4S 1500mAh 14.8V 120C soft case, XT60 (2 pack), SKU Amazon B07Y68JX7H family (per repo notes); order Oct 2. Maker URL: https://zeeebattery.com/products/zeee-4s-lipo-battery-1500mah-14-8v-120c-xt60

The repo's own pack data is a MEASURED pack (70 x 32 x 33, 165 g). The maker's size is larger, and a soft case swells.

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| length x width x height | 70 x 35.5 x 36.5 | maker listing (zeeebattery.com) | 70 x 33 x 32 | L 0, W -2.5, H -4.5 | MISMATCH | https://zeeebattery.com/products/zeee-4s-lipo-battery-1500mah-14-8v-120c-xt60 |
| mass | about 176.7 | maker listing | 165 (+ lead 10) | +11.7 | MISMATCH | https://zeeebattery.com/products/zeee-4s-lipo-battery-1500mah-14-8v-120c-xt60 |
| lead length and exit side | not published | NOT PUBLISHED | lead 10 g, runs back to the pack's front face |  | NOT PUBLISHED | https://zeeebattery.com/products/zeee-4s-lipo-battery-1500mah-14-8v-120c-xt60 |

- length x width x height: Width and height are over what is drawn. Strap channel, guides (2.75 per side) and the pack tray height are sized on 33 x 32. If the bought pack is really 35.5 x 36.5 it does not fit the guides. Measure the pack going in before printing.
- mass: Affects mass and CG a little; weigh it.
- lead length and exit side: Measure XT60 lead length, balance lead length and which end face each exits.

Mount effect: Pack tray, guides and strap channel: confirm the pack's real W x H with a caliper (35.5 x 36.5 per maker vs 33 x 32 drawn).

## 9. Props: Gemfan Hurricane SL 5125 (design default) and Hurricane 3520 (the bought one)

Identity: Gemfan, Hurricane SL 5125 3-blade T-mount 1.5; Hurricane 3520 3-blade 1.5 mm, SKU orders show only the 3520 (listed '1.5 mm 3-hole'); the 5125 is on the to-buy list (Amazon B094VKG28Q 16 pack, B08T9XZ6SW 4 pack). Maker URL: https://www.getfpv.com/propellers/mini-quad-propellers/gemfan-hurricane-sl-5125-3-blade-propeller-1-5mm-shaft-set-of-4.html (page would not load here)

Gemfan's own site was not found; values are from distributors. EMAX's manual lists both props as test props on the ECO II 2004, so both fit its shaft.

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| SL 5125 diameter | 5.1 in = 129.4 mm (BetaFPV says 127 mm disk) | retailer copy of maker spec (Pyrodrone) | R 64.7 (O129.4) | 0 | matches | https://pyrodrone.com/collections/gemfan-products/products/gemfan-hurricane-sl-5125-3-tri-blade-1-5mm-t-mount-5-inch-ultralite-racing-prop |
| SL 5125 pitch, hub thickness, mass | pitch 2.5, hub 5.5, 2.78 g | retailer copy of maker spec | swept band half thickness 4.0; mass 2.8 g | 0 | matches | https://pyrodrone.com/collections/gemfan-products/products/gemfan-hurricane-sl-5125-3-tri-blade-1-5mm-t-mount-5-inch-ultralite-racing-prop |
| SL 5125 shaft hole / mount | 1.5 mm T-mount hole; screw hole pattern not published (retail pack comes with 8 x M2 x 7 screws per 4 props) | retailer listing | n/a |  | NOT PUBLISHED | https://betafpv.com/products/gemfan-5125-3-blade-propellers-5mm-1-5mm-shaft |
| SL 5125 fits ECO II 2004 | yes: EMAX's manual lists Gemfan SL5125 thrust (1090 g at 30.2 A, 16 V, 3000KV); motor prop shaft O1.5 T-mount, 4 x M2 in the bell | maker spec (EMAX manual) | n/a |  | matches | https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf |
| 3520 diameter, hub, mass | 3.5 in = about 89 mm; hub 5.5; 1.8 g (repo section M; Gemfan page not readable here) | repo note, not re-read at the maker | retired default (R 44.45 in dimensions.md) |  | info | https://www.getfpv.com/propellers/micro-quad-propellers/gemfan-hurricane-3520-durable-3-blade-propeller-set-of-4-1-5mm.html |
| 3520 fits ECO II 2004 | yes: EMAX's manual lists the Gemfan 3520 on the ECO II 2004 (22.2 V table) | maker spec (EMAX manual) | n/a |  | matches | https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf |

- SL 5125 diameter: 127 vs 129.4 is a 1.2 mm radius spread between listings: keep 64.7.
- SL 5125 shaft hole / mount: Hole pattern: measure the hole spacing and diameter on a prop and test fit on the motor bell (EMAX 4 x M2 pattern).
- SL 5125 fits ECO II 2004: Fits. 30 A per motor at full throttle on 4S for the 3000KV.
- 3520 diameter, hub, mass: Not used by the Duet design (R 64.7).
- 3520 fits ECO II 2004: The order title says '3-hole': the ECO II bell has 4 x M2, so a 3-hole prop would use three of the four: check the unit.

Mount effect: None for geometry; swept band and disc keep-outs stay on 129.4.

## 10. usmile RC Night Flying 12 V 1.5 W LED head lights, 4 pcs

Identity: usmile (reseller brand), RC Night Flying 12V 1.5W super bright LED head lights, 4 pcs, SKU Amazon B019FD678G (title match from a search result only, page not opened). Maker URL: https://dingoship.com.au/products/usmile-rc-night-flying-12v-1-5w-super-bright-rc-led-head-lights-drone-led-light-illuminator-for-carbon-fiber-quadcopter-frame-multirotor-qav250-zmr250-qav180-zmr180-fpv-quadcopter-4pcs-1

No maker page exists; the one distributor listing that reproduces the title gives the numbers.

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| housing diameter x length | O11 x 26 | retailer listing | light strip box 2 x 8 x 8 (Clearhill COB 75 x 8 strip) | different part | MISMATCH | https://dingoship.com.au/products/usmile-rc-night-flying-12v-1-5w-super-bright-rc-led-head-lights-drone-led-light-illuminator-for-carbon-fiber-quadcopter-frame-multirotor-qav250-zmr250-qav180-zmr180-fpv-quadcopter-4pcs-1 |
| lead | JST plug on an 80 mm lead | retailer listing | lead 1.5 g |  | matches | https://dingoship.com.au/products/usmile-rc-night-flying-12v-1-5w-super-bright-rc-led-head-lights-drone-led-light-illuminator-for-carbon-fiber-quadcopter-frame-multirotor-qav250-zmr250-qav180-zmr180-fpv-quadcopter-4pcs-1 |
| mass | 5 each | retailer listing | 0.9 + 1.5 = 2.4 per strip incl. lead | +2.6 each | MISMATCH | https://dingoship.com.au/products/usmile-rc-night-flying-12v-1-5w-super-bright-rc-led-head-lights-drone-led-light-illuminator-for-carbon-fiber-quadcopter-frame-multirotor-qav250-zmr250-qav180-zmr180-fpv-quadcopter-4pcs-1 |
| voltage | 12 V DC, 'suited to 3S' | retailer listing | 3-5 V switch / lights circuit |  | MISMATCH | https://dingoship.com.au/products/usmile-rc-night-flying-12v-1-5w-super-bright-rc-led-head-lights-drone-led-light-illuminator-for-carbon-fiber-quadcopter-frame-multirotor-qav250-zmr250-qav180-zmr180-fpv-quadcopter-4pcs-1 |

- housing diameter x length: A round LED 11 x 26 replaces a flat strip. Both front-diagonal mounts must be redrawn as a round clamp or socket (O11, 26 long, light along its axis).
- lead: 80 mm may be short to reach the switch: route and extend.
- mass: 10 g for two instead of 4.8.
- voltage: The pack is 4S (14.8 to 16.8 V): 12 V LEDs run over voltage unless a resistor or 12 V regulator is added. Needs a decision, not a mount change.

Mount effect: Light mounts on the front diagonals: round O11 x 26 holders, 80 mm leads, 12 V supply.

## 11. EMAX ECO II 2004 motor

Identity: EMAX, ECO II 2004 (KV 1600, 2000, 2400, 3000), SKU KV of the 4 motors on hand not recorded. Maker URL: https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf

EMAX's own manual is hosted on Rotorama's site. Not on Amazon.

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| motor diameter x length (whole motor) | O24.7 x 19.2 | maker spec | MOTOR_R 12.3 (O24.6), MOTOR_H 19.2 | -0.1 | matches | https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf |
| mounting pattern | 4 x M2 on 12 x 12 (diagonal about 16.97) | maker spec | four O2.2 holes at radius 8.5 on 45 deg (12.02 square) | 0 | matches | https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf |
| shaft and prop mount | bearing shaft O3 steel; prop shaft O1.5; T-mount | maker spec | central relief O3.6, shaft O3 | 0 | matches | https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf |
| screws in the box | 5 x M2x6, 5 x M2x7.5, 3 x M2x8.5, 1 shaft washer + screw | maker spec | M2 x (pad + 2.5), e.g. M2 x 5 on 2.5 pad |  | matches | https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf |
| thread depth in the base | not published | NOT PUBLISHED | 2.5 assumed under the pad |  | NOT PUBLISHED | https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf |
| base diameter and underside boss/clip | not published | NOT PUBLISHED | relief O7.2 x 3.0 |  | NOT PUBLISHED | https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf |
| mass | 16.4 bare; 18 with 24 AWG 120 mm leads | maker spec | 18.0 | 0 | matches | https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf |
| max current and thrust (SL5125, 16 V) | 3000KV peak 32 A (6S); at 16 V full throttle 1090 g at 30.2 A (90 % 1010 g, 28,680 rpm); other KVs per repo section M from EMAX tables: 2400KV 850 g at 19.2 A, 2000KV 670 g at 12.5 A | maker spec (EMAX table) | n/a |  | info | https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf |

- mounting pattern: Code matches 12 x 12. The note text '16 mm diagonal' is wrong; use 16.97.
- thread depth in the base: Depth gauge or screw-in test: how far an M2 can go before it bottoms (sets the longest screw for 2.5 to 6 mm pads).
- base diameter and underside boss/clip: Measure the base OD and the shaft clip boss diameter and height under the base.
- max current and thrust (SL5125, 16 V): Max 810 W at 6S.

Mount effect: Motor pods: none (pattern, diameter and height match). Only the thread depth and base boss remain to measure.

## 12. MicoAir743v2-AIO-35A flight controller

Identity: MicoAir Tech, MicoAir743v2 AIO 35A (H743, Bluejay 35 A ESC), SKU v2, 35 A. Maker URL: https://micoair.com/flightcontroller_micoair743v2_aio_35a/

The size drawing is an image (micoair.com .../2026/04/MicoAir743v2-AIO-35A_size.webp, ArduPilot MicoAir743v2_Physical_Size.jpg); neither could be read here.

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| outline x height | 36 x 36 x 8 (8 is the overall height, includes parts) | maker spec | 36 x 36 x 8 (z+2 to z+10) | 0 | matches | https://micoair.com/flightcontroller_micoair743v2_aio_35a/ |
| mounting pattern and holes | 25.5 x 25.5, O3 (M3) | maker spec | M3 posts at +-12.75 (25.5 square) | 0 | matches | https://micoair.com/flightcontroller_micoair743v2_aio_35a/ |
| mass | 10 g | maker spec | 10.0 | 0 | matches | https://micoair.com/flightcontroller_micoair743v2_aio_35a/ |
| grommet height under the board | not published | NOT PUBLISHED | 0 (board straight on the posts; box starts z+2) |  | NOT PUBLISHED | https://micoair.com/flightcontroller_micoair743v2_aio_35a/ |
| USB-C and connector positions | not in the text; repo note: USB-C on one edge, battery pads on the next, SH1.0-6P opposite USB | NOT PUBLISHED in text (drawing image) | USB-C at the tail (rear deck reach) |  | NOT PUBLISHED | https://micoair.com/flightcontroller_micoair743v2_aio_35a/ |
| heaviest parts side | not published | NOT PUBLISHED | n/a |  | NOT PUBLISHED | https://micoair.com/flightcontroller_micoair743v2_aio_35a/ |

- grommet height under the board: Measure the bought grommets (height compressed and free, OD, bore) and the tallest part on the UNDERSIDE of the board.
- USB-C and connector positions: Check the unit: USB-C edge and corner, battery pad edge, SH1.0 edge and plug heights (they set deck clearances).
- heaviest parts side: Look: ESC MOSFETs and capacitors are usually on the underside of an AIO; note the tallest cap height on each face.

Mount effect: FC deck: none from the numbers read; grommet height and underside parts decide the post height.

## 13. Carbon: 3 mm solid rod (METERXITY 3 x 300, FOCMKEAS 3 x 400); 6 x 4 tube (Pangda 1000, uxcell 400)

Identity: generic Chinese pultruded / roll-wrapped carbon (no maker page), 3 mm solid rod; 6 x 4 x 1000 and 6 x 4 x 400 tube, SKU n/a (Amazon sellers; not opened). Maker URL: https://www.easycomposites.eu/3mm-carbon-fibre-rod

No data from the actual sellers. Reference values come from Easy Composites (3 mm solid pultruded) and TAP Plastics (pultruded rod and tube). design.py already uses SECTIONS rod3 = solid 3.0 with a 3.2 bore and tube64 = 6 x 4 tube with a 6.2 bore, both E 120 GPa, rho 1.6; the 3.175 x 1.83 tube is only the older research pick.

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| 3 mm solid rod outer diameter | 3.0 +-0.1 | distributor spec (Easy Composites) | d_out 3.0, socket bore 3.2 | 0 | matches | https://www.easycomposites.eu/3mm-carbon-fibre-rod |
| 3 mm solid rod mass per metre | about 11 (gross shipping weight 11 g per 1 m; computed 10.6 at 1.5 g/cc) | distributor spec / computed | 11.3 (rho 1.6 x area 7.07) | +0.3 to +0.7 | matches | https://www.easycomposites.eu/3mm-carbon-fibre-rod |
| 3 mm solid rod modulus and strength | Easy Composites: tensile modulus 28 to 40 GPa, strength 400 to 500 MPa (low; looks like a mixed-fibre rod); TAP pultruded carbon rod 134 to 138 GPa tensile, flexural 131 GPa and 1.83 GPa (6.1 mm rod only) | distributor spec | E 120 GPa, strength 1000 MPa | spread 28 to 138 | MISMATCH | https://www.tapplastics.com/image/pdf/Pultruded_Carbon_Rods__Tubes.pdf |
| 6 x 4 tube mass per metre | no seller figure; computed 25.1 g/m (area 15.71 mm2, rho 1.6) or 23.6 at rho 1.5 | computed | 24.3 (research); design rho 1.6 gives 25.1 | +-1 | matches | https://www.tapplastics.com/image/pdf/Pultruded_Carbon_Rods__Tubes.pdf |
| 6 x 4 tube modulus | TAP carbon tube: 134 GPa tensile, flexural 127 GPa, 1.37 GPa flexural strength (a pultruded tube); a roll-wrapped one is lower (80 GPa typical) | distributor spec | E 120 GPa, strength 600 |  | NOT PUBLISHED | https://www.tapplastics.com/image/pdf/Pultruded_Carbon_Rods__Tubes.pdf |
| bought-rod modulus and mass | not published | NOT PUBLISHED | E 120 GPa |  | NOT PUBLISHED | https://www.easycomposites.eu/3mm-carbon-fibre-rod |

- 3 mm solid rod outer diameter: Bore 3.2 leaves 0.1 to 0.3 clearance: ok.
- 3 mm solid rod modulus and strength: The two distributors disagree by a factor of 3 to 4. The bought rods' E is NOT PUBLISHED: bend-test one (see last row). If it comes near 30 GPa every rod-stiffness number in the design is optimistic.
- 6 x 4 tube modulus: Measure the Pangda tube: weigh 1 m, 3-point bend a 300 mm span with a known load and read the deflection; then E = F L^3 / (48 I d).
- bought-rod modulus and mass: Weigh 300 mm of the 3 mm rod and a 400 mm piece of tube on a 0.01 g scale; bend one rod over a 100 mm span with a 100 g weight and a caliper for the deflection.

Mount effect: None geometrically; the rod stiffness assumption (E 120 GPa) is unverified for the bought rod.

## 14. Hardware: M3 hex standoff kit, M3 x 50 socket head cap screws, M2/M3 head sizes

Identity: ISO / DIN standards (the kit and the screws are generic), ISO 4762 / DIN 912 socket cap; ISO 7380-1 button; ISO 7045 pan, SKU n/a. Maker URL: https://accu-components.com/us/metric-cap-head-screws/3789-SSCF-M2-3-A2

Head sizes are standard values (Accu Components catalogue pages quoting the standard; Engineers Edge for ISO 7045). Key access length is not in the standards: E from typical L-key short arms.

| Dimension | Maker value | Tag | Design | Delta | Verdict | Source |
|---|---|---|---|---|---|---|
| ISO 4762 M2 head | head O3.8 x 2.0 high, 1.5 hex key | standard (via Accu) | head room under the pad: O4.0 x 2.2 deep | +0.2 / +0.2 | matches | https://accu-components.com/us/metric-cap-head-screws/3789-SSCF-M2-3-A2 |
| ISO 4762 M3 head | head O5.5 x 3.0 high, 2.5 hex key | standard (via Accu) | FC posts / M3 pads (not enumerated) |  | matches | https://accu-components.com/au/metric-cap-head-screws/2802-SSC-M3-20-A2 |
| ISO 7380-1 button M3 head | head O5.7 x 1.65 high, 2.0 hex key | standard (via Accu) | n/a |  | info | https://accu-components.com/us/socket-button-screws/8101-SSB-M3-6-A2 |
| ISO 7380-1 button M2 head | head about O3.5 x 1.3 high, 1.3 hex key | standard (recalled, not fetched) | n/a |  | info | https://accu-components.com/us/socket-button-screws/8101-SSB-M3-6-A2 |
| ISO 7045 pan M2 and M3 head | M2 O4.0 x 1.6; M3 O5.6 x 2.4 (Phillips/Pozi cross recess) | standard (via Engineers Edge) | O4.0 head room (matches M2 pan) | 0 | matches | https://ns1.engineersedge.com/iso_phillips_Pan_head_screw.htm |
| hex key straight access length | not in any standard; typical L-key short arm about 14 (1.5 key) to 18 (2.5 key) plus head height, so about 17 for M2 and 22 for M3 of straight line above the head | E guess | no access probes noted for M2 pads |  | NOT PUBLISHED | https://accu-components.com/us/metric-cap-head-screws/3789-SSCF-M2-3-A2 |
| M3 x 50 socket head cap screw | head O5.5 x 3.0, key 2.5, thread length b = 18 (ISO 4762, L <= 125: 2 d + 12); the shank under the head is unthreaded for 32 | standard | n/a |  | info | https://accu-components.com/au/metric-cap-head-screws/2802-SSC-M3-20-A2 |
| M3 hex standoff across flats | 5.5 typical for M3 (steel/brass, e.g. 9 mm x 5.5 hex); 4.5 also exists in brass kits | retailer listing | not drawn |  | NOT PUBLISHED | https://hkcn.rs-online.com/web/p/spacer-standoff-kits/2179300 |

- ISO 7380-1 button M2 head: Confirm on the catalogue page before it governs a cut.
- ISO 7045 pan M2 and M3 head: M2 pan and M2 socket cap both fit the O4.0 x 2.2 seat.
- hex key straight access length: Test with the actual keys from the screw bags: measure the short arm length and the minimum angle the key can tilt; a ball-end key allows 25 deg.
- M3 x 50 socket head cap screw: A 50 mm screw is only threaded for the last 18 mm.
- M3 hex standoff across flats: Measure the bought kit's hex across flats and the male stud length with the caliper: the clearance and wrench room depend on 4.5 vs 5.5.

Mount effect: None found yet; only the standoff hex and key arm remain to measure.
