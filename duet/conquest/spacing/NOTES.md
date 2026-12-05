# Conquest prop spacing, open props (5 Dec)

Spark dropped the prop rings ("just fully space them out more"). This folder answers: how far apart must four open
1045 props (D 254) sit before their interaction stops costing thrust. Script `spacing.py` (writes `spacing.json`,
`pics/spacing.png`), picture code `pic.py`. Tags: P published, C calculated (geometry), E estimate, F model.
Run: `nice -n 15 python3 -m duet.conquest.spacing.spacing`.

## Pick

**Tip to tip gap 105 mm (0.41 D) in a square X: centres 359 mm apart, span 613 x 613 mm (C).** Interaction loss
0.92 % of thrust at equal power per prop (E, central fit; band 0.41 to 1.71 %). Arms and bumpers grow about 167 g
over a zero gap (E, aero.py's per-mm estimate). Hover 12.44 min on the 1700 g no-duct core (E, aero.py's method).

- The H (side pairs, 0.5 D fore-aft gap) is not better: at 1 % it needs an 84 mm side gap but is 635 mm long, so it is
  longer (635 vs 609) and larger in area (37.6 vs 37.1 dm2) than the central square (C, E). A free rectangle search (any fore-aft and side gap) lands on the
  square every time (`gap_for_target.*.rect`).
- 1 % gap by band (E): low 73 mm (span 581), central 101 mm (span 609), high 144 mm (span 652). The decay length is the
  least known number; the pick is the central one rounded up to 5 mm.
- Honest trade: by hover time alone the best gap is about 29 mm (span 537, loss 4.2 %, 12.97 min, E), and anything from
  13 to 50 mm is within 0.06 min of it. Going to 105 mm costs about 0.5 min of hover because the bigger frame's grams
  cost more than the thrust it wins back. That rests on aero.py's 1.6 g per mm of gap (arms, side bumpers; E); if the
  redrawn core grows less than that per mm, the wide gap costs less. Spacing out also cuts the thrust ripple (S1: about
  2.4 times the single-rotor level at 0.05 D, dropping once the gap passes about 0.5 D), which helps vibration and noise.

## aero.py check: it was far too optimistic

core_b/aero.py gives 0.33 % loss at a 0.05 D gap (13 mm) for the X square. Every hover test below puts a pair of props at
3 to 6.5 % of D apart at roughly 1.5 to 6 % thrust lost at equal power per neighbour (converted, E), so a quad with two
close neighbours loses about 5.8 % at 0.05 D (E, central; band 5.6 to 6.2, point scatter about a factor 2). aero.py read
Shukla and Komerath's "no noticeable change in figure of merit from 0.05 to 0.25 D" as "no loss"; the other tests say
the loss is real and decays over a few tenths of D, not 0.02 D. Recalibrated here; aero.py itself is untouched (another
worker owns core_b).

## Model (E)

Per prop, thrust lost at equal power, neighbours added: l(g) = A exp(-g / lam), g each neighbour's tip gap in D (the
diagonal prop's gap is sqrt(2)(1 + g) - 1).

- **Converting the tests.** Most tests held rpm and measured the thrust drop a. The flight controller holds thrust, so
  the equal-power loss is 1 - (1 - a)(1 - r a)^(-2/3), with r = 0.38 the torque drop per unit thrust drop (S4's
  averages, CT -4.77 %, CQ -1.8 %; applying it in hover is E). That makes the equal-power loss about 0.75 a. A quad's
  drop is split over its two adjacent neighbours (S3 shows four rotors about double two).
- **A:** weighted log-mean of the converted points: 3.5 % per neighbour at zero gap (E). S5 weighted half (its
  reference is a scaled single rotor, not a measured one).
- **lam (decay length):** S3's quad wake tilt falls from 10.8 deg at s/R 0.13 to 4.3 deg at s/R 0.66. If the loss goes
  with the tilt, lam is 0.29 D; if with 1 - cos(tilt), 0.14 D. Central 0.20 D. S1 and S3 both show the effect fading by
  about 1 D (s/R 2), which all three fit.
- **Hover:** aero.py's method (duet/tests/propulsion.py table x2216_880_1045, 4S 5200, 24 W avionics), power at equal
  thrust (1 - l)^(-3/2), arm wash 0.4 %, size mass 4 x 0.106 g/mm x 1.3 on the half diagonal plus 2 x 0.6 g per mm of
  fore-aft length (aero.py's numbers, E). AUW base 1700 g (aero.py's no-duct core, E; `SP_AUW_BASE` overrides).

## Published points (P, converted to per neighbour at equal power, E)

| key | test | gap / D | what they measured | per neighbour, equal power |
|---|---|---|---|---|
| S1 | Zhou et al. 2017, pair, D 240, 4860 rpm | 0.05 | fixed-rpm thrust drop under 2 % | 1.5 % (upper bound) |
| S3a | Lee et al. 2021, pair, D 76, Re 34 to 54k | 0.065 | fixed-rpm thrust drop over 4 % | 3.0 % (lower bound) |
| S3b | Lee et al. 2021, quad | 0.065 | over 8 % | 3.05 % each of 2 |
| S4 | Comunian et al. 2026, pair, D 300 | 0.033 | hover thrust drop about 8 %, efficiency about 4 % | 6.1 % |
| S5a | Intaratep et al. 2016, Phantom II, 2 rotors | 0.036 (E) | thrust -5.8 % vs a scaled single rotor | 4.4 % |
| S5b | same, 4 rotors | 0.036 (E) | -7.3 % | 2.8 % each of 2 |
| S2 | Brazinskas et al. 2016, 16 in tandem, 0.05 D stagger | 0 | about 3 % power loss near d/D 1 | 2.0 % |

Not in the fit: S6 (Shukla and Komerath 2018, D 272, so close to ours: no noticeable figure-of-merit change from
0.05 to 0.25 D at Re 80k, a dip at small gaps at Re 40k; their figure-of-merit uncertainty is 9 %, so it bounds
little); S7 (Yoon et al., NASA, a quad CFD: closer rotors cut thrust by up to 4 %, gaps not given in what I read);
S8 (Lei and Wang 2020: micro quad, reports thrust gains over isolated rotors that conflict within the paper itself);
S9 (Bhardwaj et al. 2023: a 12 in pair loses thrust when close, no numbers); S10 (Kostek et al. 2024: forward flight
only); S11 (Theys et al. 2014: coaxial and overlap only).

## Not verified

- No test found with four 10 in props swept across gaps at our Reynolds number (about 90k at 6350 rpm hover, E). The
  fit mixes 76 mm to 406 mm rotors; S3 is low Re, where S6 shows interaction grows.
- S3 gives "more than" values (lower bounds), S1 a "less than" (upper bound).
- The torque-to-thrust ratio r is S4's average over forward speeds, used in hover (E).
- Phantom II motor spacing (350 mm wheelbase) is the maker's commonly quoted figure, not checked here (E).
- The decay length lam is inferred from S3's wake tilt, not measured as loss vs gap; it sets the 1 % gap (73 to 144 mm).
- Props here are assumed counter-rotating neighbours (the usual quad); no test separated co- and counter-rotation in hover.
- The size-driven mass per mm (1.6 g) is aero.py's estimate, not the redrawn core.

## Sources

- S1: Zhou, Ning, Li, Hu, "An Experimental Study to Quantify the Rotor-to-Rotor Interaction Characteristics of a Small
  Unmanned-Aerial-Vehicle", ISPIV 2017. https://journals.library.iit.edu/index.php/ISPIV/article/view/39
- S2: Brazinskas, Prior, Scanlan, "An Empirical Study of Overlapping Rotor Interference for a Small Unmanned Aircraft
  Propulsion System", Aerospace 3, 32 (2016). https://eprints.soton.ac.uk/401416/1/aerospace-03-00032.pdf
- S3: Lee, Chae, Woo, Jang, Kim, rotor-rotor interaction of a hovering quadrotor (wake and thrust loss vs s/R), IEEE
  Access 2021. https://core.ac.uk/download/475206702.pdf
- S4: Comunian, Montagner, Serpieri, Cafiero, side-by-side propellers at low Reynolds number, Aerospace Science and
  Technology 171 (2026). https://iris.polito.it/retrieve/handle/11583/3006550/958397
- S5: Intaratep et al., "Experimental Study of Quadcopter Acoustics and Performance at Static Thrust Conditions", AIAA
  2016-2873. https://www.bu.edu/ufmal/files/2016/07/aiaa-2016-2873.pdf
- S6: Shukla, Komerath, "Multirotor Drone Aerodynamic Interaction Investigation", Drones 2(4) 43 (2018).
  https://mdpi.com/2504-446X/2/4/43
- S7: Yoon, Lee, Pulliam, "Computational Analysis of Multi-Rotor Flows", AIAA SciTech 2016.
  https://ntrs.nasa.gov/archive/nasa/casi.ntrs.nasa.gov/20160004754.pdf ; the 4 % figure as cited by Healy et al. (RPI):
  https://move.rpi.edu/sites/default/files/publication-documents/JAHSSpacingFinalFormatted.pdf
- S8: Lei, Wang, "Aerodynamic Optimization of a Micro Quadrotor Aircraft with Different Rotor Spacings in Hover",
  Applied Sciences 10(4) 1272 (2020). https://www.mdpi.com/2076-3417/10/4/1272/htm
- S9: Bhardwaj, Woodhead, Scholz, Chong, two-propeller noise and thrust in hover, AIAA 2023-3223.
  https://bura.brunel.ac.uk/bitstream/2438/28488/6/FullText.pdf
- S10: Kostek et al., quadrotor rotor interactions (DLR and partners), JAHS 2024. https://elib.dlr.de/207785/1/s9.pdf
- S11: Theys et al., "Influence of propeller configuration on propulsion system efficiency of multi-rotor UAS", 2014.
  https://orbi.uliege.be/handle/2268/200697
