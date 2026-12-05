## 2. How every option was tested

**The drone.** V2 as the joint study left it (`overseer+j`: V2 with the joint pick overseer_through), 2348 g with today's
TPU (F). The model is landing model v2 (`duet/tests/landing_model.py` CAP_V2, dynamic, Newmark) with the soft mount tooling
(`duet/tests/soft_mount.py`, `soft_mount_field.py`): every member, joint and the velcro pack strap is checked against its
capacity at every step; a bumper is a force curve along its axis (its law).

**The laws.** Each foot or top is a part spec (`duet/overseer/tpu2.py`): footprint, crown height, pattern and a stack of infill
layers from the crown down, plus an optional stiff stop (a slicer modifier cylinder low in the column) or a stepped top. Its
force curve comes from the 4 Dec bumper study's column model (`duet/bumpers/v3.py`: every column of the part crushed as layers
in series, the honeycomb's first-crush peak 1.5 x the plateau, a column over air capped), generalised to n layers, stops and
steps (E). Today's foot through the general rule gives 2.05 / 2.32 / 2.58 J below 300 / 600 / 1000 N against v3's own 2.05 /
2.32 / 2.58 (E, the check that the new rule is the old one). Grams: TPU skin, the solid zone under the plate and each layer's
core at its infill, plus the PCTG plate and two M3 screws (part), plus two inserts (tip mass in the frame) (E).

**The cases.** Five governing landings, each from 30 cm first, then real drops until the safe height is bracketed or within
10 % of a drop (up to four drops a case, every case within 1.3 x the lowest): a 20 deg and a 30 deg tilted landing on the
corner foot (az 135), the two one-foot landings at 30 deg (XB2, XB1), and the flat landing on all eight feet. The safe landing
height is the lowest of the five (F). Side hits: front and side walls at 1.5 m/s, safe speed = 1.5 / u (F). A soft mount adds
its modes (the FC, cameras and lidar must stay at or over 100 Hz, DEFAULT hard rule).

**The finalists** go through the full landing model v2 run (`run_v2`: a quasi-static pass, a dynamic screen of every case
including the eight 30 deg tilts, the worst three confirmed), the rebound from 30 cm and five wall directions
(`tpu2_field.py final`).

**The score.** Safe landing height per kg of drone (cm / kg, F): the energy a landing carries is m g h, so height per mass
ranks hit tolerance per gram. Gates: durability (section 3), both side hits at 1.5 m/s, the sensors at 100 Hz with a soft
mount. Within 3 % of the best score the lightest wins (DEFAULT).

**Not tested, and why.**
- The limit strap: a strap stops a sprung section from extending (rebound); a pad has nothing to extend. The rebound is
  reported per finalist instead (TPU's hysteresis, eta 0.5 in the model, E).
- Rubber, bungee and other elastomers than TPU: Spark's TPU rule (feet, skids, strips and bumpers only) and his 4 Dec
  "rubber and bungee stuff are going to degrade". The one non-TPU soft mount (I07) is a reference only.
