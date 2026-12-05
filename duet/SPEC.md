# Duet test harness: shared format and test list

Everything here is NEW work on branch `claude/duet-version-u2vinb` of sparkiscool/nox. Spark's current designs live in a
separate repo, read-only at `/home/claude/sparkiscool/noxen` (commit 3390ad1). Never edit, move or delete anything there; to
run its tools, copy what you need into a scratch folder (or import from it read-only with `sys.path`). The baselines are
**Scout v5** (`systems/scout_v5.assembly.json`, `tools/scout_v5_shape.py`, `systems/scout_v5.cage_loads.json`,
`systems/scout_v5.stress.json`) and the **Overseer** (`systems/overseer.assembly.json`, `systems/overseer.cage.json`,
`tools/cage_loads.py`, `systems/overseer.cage_loads.json`).

Units: mm, g, N, MPa (N/mm2), s. Frame: x forward (nose), y left, z up.

## 0. How a design choice is made (Spark, 4 Dec, standing rule for this build)

Spark: "We need to stop comps comparing one or two structures I thought we are doing research and testing for each design
choice" and "This includes the shape of the bumpers as well".

- No choice is settled by comparing one or two options. That covers infill, bumper shape, node shapes, guards, layouts,
  materials, fasteners, topology setups and anything else.
- Every choice gets real research first: the literature and known practice, cited by name and year, with each number tagged
  P (paper's measurement), M, C, E or F.
- Then a broad tested comparison of the serious candidates on the drone's own models: landing.py / landing_s.py, the crash
  cases, the system checks and the solid gate.
- The method, the whole field tried (with each one's numbers), the sources and why the pick won are written in the part's
  NOTES or STUDY file before the pick is used.
- What only a physical test can settle is said, with the coupon plan that settles it.
- A DEFAULT taken without that comparison is marked as such and listed for a redo.

## 1. Assembly manifest (`<drone>.assembly.json`)
Exactly the repo's `tools/system_check.py` manifest format (read its docstring), so the repo's own tool runs on Duet and
baseline alike: `parts[]` with name, mesh (STL path, drone frame) or box/cylinder, role (cage | protected | structure |
bought), protect, material (pctg | tpu | carbon | ...), mass_g, cg, tag (M/C/E/P), printed (bool), plus `cage_shell`,
`openings`, `cg_ref`, `thrust_axis`, `cg_tol_mm`, `cage_margin_mm`, `machine`. Extra keys Duet adds:
- `props`: list of {"centre": [x,y,z], "axis": [0,0,1], "r_mm": swept radius, "motor": part name}
- `propulsion`: {"motor", "kv", "prop", "cells", "pack_mAh", "pack_Wh"}
- `sensors`: list of {"name", "part", "min_hz"}

## 2. Frame model (`<drone>.frame.json`)
```
{"name", "nodes": [[x,y,z], ...], "node_names": [...],
 "sections": {"rod3": {"E", "A", "I", "J", "G", "g_per_mm", "d_out", "d_in", "material", "strength_MPa"}, ...},
 "members": [{"i", "j", "section", "role": "cage|arm|tie|boom|truss", "name",
              "socket_i": {"depth_mm", "bore_mm", "wall_mm"} | null (null = continuous through the node / rigid weld),
              "socket_j": ...}],
 "springs": [{"i", "j", "role": "decoupler|seat", "k_axial", "k_lateral", "k_rot",
              "preload_N" (force below which it is rigid; 0 = plain linear), "k_after" (N/mm past the preload),
              "stroke_mm" (free travel before it bottoms out on a stop), "note"}],
 "rigid_bodies": [{"name", "mass_g", "cg": [x,y,z], "I_gmm2": [Ixx,Iyy,Izz] or null, "nodes": [ids slaved to it]}],
 "masses": [{"node", "mass_g", "what"}],
 "contact_nodes": [ids that can touch a wall or the floor (the cage hull)], "landing_nodes": [ids],
 "protected": [{"name", "body" | "node", "clearance_mm"}],   # e.g. prop discs on the motor pods: how far the cage may move toward them
 "capacities": {"socket_shear_MPa": 10, "socket_bearing_MPa": 40, "node_MPa": 40, "decoupler_N": ...},
 "sensors": [{"name", "body" | "node", "min_hz"}]}
```
A member's socket end defines its joint capacity with the repo's own formulas (`tools/scout_cage_loads.py` docstring):
pull-out = pi d L tau (tau 10 MPa E), side bearing = sigma_b d L (40 MPa), end moment = 40 MPa x d L^2 / 6; rod bending
1 GPa over pi r^3/4 (3 mm rod 2.6 N m); tube: carbon 600 MPa flexural (E) unless the research file says better.

## 3. Tests (each the same code on baseline and Duet; every number tagged E/C/M)
- T1 mass and CG: all-up mass from the manifest; CG offset from the thrust axis (pack in).
- T2 propulsion: T/W, hover throttle, hover current and power, hover time (80 % usable), from
  `/mnt/project-files/noxen/duet/research/propulsion_and_parts.md` when it exists (else the repo's dimensions.md numbers).
- T3 frame, static (the repo's own method, `tools/cage_loads.py`): 35 g crash in 14 directions onto the hull face the CG ray
  leaves through, 6 g flat landing, 6 g rough landing rolled/pitched 20 deg. Per case: worst member axial / Euler pinned-end
  buckling load, worst socket pull-out / side / moment vs capacity, worst rod bending vs strength, largest node deflection,
  largest motor-pod deflection toward its prop's cage. Result = the worst utilisation over all cases (lower is better).
- T4 impact (energy): the drone hits a rigid wall / floor at speed v in each of the 14 directions. Incremental nonlinear
  solve: the contact face is held, the drone's masses load it in the T3 pattern, the load factor rises; a member that
  reaches its Euler load becomes a constant-force element (post-buckling plateau), a spring past its preload goes soft,
  a spring at its stroke stops; stored energy U(load) is integrated. Survivable speed = sqrt(2 U / m) at the first
  failure (any socket, rod, tube, node, spring stop overload, or the cage reaching a protected part). Also the peak
  deceleration (g) of each rigid body and the peak node force at v = 3 m/s. Higher survivable speed wins.
- T5 stiffness and vibration: free-free modes (first elastic), each motor pod's first mode and static deflection under
  1 N of thrust, each sensor mount's first mode vs min_hz (100 Hz), and the core body's mode on its suspension.
- T6 protection (`tools/system_check.py` in a scratch copy): cage-first flat walls and edge/post probes, shell closure,
  largest cell; plus a sphere probe: the largest ball that can reach any prop disc or protected part through a cage
  window (smaller is better).
- T7 downwash: the repo's actuator-disc model (`tools/scout_v5_downwash.py`) generalised to any manifest: hover thrust
  lost to parts in the slipstream (%).
- T8 printability: every printed part fits the A1 mini (180 x 180 x 180, any orientation it is printed in), passes the
  repo's `tools/solid_check.py`, its print mass, a print time estimate (E), overhang area needing support, part count,
  distinct part count, carbon cuts (count, total length).

Outputs: `duet/results/<design>.json` per design (every metric with its tag) and `duet/results/compare.json` (baseline vs
Duet, per metric: value, which is better, by how much).
