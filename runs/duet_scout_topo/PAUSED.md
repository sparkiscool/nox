# Duet Scout topology: paused 4 Dec 00:48Z (Spark: Overseer first)

Every queue, run and prep process was stopped. Nothing is running. Runs cut off keep their `ck.npz` (not committed) and resume with `--resume`.

## Accepted (gate and wall2 PASS, worst <= drawn, mass <= 1.10 x max(drawn, ref))
| part | run | drawn g / worst | topo g / worst |
|---|---|---|---|
| T0 (twin T6) | pass5 | 3.70 / 0.097 | 4.75 / 0.064 |
| T2 (twin T4) | pass5 | 3.69 / 0.073 | 4.77 / 0.053 |
| B7 | pass5 | 3.77 / 0.120 | 4.73 / 0.092 |
| M1 (twin M5) | pass5 | 2.07 / 0.060 | 2.74 / 0.058 |
| head | pass5 | 10.77 / 0.288 | 11.47 / 0.103 |
| B1 (twin B5) | pass6 | 5.87 / 0.096 | 8.20 / 0.088 |
| B3 | pass6_h110 | 8.68 / 1.223 | 12.15 / 0.979 |

## Kept drawn after three strikes
- B0: best 0.075 vs drawn 0.012. B2: best 0.053 vs drawn 0.017. In both, the sockets at the 2.6 wall alone weigh 1.25 x the drawn node, so the sockets set the mass.
- pod1: 0.463 vs 0.336. pod2: 0.518 vs 0.177 (strike 3 was pass6_h110).

## Open
- **core** (Spark: from topology, no drawn fallback). The v3 full run `pass6_c` reached worst 0.845 against the drawn 2.944, at 81.4 g against 72.99 g. It failed the gate on drawn walls of 0.7 to 1.0 mm after the cuts and on a 3.0 neck, and its mirror read 11.1 mm.
  - The pass 7 setup is in `duet/scout/topo/pass7/core`: mirrored about y = 0, with 2.8 cm3 of thin drawn wall frozen to WALL_MIN.
  - It was built with the 0.9 thin rule and flagged 2 walls it could not fix. The code now repairs at the 2.0 rule (erode 1.05); the rebuild was stopped before it wrote, so rebuild first.
  - Still to do: the full run, and the fair run at mass <= 72.99 g (or the lowest mass that beats 2.944).
- **cradle**: strike 3, `pass6_k5` (conn_ratio 5), cut off mid-run.
- **R0**: 2 strikes, both weaker at 0.466 vs 0.315, with ref 0.386. h110 changed nothing: the extra volume went unused. Strike 3 needs a real setup change.
- **M3**: 1 strike (0.075 vs 0.056). `pass5_smoke_h110` repeated the pass 5 setup (the head is v6 only), so it does not count. Its pass 6 setup is built; strike 2 was queued but never started.
- **M7, LEDL1, LEDL2**: the pass 5 smokes pass (M7 1.98 g; LEDL1 0.227 and LEDL2 0.221 vs 0.317). Their full runs were cut off.
- **Swap**: an uncommitted provisional swap (the 7 accepted parts) sits in `duet/scout/meshes_topo`, `scout_duet_topo.*.json` and `topo_swap.json`. Its overlaps are 5 to 8 mm3, 0.233 mm deep, into the TPU foam domes B1, B3, B5 and B7. The drawn parts read 0 there.
- Not run: the whole-Scout recheck (needs about 6 GB alone: run it with no topology run going), printset, coupons (done: 00 to 10).

## Resume (from this worktree, one queue under the heavy lock)
```
python3 duet/scout/topo_prep.py --pass pass7 --v7 --only core
nohup nice -n 10 flock /tmp/claude-0/heavy.lock python3 duet/scout/topo_queue4.py --pass pass6 --slots 4 \
  core@pass7@--gen=18,--set=conn_ratio=5,--tag=d,--no-smoke \
  cradle@pass6@--set=conn_ratio=5,--tag=k5,--no-smoke,--resume \
  M3@pass6@--bound-head=1.10,--tag=h110 \
  M7@pass5@--no-smoke,--resume LEDL1@pass5@--no-smoke,--resume LEDL2@pass5@--no-smoke,--resume \
  > runs/duet_scout_topo/_queue_resume.log 2>&1 &
```
Fair core run, after the first one passes: `core@pass7@--gen=<g>,--set=conn_ratio=5,--tag=fair,--no-smoke`, with `<g>` set so the mass is <= 72.99 g.

Then:
1. `python3 duet/scout/topo_swap.py --pass pass5,pass6,pass6_h110,pass7_d --no-tests`
2. The `run_mesh`, `clearance` and `run_struct --wash` commands from the brief.
3. `python3 duet/scout/printset.py` (40 files).
