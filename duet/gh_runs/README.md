# Topology runs on GitHub Actions

Spark (5 Dec): every V2 topology run goes to GitHub's runners, not the cloud box, to save his Claude usage. The repo is
public, so standard Linux runners are free: 4 cores and 16 GB each, up to 20 jobs at once, 6 h a job.

## Start runs

1. Write a run list `duet/gh_runs/<list>.json` (one per batch; a new name or a changed file starts it):

   ```json
   {"runs": [
     {"name": "plate1-pass5", "cmd": "python3 duet/overseer/topo_queue.py --one plate1 --pass pass5",
      "out": "duet/overseer/topo_runs/plate1/pass5", "minutes": 340}
   ]}
   ```

   `cmd` runs from the repo root on a fresh checkout of the pushed commit, so everything it reads must be committed.
   `out` is the folder the job commits back onto the branch (one commit, "gh run <name>: results (<state>)"), also on a
   failure or a timeout; a file over 45 MB is left out and named in `out/gh_too_big.txt`, so write final meshes only. `minutes` (≤ 350)
   stops the command first, so a long run must checkpoint into `out` and be resumed by a second list.
2. Commit and push the list. `.github/workflows/topo.yml` starts one job per run in every list the push added or changed
   on the branch itself (a list that arrives through a merge does not run). A run whose `out` folder already holds a
   finished `gh_state.json` (done, failed or capped) is skipped, so a list never runs twice; to run it again on purpose,
   use a new `out` folder or add `"rerun": true` to the run (or to the list). A list with `"retired"` (a superseded design)
   never runs again.
3. Merge another branch with `git merge --no-ff`: a fast-forward puts that branch's commits on this branch's first-parent
   line, and its lists would count as this branch's own.

## Self-healing (Spark 5 Dec)

Every job gets up to three attempts in the same workflow run (`a1` to `a3`, `.github/workflows/topo-attempt.yml`), each
up to `minutes`, with 16 GB of swap on top of the runner's 16 GB. An attempt that times out or is killed for memory is
resumed by the next one from its checkpoints (the out folder, `ck*.npz` included, rides in the Actions cache between
attempts); one that ends with any other error is not retried. `out/gh_state.json` says how the job ended: done, failed,
or capped (still timing out or out of memory after the third attempt). Each attempt commits its out folder back
(checkpoints left out). `GH_PREV` (the last attempt's state) and `ATTEMPT` reach the command, so a job script can go
coarser after an `oom`. The workflow run ends when every job has, which is the one time to read results.

## Pull results back

`python3 duet/gh_runs/pull.py [--branch B]` prints that branch's latest topo workflow run and each job's state, then
`git pull`s the branch, which brings every finished job's out folder. Artifact downloads are blocked from the cloud boxes,
so results come back through git only.

No check-ins (Spark 5 Dec: no Claude usage on check-ins): after a push, wait shell-side for the run to finish (one
background command that asks the GitHub API until the run completes) and read results once, when it has.
