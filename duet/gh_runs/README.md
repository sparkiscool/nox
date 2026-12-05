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
   `out` is the folder uploaded as the artifact (named `name`), also on a failure or a timeout. `minutes` (≤ 350)
   stops the command first, so a long run must checkpoint into `out` and be resumed by a second list.
2. Commit and push the list. `.github/workflows/topo.yml` starts one job per run in every list the push added or changed.

## Pull results back

`python3 duet/gh_runs/pull.py <list>` lists that branch's latest topo workflow run, each job's state, and unpacks every
finished artifact into its `out` folder. Check sparingly: a run takes hours, and every check costs Claude usage.
