# Fit queue

`driver.py <queue dir>` pulls `jobs.jsonl` onto the kfit, bfit and laptop lanes, the laptop drives it and has to stay awake.
The bfit lane waits while `ssh batocera-fit` does not answer.

## Cluster queue

`kq` runs the standard autolite fit of a device as a Kubernetes Job in namespace `livewdf-fit`, so the queue lives on the
cluster and keeps going while the laptop sleeps or changes network. The laptop only submits and collects.

- One Job per device and ref (`kq-<device>-<sha8>`, label `app=livewdf-fit-queue`): the init container `render` runs
  `autolite.py` with a runner that gives every fit back, so the pools (`gen_pool.py`, verified) and Full references land
  on the volume; the container `fit` runs `autolite.py` again, which reuses them and does the fits, the Lite scoring and
  the pick in the pod. A pod that dies is retried (`backoffLimit`), and autolite picks up the finished pools, references
  and fits. Finished Jobs go after three days, their results stay on the volume until collected.
- The volume `kq-data` mirrors `$HOME`, so every path a fit records reads as on the laptop. The bench of the ref, the repo
  at the ref, the T3K signal, the scorer's inputs and a first copy of `lites.sqlite3` are shipped once (by sha).
- The quota `kq-jobs` lets two Job pods run at once; more wait as queued. Requests are small, everything runs at
  nice 19, and a Job fits one candidate at a time, started only while the node has spare cores and 6 GiB free, so kfit,
  krender and ktest keep the node first.

One-time: `fit-tools/queue/kq setup`. Then, with the bench built (`livewdf-build <sha> LiveWDF_PluginBench`):

    fit-tools/queue/kq submit 'schematics/pedals_fx/Ibanez TS_808.livewdf' origin/main
    fit-tools/queue/kq status
    fit-tools/queue/kq collect

`collect` brings every finished Job's results into `$LIVEWDF_FIT_DATA/autolite-2026-12-03/<device>/` (no pools, no
references), appends its log to `autolite.log`, adds its rows to `lites.sqlite3` and rewrites `LITES.md` and `RESULTS.md`;
a Job is collected once. `kq logs <job>` shows a Job's output, `kq cancel <job>` stops it.

This replaces, for autolite fits, the kfit lane of `driver.py` and the laptop renders around it (pool, Full references,
Lite scoring). switchlite, dynamics and modulation jobs still go through `driver.py`.
