# Lite fitting tools

The offline Lite pipeline the shipped Lites come from. Run with the torch python (`$AUTOLITE_PY`) from this checkout;
documents are read with `git show` at `$AUTOLITE_REF` (default `origin/main`), pools come from `tools/lite_pool`.
Data stays out of the repo: pools, fits, results and `lites.sqlite3` live in `$LIVEWDF_FIT_DATA`
(default `~/Documents/livewdf-power-profile-data`).

- `autolite.py <document>`: every preamp, drive, EQ and power section of a document; `switchlite.py <document> LABEL=POS`
  the same for a switch position the document does not ship with (`SWITCHLITE_DRY=1` prints the plan only).
- `autolite_dyn.py`, `dyncut.py`, `dyn/dynkern.c`: dynamics devices; `autolite_mod.py`, `automod_*`, `modgraph.py`:
  modulation (BBD parts call `$LIVEWDF_FIT_DATA/bbd-lite-tools-2026-12-03`). `autolite.py` routes to both.
- `fitter/`: the one fitter every candidate runs (`poolfit.py` from scratch, `finetune.py` from the shipped profile,
  `fastfit.py` the model and losses, `holdout.py` the loader).
- `scorepass.py`, `scoreamp.py`: the uniform scorer; `litesdb.py`: the fit record.
- `queue/`: `driver.py <queue dir>` pulls `jobs.jsonl` onto the kfit, bfit and laptop lanes; `candcheck.py` and
  `dbscore.py` score candidates through the plugin and record the results. `kq` runs autolite as Jobs on the cluster (`queue/README.md`).

Fits run remote through `$AUTOLITE_RUNNER <dir> -- <command>` (default `livewdf-kfit`), exit 75 gives the device back.
