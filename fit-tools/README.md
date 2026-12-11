# Lite fitting tools

Lites come from the in-app C++ fit (`plugin/source/LiteFit.cpp`, `LiveWDF_PluginBench --prepare-lite`). Run with the torch python
(`$AUTOLITE_PY`); data stays out of the repo in `$LIVEWDF_FIT_DATA` (default `~/Documents/livewdf-power-profile-data`).

- `fitbench.py`: the in-app fit on the devices of `fitbench.json` against the shipped Lites; `autolite.py` and `fitter/` hold its
  helpers and held-out scorer.
- `lite_score.sh`: a Lite against Full on pieces its fit never saw, through the plugin's Lite player.
- `scorepass.py`, `scoreamp.py`: Lite vs Full of a shipped device through the plugin bench; `litesdb.py`: the fit record.
