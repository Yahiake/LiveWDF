# Driver-elimination replay (diag, 2026-12-19)
STATE: hook + bench replay written (plugin/bench/elim_replay.cpp); next: queue build, run IIC+/SLO/DualRec rec and +12 on cores 16-21.
Run: LWDF_ELIM_REPLAY=out.csv LIVEWDF_PLAN_SCREEN=first LiveWDF_PluginBench schematics/amps/<amp>.livewdf --wav in12.wav --block 128 --live-preview --lite-fallback-off --set lite_preamp 0 --set lite_power_amp 0
Arms: A today (copy of solveBlockNewton, checked vs real counters), B driver eliminated (closed form per trial, Zeff), C floor (driver currents fixed at real solution).
