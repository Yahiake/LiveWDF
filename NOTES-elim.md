# Driver-elimination replay (diag, 2026-12-19)
STATE: done 2026-12-19, KILL + joint-pass follow-up (arms D, E). Record ~/Documents/livewdf-power-profile-data/driver-elimination-replay-2026-12-19/README.md; worktree kept (pushed diag code).
Run: LWDF_ELIM_REPLAY=out.csv LIVEWDF_PLAN_SCREEN=first LiveWDF_PluginBench schematics/amps/<amp>.livewdf --wav in12.wav --block 128 --live-preview --lite-fallback-off --set lite_preamp 0 --set lite_power_amp 0
Arms: A today (copy of solveBlockNewton, checked vs real counters), B driver eliminated (closed form per trial, Zeff), C floor (driver currents fixed at real solution).
