Changing any rule here needs the owner's decision. A pool that breaks a rule is not used for a fit.

# How a Lite training pool is made

Settled 2026-12-02/03 after every generator turned out to have inherited an 18 dB attenuation, blanked pieces and
grid-aligned starts that nobody had decided. Pools are made only with `tools/lite_pool/gen_pool.py` and checked with `tools/lite_pool/verify_pool.py` (repo).

## The signal
1. Input is `training-signals/T3K-sweep-v3.wav` (the NAM/T3K v3 capture signal shipped with the app), channel 0, 48 kHz.
2. Its samples are used exactly as they are in the file. No attenuation, no gain, no normalisation, no filtering,
   no pieces blanked to silence. The generator only cuts pieces. The file has its own loud and soft parts and its own
   silences; those are the level coverage.
3. DI recordings and the owner's takes are never trained on. They validate (see "Validation").

## The pieces
4. A piece is 32768 samples (0.68 s). The first 8192 are lead-in and not scored; the last 24576 are scored.
5. A piece starts at ANY sample of the file: uniform random, seeded, never on a grid. The starts are saved (`starts.npy`).
6. 1600 pieces per section pool.

## The knobs
7. There is one kind of dataset: every piece has its own setting of ALL the knobs that affect the section's output.
   No one-knob sweeps, no knobs held at default. A power-section pool also varies the preamp knobs (they shape what
   the power section gets), drawn together with the power knobs. A knob with no effect in the section (output within
   -100 dB of the default render at both 0 and 1) is left out and listed in the README. Trimmers inside the device
   are not knobs.
8. Mix per piece: 50 % corners (every knob at 0 or 1, spread 0.08), 20 % around the default (spread 0.12),
   30 % anywhere (uniform). So every knob is seen at both extremes and in combinations.
   The in-app pool's extra rows (LitePool.cpp) hold each knob alone at its low end (0, a level knob at rule 9's 0.02) as
   often as alone at 1, and all knobs low as often as all at 1, level knobs then at default: knob-at-0 rows were missing and
   every fit was dark with a tone knob at 0 (2026-12-21).
9. Level knobs are measured, not named: a knob is a level knob only if turning it to 0 (others at default) drops the
   output more than 40 dB below the default render. Of those, at most one is low (< 0.15) in a piece, drawn log-uniform
   between 0.02 and 0.15; the others are moved up. Every other knob (tone, drive, EQ band gain) reaches 0 and 1.
   (A silenced piece has nothing to score. Decided by the assistant 12-03 as the smallest exception to "every knob at
   its extremes"; the earlier generators used a list of knob names instead, which also caught EQ band gains.)
10. Switches stay at the positions the document ships with. The Lite is for those positions; a moved switch plays Full.

## Dynamics: level-step and burst rows (proposed 2026-12-21, waiting for the owner's decision)
11a. A dynamics pool also gets measurement rows (`levelSteps`/`toneBurst` in `plugin/source/LiteFitCore.cpp`): a 1 kHz sine held at
   -60 to 0 dBFS peak in 6 dB steps of a quarter second, and bursts of one second at -30, -18 and -6 dBFS out of -50 dBFS, each
   after the usual lead-in. They are rendered at the default, at each knob at 0 and 1 alone (a level knob at .1) and at each other
   switch throw. The fit takes its static curve from the steps and its attack and release from the bursts before the pool's
   pieces (Eichas 2016, Thompson 2026); one burst level per setting is held out.

## The render
11. The document is the one on `origin/main` (`git show`), never a working tree.
12. Preview path: every render passes `--live-preview`. Never Accurate.
13. Lite profiles off (`--power-profile off`, every lite switch on Full): the target is the exact circuit.
14. Each piece is rendered from the circuit's settled state at its own knob setting (`--reset-every 32768` with a knob
    schedule). Exception to be decided with the modulation design: effects with an LFO need continuous stretches.
15. Section pools: preamp pool = input → preamp output; power pool = preamp output (at the piece's preamp knobs) →
    amp output.

## The files
16. `input.f32`, `target.f32` (float32 mono, pieces back to back), `positions.npy` (pieces × knobs), `controls.json`
    (level knobs flagged; pedal switch groups as constant columns), `starts.npy`, `README.txt` (document sha, bench sha,
    command, knobs left out). A power pool also gets a `-nonsilent` copy without the pieces whose preamp output is
    below -100 dB. Seeds are fixed (knobs 1, level draws 2, starts 3).
17. Pools and reference renders are kept under `~/Documents/livewdf-power-profile-data/<device>/`. Outdated ones are
    labelled and kept, never deleted.

## Validation (never trained on)
18. Every fit is scored against the exact circuit on the repo's five DI fixtures and the owner's three takes
    (`validation-inputs-2026-12-02/`), at file level, at the default and at the knob extremes; the worst clip is reported.
19. Before blaming a recipe for a gap between pool and takes: compare the pool's input level range with the validation
    inputs and split the error by input level.

## What went wrong before (so it is recognised if it comes back)
- `sig * 10 ** (-18 / 20)`: the signal peaked at 0.125 while takes peak at 0.55–1.0; high-gain fits were 5 dB off on hot takes.
- `x[rng.random(n) < 0.05] = 0`: 5 % of the pieces blanked.
- `starts = rng.integers(0, len(sig) // CH, n) * CH`: 278 fixed slots, 47 s of the 190 s never scored.
- A proposed random gain per piece: also wrong, see rule 2.
