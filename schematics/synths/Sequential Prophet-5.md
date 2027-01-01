# Sequential Circuits Prophet-5 Rev 3 (3.0-3.2): acceptance spec for the LiveWDF device

Sources: T = Prophet-5 Technical Manual TM1000D.2, 2nd ed., Rev 3.0-3.2, S/N 1301+ (sequential-prophet-5/service__…pdf; page = pdf page):
theory 2-4..2-8 (pp 21-22), SD430 CV demux / env CV networks (p 48), SD334 W-mod + master summers (p 47), SD431 voice 1 (p 50),
service 4-16..4-22 (VCO scale, filter tuning, VCA balance), appendix datasheets CEM3340, CEM3320, CEM3310, CA3280.
O = owner's manual (sequential-prophet-5/owners__…pdf, scanned, pages to be cited as read). Datasheets also in _chips/.
Kinds: manual / derived (from T parts) / measured (ngspice on the drawn sub-circuit) / unknown.

## How a knob reaches a voice (T 2-3, 2-12)
Every panel knob is read by the computer and sent as a DAC voltage into a sample/hold: OSC FREQ CVs with 14-bit resolution
(651 uV steps, 0..10.67 V), all others 7-bit (83.3 mV steps, 128 steps). The device draws each knob as the voltage its S/H holds:
a pot across the S/H's range, so the analog voice sees what the Prophet's voice sees. Quantisation to 128 steps is not modelled
(the knob is continuous); listed as a known difference.

## Voice (SD431), per voice
| Item | Value | Kind |
|---|---|---|
| OSC A, OSC B | CEM3340, 1 V/oct at the SUM pin through matched 100K 1 % (R4321/4322), offset R4324 357K from +15, CF 1000 pF poly, scale trim R4294 5K + R4292 26.7K + R4293 5.62K at TCO | T 2-4, SD431 |
| Pitch range | 9 octaves: keyboard 0..5 V + OSC FREQ knob 0..4 V | manual T 2-4 |
| OSC FREQ knob | 0..4 V = 4 octaves, semitone steps on the panel (the 14-bit DAC holds exact semitones in normal mode) | manual T 2-4 |
| OSC B LO FREQ | adds -7.5 V through B SUM CV; INIT FREQ range doubles to 9 V | manual T 2-4 |
| OSC B KBD | off: keyboard CV removed from OSC B | T 2-4, SD334 |
| Waveforms | A: saw, pulse; B: saw, triangle, pulse (switched by 4016 into the mixer OTAs); levels: saw 0..10 V, tri 0..5 V, pulse 0..+10 V (CEM3340 datasheet) | datasheet |
| Pulse width | PW SUM (LM348) of OSC PW CV + W-MOD PW + P-MOD PW into pin 5: 0 V = 0 %, 5 V = 100 % (datasheet) | T, datasheet |
| Sync | OSC A hard-synced to OSC B (pin 6/9 via 4016, C4120 .1 uF) | T 2-4, SD431 |
| Mixer | CA3280 (Id off) OSC A amount / OSC B amount, noise through R4367 100K into the 3320 input; its amount is (V - 0.6 V)/75K of bias (R327, U430), so it starts at about 0.6 of 10 | T 2-5, SD431, SD333, SD430 |
| Filter | CEM3320, 4-pole LP, 150 pF poly per pole, 1 V/oct, resonance CV into Q CNTL through R4414 200K; FREQ SUM U433 = FILT S/H + FILT SUM CV + P-MOD | T 2-6, SD431 |
| Filter env amount | CA3280 (Id active) between FILT ENV GEN and the FREQ SUM | T 2-6 |
| Envelopes | two CEM3310; the computer limits the knobs to 0..+10 V (not the DAC's 10.67 V) and inverts ATK/DEC/REL, +10 V the shortest; R415 24.3K, R407 13K to -5 V and R402 806 make +20..-283 mV at the chip. SUS halved to 0..+5 V. Decay and release time constant 0.44 ms at 0, 0.16 s at 5, 0.52 s at 6, 54 s at 10; attack 1.47 times that. The buffer draws its typical 0.5 nA from the .039 uF timing capacitor, so at 10 the release is 20 dB down after 85 s instead of 125 s and the attack takes 107 s instead of 79 s; up to 6 nothing moves by a percent. T 4-5, 4-6 ask for about 1 s at 6 and over 20 s at 10 | manual T 2-7, 2-12, 4-14, SD430, CEM3310 datasheet |
| Final VCA | CA3280 (Id active) driven by AMP ENV; voice out through VOICE SUMMER | T 2-5, SD431 |
| Poly-mod | sources FILT ENV (CA3280 amount) + OSC B (CA3280 amount) mixed (PMOD buffer LM348) to FREQ A, PW A, FILTER (4016 switches) | T 2-4, SD431 |
| Wheel-mod | LFO / noise mix (SOURCE MIX) through W-MOD VCA (CA3280) by the mod wheel to FREQ A, FREQ B, PW A, PW B, FILTER | SD334 |
| Wheel-mod depth, wheel full, SOURCE MIX 0 | triangle +-1.4 octaves on FREQ A and B (182K into 100K), +-10 octaves asked of FILTER (13.3K); saw and square go up only | derived, SD334 |
| SOURCE MIX | LFO falls from full at 0 to nothing at 9.4; noise starts at 0.6 (Q308 on the 10K/20K divider, Q307 behind 8.2K) | derived, SD334 |
| Unison | every voice on the lowest held note, envelopes struck only when no key was held; the UNISON CV passes GLIDE, which works only here | T 2-2, O 2-8 |
| Glide | a straight slew of I/C376 volts a second, at most 1470: 480 uA/(1 + exp(V x 2.7/102.7/VT)) = 34 ms an octave at 5, 0.7 s at 8, 5.4 s at 10 | derived, SD334 |
| Voices apart | each voice's oscillators start at their own phase and sit within 1/128 semitone (the TUNE resolution) | T 2-4 |
| LFO | CEM3340 on PCB 3; saw 0..10 V, triangle +-5 V behind U380, square 0..12.8 V, any of them together; 0.044 Hz x 2^(V/1.1) = 0.044..24 Hz over the knob's 0..10 V (487K, 110K, .1 uF; O p.20 says about 0.04..20 Hz) | derived, SD334 |

Panel ranges in real units (Hz, s, cents) for cutoff, resonance, envelope times, LFO rate, glide: measured on the drawn
sub-circuits and filled in here as each passes ngspice.

## MIDI front-end (one voice now; five with the poly plumbing)
- KEY: keyboard CV 0..5 V (5 octaves) into OSC A and OSC B MSUMs (OSC B only with KBD on) and the filter keyboard amount
  (off / half / full); 1 V/oct.
- GATE: both CEM3310 gate inputs; retrigger per note.
- Velocity: none on a Rev 3 (nothing invented). Bend: pitch wheel into the oscillator summers (+-? from P-WH trim, measured).
  Mod wheel: the W-MOD amount.
- Poly plumbing needed when #633 lands: 5 voices, assign = rotate (the Rev 3 computer assigns to the next free voice); unison =
  all five on one note with GLIDE; shared: LFO, noise, W-MOD and the master summers (one per CV type feeding all voices);
  per voice: its own OSC/FILT S/H CVs (the tune table), so per-voice tuning spread = per-voice offsets on A SUM/B SUM/FILT.

## Doubts
- The two FREQUENCY knobs step in semitones (O 2-3); the 7-bit steps of the other knobs are not modelled.
- FILT ENV AMT at full opens the filter about 17 octaves: 5.1K (R321, SD333) shared by five voices, 47.5K and 121K at U422.

## Checked in ngspice (CEM3340 macro as OSC A, SD431 values, SCALE at mid)
| Keyboard CV (V) | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|---|
| ngspice Hz | 9.609 | 19.21 | 38.42 | 76.81 | 153.5 | 306.6 | 611.5 | 1216.8 | 2410.5 |
| cents vs 1 V/oct from 0 V | 0 | -0.5 | -0.9 | -1.4 | -2.5 | -4.9 | -9.7 | -18.5 | -35.1 |
| engine Hz (main, Accurate) | 10.63 | 20.31 | 39.60 | 78.13 | 154.8 | 307.7 | 614.8 | 1223.1 | 2424.0 |

Saw 0..10 V, triangle -0.07..5.07 V, pulse 0..12.8 V, 50 % at PWM 2.5 V. The droop above 4 kHz is the macro's comparator
speed; the Prophet's autotune corrects the offset per voice, not the droop. The engine runs about 1.2 Hz sharp at every pitch.

## Engine
Not yet: the CEM3310 macro is rejected at load (no DC operating point, two attempts) and the CEM3320 macro does not finish its
DC search, so the voice does not load. Its Lite does not need it. One CEM3340 alone plays: 4.4 ms per 128-sample block p50 on Accurate (1.7x the block).

## Assumed
The filter's pitch is set as the manual tunes it (T 4-20): 440 Hz at FILT CV 2.000 V and key A3, by the F1 OFF trimmer and
R356 of the FILT MSUM (SD334, drawn into U433 from -15 V). Middle C is 2 V of keyboard, as on a 61-key board.
The tune biases put note 60 on 261.6 Hz at the knobs' centre. TRI REF is 5 V (SD431).
The 2N4250 emitter resistors of SD333 (33K mixer, 5.1K FILT ENV AMT, 3K PMOD ENV, 5.6K PMOD OSC B) feed all five voices, so
each voice is drawn with five times the value. R4569 39K and the other voices at the summer load each voice; the volume VCA after
the summer is not drawn, and the 4 V full scale is chosen for a five-note chord. RJACK 1K stands at the output for the
same reason: the summed voices need a part between them and the jack.

Chip internals are textbook circuits built to the datasheet block diagrams (CEM3340/3345 Curtis sheet, CoolAudio V3320 for the
CEM3320, Curtis CEM3310, Intersil CA3280 FN1174). The 2N4250 is drawn with the 2N3906 card. Not drawn:
INIT FREQ doubling. The LFO and wheel-mod section of SD334 is one for all voices; each voice has a copy, and the copies run in
step. The 5837's output is drawn as 0..-4.7 V, whose mean is what R394 cancels, at 90 kHz: its data sheet is not at hand. The board has a second 5837 for the mixer
noise (SD430); here one feeds both. OSC A's sync pulls its timing capacitor down instead of the triangle pin, which this 3340 buffers. The LFO and SOURCE MIX
knobs give 0..10 V, 120 of the ADC's steps (SD332). The mod wheel is a knob; MIDI's does not move it.
The CEM3320 follows its sheet: 1M reflected at each stage input (which is why the board has 91K between stages), and a resonance
transconductance linear in the control current behind the 3.6K input. Its 0.8..1.2 mmho at 100 uA is set to 1.12, where the filter breaks
into oscillation at 7 (O p.18).
