# Roland SH-101

From Roland's service notes, first edition, 1 November 1982 (S, printed page numbers): control board, synth board (S 7), bender board and jacks (S 5),
CPU program (S 2-3), adjustment (S 4), parts list (S 8); owner's manual (O). B before a reference is the bender board.
M is printed by Roland, D follows from the parts named, U is a reading or a choice.

## What plays
The voice Lite `schematics/power-profiles/roland-sh-101-lite.json`, everything from the keyboard CV to OUTPUT. The sheet `Roland SH-101.livewdf` is the
whole circuit; Full is not offered yet, see the end.

## Sliders and knobs
0 is down, 1 is up. A is the audio taper, 15 % at half travel (U); B is linear. Octaves are at full travel. All defaults are U: a sawtooth patch at 8'.

| Control | Part | Law and range | Default |
|---|---|---|---|
| Tune | VR9 100K B, R90 4.7M | +-64 cents, D; M +-50 cents | 0.5 |
| LFO/CLK Rate | VR10 100K A, R168 220, R15 120K, C9 0.1u | 0.08 .. 37 Hz, follows the taper, D; M 0.1 .. 30 Hz | 0.5 |
| VCO Mod | VR11 100K A, BR1 150K | triangle, square +-1.35 octaves, random +-1.7, D | 0 |
| Pulse Width | VR12 100K B, R178 120K, R176 82K, R190 18K, VR4 | 50 % down, 1.5 % up, D; M 50 .. 0 % | 0 |
| Pulse | VR13 100K B, R110 680K | off .. full, D | 0 |
| Saw | VR14 100K B, R111 470K | off .. full, 1.4 times the pulse, D | 1 |
| Sub Osc | VR15 100K B, R112 820K | off .. full, 0.8 times the pulse, D | 0 |
| Noise | VR16 100K B, R109 150K | off .. full, D; near the sawtooth's level, U; IC12a has no negative supply, so only the positive halves pass, D | 0 |
| VCF Freq | VR17 100K B, R186 200K, R187 680K | 14 octaves, 1.2 Hz .. 26 kHz at 0 V of keyboard, R186 loads the slider, D; M 10 Hz .. 20 kHz | 0.6 |
| VCF Res | VR18 100K B, TR26, TR27, D30, D31 | nothing below 0.12, oscillates from about 0.8, D; M self-oscillation at the top | 0 |
| VCF Env | VR19 100K B, R189 100K | 0 .. 10 octaves up, D | 0.3 |
| VCF Mod | VR20 100K A, R191 100K | triangle, square +-3.9 octaves, random +-5, D | 0 |
| VCF Kybd | VR21 100K B, VR8, R193 150K | 0 .. 1 octave per volt, D; M 0 .. 100 % | 1 |
| Attack | VR22 1M A, R141 270, C59 4.7u | 1.6 ms .. 3.7 s, D; M 1.5 ms .. 4 s | 0 |
| Decay | VR23 1M A, R164 150, C59 | time constant 0.7 ms .. 4.7 s, D; M 2 ms .. 10 s | 0.5 |
| Sustain | VR24 100K B, R158 82K | 0 .. 100 % of the 5.2 V peak, D and M | 0.5 |
| Release | VR25 1M A, R148 220, R163 47, C59 | time constant 1.3 ms .. 4.7 s, D; M 2 ms .. 10 s | 0.3 |
| Volume | BVR1 100K A | off .. full, D | 1 |
| Portamento | BVR2 2M A, BC10 0.33u | time constant 0 .. 0.66 s, D; M 0 .. 5 s | 0 |
| Bender VCO | BVR4 100K B, BR4 100K | lever down 1.25, up 1.17 octaves, D; M about 1200 cents | 0.14 |
| Bender VCF | BVR5 100K B, R185 100K | lever down 2.4, up 2.3 octaves, D | 0 |
| LFO Mod | BVR6 100K A, BR2 150K, R184 220K | rounded triangle, VCO +-0.9, VCF +-1.2 octaves, D | 0.5 |

## Switches
In the order of the drawing; up or left first.

| Switch | Part | Positions | Default |
|---|---|---|---|
| Waveform | S2 | triangle, square, random, noise | triangle |
| Range | S3 | 16', 8', 4', 2' (1, 2, 3, 4 V, M); does not glide | 8' |
| Pulse Width source | S4 | LFO triangle, MAN, ENV; the slider sets the depth | MAN |
| Sub Osc wave | S5 | 1 octave down square, 2 octaves down square, 2 octaves down pulse (high 75 % of the time, D) | 1 octave |
| VCA | S6 | ENV, GATE | ENV |
| Trigger | S7 | GATE+TRIG, GATE, LFO | GATE+TRIG |
| Portamento mode | BS3 | AUTO, OFF, ON | OFF |
| Transpose | BS2 | L, M, H (-1, 0, +1 V, M); glides and moves the filter with the keys | M |

- GATE+TRIG starts the envelope at every new pitch, last key wins. GATE starts it only from no key held, lowest key wins (M, O 29).
- LFO starts it at every LFO period while a key is held and releases it for the falling half of the period (D), lowest key wins, and a new key restarts the LFO (M, O 29, S 3).
- AUTO glides only while the previous key is still held (M, O 31).
- Random is a new voltage from the CPU at every LFO period (M, S 3); it steps, and its range is taken as the converter's whole 0 .. 5.25 V (U).

## MIDI
- Note 60 is 2 V, the lowest C of the keyboard and middle C at 8' (M). Notes outside the 32 keys go on at 1 V per octave.
- Pitch bend is the bender lever, through Bender VCO and Bender VCF.
- The modulation wheel is the push of the lever, a switch: from half way it lets LFO Mod in, which fades in over about 0.2 s (BR22 1M, BC9 0.47u, D). The wheel's threshold is U.
- No velocity; the synth has none.

## Jacks
| Jack | Direction | Level | Plug breaks |
|---|---|---|---|
| CV IN BJ6 | in | 1 V per octave, 0 .. 7 V, M | keyboard CV |
| GATE IN BJ5 | in | from 2.5 V, M | keyboard gate |
| EXT CLK IN BJ8 | in | from 2.5 V, M | the LFO's clock to Random and to the LFO trigger, D |
| CV OUT BJ4 | out | 1 V per octave, 0.417 .. 5 V, before the portamento, M | |
| GATE OUT BJ3 | out | 0 and 12 V, S; 10 V into 100K, O | |
| OUTPUT BJ1 | out | 0 dBm at most, M; through 3.2K | |

Left out: PHONES (the same signal as OUTPUT), HOLD (a pedal into the CPU), DC IN, and the two sockets of the MGS-1 grip, which repeat the lever's upward bend and its push.

## Not in it
The sequencer, the arpeggiator and their buttons (LOAD, PLAY, UP, U&D, DOWN), HOLD and KEY TRANSPOSE: these are the program of the CPU, not circuit.

## Readings where the prints are unclear
| Part | Used | Alternative | Why |
|---|---|---|---|
| VR8, VCF Kybd | from the keyboard CV (pin 73) | from the VCO mod line (pin 72) | S 7 puts the dot on pin 72; the block diagram and the VR8 adjustment need the keyboard, and VR8 at 28K then gives 1 octave per volt |
| Collector resistors of TR5, TR6, TR7 | 47K | 22K | no value printed; 47K puts the LFO triangle on exactly 0 .. 10 V and the square at the same level |
| R162, IC16b to IC16a pin 3 | 100K | 47K | S 7 joins them straight, which could not latch; the board drawing S 6 has R162 between them, without a value. It sets no level |
| R137, R195 | 10K, 47K | | emitter resistors without a value; followers, so they set no level |
| TH1 at 25 C | 1K | | from its name SDT-1000 |
| Filter at 0 V control | 233 Hz | | the Juno-60 sheet's IR3109, which has the same 240 pF, 68K and 560 |
| Concert pitch | A = 440 Hz | 442 Hz | S 4 tunes VR7 to 442 Hz; 440 agrees with the other synths, Tune at 0.56 gives 442 |
| "VR-2" for the pulse width, S 4 | VR4 | | misprint, VR2 is the converter's |

## Part cards
| Part | Card | Why |
|---|---|---|
| CEM3340 | the Prophet-5 sheet's, with R98, R101, R106 and VR6 in their places | |
| IR3109 | the Juno-60 sheet's, 5.8 octaves per volt through TH1's divider; its offset is set for 233 Hz on +9 V | 1 Gohm output resistance per stage, as the pitch of its oscillation needs |
| BA662 | an OTA with a 26 mV pair, as on the Juno-60 sheet | |
| 2SC945, 2SA733, 2SK30A, 1S2473 | their own cards, for every transistor and diode of that class | |
| 4013 | gates of K 0.36 mA/V2, Vt 1.5 V, 20 pF per storage node | as on the MS-20 sheet, assumed |
| IC1 .. IC18 op-amps | TL022 | small Roland op-amps of the same speed; assumed |
| TR23 | white source of 2.1 mV rms | set for 2 V rms at IC12a before the clipping, assumed |

VR3, VR4, VR5, VR6, VR7 and VR8 stand where S 4's adjustment puts them.

## What the circuit engine does not play right yet
- The whole sheet: the engine finds no resting point for the LFO's restart, so it plays the Lite only. Every block was checked on its own in ngspice against the Lite.
- The CEM3340 card goes flat above 2 kHz, up to a semitone at 2.4 kHz. The Lite is in tune.
