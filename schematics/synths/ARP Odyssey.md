# ARP Odyssey (Rev 3, models 2820-2823)

From ARP's Odyssey service manual (S, printed page numbers): boards A-II (S 28), B-II (S 32), C-II (S 36), panel (S 4), specifications (S 3),
pot tapers (S 43-44). A, B and C before a reference name the board. M is printed by ARP, D follows from the parts named, U is a reading.

## Sliders
0 is down, 1 is up. AUD is 15 % at half travel (U). Defaults are U: a sawtooth patch in tune at 8'.

| Control | Part | Law and range | Default |
|---|---|---|---|
| Portamento | A R30 1M AUD, C8 0.47u | time constant 0 .. 0.47 s, D; M 1.5 s per octave | 0 |
| VCO1, VCO2 Frequency Coarse | B R114, R38 100K LIN, 221K to +15 V | 6.8 octaves up from 20 Hz at low C, D; M 20 Hz .. 2 kHz | 0.40 |
| VCO1, VCO2 Frequency Fine | B R116, R40 100K LIN, 3.3M, +-15 V | +-0.45 octave, D; M about one octave in all | 0.5 |
| VCO1, VCO2 FM LFO | B R111, R51 100K AUD, 100K | sine +-0.5 octave, square 0 .. 1.5 octaves, D and M | 0 |
| VCO1, VCO2 FM S/H ADSR | B R108, R49 100K AUD, 100K | ADSR 0 .. 9 octaves, S/H 0 .. 2 octaves, D and M | 0 |
| VCO1, VCO2 Pulse Width | B R143, R82 100K LIN, 390K | 50 % down, 5 % up, M; linear, D | 0 |
| VCO1, VCO2 Pulse Width Mod | B R138, R77 100K AUD, 56K | LFO 15 %, ADSR 45 %, M | 0 |
| LFO Frequency | B R34 100K AUD, R35 470, R33 390K, C7 0.1u | 0.10 .. 21 Hz, follows the taper, D; M 0.2 .. 20 Hz | 0.5 |
| S/H Mixer VCO1, S/H Mixer Noise VCO2 | B R2, R1 100K LIN | off .. full, D | 0, 0.7 |
| S/H Output Lag | B R15 1M AUD, C2 0.047u | time constant 0.5 .. 47 ms, D | 0 |
| Mixer Noise Ring Mod, Mixer VCO1, Mixer VCO2 | C R78, R79, R80 100K AUD, 680K | off .. full, D | 0, 0.8, 0 |
| VCF Frequency | C R72 100K LIN, 150K to -15 V | 9.2 octaves from 16 Hz, D; M 16 Hz .. 16 kHz | 0.6 |
| VCF Resonance | C R73 100K LIN, R12 22K | Q from 1/2 to self oscillation, M; oscillates from 0.86 of travel, D | 0 |
| VCF Kybd CV | C R81 100K LIN, 100K | 0 .. 1 octave per volt, D and M | 0 |
| VCF S/H LFO | C R82 100K LIN, 33K, S/H through R23 12K | 0 .. 3 octaves per volt, D | 0 |
| VCF ADSR AR | C R83 100K LIN, 100K | 0 .. 10 octaves, D | 0.3 |
| HPF Cutoff | C R74 1M reverse AUD, R13 1.8K, C3 0.02u | 16 Hz .. 4.4 kHz, D; the panel prints 16 kHz | 0 |
| VCA Gain | C R75 100K LIN, 68K | linear bias current, D | 0 |
| VCA AR ADSR | C R84 100K AUD, 47K | bias current by the taper, D | 1 |
| AR Attack, AR Release | C R76, R77 1M AUD, C7 3.3u | 5 ms .. 5 s, 10 ms .. 8 s, M; attack 3 ms .. 4.5 s, D | 0, 0.3 |
| ADSR Attack, Decay, Release | C R85, R86, R88 1M AUD, C8 3.3u | 5 ms .. 5 s, 10 ms .. 8 s, 15 ms .. 10 s, M | 0, 0.5, 0.3 |
| ADSR Sustain | C R87 100K LIN | 0 .. 100 % of the 10 V peak, M | 0.5 |

## Switches
Up position first.

| Switch | Part | Positions | Default |
|---|---|---|---|
| Noise Generator | A S2 | white, pink | white |
| Transpose | A S1 | 2 octaves up, normal, 2 octaves down (+-2 V) | normal |
| VCO1 Range | B S1 | audio with keyboard, low frequency without | audio |
| VCO1 FM LFO source | B S3 | sine, square | sine |
| VCO1, VCO2 FM S/H ADSR source | B S4, S7 | S/H, ADSR | S/H |
| VCO1, VCO2 Pulse Width Mod source | B S5, S8 | LFO sine, ADSR | LFO |
| VCO2 Sync | B S2 | off, on | off |
| VCO2 FM LFO source | B S6 | LFO sine, S/H mixer or pedal | sine |
| S/H Mixer VCO1 wave | B S9 | saw, square | saw |
| S/H Mixer source | B S10 | noise, VCO2 square | noise |
| S/H Trigger | B S11 | LFO, keyboard | LFO |
| Mixer source | C S1 | noise, ring modulator | noise |
| Mixer VCO1, VCO2 wave | C S2, S3 | saw, square | saw |
| VCF Kybd source | C S4 | keyboard CV, S/H mixer or pedal | keyboard |
| VCF S/H LFO source | C S5 | S/H, LFO sine | S/H |
| VCF Envelope | C S6 | ADSR, AR | ADSR |
| VCA Envelope | C S7 | AR, ADSR | ADSR |
| ADSR Trigger, AR Trigger | C S8, S10 | keyboard gate, LFO repeat | keyboard |
| Repeat | C S9 | keyboard repeat, auto repeat | keyboard |

## Second key and pads
The lowest held key plays both oscillators; the keyboard's second voltage, the volts between the lowest and the highest held key, adds to VCO 2
alone (S 8, 28), after PORTAMENTO, so it jumps. With the last key let go VCO 2 falls back to the low note.
The three PPC pads bend flat, vibrato and sharp by 5 semitones +-1 (M). The bend wheel presses the outer two, 7.5 V before their two diodes (U: the
pad's board is not drawn), 5.1 semitones at its end, and little happens in its first tenth, as the diodes ask (S 10). The mod wheel presses the
middle one, which passes the LFO's triangle to 2.2K and 100K: 4.9 semitones either way.

## Sample and hold
Q1 conducts for 0.6 to 0.75 ms after the square's rise or a key, until C3 and R11 let its gate fall 2.1 V under the sound, and C1 follows through 60 us.
The S/H mixer reaches VCO 2 and the filter at audio rate. NOISE there is always the pink one (S 28).

## Readings where the prints are unclear
| Part | Used | Alternative | Why |
|---|---|---|---|
| B R102 | 62K | 270K | the scan reads 270K, which lowers VCO1 by 2.3 octaves in its low range; the panel and S 3 say a hundredfold, 6.6 octaves |
| HPF top | 4.4 kHz | 16 kHz | C3 with R13 gives 4.4 kHz; 16 kHz is only printed |
| VCF module | 4075 | 4035 | S 36 draws the 4035; S 2: a 4075 takes its place without changes |
| 4075 R2, R7, R12, R17 | 4.7K | 2.2K | T draws 4.7K and names 2.2K as a later change that lifts the cutoff's ceiling |
| Noise source | zener | transistor | S 3: the later models use a zener |
| Gate delay | none | 10 to 15 ms after the key | the gate and trigger fire with the note |

## The 4075
From the redrawn module sheet on till.com (T; J. Verghese 1996 after ARP's 1974 drawing), a third party's copy; its later revision, with CR1 and C8.
A transistor pair limits the input less the resonance, then four integrators follow, each behind a pair with 220 ohm from base to base rail.
With the trimmers set as S 18 says, the slider covers 16 Hz .. 9.5 kHz in simulation, and the envelopes stop at 12.6 kHz, where the 4.7K
resistors run out of volts. ARP prints 16 kHz.

## Parts without a card
2N5172, 2N6076 and 2N5910 are a 2N3904 and 2N3906, TZ-81 a 2N5088, CA3086 and the LM3900's mirrors a CA3046, LM1458, LM301A and the LM3900's
amplifier an LM741, IMF3958 two 2N5457, 2N4392 a JFET with its data sheet's middle threshold.
