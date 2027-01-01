# Korg MS-20

Drawn part for part from Korg's MS-20 service notes (S: boards KLM-127, KLM-128C, KLM-129) and, for the inside of the two KORG35 filter
hybrids, Korg's own hand-drawn circuit and test circuit (K). Panel names and laws from the owner's manual (O). Device:
`schematics/synths/Korg MS-20.livewdf`, played by its voice Lite only (see "What plays"). KLM-128 parts end in `_128`, KLM-129 parts in
`_129`; the parts inside the hybrids are `IC9_R1`.. (highpass) and `IC10_R1`.. (lowpass).

## Controls
| Control | Part, taper | Range |
|---|---|---|
| VCO1 WAVE FORM, SCALE | SW1, SW2 | triangle, saw, pulse, white noise; 32', 16', 8', 4' |
| VCO1 PW | VR9 1M linear | 50 % at 0, no pulse at 10 |
| VCO2 WAVE FORM, SCALE | SW4, SW3 | saw, square, pulse, ring; 16', 8', 4', 2' |
| VCO2 PITCH, MASTER TUNE | VR12, VR11 100K linear | +-1.1 octave, +-2 semitones |
| PORTAMENTO | VR10 2M audio | time constant 0.15 ms .. 0.44 s |
| VCO MIXER VCO1, VCO2 LEVEL | VR13, VR14 100K audio | |
| HPF, LPF CUTOFF FREQUENCY | VR20, VR21 100K linear | 500 Hz at 5, 1.9 octaves per volt at the jacks |
| HPF, LPF PEAK | VR19, VR22 10K linear | oscillates from between 7 and 8 |
| FREQUENCY MODULATION MG/T.EXT, EG1/EXT | VR15, VR16 100K audio | 1.14 octaves per volt at 10 |
| HPF, LPF CUTOFF MODULATION MG/T.EXT, EG2/EXT | VR18, VR17, VR23, VR24 100K audio | |
| MG WAVE FORM, FREQUENCY | VR26 1M, VR25 10K linear | falling saw .. triangle .. rising saw; 0.09 .. 20 Hz |
| EG1 DELAY, ATTACK, RELEASE TIME | VR27, VR28, VR29 2M audio | 0 .. 10 s |
| EG2 HOLD, ATTACK, DECAY, RELEASE TIME | VR34, VR33 2M, VR32, VR30 1M audio | 0 .. 10 s, hold to 14 s |
| EG2 SUSTAIN LEVEL | VR31 10K linear | 0 .. 4.93 V |
| ESP SIGNAL LEVEL, THRESHOLD LEVEL, CV ADJUST | VR7, VR3, VR4 | |
| ESP LOW CUT, HIGH CUT FREQUENCY | four-gang 100K reverse audio | 47 .. 2400 Hz, 104 .. 5300 Hz |
| VOLUME, CONTROL WHEEL, MOMENTARY SWITCH | 10K, 10K centre-tapped, push | |

## What plays
A voice Lite (`plugin/source/VoiceLiteMs20.h`) made from these part values: both oscillators and the ring
modulator, the mixer, portamento, the highpass into the lowpass, the VCA, both envelopes, the modulation generator, white and pink noise, the sample and hold, the modulation VCA, CONTROL WHEEL, MOMENTARY SWITCH and the patch panel. VOLUME and the phones amplifier behind it run as the circuit. Not in it:
- the external signal processor with its five knobs: its outputs rest where they do without a signal;
- EXT SIGNAL IN and ESP SIGNAL IN;
- what a cable's far end loads its output with (3 % at most), and MOMENTARY SWITCH as an open contact: into a jack without a pull-up it reads 4.78 V.

## Keyboard
Hz per volt: MIDI note 84 is the top C, 8.386 V at KBD CV OUT and 1046.5 Hz at 8'. The 37-key resistor ladder and its trimmer VR4 are the `KEY`
source, highest key wins. The ladder's fall to 0 V with no key, which starts the trigger detector, is the `GATE` source on R141.
The envelopes start 7.4 ms after a key (R85 and C17), and EG2's attack another 10.5 ms later (C43 forces a release first). Modern keys skip both.

## Jacks
An input is a source with the jack's printed name; where the socket has a break contact, a two-way switch of the same name carries the
internal link and the plug opens it. An output is a probe. The host parameter `<jack> source` puts a cable from any output into an input.

| Input | Plug breaks | Input | Plug breaks |
|---|---|---|---|
| J1 ESP SIGNAL IN | | J15 MVCA CONTROL IN | EG1, 0 .. +5 V |
| J2 SAMPLE & HOLD IN | | J20 EG1 TRIG IN | J27 |
| J4 TOTAL | MG triangle | J21 LPF CUTOFF FREQ IN | EG2 less its sustain level |
| J5 SAMPLE & HOLD CLOCK TRIG IN | (open, idles high) | J22 INITIAL GAIN IN | |
| J6 VCO1+VCO2 FREQ IN | EG1, -5 .. 0 V | J24 VCO2 CV IN | J26 |
| J10 MVCA IN | | J26 VCO1+VCO2 CV IN | keyboard CV |
| J13 EXT SIGNAL IN | ground | J27 EG1+EG2 TRIG IN | keyboard trigger |
| J14 HPF CUTOFF FREQ IN | EG2 less its sustain level | | |

Outputs: J3 MG triangle, J7 MG rectangle, J8 S&H, J9 ESP AMP, J11 EG1 REVERSE, J12 EG1, J16 MVCA, J17 ESP BAND PASS FILTER, J18 ESP F-V CV,
J19 PINK NOISE, J23 EG2 REVERSE, J25 WHITE NOISE, J28 CONTROL WHEEL, J29 ESP ENVELOPE, J30 ESP TRIG, J31 MOMENTARY SWITCH, J32 KBD TRIG,
J33 KBD CV, J34 PHONES, J35 SIGNAL OUT.

## Readings where the prints are unclear
| Part | Drawn | Alternative | Why |
|---|---|---|---|
| Wheel supply | +-15 V | +-5 V | drawn on the rails in S; the +-5 V is only in the specification table |
| VR14 taper | audio | linear | the parts list has eight audio 100K |
| J15 | switched normal | EG1 wired to the tip | every other EG normal, the block diagram and O |
| 61.9K in the ladder | 18 | 17 | drawn so; moves only the lowest key |
| VCO2 saw | straight to SW4 | through R62 | R62 is on the board view, its value nowhere |
| R101 | 4.7K | | digits lost; its twin R116 |
| Q19 base resistor | R124 1M | R126 680K | chosen per transistor for 2 Vpp out; 1M comes nearer |
| R169 | 4.3K | 43K | 43K gives 0.7 V of sustain |
| Q17, Q18 | 2SK30A(O) | GR | the parts list's rank count |
| 128 R35, VR2 | 6.8K, 22K | 68K, 10K | pink noise level; parts list |
| 129 C5 | 0.015 | 0.15 | its three twins, the printed range |
| 129 IC2 fourth output | pin 13 | pin 3 | pin 3 is the supply |
| KORG35 R3 | 470K | 376K | K reads 470K |

## Part values not on the schematic
| Part | Card | From |
|---|---|---|
| 2SC1623 (KORG35) | BF 206.7, BR 4.21, IS 3.58e-14, NF = NR = 1 | BF and BR are the PSpice card of the published filter study; IS is the 2SC945's |
| 2SK94 (KORG35) | beta 1.17e-3, VTO -1.74, lambda 0.018 | the public BF245A, which the study uses in its place |
| 2SA812 (KORG35), 2SA564 | the 2SA733 card | same class; no data sheet |
| 2SC1685, 2SC644 | the 2SC945 card | same class; no data sheet |
| 2SC945(L)K | the 2SC945 card at BF 424 | hFE rank K |
| 2SC1583 | BF 400, IS 8.3e-14 | data sheet: hFE, VBE at 1 mA |
| 2SK30A(O), (GR) | beta 1.0e-3, VTO -1.0; 0.85e-3, -2.2 | data sheet, VGS(off) against IDSS |
| 1S1555 | IS 4.35e-9, N 1.905, RS 0.56, no leak | the 1S2473 |
| CMOS | K 0.36 mA/V2, Vt 1.5 V, lambda 0.03, 10 pF per input | CD4069UB data sheet: output current and input capacitance; Vt and lambda assumed |
| CA3140, TL081 | the TL082 card | |
| LM339 | an op-amp driving an open-collector NPN | as on the TR-909 sheet |
| HTV-P873 | 3K at 4 mA of LED current, 5 ms on, 30 ms off | assumed; the MVCA trim is set to unity on it |
| Noise junction | white source of 2.3 mV rms | set for the printed 5 Vpp at J25 |

Potentiometers printed A are 15 % at half turn, C the reverse.

## Trimmers
VR1, VR6 (pitch), VR2, VR5 (oscillator offset, drawn as the offset source they leave), VR7, VR8 (filter cutoff), and VR2, VR3 of KLM-128 and VR2 of
KLM-129 stand where S's adjustment procedure puts them; the ones without a procedure are set for the printed level of the jack.

## What the circuit engine does not play right yet
- The whole sheet: the engine does not get through its first milliseconds. Every block was checked on its own.
- VCO1 and VCO2: the reset of the core is not solved, so the pitch is wrong. ngspice on the engine's own export has it within a few cents.
- EG2 HOLD above 0: the envelope falls back to its start when the hold voltage crosses the CMOS threshold.

## Known differences
- ESP F-V CV: about 5 % high, the edge pulses are shorter than a sample.
- The filters oscillate up to 35 kHz at the top of the cutoff knob; at 48 kHz they stop near half the sample rate.
- The VCA is louder than the printed 2 Vpp at SIGNAL OUT, in ngspice too: the 2SC945 card conducts better in reverse than the part must.
