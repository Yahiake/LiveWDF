# Oberheim SEM-1A voice

Drawn part for part from the SEM-1A schematic (VCO 1/2, VCF, ENV 1/2, LFO, mixer, VCA). Sources: 1975 owner's manual (O),
SEM-1A schematic images (S), 2009 patch-panel manual (PP). Device: `schematics/synths/Oberheim SEM.livewdf`, hidden from the
factory list until the engine can start its saw core (below).

## Panel and jacks
| Control | Range and law | Source |
|---|---|---|
| CV 1 / CV 2 | 1 V/oct, 100K 1 % into the A2/A7 summer; MIDI note 24 = 0 V on CV 1, bend +-2 semitones on CV 2 | O p.4, S |
| VCO Frequency | 50K pot, +15 V into 374K: 0 .. +4 oct, linear in volts | S |
| VCO Modulation | centre off; left FM from the source switch (0.1 oct/V at full), right PWM | O p.7, S |
| Source switch | ENV 1 / EXT / LFO | O p.7 |
| Pulse width | 50K pot 0 .. -15 V through 180K into A5; 50 % at centre (T4) | O p.7 |
| Sync | VCO 2 hard-synced to VCO 1 | S, PP p.2 |
| Mixer | three centre-tapped 50K pots: saw left, pulse right, centre off | O p.8, S |
| Mix EXT | EXT 1 left, EXT 2 right; no noise source of its own, so both hear the plugin's input, full scale at 5 V, or white noise plugged in from the host | S |
| Filter Frequency / CV / Modulation | 0 .. 10 oct; 1 V/oct inputs; modulation centre off, via A18 | S, O p.7 |
| Resonance | 50K, peaking, no self-oscillation (D11/D12 limiter) | O p.7, S |
| Mode | pot LP - notch - HP, click = BP | O p.7, S |
| ENV Attack / Decay | 1M pot + 470R into 4.7 uF | S |
| ENV Sustain | 50K pot fed from the buffered gate | S |
| LFO rate | 1M pot on the A22 integrator, A25 Schmitt, CA3080 sine shaper | S |
| VCA | CA3080 from ENV 1 through Q43 / 47K; ON = +15 V through 22K | S, O p.8 |

Knob slots 1-16: VCO 1/2 Frequency, VCO 1/2 Pulse Width, Mix VCO 1/2, Filter Frequency, Resonance, Filter Modulation, Mode,
ENV 1 and ENV 2 Attack/Decay/Sustain. VCO Modulation x2, LFO rate and the EXT mix pot sit past slot 16 in their drawn place.

## Checked in ngspice (main's export, op-amp pole + slew, datasheet junction charge)
Trims set the manual's way: 0 V = 32.70 Hz, +3 V = 261.6 Hz (T1/T2), HI-FREQ TRACK T3 for the top octaves, T4 for 50 %.

| CV (V) | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|---|
| Hz | 32.70 | 65.41 | 130.81 | 261.62 | 523.19 | 1046.3 | 2092.9 | 4188.5 | 8393.1 |
| cents | -0.06 | +0.01 | +0.01 | -0.06 | -0.19 | -0.27 | -0.06 | +1.03 | +4.35 |

Saw 0.8 .. 10.6 V, pulse 0 .. 8.5 V. ENV: attack 4.3 ms to the 11.1 V peak at minimum, release time constant follows the
pot (0.3 -> 1.39 s, 0.6 -> 2.74 s), sustain 1.75 / 3.09 / 4.66 / 7.12 V at 1/4 .. full. LFO 0.065 .. 14.1 Hz, triangle
+-3.96 V, sine +-3.83 V. VCA linear in the envelope above Q43's 0.6 V: gain 0.083 per volt, 0.86 at the 11.1 V peak.

## Engine
Not yet: main rejects the VCO at load ("no DC operating point") because its reset is a discrete transistor latch
(Q5/Q6 -> Q7), which the engine neither starts nor times. The unmerged engine work in `fix/minimoog-loads` loads the VCO
but resets it early and costs about 50x real time per block. The device plays its Lite,
`power-profiles/oberheim-sem-lite.json`: one voice computed from the part values and the ngspice checks above, never fitted.

## Assumed
CA3086 pin reading on VCO 1 as on VCO 2; saw-core JFETs 2N5457; LM301A drawn with the LM741 card (pulse duty drifts with
pitch: 45 % at 33 Hz, 32 % at 4 kHz); pot tapers linear (not printed).
