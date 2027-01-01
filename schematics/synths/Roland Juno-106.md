# Roland Juno-106

Readings behind the control laws, from the July 1984 service notes and the owner's manual.

- **Cutoff**: the notes print 5 Hz to 50 kHz and 248 Hz at 6.3, which no straight line meets. Drawn as 14 octaves over the travel through 248 Hz at 6.3, held at 5 Hz below. The alternative is 5 Hz at 0 and 50 kHz at 10, bent through 248 Hz. The 248 Hz is where the filter sings with Resonance at 10, as the notes trim it. The Lite's `hz`, 275.6, is each stage's corner instead, fitted to Full: at that swing the OTAs limit, so the filter sings about 1.8 semitones below its corners.
- **Portamento**: 4.2 ms to 3 s per octave, the notes give no law. Drawn as a constant rate, exponential over the slider. The alternative is a constant time per glide. Each voice slides from its own last note, so a voice's first note does not slide.
- **Attack, Decay, Release**: the voice CPU's own law and tables, read from the IC29 listing in github.com/ErroneousBosh/j106roms (code at 0500, product at 083D, tables at 0B60 and 0D60), a partial and unofficial disassembly. Every loop the attack adds its table's step to a 14-bit level, a straight line to the peak; decay and release multiply what is left above Sustain or zero. The slider picks one of 128 entries. The slowest attack is 3.3 s where the notes print 3 s; the slowest decay halves in 9.7 s and is 20 dB down in 21.7 s where they print 12 s, which the notes do not define.
- **CPU loop**: 4.2335 ms, from others' recordings of a real unit; the notes print 4.2 ms. The hold capacitors (C65 to C87) keep each level until the next, and only R106, R105 and C58 (0.69 ms) round the VCA's steps, C61 the filter's. 0.69 ms rises from 10 to 90 % in 1.5 ms, the shortest time the notes print.
- **LFO Rate**: only the ends are printed; exponential between them.
- **PWM**: IC17a's resistors put the comparator at 6 V (50 %) to -0.8 V. The pulse switch holds it at -0.8 V, where the comparator stays high.
- **HPF**: position 0 is IC4b's bass boost, 1 is flat, 2 and 3 cut below 226 and 720 Hz.
- **VCA Level**: the uPC1252's law is not printed; drawn as 20 dB over the slider, 4.7 dB up at 10.
- **80017A and MC5534**: potted, so their inner resistors are the Juno-60's discrete ones, trimmed to the notes' 4.8 V and 6 V peak to peak. The filter's OTAs run at microamps, so they carry 1 G of output resistance and not the CA3080's 15 M at 500 uA, which kept the filter from singing.
- **Chorus**: rates from the oscillator's parts. The clock and depth are not printed and are the Juno-60's; the two lines are drawn as one.
- **LFO Delay**: 0 to 3 s, "the time needed for the LFO to start to function". Drawn as a straight rise from nothing over that time, the seconds linear in the slider, started by the first key after none. The alternative is silence for the delay and then the whole LFO.
- **Patch bytes**: a slider's byte over 127 is its travel. Portamento and both bend depths are not in the patch.
