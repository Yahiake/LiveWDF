# Roland Juno-60

Readings behind the control laws, from the April 1983 service notes.

- **VCF Env**: adjustment 8-9 trims Env 10 at Freq 0 to 30 kHz, Table 6 puts Freq 3 at 248 Hz. With Freq spanning 10 octaves, Freq 0 is 31 Hz and Env 10 opens 9.9 octaves. The 10-octave span is the uncertain reading: the resistor on the Freq slider's sum is hard to read on the scan.
- **Attack, Decay, Release**: an 18K from each 50K slider's wiper to +5 V bends its volts, and the times run exponentially with those volts. The notes print 2 ms to 12 s for decay and release without a level. Read as one time constant, they give a release to -20 dB within 1.5 times of a measured Juno-6's at 5, 6, 7 and 8; read as the time to -20 dB or to 1 % they come out 3 to 7 times too short.
- **DCO LFO**: 300 cents each way at 10 (p. 8).
- **Chorus I+II**: panel board B filters the triangle to 1.6 Vpp at about 10 Hz and stops inverting it for the second line. The two lines are drawn as one here.
- **LFO Delay**: panel board A charges for 3 s at 10, silent for the first two (TP20). The 50K slider, loaded by 22K, sets an exponential current, so the time falls 937-fold to 3 ms at 0. The total gate restarts it, so only a key struck with none held does. PWM takes the LFO ahead of it.
- **Octave**: the bender board's switch is read by the CPU, so it moves the key CV too.
- **Portamento**: no portamento on this model (owner's manual p.14).
- **Sub**: the button opens IC16c, a 4066 between the sub level's op-amp IC17b and the voices (panel board A); off, 47K (R90 there) holds the line at ground. The flip-flop keeps running.
- **Volume**: VR3 on the bender board, 10K linear after the chorus board's 10 uF and 1.5K, loaded by the jack board's level divider and headphone amp. The output is the level switch's H position, and full scale moved with it so that 10 plays as before.
- **LFO Trig Mode**: on MAN the LFO is off until LFO Trig, TR20 holding the delay's ramp at zero; held, it opens over 3.5 s at Delay 10, from 0 V to 7 V at TP20. The 1 V where the figure counts AUTO's silence as over is taken for MAN too. PWM is not gated.
- **Key Transpose**: the chosen key's semitones, 0 to 11, and 12 for the highest C (owner's manual p. 20). The unit takes it from a key pressed with the button, which it cannot do while an arpeggio plays; the switch here can.
- **Hold**: the button and the pedal jack share one line to the CPU (TR3, panel board A); CC 64 is the pedal. A seventh held key takes the oldest voice, so the last six remain.
- **Arpeggio rate**: IC26a charges C7 0.47 uF through 33K and the 1M log slider, turning at 47/147 of its swing: 2 R C ln 1.94, 48.6 Hz at 10 and 1.55 Hz at 0 (p. 1 prints 50 and 1.5). Which end of the slider is the log track's low end is not drawn; the rates are spread as evenly as it allows. The first key restarts it (TR8) with a step at once; that first period is 4 % longer on the unit.
- **Arpeggio order**: the owner's manual's tables (p. 19, 23): the chord in pitch order, then the same an octave up, the ends of Up & Down once. Above the keyboard's top C the highest octave repeats.
- **Arpeggio, assumed**, as the CPU's program is not public: a step sounds until the next; every step takes the next voice and strikes its envelope; a key added or let go counts from the next step; with Hold on, new keys join the held ones until Hold is let go; switching Arpeggio off lets the held keys sound as a chord.
