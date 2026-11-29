# Factory presets

The Factory browser ships 111 presets in three collections.

- **Amps (25)** covers complete dry signal paths for 25 amp and channel selections. Use **Power Amp** beside **Circuit** to choose the complete amp, calibrated preamp tap or isolated power stage.
- **Pedals (46)** covers drive, fuzz, delay, modulation, EQ, filters, and dynamics.
- **Studio (40)** covers preamps, EQ, dynamics, and saturation or enhancement.

[Sorted by maxed mean CPU](#maxed-mean-cpu-time) · [Sorted by maxed p99 CPU](#maxed-p99-cpu-time) · [Benchmark method](#benchmark-method)

## Maxed mean CPU time

Lower is lighter. All timings are CPU microseconds per 128-sample block. Amp rows measure the full amplifier selection.

| Preset | Collection | Type | Circuit | Factory mean | Factory median | Factory p99 | Maxed mean | Maxed median | Maxed p99 |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [MXR Micro Amp][preset-58] | Pedals | Boost | TL061 boost with the original 50 pF feedback capacitor. | 15.8 | 16.0 | 19.0 | 16.1 | 16.0 | 20.0 |
| [API 312 Preamp VP312 Rev A][preset-109] | Studio | Preamp | VP312 Rev A preamp with an AP2520 model and input and output transformers. | 19.0 | 19.0 | 23.0 | 22.3 | 19.0 | 28.0 |
| [Ibanez TS_808][preset-52] | Pedals | Overdrive | Tube Screamer circuit with JRC4558 op-amps and 1N914 clipping diodes. | 27.4 | 27.0 | 32.0 | 26.5 | 26.0 | 30.0 |
| [DOD 250 Overdrive Preamp Gray][preset-41] | Pedals | Overdrive | Gray-version LM741 overdrive with frequency-dependent gain and shunt diode clipping. | 28.2 | 27.0 | 35.0 | 28.1 | 27.0 | 34.0 |
| [Mosrite Fuzzrite Silicon][preset-63] | Pedals | Fuzz | Two-stage silicon fuzz with a 22 kΩ load on the Depth blend. | 41.1 | 40.0 | 49.0 | 40.0 | 39.0 | 48.0 |
| [Dan Armstrong Orange Squeezer][preset-42] | Pedals | Compressor | Feedback compressor with a JFET gain cell and germanium envelope detector. | 41.7 | 40.0 | 51.0 | 42.6 | 40.0 | 53.0 |
| [Marshall Guv'nor][preset-62] | Pedals | Distortion | First-generation distortion with red LED clipping and a normalled effects loop. | 40.4 | 39.0 | 57.0 | 46.7 | 39.0 | 96.0 |
| [Neve 1073 Line Preamp EH10023][preset-111] | Studio | Preamp | Transformer-coupled line path with selectable input attenuation and a discrete BA283AV stage. | 99.4 | 100.0 | 105.0 | 48.0 | 48.0 | 55.0 |
| [Dunlop Cry Baby GCB-95][preset-44] | Pedals | Wah | Buffered transistor wah with separate AC treadle feedback and DC bias paths. | 39.8 | 40.0 | 44.0 | 53.6 | 52.0 | 69.0 |
| [Trident Series 80B Four-Band EQ S800][preset-107] | Studio | EQ | Four-band active RC EQ with two swept mids, shared shelf stages, and low cut. | 53.1 | 53.0 | 57.0 | 55.3 | 55.0 | 60.0 |
| [Maag EQ4-500 Parallel Circuit Model][preset-98] | Studio | EQ | Parallel RC equalizer with four fixed bells and five selectable Air frequencies. | 47.9 | 48.0 | 52.0 | 56.2 | 56.0 | 64.0 |
| [Pro Co RAT LM308][preset-67] | Pedals | Distortion | LM308 distortion with silicon clipping and an internal 30 pF compensation model. | 56.3 | 57.0 | 66.0 | 57.0 | 58.0 | 64.0 |
| [Klon Centaur][preset-53] | Pedals | Overdrive | S 698 circuit with a fixed clean summing feed and retained bypass-buffer loading. | 57.9 | 57.0 | 64.0 | 59.0 | 58.0 | 67.0 |
| [Marshall Bluesbreaker Mk I][preset-61] | Pedals | Overdrive | Black-box overdrive with a TL072, linked gain stages, and series clipping diodes. | 50.9 | 50.0 | 56.0 | 64.3 | 59.0 | 104.0 |
| [Colorsound Power Boost 18V][preset-40] | Pedals | Boost | Three-transistor 18 V boost with an active Baxandall tone network. | 56.4 | 55.0 | 66.0 | 65.4 | 58.0 | 93.0 |
| [Boss SD-1 Super OverDrive][preset-38] | Pedals | Overdrive | Asymmetric feedback clipping with one silicon junction against two. | 66.1 | 63.0 | 81.0 | 65.7 | 63.0 | 80.0 |
| [Origin Effects Cali76 FET Compressor (Circuit Approximation)][preset-66] | Pedals | Compressor | 1176-inspired JFET compressor approximation with independent attack, release, and dry and compressed levels. | 80.9 | 79.0 | 100.0 | 87.7 | 84.0 | 104.0 |
| [Fuzz Face][preset-50] | Pedals | Fuzz | Two-transistor fuzz modeled with germanium AC128 devices. | 80.5 | 80.0 | 97.0 | 91.9 | 90.0 | 126.0 |
| [Helios Type 69 Musicland EQ][preset-97] | Studio | EQ | Switched LC mids, independent bass cut, and discrete 2128 makeup. | 102.3 | 102.0 | 109.0 | 102.1 | 102.0 | 107.0 |
| [MCI JH-400B Mic Preamp 43E241][preset-110] | Studio | Preamp | Microphone input to patch output with live input pad, gain, and representative 1:10 transformer. | 102.7 | 103.0 | 109.0 | 107.4 | 103.0 | 132.0 |
| [Harrison 32-Series 3232 Channel EQ][preset-96] | Studio | EQ | Four-band proportional-Q EQ with separate sweepable high-pass and low-pass filters. | 116.2 | 116.0 | 122.0 | 115.2 | 115.0 | 121.0 |
| [Nobels ODR-1 Natural Overdrive][preset-65] | Pedals | Overdrive | Rev 5 overdrive with a Spectrum gyrator and feedback and shunt clipping. | 119.1 | 118.0 | 132.0 | 117.4 | 116.0 | 130.0 |
| [Fender Tweed Champ 5F1 - Input 1][preset-11] | Amps | Amplifier | Fender 5F1 high input, two 12AX7 stages and a cathode-biased 6V6 with transformer feedback. Uses a fixed rectifier supply, a 4 Ω resistive load and an estimated single-ended transformer. | 113.3 | 113.0 | 124.0 | 123.9 | 122.0 | 154.0 |
| [Boss DS-1A Distortion][preset-31] | Pedals | Distortion | 1994 engaged distortion circuit with silicon clipping diodes and op-amp gain. | 118.8 | 109.0 | 153.0 | 126.5 | 127.0 | 150.0 |
| [Trident A-Range 1038 Four-Band EQ ED3001][preset-106] | Studio | EQ | Four stepped-frequency EQ bands with two discrete class-A amplifiers. | 102.6 | 102.0 | 108.0 | 137.5 | 137.0 | 148.0 |
| [SSL 4000 E 82E242 Black EQ][preset-103] | Studio | EQ | Black EQ core with four two-op-amp filters and switchable low and high bell bands. | 182.2 | 182.0 | 285.0 | 147.7 | 148.0 | 154.0 |
| [SPL Transient Designer 9842 DET Model][preset-83] | Studio | Transient shaper | Differential envelope model with independent Attack and Sustain driving a THAT2180 gain cell. | 156.6 | 157.0 | 197.0 | 156.0 | 156.0 | 197.0 |
| [API 560 Graphic EQ Gyrator Model][preset-94] | Studio | EQ | Ten octave-spaced active bandpass cells with a shared boost/cut mixer and transformer output. | 325.5 | 324.0 | 391.0 | 168.4 | 168.0 | 184.0 |
| [Pultec EQP-1A Program Equalizer][preset-101] | Studio | EQ | Passive EQ with interacting bass boost and attenuation, switched resonators, and push-pull tube makeup. | 205.1 | 205.0 | 221.0 | 183.5 | 178.0 | 221.0 |
| [Roland JC-120][preset-22] | Amps | Amplifier | 1979 Jazz Chorus Channel 1 high input and four 2SK117-GR JFETs, with passive three-band EQ and switchable Bright. The AP113 output stage uses a reduced class-AB model with the discrete circuit’s voltage and current feedback, output choke and 8 Ω load. | 165.4 | 159.0 | 214.0 | 185.3 | 181.0 | 216.0 |
| [Sontec MES-432C-9 Circuit Model][preset-104] | Studio | EQ | Three adjustable bridged feedback resonators, two shelves, and a servo-stabilized output. | 194.3 | 194.0 | 202.0 | 191.5 | 191.0 | 214.0 |
| [ENGL E530 - Lead Hi Gain][preset-7] | Amps | Amplifier | Four ECC83 triodes in Lead Hi Gain mode, with its four-band tone network and instrument send divider. Contour off. Fixed supply rails. The output is the line out after the return buffer, with the TBA820M headphone amplifier and its 4 Ω load hanging on the buffer. The log pots (1MA Lead Gain, Bass and Post Treble, 50KA Lead Volume) use a two-segment audio track at 15% at half rotation: the drawing prints A without a maker (grade B), the 15% is the common A-code convention (grade C, alternative 10%); positions are re-mapped to the same resistances as before. | 120.4 | 120.0 | 127.0 | 194.2 | 191.0 | 360.0 |
| [Boss MT-2 Metal Zone][preset-35] | Pedals | Distortion | Engaged distortion circuit with ganged Mid Frequency controls for swept mids. | 209.8 | 207.0 | 236.0 | 212.3 | 213.0 | 239.0 |
| [EHX Electric Mistress 9V][preset-47] | Pedals | Flanger | SAD1024 flanger model with shaped feedback and a Filter Matrix switch. | 225.7 | 219.0 | 256.0 | 220.3 | 220.0 | 229.0 |
| [Boss TR-2 Tremolo][preset-39] | Pedals | Tremolo | VCA tremolo with an analog oscillator and separate Rate, Wave, and Depth. | 209.4 | 196.0 | 272.0 | 225.4 | 225.0 | 279.0 |
| [Pultec MEQ-5 Mid-Range Equalizer][preset-102] | Studio | EQ | Passive midrange EQ with switched boost and dip bands and tube amplification. | 220.4 | 218.0 | 241.0 | 230.8 | 221.0 | 271.0 |
| [API-2500][preset-73] | Studio | Compressor | Blackmer VCA compressor reconstruction with switchable feedforward or feedback detection and Thrust filtering. | 183.8 | 181.0 | 207.0 | 231.6 | 247.0 | 268.0 |
| [Aphex Aural Exciter Type B][preset-90] | Studio | Exciter | Tunable high-pass filter feeds a limiter detector and an OTA harmonic generator. | 231.0 | 230.0 | 248.0 | 235.0 | 230.0 | 305.0 |
| [Thermionic-Culture-Vulture][preset-92] | Studio | Tube saturator | Valve distortion reconstruction with selectable 6AS6 triode, pentode, and approximate P2 modes. | 219.4 | 218.0 | 242.0 | 235.8 | 217.0 | 320.0 |
| [Fender Tweed Deluxe 5E3 - Instrument][preset-12] | Amps | Amplifier | Fender 5E3 Instrument channel, interactive volumes and tone, 12AX7 cathodyne and cathode-biased 6V6 pair. Fixed supply at Fender ’57 service voltages and estimated 8.5 kΩ:8 Ω transformer. Power Amp off uses the calibrated preamp tap. | 257.4 | 238.0 | 401.0 | 246.4 | 239.0 | 306.0 |
| [MXR Dyna Comp CA3080][preset-55] | Pedals | Compressor | CA3080 compressor with a discrete full-wave detector and OTA Balance trim. | 266.7 | 271.0 | 399.0 | 246.5 | 240.0 | 301.0 |
| [Pye-4060][preset-82] | Studio | Compressor | Baseband reconstruction of the transistor-chopper compressor with transformer equivalents and feedback timing. | 291.3 | 291.0 | 350.0 | 250.8 | 244.0 | 313.0 |
| [API 550A Proportional-Q Circuit Model][preset-93] | Studio | EQ | Early 15-frequency proportional-Q approximation with Twin-T filters and transformer output. | 249.1 | 248.5 | 263.0 | 251.9 | 249.0 | 269.0 |
| [Boss HM-2 Heavy Metal][preset-34] | Pedals | Distortion | Germanium and silicon clipping with three active gyrators under two Color Mix controls. | 234.3 | 231.0 | 270.0 | 252.0 | 245.0 | 282.0 |
| [EMI-RS124][preset-76] | Studio | Compressor | 6BC8 variable-mu compressor with continuous Recovery and a timing Hold switch. | 266.3 | 260.0 | 332.0 | 254.8 | 256.0 | 278.0 |
| [dbx-160-VU][preset-89] | Studio | Compressor | Hard-knee compression modeled with the dbx 200 VCA and 209 RMS detector. | 258.4 | 258.0 | 269.0 | 255.5 | 255.0 | 274.0 |
| [Altec-436C][preset-74] | Studio | Compressor | Push-pull 6BC8 variable-mu gain stage with a 6CG7 line output. | 261.9 | 259.0 | 269.0 | 259.2 | 257.0 | 283.0 |
| [SSL-4000-G-Bus-Compressor][preset-84] | Studio | Compressor | Single bus-compressor lane with Blackmer VCA equivalents, full-wave detection, and Auto Release. | 318.4 | 316.0 | 370.0 | 263.5 | 251.0 | 352.0 |
| [BBE 482i Sonic Maximizer Channel B][preset-91] | Studio | Enhancer | Channel B with a pseudo state-variable filter and a level-dependent high-band stage. | 265.5 | 264.0 | 286.0 | 265.5 | 264.0 | 318.0 |
| [Manley-Variable-Mu][preset-80] | Studio | Compressor | Transformer-coupled reconstruction with paired 5670 gain stages and 5687 output tubes. | 267.9 | 268.0 | 277.0 | 265.7 | 264.0 | 340.0 |
| [Drawmer-DS201][preset-75] | Studio | Noise gate | JFET gate with analog key filters, independent timing, and a Duck mode. | 327.1 | 316.0 | 388.0 | 267.3 | 265.0 | 286.0 |
| [Boss BF-2 Flanger][preset-27] | Pedals | Flanger | MN3207 flanger with diode limiting, adjustable delay bias, and post-filter resonance. | 225.4 | 218.0 | 264.0 | 273.4 | 218.5 | 613.0 |
| [Roger Mayer Octavia Transistor][preset-68] | Pedals | Fuzz | Transistor octave fuzz with Darlington stages and opposite half-cycle silicon rectifiers. | 132.9 | 121.0 | 203.0 | 276.1 | 280.0 | 340.0 |
| [Orange Rockerverb 50w - Clean Channel][preset-4] | Amps | Amplifier | Rockerverb 50 Mk I channel preamp, dry feed, ORA-CD204 ECC83 phase-splitter and ORA-CD206 fixed-biased 6V6 pairs. High damping feedback, fixed supplies and estimated 4 kΩ:8 Ω transformer. Power Amp off uses the calibrated preamp. | 261.4 | 257.0 | 306.0 | 282.5 | 276.0 | 339.0 |
| [EHX Small Clone MN3007][preset-48] | Pedals | Chorus | EH-460D chorus with MN3007 delay, switched depth, and the original wet mix. | 286.9 | 280.0 | 346.0 | 284.0 | 277.0 | 335.0 |
| [Vox AC15 No. 3 - EF86 Normal][preset-24] | Amps | Amplifier | Jennings OA/031 EF86 Normal channel, ECC83 long-tail phase splitter, Cut control and cathode-biased EL84 output stage. Fixed rectified supply, estimated transformer parasitics and resistive speaker load. Power Amp off uses the calibrated preamp. | 257.7 | 244.0 | 353.0 | 288.7 | 275.0 | 398.0 |
| [dbx 902 De-Esser][preset-88] | Studio | De-esser | Dual RMS detectors and a Blackmer VCA with broadband or high-band-only reduction. | 272.2 | 270.0 | 316.0 | 288.9 | 281.0 | 343.0 |
| [GML 8200 Series II Circuit Model][preset-95] | Studio | EQ | Five parallel tracking-notch EQ branches with continuously variable Q. | 290.7 | 294.0 | 307.0 | 296.4 | 297.0 | 310.0 |
| [Neve 1081 Gold Label Equalizer][preset-100] | Studio | EQ | Four Gold Label EQ stages with switched presence coils and shelf/peak selectors. | 287.2 | 287.0 | 296.0 | 298.2 | 291.0 | 359.0 |
| [Empirical Labs FATSO EL7][preset-77] | Studio | Compressor | Single-channel reconstruction with feedback compression, soft clipping, Warmth, and a switchable transformer model. | 300.0 | 293.0 | 357.0 | 302.6 | 294.0 | 359.0 |
| [EHX Big Muff Pi Ram's Head Violet][preset-45] | Pedals | Fuzz | 1973 Violet fuzz with two diode-feedback clipping stages and an asymmetric tone network. | 204.2 | 177.0 | 338.0 | 306.2 | 300.0 | 430.0 |
| [Boss CE-2 Chorus][preset-28] | Pedals | Chorus | MN3007 chorus with pre-emphasis, reconstruction filtering, and a TL022 modulation oscillator. | 303.3 | 301.0 | 341.0 | 306.9 | 305.0 | 347.0 |
| [UREI 545 Parametric Equalizer][preset-108] | Studio | EQ | Four state-variable bands with variable end cuts and a transformer line output. | 308.9 | 304.0 | 355.0 | 311.6 | 305.0 | 346.0 |
| [Ampeg B-15N Portaflex][preset-6] | Amps | Amplifier | Rev C Portaflex Channel One Normal jack through the 6SL7 stages and passive Bass/Treble network to the Ext. Amp node. The Rev C 6SL7 paraphase inverter drives a fixed-bias 6L6GC pair. The internal 8 Ω speaker is reflected to the feedback winding by its turns ratio. | 268.8 | 262.0 | 335.0 | 313.7 | 288.0 | 459.0 |
| [Sola Sound Tone Bender Professional Mk II][preset-70] | Pedals | Fuzz | Early positive-ground fuzz with three germanium transistor stages. | 240.0 | 242.5 | 353.0 | 320.5 | 346.0 | 458.0 |
| [Maestro FZ-1 Fuzz-Tone 1962][preset-60] | Pedals | Fuzz | Positive-ground 3 V fuzz with three 2N270 germanium transistor models. | 182.4 | 183.0 | 265.0 | 325.6 | 348.0 | 432.0 |
| [Neve-33609J][preset-81] | Studio | Compressor | Diode-bridge dynamics with separate feedback paths for the compressor and limiter. | 314.4 | 306.0 | 382.0 | 337.1 | 319.0 | 449.0 |
| [Diamond CPR-1 (Quartz Reference)][preset-43] | Pedals | Compressor | Quartz optical compressor with a VTL5C3 model and the original 900 Hz setting. | 340.2 | 325.0 | 460.0 | 340.4 | 326.0 | 460.0 |
| [Orange OR120 Graphic MkII][preset-20] | Amps | Amplifier | January 1974 Graphic MkII preamp, feedback driver and cathodyne, and fixed-biased matched EL34 pairs. Boost affects the driver feedback and cathode bypass. Estimated transformer and 15 Ω resistive load. Power Amp off keeps the original calibrated preamp. | 311.3 | 291.0 | 438.0 | 349.5 | 337.0 | 484.0 |
| [MXR M108S Ten Band EQ (Rev E Reference)][preset-56] | Pedals | EQ | Ten-band EQ with M108S-style dual outputs and a Rev E audio circuit. | 356.5 | 356.0 | 421.0 | 357.1 | 354.0 | 432.0 |
| [ADR-Compex-F760X-RS][preset-72] | Studio | Compressor | JFET gain control shared by separate compressor, peak limiter, and expander/gate circuits. | 287.0 | 276.0 | 353.0 | 370.4 | 369.0 | 470.0 |
| [Fender Princeton Reverb AA1164][preset-10] | Amps | Amplifier | Black-panel Princeton Reverb dry high-input path through its two-band stack and the third recovery triode. The AA1164 12AX7 cathodyne and fixed-bias 6V6 pair drive an 8 Ω Jensen C10R; the 2.7 kΩ return feeds the preamp cathode network. | 280.6 | 272.0 | 331.0 | 371.6 | 358.0 | 550.0 |
| [Marshall Valvestate 8100 - Boost Channel][preset-2] | Amps | Amplifier | Marshall Valvestate 8100 (model 8080/8100 preamp, Iss.1), overdrive channel. Input buffer, op-amp gain stage with GAIN pot, diode clipper, ECC83 on the low HT rail, Marshall-style tone stack, volume and output op-amp (contour left out). Knobs are set as a starting point for a tight, mid-forward Chuck Schuldiner death-metal voicing. Parts values are partly read from a low-resolution scan and partly estimated. The reduced PC0689P class-AB stage retains the speaker current and voltage feedback network. | 358.8 | 340.0 | 504.0 | 383.0 | 346.0 | 524.0 |
| [EHX Deluxe Memory Man][preset-46] | Pedals | Analog delay | Dual-MN3005 echo with NE570 companding and selectable chorus or vibrato. | 389.8 | 382.0 | 447.0 | 383.1 | 375.0 | 458.0 |
| [Boss GE-7 Equalizer][preset-33] | Pedals | EQ | Seven-band graphic EQ with six gyrator bands, a high shelf, and Level. | 314.3 | 314.0 | 342.0 | 392.2 | 381.0 | 508.0 |
| [MXR Phase 90 Script][preset-59] | Pedals | Phaser | Script-era phaser with four matched 2N5952 all-pass stages and an LM741 oscillator. | 416.6 | 382.0 | 501.0 | 415.9 | 405.0 | 540.0 |
| [Boss PQ-4 Parametric EQ][preset-37] | Pedals | EQ | Parametric EQ with linked tuning pairs for the High and Middle bands. | 391.7 | 386.0 | 440.0 | 436.1 | 433.0 | 498.0 |
| [ZVEX Fuzz Factory][preset-71] | Pedals | Fuzz | Five-control fuzz with an input transistor and two germanium AC128 stages. | 142.5 | 133.0 | 208.0 | 452.3 | 408.0 | 1,361.0 |
| [Gates-Sta-Level-M5167][preset-79] | Studio | Compressor | 6386 broadcast leveler with a 6V6 output and Single or Double timing. | 393.8 | 380.0 | 496.0 | 478.4 | 480.0 | 641.0 |
| [Teletronix-LA-2A][preset-85] | Studio | Compressor | Valve-driven T4 optical compression with fast and program-dependent release. | 486.4 | 482.0 | 538.0 | 509.6 | 506.0 | 607.0 |
| [Fender Bassman 5F6-A][preset-8] | Amps | Amplifier | Tweed Bassman Normal high jack, 12AY7 input and cathode-follower three-band preamp. The 12AX7 long-tailed pair, Presence loop, fixed-bias 5881 pair and 2 Ω output follow the Fender 5F6-A drawing, using the 6L6GC model for the 5881s. | 436.1 | 420.0 | 519.0 | 510.2 | 478.0 | 756.0 |
| [Boss DS-2 Turbo Distortion][preset-32] | Pedals | Distortion | Turbo I/II switches pre-emphasis, feedback bypass, and an output notch together. | 501.3 | 454.0 | 669.0 | 511.4 | 470.0 | 675.0 |
| [ISP Decimator II G String (Noise Terminator Reference)][preset-51] | Pedals | Noise suppressor | Noise Terminator reference with THAT2180 gain control and an internally patched Send and Return. | 551.3 | 535.0 | 723.0 | 517.4 | 492.0 | 628.0 |
| [Boss BD-2 Blues Driver][preset-26] | Pedals | Overdrive | Two JFET differential gain stages with ganged Gain and silicon diode clipping. | 336.5 | 310.0 | 445.0 | 523.1 | 495.0 | 694.0 |
| [Boss NS-2 Noise Suppressor][preset-36] | Pedals | Noise suppressor | Noise suppressor with return emphasis, peak detection, and analog threshold and decay. | 299.8 | 265.0 | 529.0 | 565.8 | 443.0 | 1,207.0 |
| [Musitronics Mu-Tron III][preset-64] | Pedals | Envelope filter | Envelope filter with paired photoresistors and low-pass, band-pass, or high-pass operation. | 501.4 | 496.0 | 590.0 | 566.0 | 606.0 | 707.0 |
| [Marshall 1959 Super Lead - Jumped][preset-16] | Amps | Amplifier | Marshall 1959 Super Lead from the July 1970 Unicord drawing. Split-cathode V1, 500 pF bright mix, bypassed V2a, 47 kΩ feedback from the 16 Ω tap with the 5 kΩ Presence, four EL34s on fixed rails and bias. JCM800 era switches to the 1981 Lead Series values and its 100 kΩ feedback from the 4 Ω tap of the same secondary with the 22 kΩ Presence. | 568.3 | 538.0 | 790.0 | 611.9 | 588.0 | 858.0 |
| [Fairchild-660][preset-78] | Studio | Compressor | 6386 variable-mu limiter with tube feedback stages and a switchable release tail. | 558.0 | 530.0 | 843.0 | 613.3 | 609.0 | 676.0 |
| [Vox AC30 - Top Boost][preset-25] | Amps | Amplifier | Jennings OS/065 and OS/010 Brilliant Top Boost, ECC83 long-tail phase splitter, Cut control and cathode-biased EL84 output stage. Fixed rectified supply, estimated transformer parasitics and resistive speaker load. Power Amp off uses the calibrated preamp. | 513.4 | 477.0 | 777.0 | 620.6 | 557.0 | 1,105.0 |
| [Boss CS-3 Compression Sustainer (August 1986)][preset-29] | Pedals | Compressor | August 1986 compressor circuit with a differential VCA and analog detector. | 549.4 | 517.0 | 796.0 | 620.8 | 624.0 | 805.0 |
| [MXR M234 Analog Chorus][preset-57] | Pedals | Chorus | Rev C approximation with 3207-family delay, wet/dry routing, and adjustable filters. | 636.2 | 621.0 | 736.0 | 624.1 | 617.0 | 722.0 |
| [Orange Rockerverb 50w - Dirty Channel][preset-5] | Amps | Amplifier | Rockerverb 50 Mk I channel preamp, dry feed, ORA-CD204 ECC83 phase-splitter and ORA-CD206 fixed-biased 6V6 pairs. High damping feedback, fixed supplies and estimated 4 kΩ:8 Ω transformer. Power Amp off uses the calibrated preamp. | 416.0 | 381.0 | 580.0 | 674.4 | 672.0 | 918.0 |
| [Fender Twin Reverb AB763][preset-13] | Amps | Amplifier | Black-panel Twin Reverb Normal high input with the 120 pF Bright switch engaged and its three-band tone stack. The AB763 12AT7 phase inverter drives four fixed-bias 6L6GCs into the 4 Ω speaker output with global feedback. | 620.5 | 598.0 | 833.0 | 738.0 | 710.0 | 978.0 |
| [Manley Massive Passive Standard Circuit Model][preset-99] | Studio | EQ | Four parallel passive LC bands with selectable frequencies and tube makeup stages. | 718.7 | 710.0 | 812.0 | 746.3 | 706.0 | 865.0 |
| [MXR Carbon Copy Analog Delay][preset-54] | Pedals | Analog delay | Four BL3208A delay lines with SA571 companding and switchable modulation. | 765.6 | 757.0 | 880.0 | 754.6 | 733.0 | 862.0 |
| [Fender Deluxe Reverb AB763][preset-9] | Amps | Amplifier | Black-panel Deluxe Reverb dry Vibrato channel, high input, 47 pF volume bright cap and reverb mixer recovery triode. The dry Vibrato path feeds the AB763 12AT7 phase inverter, fixed-bias 6V6 pair and an 8 Ω Jensen C12N. | 583.2 | 566.0 | 777.0 | 758.7 | 747.5 | 1,051.0 |
| [Hiwatt DR103][preset-14] | Amps | Amplifier | Four-input DR103 Normal high path with the plate-driven three-band stack, master volume and V3A stage. The Audio Brothers 1975-circuit reissue uses the ECC81 phase inverter, matched EL34 quartet, 16 Ω output and original feedback and Presence network. | 719.5 | 708.0 | 833.0 | 794.1 | 747.0 | 1,172.0 |
| [Marshall JCM800 2203 - High Input][preset-18] | Amps | Amplifier | Marshall 1981 Lead Series phase-splitter and 100 W EL34 power circuit. Matched EL34 pairs, fixed rails and bias, 4 Ω output into a closed 4x12 of G12T-75s, with Presence feedback. Power Amp off keeps the original calibrated preamp. | 505.3 | 478.0 | 681.0 | 860.7 | 863.0 | 1,145.0 |
| [Marshall 2555 Silver Jubilee - Lead][preset-17] | Amps | Amplifier | Silver Jubilee Lead path with asymmetric LED and silicon clipping, lead master, normalled effects loop and the ganged bass tone network. Includes the high-power pentode position of the 2555 STD output stage, four EL34s and Presence. The 4 Ω load and output transformer use estimated winding parameters. | 893.5 | 846.0 | 1,252.0 | 865.7 | 796.0 | 1,309.0 |
| [Soundcraft Series 600 Mono Input][preset-105] | Studio | EQ | Mono line channel with transistor preamp, low cut, swept mids, and a fader amplifier. | 384.2 | 385.0 | 402.0 | 1,061.2 | 959.0 | 2,303.0 |
| [Boss DM-2 Analog Delay][preset-30] | Pedals | Analog delay | First-edition MN3005 delay with NE570 compression and expansion. | 516.4 | 523.0 | 565.0 | 1,080.6 | 1,126.5 | 1,290.0 |
| [UREI-1176LN-Rev-D][preset-86] | Studio | Compressor | Rev D FET compressor with dual-phase feedback detection and a transformer-loaded class-A output. | 234.3 | 230.0 | 272.0 | 1,099.5 | 1,089.0 | 1,198.0 |
| [Shin-ei Univox Uni-Vibe 915][preset-69] | Pedals | Phaser | Four staggered phase stages driven by a modeled lamp and photocell response. | 671.1 | 674.0 | 1,057.0 | 1,124.9 | 1,106.0 | 1,323.0 |
| [EHX Small Stone Issue J][preset-49] | Pedals | Phaser | Four-stage OTA phaser with linked Color feedback and sweep range. | 1,203.8 | 1,187.0 | 1,468.0 | 1,164.0 | 1,156.0 | 1,276.0 |
| [UREI-LA-3A][preset-87] | Studio | Compressor | T4B optical compression with transistor gain and a separate transformer-coupled optical driver. | 308.2 | 297.0 | 560.0 | 1,326.0 | 883.5 | 3,619.0 |
| [Mesa Boogie Dual Rectifier][preset-3] | Amps | Amplifier | Two-channel RP-1F in Orange/Vintage and Red/Modern. 5U4 RECTIFIER selects two hot 5U4GBs or four 1N4007 diodes. Models the domestic Bold transformer secondary and 6L6 fixed-bias path. | 915.5 | 853.0 | 1,370.0 | 1,333.9 | 1,347.0 | 1,739.0 |
| [Peavey 5150 - Lead][preset-21] | Amps | Amplifier | Original 5150 high-input Lead path with the 39k cold clipper, parallel V5 feed, passive EQ and Post control. Includes the original 5150 post-loop recovery, four-6L6GC power stage, Presence and Resonance controls. The 8 Ω load and output transformer use estimated winding parameters. | 842.9 | 793.0 | 1,103.0 | 1,490.4 | 1,471.5 | 2,068.0 |
| [Mesa Boogie Mark IIC+ - Lead][preset-19] | Amps | Amplifier | Vintage Mark IIC+ Lead mode with the early tone stack, cascaded lead stages, and parallel dry path. Bright, Deep and graphic EQ bypassed, effects loop normalled and reverb dry. Uses the 100 W non-Simul-Class four-6L6GC output section, including the vintage feedback and Presence network. The 8 Ω load and output transformer use estimated winding parameters. | 880.6 | 797.0 | 1,430.0 | 1,532.4 | 1,519.0 | 2,206.0 |
| [EVH 5150 III 100S Stealth - Channel 3][preset-1] | Amps | Amplifier | Channel 3 and the 100S four-6L6GC output stage, with Presence and Resonance. The 8 Ω load and output transformer use estimated winding parameters. Channels 1 and 2, the loop send and the loop return are not in the signal path; each of their seven triodes is drawn as a resistor carrying its idle current from the service diagram. | 1,096.2 | 1,083.0 | 1,308.0 | 1,556.5 | 1,601.5 | 2,067.0 |
| [Soldano SLO-100 - Overdrive][preset-23] | Amps | Amplifier | Classic overdrive channel with the parallel clean branch, cold clipper, effects buffer and recovery, and cathode-follower tone stack. Normal Gain starts at minimum, with its switch in Clean and Bright off. Adds the original SLO-100 four-6L6GC output stage and Presence from its 4 Ω feedback tap. Output transformer winding parameters are estimated. | 922.3 | 852.0 | 1,349.0 | 1,789.3 | 1,805.0 | 2,419.0 |
| [Laney GH100L - Drive][preset-15] | Amps | Amplifier | High input with Drive engaged, both gain controls, cold clipper and three-band EQ. Fixed supply rails and bypassed effects loop. Includes the Laney GH100L 2188 four-EL34 output stage, Presence and Resonance circuits at the 4 Ω feedback tap. Transformer winding parameters are estimated. | 744.0 | 687.0 | 1,064.0 | 2,108.4 | 2,246.0 | 3,544.0 |

## Maxed p99 CPU time

| Preset | Factory p99 µs | Maxed p99 µs |
| --- | ---: | ---: |
| [MXR Micro Amp][preset-58] | 19.0 | 20.0 |
| [API 312 Preamp VP312 Rev A][preset-109] | 23.0 | 28.0 |
| [Ibanez TS_808][preset-52] | 32.0 | 30.0 |
| [DOD 250 Overdrive Preamp Gray][preset-41] | 35.0 | 34.0 |
| [Mosrite Fuzzrite Silicon][preset-63] | 49.0 | 48.0 |
| [Dan Armstrong Orange Squeezer][preset-42] | 51.0 | 53.0 |
| [Neve 1073 Line Preamp EH10023][preset-111] | 105.0 | 55.0 |
| [Trident Series 80B Four-Band EQ S800][preset-107] | 57.0 | 60.0 |
| [Maag EQ4-500 Parallel Circuit Model][preset-98] | 52.0 | 64.0 |
| [Pro Co RAT LM308][preset-67] | 66.0 | 64.0 |
| [Klon Centaur][preset-53] | 64.0 | 67.0 |
| [Dunlop Cry Baby GCB-95][preset-44] | 44.0 | 69.0 |
| [Boss SD-1 Super OverDrive][preset-38] | 81.0 | 80.0 |
| [Colorsound Power Boost 18V][preset-40] | 66.0 | 93.0 |
| [Marshall Guv'nor][preset-62] | 57.0 | 96.0 |
| [Marshall Bluesbreaker Mk I][preset-61] | 56.0 | 104.0 |
| [Origin Effects Cali76 FET Compressor (Circuit Approximation)][preset-66] | 100.0 | 104.0 |
| [Helios Type 69 Musicland EQ][preset-97] | 109.0 | 107.0 |
| [Harrison 32-Series 3232 Channel EQ][preset-96] | 122.0 | 121.0 |
| [Fuzz Face][preset-50] | 97.0 | 126.0 |
| [Nobels ODR-1 Natural Overdrive][preset-65] | 132.0 | 130.0 |
| [MCI JH-400B Mic Preamp 43E241][preset-110] | 109.0 | 132.0 |
| [Trident A-Range 1038 Four-Band EQ ED3001][preset-106] | 108.0 | 148.0 |
| [Boss DS-1A Distortion][preset-31] | 153.0 | 150.0 |
| [Fender Tweed Champ 5F1 - Input 1][preset-11] | 124.0 | 154.0 |
| [SSL 4000 E 82E242 Black EQ][preset-103] | 285.0 | 154.0 |
| [API 560 Graphic EQ Gyrator Model][preset-94] | 391.0 | 184.0 |
| [SPL Transient Designer 9842 DET Model][preset-83] | 197.0 | 197.0 |
| [Sontec MES-432C-9 Circuit Model][preset-104] | 202.0 | 214.0 |
| [Roland JC-120][preset-22] | 214.0 | 216.0 |
| [Pultec EQP-1A Program Equalizer][preset-101] | 221.0 | 221.0 |
| [EHX Electric Mistress 9V][preset-47] | 256.0 | 229.0 |
| [Boss MT-2 Metal Zone][preset-35] | 236.0 | 239.0 |
| [API-2500][preset-73] | 207.0 | 268.0 |
| [API 550A Proportional-Q Circuit Model][preset-93] | 263.0 | 269.0 |
| [Pultec MEQ-5 Mid-Range Equalizer][preset-102] | 241.0 | 271.0 |
| [dbx-160-VU][preset-89] | 269.0 | 274.0 |
| [EMI-RS124][preset-76] | 332.0 | 278.0 |
| [Boss TR-2 Tremolo][preset-39] | 272.0 | 279.0 |
| [Boss HM-2 Heavy Metal][preset-34] | 270.0 | 282.0 |
| [Altec-436C][preset-74] | 269.0 | 283.0 |
| [Drawmer-DS201][preset-75] | 388.0 | 286.0 |
| [MXR Dyna Comp CA3080][preset-55] | 399.0 | 301.0 |
| [Aphex Aural Exciter Type B][preset-90] | 248.0 | 305.0 |
| [Fender Tweed Deluxe 5E3 - Instrument][preset-12] | 401.0 | 306.0 |
| [GML 8200 Series II Circuit Model][preset-95] | 307.0 | 310.0 |
| [Pye-4060][preset-82] | 350.0 | 313.0 |
| [BBE 482i Sonic Maximizer Channel B][preset-91] | 286.0 | 318.0 |
| [Thermionic-Culture-Vulture][preset-92] | 242.0 | 320.0 |
| [EHX Small Clone MN3007][preset-48] | 346.0 | 335.0 |
| [Orange Rockerverb 50w - Clean Channel][preset-4] | 306.0 | 339.0 |
| [Manley-Variable-Mu][preset-80] | 277.0 | 340.0 |
| [Roger Mayer Octavia Transistor][preset-68] | 203.0 | 340.0 |
| [dbx 902 De-Esser][preset-88] | 316.0 | 343.0 |
| [UREI 545 Parametric Equalizer][preset-108] | 355.0 | 346.0 |
| [Boss CE-2 Chorus][preset-28] | 341.0 | 347.0 |
| [SSL-4000-G-Bus-Compressor][preset-84] | 370.0 | 352.0 |
| [Empirical Labs FATSO EL7][preset-77] | 357.0 | 359.0 |
| [Neve 1081 Gold Label Equalizer][preset-100] | 296.0 | 359.0 |
| [ENGL E530 - Lead Hi Gain][preset-7] | 127.0 | 360.0 |
| [Vox AC15 No. 3 - EF86 Normal][preset-24] | 353.0 | 398.0 |
| [EHX Big Muff Pi Ram's Head Violet][preset-45] | 338.0 | 430.0 |
| [MXR M108S Ten Band EQ (Rev E Reference)][preset-56] | 421.0 | 432.0 |
| [Maestro FZ-1 Fuzz-Tone 1962][preset-60] | 265.0 | 432.0 |
| [Neve-33609J][preset-81] | 382.0 | 449.0 |
| [EHX Deluxe Memory Man][preset-46] | 447.0 | 458.0 |
| [Sola Sound Tone Bender Professional Mk II][preset-70] | 353.0 | 458.0 |
| [Ampeg B-15N Portaflex][preset-6] | 335.0 | 459.0 |
| [Diamond CPR-1 (Quartz Reference)][preset-43] | 460.0 | 460.0 |
| [ADR-Compex-F760X-RS][preset-72] | 353.0 | 470.0 |
| [Orange OR120 Graphic MkII][preset-20] | 438.0 | 484.0 |
| [Boss PQ-4 Parametric EQ][preset-37] | 440.0 | 498.0 |
| [Boss GE-7 Equalizer][preset-33] | 342.0 | 508.0 |
| [Marshall Valvestate 8100 - Boost Channel][preset-2] | 504.0 | 524.0 |
| [MXR Phase 90 Script][preset-59] | 501.0 | 540.0 |
| [Fender Princeton Reverb AA1164][preset-10] | 331.0 | 550.0 |
| [Teletronix-LA-2A][preset-85] | 538.0 | 607.0 |
| [Boss BF-2 Flanger][preset-27] | 264.0 | 613.0 |
| [ISP Decimator II G String (Noise Terminator Reference)][preset-51] | 723.0 | 628.0 |
| [Gates-Sta-Level-M5167][preset-79] | 496.0 | 641.0 |
| [Boss DS-2 Turbo Distortion][preset-32] | 669.0 | 675.0 |
| [Fairchild-660][preset-78] | 843.0 | 676.0 |
| [Boss BD-2 Blues Driver][preset-26] | 445.0 | 694.0 |
| [Musitronics Mu-Tron III][preset-64] | 590.0 | 707.0 |
| [MXR M234 Analog Chorus][preset-57] | 736.0 | 722.0 |
| [Fender Bassman 5F6-A][preset-8] | 519.0 | 756.0 |
| [Boss CS-3 Compression Sustainer (August 1986)][preset-29] | 796.0 | 805.0 |
| [Marshall 1959 Super Lead - Jumped][preset-16] | 790.0 | 858.0 |
| [MXR Carbon Copy Analog Delay][preset-54] | 880.0 | 862.0 |
| [Manley Massive Passive Standard Circuit Model][preset-99] | 812.0 | 865.0 |
| [Orange Rockerverb 50w - Dirty Channel][preset-5] | 580.0 | 918.0 |
| [Fender Twin Reverb AB763][preset-13] | 833.0 | 978.0 |
| [Fender Deluxe Reverb AB763][preset-9] | 777.0 | 1,051.0 |
| [Vox AC30 - Top Boost][preset-25] | 777.0 | 1,105.0 |
| [Marshall JCM800 2203 - High Input][preset-18] | 681.0 | 1,145.0 |
| [Hiwatt DR103][preset-14] | 833.0 | 1,172.0 |
| [UREI-1176LN-Rev-D][preset-86] | 272.0 | 1,198.0 |
| [Boss NS-2 Noise Suppressor][preset-36] | 529.0 | 1,207.0 |
| [EHX Small Stone Issue J][preset-49] | 1,468.0 | 1,276.0 |
| [Boss DM-2 Analog Delay][preset-30] | 565.0 | 1,290.0 |
| [Marshall 2555 Silver Jubilee - Lead][preset-17] | 1,252.0 | 1,309.0 |
| [Shin-ei Univox Uni-Vibe 915][preset-69] | 1,057.0 | 1,323.0 |
| [ZVEX Fuzz Factory][preset-71] | 208.0 | 1,361.0 |
| [Mesa Boogie Dual Rectifier][preset-3] | 1,370.0 | 1,739.0 |
| [EVH 5150 III 100S Stealth - Channel 3][preset-1] | 1,308.0 | 2,067.0 |
| [Peavey 5150 - Lead][preset-21] | 1,103.0 | 2,068.0 |
| [Mesa Boogie Mark IIC+ - Lead][preset-19] | 1,430.0 | 2,206.0 |
| [Soundcraft Series 600 Mono Input][preset-105] | 402.0 | 2,303.0 |
| [Soldano SLO-100 - Overdrive][preset-23] | 1,349.0 | 2,419.0 |
| [Laney GH100L - Drive][preset-15] | 1,064.0 | 3,544.0 |
| [UREI-LA-3A][preset-87] | 560.0 | 3,619.0 |

## Benchmark method

Release build at [`4bcb057`](https://github.com/Yahiake/LiveWDF/commit/4bcb057), measured 29 November 2026 in an exclusive quiet window on Linux with an Intel Core Ultra 7 155H. The renderer was built with the normal CMake Release configuration (GCC 15.2, `-O3 -DNDEBUG`) and pinned at normal priority to logical CPU 9 with its performance-core sibling, CPU 8, idle. [The circuit renderer](https://github.com/Yahiake/LiveWDF/blob/4bcb057/tests/regression/render_circuit.cpp) used real-time Preview as the plugin runs it in one-core mode, mono, 1×, 48 kHz, and 128-sample blocks. Amp rows measure full amplifiers including power stage and output transformer where present.

Every preset was measured at factory controls and maxed controls. Maxed amps put volume, gain, drive, master, treble, high, and presence controls at maximum. Pedal and studio maxed controls follow the documented general-set cranked policy for level, drive, boost, dynamics, and modulation controls. Maxed is the worst case a player can dial in, not an extra input boost.

Three takes used the Guitar-TECHS Sire T7 DI excerpt starting at 6 seconds at its recorded level, with no +12 dB trim. Each take used 1,024 silent warm-up samples and discarded the first 32 audio blocks. Mean, median, and p99 pool the next 512 blocks from each take. [Recording and license](../tests/fixtures/guitar-techs-di/README.md)

Across three complete catalog runs per setting, the worst repeat ranges were 26.8% mean, 23.6% median, and 117.8% p99 at factory controls; and 22.3% mean, 26.3% median, and 167.3% p99 maxed. The published value for each statistic is the median of those three runs. Mean is the arithmetic average. Median is the middle block CPU time. p99 is the nearest-rank 99th percentile. The block budget at these settings is 2.67 ms. These figures measure renderer CPU time.

[preset-1]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/EVH%205150%20III%20100S%20Stealth%20-%20Channel%203.livewdf
[preset-2]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Marshall%20Valvestate%208100%20-%20Boost%20Channel.livewdf
[preset-3]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Mesa%20Boogie%20Dual%20Rectifier.livewdf
[preset-4]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Orange%20Rockerverb%2050w%20-%20Clean%20Channel.livewdf
[preset-5]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Orange%20Rockerverb%2050w%20-%20Dirty%20Channel.livewdf
[preset-6]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20BD-2%20Blues%20Driver.livewdf
[preset-7]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20BF-2%20Flanger.livewdf
[preset-8]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20CE-2%20Chorus.livewdf
[preset-9]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20CS-3%20Compression%20Sustainer%20%28August%201986%29.livewdf
[preset-10]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20DM-2%20Analog%20Delay.livewdf
[preset-11]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20DS-1A%20Distortion.livewdf
[preset-12]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20DS-2%20Turbo%20Distortion.livewdf
[preset-13]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20GE-7%20Equalizer.livewdf
[preset-14]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20HM-2%20Heavy%20Metal.livewdf
[preset-15]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20MT-2%20Metal%20Zone.livewdf
[preset-16]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20NS-2%20Noise%20Suppressor.livewdf
[preset-17]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20PQ-4%20Parametric%20EQ.livewdf
[preset-18]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20SD-1%20Super%20OverDrive.livewdf
[preset-19]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Boss%20TR-2%20Tremolo.livewdf
[preset-20]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Colorsound%20Power%20Boost%2018V.livewdf
[preset-21]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/DOD%20250%20Overdrive%20Preamp%20Gray.livewdf
[preset-22]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Dan%20Armstrong%20Orange%20Squeezer.livewdf
[preset-23]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Diamond%20CPR-1%20%28Quartz%20Reference%29.livewdf
[preset-24]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Dunlop%20Cry%20Baby%20GCB-95.livewdf
[preset-25]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/EHX%20Big%20Muff%20Pi%20Ram%27s%20Head%20Violet.livewdf
[preset-26]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/EHX%20Deluxe%20Memory%20Man.livewdf
[preset-27]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/EHX%20Electric%20Mistress%209V.livewdf
[preset-28]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/EHX%20Small%20Clone%20MN3007.livewdf
[preset-29]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/EHX%20Small%20Stone%20Issue%20J.livewdf
[preset-30]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Fuzz%20Face.livewdf
[preset-31]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/ISP%20Decimator%20II%20G%20String%20%28Noise%20Terminator%20Reference%29.livewdf
[preset-32]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Ibanez%20TS_808.livewdf
[preset-33]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Klon%20Centaur.livewdf
[preset-34]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/MXR%20Carbon%20Copy%20Analog%20Delay.livewdf
[preset-35]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/MXR%20Dyna%20Comp%20CA3080.livewdf
[preset-36]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/MXR%20M108S%20Ten%20Band%20EQ%20%28Rev%20E%20Reference%29.livewdf
[preset-37]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/MXR%20M234%20Analog%20Chorus.livewdf
[preset-38]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/MXR%20Micro%20Amp.livewdf
[preset-39]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/MXR%20Phase%2090%20Script.livewdf
[preset-40]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Maestro%20FZ-1%20Fuzz-Tone%201962.livewdf
[preset-41]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Marshall%20Bluesbreaker%20Mk%20I.livewdf
[preset-42]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Marshall%20Guv%27nor.livewdf
[preset-43]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Mosrite%20Fuzzrite%20Silicon.livewdf
[preset-44]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Musitronics%20Mu-Tron%20III.livewdf
[preset-45]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Nobels%20ODR-1%20Natural%20Overdrive.livewdf
[preset-46]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Origin%20Effects%20Cali76%20FET%20Compressor%20%28Circuit%20Approximation%29.livewdf
[preset-47]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Pro%20Co%20RAT%20LM308.livewdf
[preset-48]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Roger%20Mayer%20Octavia%20Transistor.livewdf
[preset-49]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Shin-ei%20Univox%20Uni-Vibe%20915.livewdf
[preset-50]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/Sola%20Sound%20Tone%20Bender%20Professional%20Mk%20II.livewdf
[preset-51]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/pedals_fx/ZVEX%20Fuzz%20Factory.livewdf
[preset-52]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/ADR-Compex-F760X-RS.livewdf
[preset-53]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/API-2500.livewdf
[preset-54]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/Altec-436C.livewdf
[preset-55]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/Drawmer-DS201.livewdf
[preset-56]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/EMI-RS124.livewdf
[preset-57]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/Empirical%20Labs%20FATSO%20EL7.livewdf
[preset-58]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/Fairchild-660.livewdf
[preset-59]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/Gates-Sta-Level-M5167.livewdf
[preset-60]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/Manley-Variable-Mu.livewdf
[preset-61]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/Neve-33609J.livewdf
[preset-62]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/Pye-4060.livewdf
[preset-63]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/SPL%20Transient%20Designer%209842%20DET%20Model.livewdf
[preset-64]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/SSL-4000-G-Bus-Compressor.livewdf
[preset-65]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/Teletronix-LA-2A.livewdf
[preset-66]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/UREI-1176LN-Rev-D.livewdf
[preset-67]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/UREI-LA-3A.livewdf
[preset-68]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/dbx%20902%20De-Esser.livewdf
[preset-69]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/dynamics/dbx-160-VU.livewdf
[preset-70]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/enhancement/Aphex%20Aural%20Exciter%20Type%20B.livewdf
[preset-71]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/enhancement/BBE%20482i%20Sonic%20Maximizer%20Channel%20B.livewdf
[preset-72]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/enhancement/Thermionic-Culture-Vulture.livewdf
[preset-73]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/API%20550A%20Proportional-Q%20Circuit%20Model.livewdf
[preset-74]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/API%20560%20Graphic%20EQ%20Gyrator%20Model.livewdf
[preset-75]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/GML%208200%20Series%20II%20Circuit%20Model.livewdf
[preset-76]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/Harrison%2032-Series%203232%20Channel%20EQ.livewdf
[preset-77]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/Helios%20Type%2069%20Musicland%20EQ.livewdf
[preset-78]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/Maag%20EQ4-500%20Parallel%20Circuit%20Model.livewdf
[preset-79]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/Manley%20Massive%20Passive%20Standard%20Circuit%20Model.livewdf
[preset-80]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/Neve%201081%20Gold%20Label%20Equalizer.livewdf
[preset-81]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/Pultec%20EQP-1A%20Program%20Equalizer.livewdf
[preset-82]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/Pultec%20MEQ-5%20Mid-Range%20Equalizer.livewdf
[preset-83]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/SSL%204000%20E%2082E242%20Black%20EQ.livewdf
[preset-84]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/Sontec%20MES-432C-9%20Circuit%20Model.livewdf
[preset-85]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/Soundcraft%20Series%20600%20Mono%20Input.livewdf
[preset-86]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/Trident%20A-Range%201038%20Four-Band%20EQ%20ED3001.livewdf
[preset-87]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/Trident%20Series%2080B%20Four-Band%20EQ%20S800.livewdf
[preset-88]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/eq/UREI%20545%20Parametric%20Equalizer.livewdf
[preset-89]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/preamps/API%20312%20Preamp%20VP312%20Rev%20A.livewdf
[preset-90]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/preamps/MCI%20JH-400B%20Mic%20Preamp%2043E241.livewdf
[preset-91]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/studio/preamps/Neve%201073%20Line%20Preamp%20EH10023.livewdf
[preset-92]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Ampeg%20B-15N%20Portaflex.livewdf
[preset-93]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/ENGL%20E530%20-%20Lead%20Hi%20Gain.livewdf
[preset-94]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Fender%20Bassman%205F6-A.livewdf
[preset-95]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Fender%20Deluxe%20Reverb%20AB763.livewdf
[preset-96]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Fender%20Princeton%20Reverb%20AA1164.livewdf
[preset-97]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Fender%20Tweed%20Champ%205F1%20-%20Input%201.livewdf
[preset-98]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Fender%20Tweed%20Deluxe%205E3%20-%20Instrument.livewdf
[preset-99]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Fender%20Twin%20Reverb%20AB763.livewdf
[preset-100]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Hiwatt%20DR103.livewdf
[preset-101]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Laney%20GH100L%20-%20Drive.livewdf
[preset-102]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Marshall%201959%20Super%20Lead%20-%20Jumped.livewdf
[preset-103]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Marshall%202555%20Silver%20Jubilee%20-%20Lead.livewdf
[preset-104]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Marshall%20JCM800%202203%20-%20High%20Input.livewdf
[preset-105]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Mesa%20Boogie%20Mark%20IIC%2B%20-%20Lead.livewdf
[preset-106]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Orange%20OR120%20Graphic%20MkII.livewdf
[preset-107]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Peavey%205150%20-%20Lead.livewdf
[preset-108]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Roland%20JC-120.livewdf
[preset-109]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Soldano%20SLO-100%20-%20Overdrive.livewdf
[preset-110]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Vox%20AC15%20No.%203%20-%20EF86%20Normal.livewdf
[preset-111]: https://github.com/Yahiake/LiveWDF/blob/main/schematics/amps/Vox%20AC30%20-%20Top%20Boost.livewdf
