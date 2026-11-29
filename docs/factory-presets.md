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
| [API 312 Preamp VP312 Rev A][preset-89] | Studio | Preamp | VP312 Rev A preamp with an AP2520 model and input and output transformers. | 39.1 | 39.0 | 45.0 | 38.8 | 38.0 | 51.0 |
| [MXR Micro Amp][preset-38] | Pedals | Boost | TL061 boost with the original 50 pF feedback capacitor. | 20.3 | 20.0 | 24.0 | 39.0 | 34.0 | 56.0 |
| [Ibanez TS_808][preset-32] | Pedals | Overdrive | Tube Screamer circuit with JRC4558 op-amps and 1N914 clipping diodes. | 34.6 | 34.5 | 39.0 | 51.4 | 51.0 | 61.0 |
| [DOD 250 Overdrive Preamp Gray][preset-21] | Pedals | Overdrive | Gray-version LM741 overdrive with frequency-dependent gain and shunt diode clipping. | 35.4 | 35.0 | 41.0 | 52.2 | 50.0 | 63.0 |
| [Dan Armstrong Orange Squeezer][preset-22] | Pedals | Compressor | Feedback compressor with a JFET gain cell and germanium envelope detector. | 52.1 | 49.0 | 63.0 | 75.0 | 71.0 | 93.0 |
| [Mosrite Fuzzrite Silicon][preset-43] | Pedals | Fuzz | Two-stage silicon fuzz with a 22 kΩ load on the Depth blend. | 49.7 | 49.0 | 60.0 | 78.5 | 76.0 | 108.0 |
| [Neve 1073 Line Preamp EH10023][preset-91] | Studio | Preamp | Transformer-coupled line path with selectable input attenuation and a discrete BA283AV stage. | 217.0 | 217.0 | 236.0 | 80.5 | 81.0 | 88.0 |
| [Marshall Guv'nor][preset-42] | Pedals | Distortion | First-generation distortion with red LED clipping and a normalled effects loop. | 47.0 | 45.0 | 66.0 | 87.9 | 72.0 | 183.0 |
| [Trident Series 80B Four-Band EQ S800][preset-87] | Studio | EQ | Four-band active RC EQ with two swept mids, shared shelf stages, and low cut. | 110.3 | 109.0 | 131.0 | 88.1 | 87.0 | 97.0 |
| [Dunlop Cry Baby GCB-95][preset-24] | Pedals | Wah | Buffered transistor wah with separate AC treadle feedback and DC bias paths. | 52.3 | 52.0 | 57.0 | 104.2 | 100.0 | 134.0 |
| [Maag EQ4-500 Parallel Circuit Model][preset-78] | Studio | EQ | Parallel RC equalizer with four fixed bells and five selectable Air frequencies. | 64.0 | 64.0 | 68.0 | 106.6 | 106.0 | 115.0 |
| [Pro Co RAT LM308][preset-47] | Pedals | Distortion | LM308 distortion with silicon clipping and an internal 30 pF compensation model. | 66.8 | 67.0 | 77.0 | 109.9 | 111.0 | 125.0 |
| [Klon Centaur][preset-33] | Pedals | Overdrive | S 698 circuit with a fixed clean summing feed and retained bypass-buffer loading. | 75.5 | 74.0 | 82.0 | 112.3 | 112.0 | 125.0 |
| [Colorsound Power Boost 18V][preset-20] | Pedals | Boost | Three-transistor 18 V boost with an active Baxandall tone network. | 71.3 | 70.0 | 83.0 | 118.8 | 108.0 | 166.0 |
| [Marshall Bluesbreaker Mk I][preset-41] | Pedals | Overdrive | Black-box overdrive with a TL072, linked gain stages, and series clipping diodes. | 60.3 | 60.0 | 66.0 | 119.8 | 110.0 | 193.0 |
| [Boss SD-1 Super OverDrive][preset-18] | Pedals | Overdrive | Asymmetric feedback clipping with one silicon junction against two. | 87.5 | 84.0 | 105.0 | 129.4 | 122.0 | 158.0 |
| [Origin Effects Cali76 FET Compressor (Circuit Approximation)][preset-46] | Pedals | Compressor | 1176-inspired JFET compressor approximation with independent attack, release, and dry and compressed levels. | 94.1 | 94.0 | 100.0 | 166.9 | 158.0 | 203.0 |
| [Fuzz Face][preset-30] | Pedals | Fuzz | Two-transistor fuzz modeled with germanium AC128 devices. | 98.6 | 97.0 | 121.0 | 177.6 | 176.0 | 247.0 |
| [MCI JH-400B Mic Preamp 43E241][preset-90] | Studio | Preamp | Microphone input to patch output with live input pad, gain, and representative 1:10 transformer. | 203.5 | 201.0 | 218.0 | 183.2 | 173.0 | 233.0 |
| [Helios Type 69 Musicland EQ][preset-77] | Studio | EQ | Switched LC mids, independent bass cut, and discrete 2128 makeup. | 136.1 | 135.0 | 143.0 | 193.3 | 192.0 | 285.0 |
| [Harrison 32-Series 3232 Channel EQ][preset-76] | Studio | EQ | Four-band proportional-Q EQ with separate sweepable high-pass and low-pass filters. | 159.1 | 161.0 | 179.0 | 221.5 | 223.0 | 240.0 |
| [Trident A-Range 1038 Four-Band EQ ED3001][preset-86] | Studio | EQ | Four stepped-frequency EQ bands with two discrete class-A amplifiers. | 219.4 | 216.0 | 260.0 | 226.3 | 226.0 | 246.0 |
| [Nobels ODR-1 Natural Overdrive][preset-45] | Pedals | Overdrive | Rev 5 overdrive with a Spectrum gyrator and feedback and shunt clipping. | 140.2 | 139.0 | 154.0 | 229.6 | 228.0 | 258.0 |
| [Boss DS-1A Distortion][preset-11] | Pedals | Distortion | 1994 engaged distortion circuit with silicon clipping diodes and op-amp gain. | 198.0 | 176.0 | 322.0 | 242.1 | 242.0 | 288.0 |
| [SSL 4000 E 82E242 Black EQ][preset-83] | Studio | EQ | Black EQ core with four two-op-amp filters and switchable low and high bell bands. | 287.9 | 271.0 | 341.0 | 243.3 | 242.0 | 260.0 |
| [Fender Tweed Champ 5F1 - Input 1][preset-97] | Amps | Amplifier | Fender 5F1 high input, two 12AX7 stages and a cathode-biased 6V6 with transformer feedback. Uses a fixed rectifier supply, a 4 Ω resistive load and an estimated single-ended transformer. | 249.5 | 243.0 | 300.0 | 269.9 | 267.0 | 336.0 |
| [Pultec EQP-1A Program Equalizer][preset-81] | Studio | EQ | Passive EQ with interacting bass boost and attenuation, switched resonators, and push-pull tube makeup. | 312.9 | 315.0 | 353.0 | 283.5 | 277.0 | 367.0 |
| [SPL Transient Designer 9842 DET Model][preset-63] | Studio | Transient shaper | Differential envelope model with independent Attack and Sustain driving a THAT2180 gain cell. | 164.2 | 159.0 | 344.0 | 302.4 | 300.0 | 402.0 |
| [API 560 Graphic EQ Gyrator Model][preset-74] | Studio | EQ | Ten octave-spaced active bandpass cells with a shared boost/cut mixer and transformer output. | 521.7 | 518.0 | 552.0 | 324.2 | 326.0 | 340.0 |
| [Sontec MES-432C-9 Circuit Model][preset-84] | Studio | EQ | Three adjustable bridged feedback resonators, two shelves, and a servo-stabilized output. | 305.6 | 306.5 | 325.0 | 325.7 | 328.0 | 340.0 |
| [Pultec MEQ-5 Mid-Range Equalizer][preset-82] | Studio | EQ | Passive midrange EQ with switched boost and dip bands and tube amplification. | 304.5 | 302.0 | 337.0 | 357.0 | 354.0 | 388.0 |
| [Boss MT-2 Metal Zone][preset-15] | Pedals | Distortion | Engaged distortion circuit with ganged Mid Frequency controls for swept mids. | 271.1 | 268.0 | 320.0 | 403.9 | 403.0 | 450.0 |
| [ENGL E530 - Lead Hi Gain][preset-93] | Amps | Amplifier | Four ECC83 triodes in Lead Hi Gain mode, with its four-band tone network and instrument send divider. Contour off. Fixed supply rails. The output is the line out after the return buffer, with the TBA820M headphone amplifier and its 4 Ω load hanging on the buffer. The log pots (1MA Lead Gain, Bass and Post Treble, 50KA Lead Volume) use a two-segment audio track at 15% at half rotation: the drawing prints A without a maker (grade B), the 15% is the common A-code convention (grade C, alternative 10%); positions are re-mapped to the same resistances as before. | 284.3 | 264.0 | 307.0 | 413.3 | 404.0 | 769.0 |
| [Boss TR-2 Tremolo][preset-19] | Pedals | Tremolo | VCA tremolo with an analog oscillator and separate Rate, Wave, and Depth. | 256.1 | 247.0 | 330.0 | 413.6 | 411.0 | 516.0 |
| [EHX Electric Mistress 9V][preset-27] | Pedals | Flanger | SAD1024 flanger model with shaped feedback and a Filter Matrix switch. | 286.7 | 286.0 | 303.0 | 413.9 | 416.0 | 435.0 |
| [Roland JC-120][preset-108] | Amps | Amplifier | 1979 Jazz Chorus Channel 1 high input and four 2SK117-GR JFETs, with passive three-band EQ and switchable Bright. The AP113 output stage uses a reduced class-AB model with the discrete circuit’s voltage and current feedback, output choke and 8 Ω load. | 335.0 | 322.0 | 431.0 | 429.1 | 422.0 | 517.0 |
| [Thermionic-Culture-Vulture][preset-72] | Studio | Tube saturator | Valve distortion reconstruction with selectable 6AS6 triode, pentode, and approximate P2 modes. | 284.1 | 282.0 | 315.0 | 439.4 | 417.0 | 594.0 |
| [MXR Dyna Comp CA3080][preset-35] | Pedals | Compressor | CA3080 compressor with a discrete full-wave detector and OTA Balance trim. | 292.6 | 267.0 | 478.0 | 439.5 | 434.0 | 543.0 |
| [Aphex Aural Exciter Type B][preset-70] | Studio | Exciter | Tunable high-pass filter feeds a limiter detector and an OTA harmonic generator. | 315.3 | 311.0 | 422.0 | 447.9 | 442.0 | 566.0 |
| [API-2500][preset-53] | Studio | Compressor | Blackmer VCA compressor reconstruction with switchable feedforward or feedback detection and Thrust filtering. | 191.8 | 190.0 | 238.0 | 454.1 | 478.0 | 538.0 |
| [Boss HM-2 Heavy Metal][preset-14] | Pedals | Distortion | Germanium and silicon clipping with three active gyrators under two Color Mix controls. | 310.7 | 307.0 | 365.0 | 457.9 | 459.0 | 516.0 |
| [Pye-4060][preset-62] | Studio | Compressor | Baseband reconstruction of the transistor-chopper compressor with transformer equivalents and feedback timing. | 295.6 | 295.0 | 356.0 | 468.1 | 452.0 | 595.0 |
| [Neve 1081 Gold Label Equalizer][preset-80] | Studio | EQ | Four Gold Label EQ stages with switched presence coils and shelf/peak selectors. | 440.8 | 417.0 | 485.0 | 477.3 | 474.0 | 560.0 |
| [dbx-160-VU][preset-69] | Studio | Compressor | Hard-knee compression modeled with the dbx 200 VCA and 209 RMS detector. | 325.2 | 324.0 | 346.0 | 481.1 | 482.0 | 496.0 |
| [SSL-4000-G-Bus-Compressor][preset-64] | Studio | Compressor | Single bus-compressor lane with Blackmer VCA equivalents, full-wave detection, and Auto Release. | 320.4 | 320.0 | 390.0 | 483.8 | 472.0 | 623.0 |
| [API 550A Proportional-Q Circuit Model][preset-73] | Studio | EQ | Early 15-frequency proportional-Q approximation with Twin-T filters and transformer output. | 448.7 | 434.0 | 515.0 | 483.9 | 479.0 | 508.0 |
| [BBE 482i Sonic Maximizer Channel B][preset-71] | Studio | Enhancer | Channel B with a pseudo state-variable filter and a level-dependent high-band stage. | 344.3 | 341.0 | 367.0 | 484.3 | 484.0 | 513.0 |
| [EMI-RS124][preset-56] | Studio | Compressor | 6BC8 variable-mu compressor with continuous Recovery and a timing Hold switch. | 279.7 | 279.0 | 558.0 | 500.8 | 510.0 | 534.0 |
| [UREI 545 Parametric Equalizer][preset-88] | Studio | EQ | Four state-variable bands with variable end cuts and a transformer line output. | 665.7 | 655.0 | 736.0 | 517.5 | 505.0 | 574.0 |
| [Altec-436C][preset-54] | Studio | Compressor | Push-pull 6BC8 variable-mu gain stage with a 6CG7 line output. | 284.2 | 280.0 | 379.0 | 519.9 | 516.0 | 550.0 |
| [Drawmer-DS201][preset-55] | Studio | Noise gate | JFET gate with analog key filters, independent timing, and a Duck mode. | 346.0 | 339.0 | 407.0 | 523.8 | 528.0 | 546.0 |
| [dbx 902 De-Esser][preset-68] | Studio | De-esser | Dual RMS detectors and a Blackmer VCA with broadband or high-band-only reduction. | 343.8 | 341.0 | 403.0 | 529.6 | 526.0 | 606.0 |
| [EHX Small Clone MN3007][preset-28] | Pedals | Chorus | EH-460D chorus with MN3007 delay, switched depth, and the original wet mix. | 361.8 | 355.0 | 416.0 | 529.8 | 524.0 | 625.0 |
| [Manley-Variable-Mu][preset-60] | Studio | Compressor | Transformer-coupled reconstruction with paired 5670 gain stages and 5687 output tubes. | 293.3 | 289.0 | 353.0 | 534.5 | 531.0 | 661.0 |
| [Boss BF-2 Flanger][preset-7] | Pedals | Flanger | MN3207 flanger with diode limiting, adjustable delay bias, and post-filter resonance. | 371.2 | 367.0 | 455.0 | 539.3 | 434.5 | 1,164.0 |
| [Fender Tweed Deluxe 5E3 - Instrument][preset-98] | Amps | Amplifier | Fender 5E3 Instrument channel, interactive volumes and tone, 12AX7 cathodyne and cathode-biased 6V6 pair. Fixed supply at Fender ’57 service voltages and estimated 8.5 kΩ:8 Ω transformer. Power Amp off uses the calibrated preamp tap. | 539.5 | 519.0 | 729.0 | 542.6 | 522.0 | 725.0 |
| [Roger Mayer Octavia Transistor][preset-48] | Pedals | Fuzz | Transistor octave fuzz with Darlington stages and opposite half-cycle silicon rectifiers. | 155.8 | 141.0 | 214.0 | 543.8 | 547.5 | 667.0 |
| [Empirical Labs FATSO EL7][preset-57] | Studio | Compressor | Single-channel reconstruction with feedback compression, soft clipping, Warmth, and a switchable transformer model. | 299.0 | 296.0 | 359.0 | 557.9 | 550.0 | 684.0 |
| [Boss CE-2 Chorus][preset-8] | Pedals | Chorus | MN3007 chorus with pre-emphasis, reconstruction filtering, and a TL022 modulation oscillator. | 509.3 | 524.0 | 664.0 | 582.4 | 577.0 | 689.0 |
| [Vox AC15 No. 3 - EF86 Normal][preset-110] | Amps | Amplifier | Jennings OA/031 EF86 Normal channel, ECC83 long-tail phase splitter, Cut control and cathode-biased EL84 output stage. Fixed rectified supply, estimated transformer parasitics and resistive speaker load. Power Amp off uses the calibrated preamp. | 534.1 | 506.0 | 739.0 | 584.8 | 565.0 | 796.0 |
| [GML 8200 Series II Circuit Model][preset-75] | Studio | EQ | Five parallel tracking-notch EQ branches with continuously variable Q. | 461.2 | 457.0 | 562.0 | 590.8 | 596.0 | 622.0 |
| [Sola Sound Tone Bender Professional Mk II][preset-50] | Pedals | Fuzz | Early positive-ground fuzz with three germanium transistor stages. | 285.3 | 287.5 | 420.0 | 593.7 | 657.0 | 838.0 |
| [EHX Big Muff Pi Ram's Head Violet][preset-25] | Pedals | Fuzz | 1973 Violet fuzz with two diode-feedback clipping stages and an asymmetric tone network. | 261.9 | 227.0 | 419.0 | 594.8 | 578.5 | 841.0 |
| [Diamond CPR-1 (Quartz Reference)][preset-23] | Pedals | Compressor | Quartz optical compressor with a VTL5C3 model and the original 900 Hz setting. | 425.5 | 406.0 | 629.0 | 605.4 | 577.0 | 830.0 |
| [Orange Rockerverb 50w - Clean Channel][preset-4] | Amps | Amplifier | Rockerverb 50 Mk I channel preamp, dry feed, ORA-CD204 ECC83 phase-splitter and ORA-CD206 fixed-biased 6V6 pairs. High damping feedback, fixed supplies and estimated 4 kΩ:8 Ω transformer. Power Amp off uses the calibrated preamp. | 582.6 | 575.0 | 661.0 | 610.6 | 595.0 | 768.0 |
| [Maestro FZ-1 Fuzz-Tone 1962][preset-40] | Pedals | Fuzz | Positive-ground 3 V fuzz with three 2N270 germanium transistor models. | 218.7 | 210.0 | 328.0 | 635.5 | 668.0 | 943.0 |
| [Neve-33609J][preset-61] | Studio | Compressor | Diode-bridge dynamics with separate feedback paths for the compressor and limiter. | 329.5 | 319.0 | 416.0 | 645.5 | 611.0 | 845.0 |
| [Ampeg B-15N Portaflex][preset-92] | Amps | Amplifier | Rev C Portaflex Channel One Normal jack through the 6SL7 stages and passive Bass/Treble network to the Ext. Amp node. The Rev C 6SL7 paraphase inverter drives a fixed-bias 6L6GC pair. The internal 8 Ω speaker is reflected to the feedback winding by its turns ratio. | 581.8 | 575.0 | 717.0 | 660.1 | 612.0 | 972.0 |
| [MXR M108S Ten Band EQ (Rev E Reference)][preset-36] | Pedals | EQ | Ten-band EQ with M108S-style dual outputs and a Rev E audio circuit. | 422.8 | 416.0 | 471.0 | 669.3 | 672.0 | 716.0 |
| [ADR-Compex-F760X-RS][preset-52] | Studio | Compressor | JFET gain control shared by separate compressor, peak limiter, and expander/gate circuits. | 315.4 | 302.0 | 424.0 | 727.6 | 725.0 | 925.0 |
| [Boss GE-7 Equalizer][preset-13] | Pedals | EQ | Seven-band graphic EQ with six gyrator bands, a high shelf, and Level. | 435.7 | 422.0 | 493.0 | 735.2 | 727.0 | 883.0 |
| [Marshall Valvestate 8100 - Boost Channel][preset-2] | Amps | Amplifier | Marshall Valvestate 8100 (model 8080/8100 preamp, Iss.1), overdrive channel. Input buffer, op-amp gain stage with GAIN pot, diode clipper, ECC83 on the low HT rail, Marshall-style tone stack, volume and output op-amp (contour left out). Knobs are set as a starting point for a tight, mid-forward Chuck Schuldiner death-metal voicing. Parts values are partly read from a low-resolution scan and partly estimated. The reduced PC0689P class-AB stage retains the speaker current and voltage feedback network. | 720.3 | 684.0 | 970.0 | 780.0 | 699.0 | 1,063.0 |
| [EHX Deluxe Memory Man][preset-26] | Pedals | Analog delay | Dual-MN3005 echo with NE570 companding and selectable chorus or vibrato. | 478.8 | 480.0 | 527.0 | 780.0 | 754.0 | 1,025.0 |
| [MXR Phase 90 Script][preset-39] | Pedals | Phaser | Script-era phaser with four matched 2N5952 all-pass stages and an LM741 oscillator. | 502.4 | 475.0 | 621.0 | 786.7 | 778.0 | 1,001.0 |
| [Fender Princeton Reverb AA1164][preset-96] | Amps | Amplifier | Black-panel Princeton Reverb dry high-input path through its two-band stack and the third recovery triode. The AA1164 12AX7 cathodyne and fixed-bias 6V6 pair drive an 8 Ω Jensen C10R; the 2.7 kΩ return feeds the preamp cathode network. | 573.3 | 549.0 | 830.0 | 807.2 | 773.0 | 1,201.0 |
| [Boss PQ-4 Parametric EQ][preset-17] | Pedals | EQ | Parametric EQ with linked tuning pairs for the High and Middle bands. | 507.3 | 505.0 | 542.0 | 811.3 | 805.0 | 928.0 |
| [Orange OR120 Graphic MkII][preset-106] | Amps | Amplifier | January 1974 Graphic MkII preamp, feedback driver and cathodyne, and fixed-biased matched EL34 pairs. Boost affects the driver feedback and cathode bypass. Estimated transformer and 15 Ω resistive load. Power Amp off keeps the original calibrated preamp. | 632.1 | 587.0 | 898.0 | 813.9 | 798.0 | 1,163.0 |
| [ZVEX Fuzz Factory][preset-51] | Pedals | Fuzz | Five-control fuzz with an input transistor and two germanium AC128 stages. | 162.0 | 151.5 | 236.0 | 841.2 | 757.5 | 2,539.0 |
| [Gates-Sta-Level-M5167][preset-59] | Studio | Compressor | 6386 broadcast leveler with a 6V6 output and Single or Double timing. | 420.7 | 409.0 | 539.0 | 924.9 | 941.0 | 1,152.0 |
| [Teletronix-LA-2A][preset-65] | Studio | Compressor | Valve-driven T4 optical compression with fast and program-dependent release. | 500.4 | 494.0 | 598.0 | 940.6 | 933.0 | 1,116.0 |
| [ISP Decimator II G String (Noise Terminator Reference)][preset-31] | Pedals | Noise suppressor | Noise Terminator reference with THAT2180 gain control and an internally patched Send and Return. | 673.6 | 638.0 | 841.0 | 950.3 | 910.0 | 1,155.0 |
| [Boss DS-2 Turbo Distortion][preset-12] | Pedals | Distortion | Turbo I/II switches pre-emphasis, feedback bypass, and an output notch together. | 784.5 | 710.0 | 1,057.0 | 978.5 | 909.0 | 1,311.0 |
| [Boss NS-2 Noise Suppressor][preset-16] | Pedals | Noise suppressor | Noise suppressor with return emphasis, peak detection, and analog threshold and decay. | 437.6 | 396.0 | 733.0 | 1,068.5 | 824.0 | 2,326.0 |
| [Musitronics Mu-Tron III][preset-44] | Pedals | Envelope filter | Envelope filter with paired photoresistors and low-pass, band-pass, or high-pass operation. | 654.0 | 634.0 | 912.0 | 1,069.2 | 1,144.0 | 1,272.0 |
| [Boss BD-2 Blues Driver][preset-6] | Pedals | Overdrive | Two JFET differential gain stages with ganged Gain and silicon diode clipping. | 600.4 | 577.0 | 870.0 | 1,106.3 | 1,052.0 | 1,450.0 |
| [Fender Bassman 5F6-A][preset-94] | Amps | Amplifier | Tweed Bassman Normal high jack, 12AY7 input and cathode-follower three-band preamp. The 12AX7 long-tailed pair, Presence loop, fixed-bias 5881 pair and 2 Ω output follow the Fender 5F6-A drawing, using the 6L6GC model for the 5881s. | 985.2 | 953.0 | 1,188.0 | 1,119.6 | 1,036.0 | 1,729.0 |
| [MXR M234 Analog Chorus][preset-37] | Pedals | Chorus | Rev C approximation with 3207-family delay, wet/dry routing, and adjustable filters. | 740.8 | 739.0 | 877.0 | 1,162.2 | 1,138.0 | 1,394.0 |
| [Fairchild-660][preset-58] | Studio | Compressor | 6386 variable-mu limiter with tube feedback stages and a switchable release tail. | 581.6 | 558.5 | 818.0 | 1,174.6 | 1,167.0 | 1,286.0 |
| [Boss CS-3 Compression Sustainer (August 1986)][preset-9] | Pedals | Compressor | August 1986 compressor circuit with a differential VCA and analog detector. | 784.4 | 807.0 | 1,127.0 | 1,202.5 | 1,220.0 | 1,552.0 |
| [Vox AC30 - Top Boost][preset-111] | Amps | Amplifier | Jennings OS/065 and OS/010 Brilliant Top Boost, ECC83 long-tail phase splitter, Cut control and cathode-biased EL84 output stage. Fixed rectified supply, estimated transformer parasitics and resistive speaker load. Power Amp off uses the calibrated preamp. | 1,041.7 | 977.5 | 1,525.0 | 1,284.6 | 1,155.0 | 2,211.0 |
| [Manley Massive Passive Standard Circuit Model][preset-79] | Studio | EQ | Four parallel passive LC bands with selectable frequencies and tube makeup stages. | 991.8 | 971.5 | 1,188.0 | 1,367.7 | 1,336.0 | 1,616.0 |
| [Marshall 1959 Super Lead - Jumped][preset-102] | Amps | Amplifier | Marshall 1959 Super Lead from the July 1970 Unicord drawing. Split-cathode V1, 500 pF bright mix, bypassed V2a, 47 kΩ feedback from the 16 Ω tap with the 5 kΩ Presence, four EL34s on fixed rails and bias. JCM800 era switches to the 1981 Lead Series values and its 100 kΩ feedback from the 4 Ω tap of the same secondary with the 22 kΩ Presence. | 1,328.7 | 1,255.0 | 1,943.0 | 1,390.0 | 1,334.0 | 2,015.0 |
| [MXR Carbon Copy Analog Delay][preset-34] | Pedals | Analog delay | Four BL3208A delay lines with SA571 companding and switchable modulation. | 943.1 | 950.0 | 1,057.0 | 1,415.2 | 1,411.0 | 1,582.0 |
| [Orange Rockerverb 50w - Dirty Channel][preset-5] | Amps | Amplifier | Rockerverb 50 Mk I channel preamp, dry feed, ORA-CD204 ECC83 phase-splitter and ORA-CD206 fixed-biased 6V6 pairs. High damping feedback, fixed supplies and estimated 4 kΩ:8 Ω transformer. Power Amp off uses the calibrated preamp. | 939.4 | 851.0 | 1,316.0 | 1,459.0 | 1,463.0 | 1,888.0 |
| [Fender Deluxe Reverb AB763][preset-95] | Amps | Amplifier | Black-panel Deluxe Reverb dry Vibrato channel, high input, 47 pF volume bright cap and reverb mixer recovery triode. The dry Vibrato path feeds the AB763 12AT7 phase inverter, fixed-bias 6V6 pair and an 8 Ω Jensen C12N. | 1,304.6 | 1,295.0 | 1,668.0 | 1,668.7 | 1,651.0 | 2,294.0 |
| [Fender Twin Reverb AB763][preset-99] | Amps | Amplifier | Black-panel Twin Reverb Normal high input with the 120 pF Bright switch engaged and its three-band tone stack. The AB763 12AT7 phase inverter drives four fixed-bias 6L6GCs into the 4 Ω speaker output with global feedback. | 1,284.2 | 1,259.0 | 1,514.0 | 1,714.3 | 1,658.0 | 2,533.0 |
| [Soundcraft Series 600 Mono Input][preset-85] | Studio | EQ | Mono line channel with transistor preamp, low cut, swept mids, and a fader amplifier. | 772.2 | 770.0 | 811.0 | 1,768.8 | 1,605.5 | 3,775.0 |
| [Hiwatt DR103][preset-100] | Amps | Amplifier | Four-input DR103 Normal high path with the plate-driven three-band stack, master volume and V3A stage. The Audio Brothers 1975-circuit reissue uses the ECC81 phase inverter, matched EL34 quartet, 16 Ω output and original feedback and Presence network. | 1,603.2 | 1,577.0 | 1,947.0 | 1,836.0 | 1,737.5 | 2,756.0 |
| [Boss DM-2 Analog Delay][preset-10] | Pedals | Analog delay | First-edition MN3005 delay with NE570 compression and expansion. | 788.5 | 800.0 | 864.0 | 2,038.0 | 2,128.0 | 2,411.0 |
| [UREI-1176LN-Rev-D][preset-66] | Studio | Compressor | Rev D FET compressor with dual-phase feedback detection and a transformer-loaded class-A output. | 293.0 | 294.0 | 343.0 | 2,075.6 | 2,073.0 | 2,305.0 |
| [Shin-ei Univox Uni-Vibe 915][preset-49] | Pedals | Phaser | Four staggered phase stages driven by a modeled lamp and photocell response. | 888.3 | 866.5 | 1,486.0 | 2,108.0 | 2,111.0 | 2,489.0 |
| [Marshall JCM800 2203 - High Input][preset-104] | Amps | Amplifier | Marshall 1981 Lead Series phase-splitter and 100 W EL34 power circuit. Matched EL34 pairs, fixed rails and bias, 4 Ω output into a closed 4x12 of G12T-75s, with Presence feedback. Power Amp off keeps the original calibrated preamp. | 1,033.9 | 980.0 | 1,379.0 | 2,132.7 | 2,142.0 | 2,947.0 |
| [Marshall 2555 Silver Jubilee - Lead][preset-103] | Amps | Amplifier | Silver Jubilee Lead path with asymmetric LED and silicon clipping, lead master, normalled effects loop and the ganged bass tone network. Includes the high-power pentode position of the 2555 STD output stage, four EL34s and Presence. The 4 Ω load and output transformer use estimated winding parameters. | 1,872.6 | 1,776.0 | 2,524.0 | 2,209.0 | 2,064.0 | 3,484.0 |
| [EHX Small Stone Issue J][preset-29] | Pedals | Phaser | Four-stage OTA phaser with linked Color feedback and sweep range. | 1,549.8 | 1,524.0 | 1,665.0 | 2,238.5 | 2,224.0 | 2,356.0 |
| [UREI-LA-3A][preset-67] | Studio | Compressor | T4B optical compression with transistor gain and a separate transformer-coupled optical driver. | 408.6 | 400.0 | 486.0 | 2,540.6 | 1,690.5 | 7,235.0 |
| [Mesa Boogie Dual Rectifier][preset-3] | Amps | Amplifier | Two-channel RP-1F in Orange/Vintage and Red/Modern. 5U4 RECTIFIER selects two hot 5U4GBs or four 1N4007 diodes. Models the domestic Bold transformer secondary and 6L6 fixed-bias path. | 1,987.4 | 1,887.0 | 3,031.0 | 2,907.9 | 2,941.0 | 3,863.0 |
| [EVH 5150 III 100S Stealth - Channel 3][preset-1] | Amps | Amplifier | Channel 3 and the 100S four-6L6GC output stage, with Presence and Resonance. The 8 Ω load and output transformer use estimated winding parameters. Channels 1 and 2, the loop send and the loop return are not in the signal path; each of their seven triodes is drawn as a resistor carrying its idle current from the service diagram. | 2,227.9 | 2,216.5 | 2,590.0 | 3,368.8 | 3,472.5 | 4,575.0 |
| [Peavey 5150 - Lead][preset-107] | Amps | Amplifier | Original 5150 high-input Lead path with the 39k cold clipper, parallel V5 feed, passive EQ and Post control. Includes the original 5150 post-loop recovery, four-6L6GC power stage, Presence and Resonance controls. The 8 Ω load and output transformer use estimated winding parameters. | 1,719.6 | 1,625.0 | 2,242.0 | 3,831.6 | 3,836.0 | 5,529.0 |
| [Mesa Boogie Mark IIC+ - Lead][preset-105] | Amps | Amplifier | Vintage Mark IIC+ Lead mode with the early tone stack, cascaded lead stages, and parallel dry path. Bright, Deep and graphic EQ bypassed, effects loop normalled and reverb dry. Uses the 100 W non-Simul-Class four-6L6GC output section, including the vintage feedback and Presence network. The 8 Ω load and output transformer use estimated winding parameters. | 1,860.2 | 1,660.0 | 3,036.0 | 3,833.8 | 3,801.0 | 5,836.0 |
| [Soldano SLO-100 - Overdrive][preset-109] | Amps | Amplifier | Classic overdrive channel with the parallel clean branch, cold clipper, effects buffer and recovery, and cathode-follower tone stack. Normal Gain starts at minimum, with its switch in Clean and Bright off. Adds the original SLO-100 four-6L6GC output stage and Presence from its 4 Ω feedback tap. Output transformer winding parameters are estimated. | 1,883.5 | 1,742.0 | 2,749.0 | 4,726.4 | 4,773.5 | 6,649.0 |
| [Laney GH100L - Drive][preset-101] | Amps | Amplifier | High input with Drive engaged, both gain controls, cold clipper and three-band EQ. Fixed supply rails and bypassed effects loop. Includes the Laney GH100L 2188 four-EL34 output stage, Presence and Resonance circuits at the 4 Ω feedback tap. Transformer winding parameters are estimated. | 1,803.9 | 1,721.0 | 2,539.0 | 4,881.0 | 5,141.0 | 8,353.0 |

## Maxed p99 CPU time

| Preset | Factory p99 µs | Maxed p99 µs |
| --- | ---: | ---: |
| [API 312 Preamp VP312 Rev A][preset-89] | 45.0 | 51.0 |
| [MXR Micro Amp][preset-38] | 24.0 | 56.0 |
| [Ibanez TS_808][preset-32] | 39.0 | 61.0 |
| [DOD 250 Overdrive Preamp Gray][preset-21] | 41.0 | 63.0 |
| [Neve 1073 Line Preamp EH10023][preset-91] | 236.0 | 88.0 |
| [Dan Armstrong Orange Squeezer][preset-22] | 63.0 | 93.0 |
| [Trident Series 80B Four-Band EQ S800][preset-87] | 131.0 | 97.0 |
| [Mosrite Fuzzrite Silicon][preset-43] | 60.0 | 108.0 |
| [Maag EQ4-500 Parallel Circuit Model][preset-78] | 68.0 | 115.0 |
| [Klon Centaur][preset-33] | 82.0 | 125.0 |
| [Pro Co RAT LM308][preset-47] | 77.0 | 125.0 |
| [Dunlop Cry Baby GCB-95][preset-24] | 57.0 | 134.0 |
| [Boss SD-1 Super OverDrive][preset-18] | 105.0 | 158.0 |
| [Colorsound Power Boost 18V][preset-20] | 83.0 | 166.0 |
| [Marshall Guv'nor][preset-42] | 66.0 | 183.0 |
| [Marshall Bluesbreaker Mk I][preset-41] | 66.0 | 193.0 |
| [Origin Effects Cali76 FET Compressor (Circuit Approximation)][preset-46] | 100.0 | 203.0 |
| [MCI JH-400B Mic Preamp 43E241][preset-90] | 218.0 | 233.0 |
| [Harrison 32-Series 3232 Channel EQ][preset-76] | 179.0 | 240.0 |
| [Trident A-Range 1038 Four-Band EQ ED3001][preset-86] | 260.0 | 246.0 |
| [Fuzz Face][preset-30] | 121.0 | 247.0 |
| [Nobels ODR-1 Natural Overdrive][preset-45] | 154.0 | 258.0 |
| [SSL 4000 E 82E242 Black EQ][preset-83] | 341.0 | 260.0 |
| [Helios Type 69 Musicland EQ][preset-77] | 143.0 | 285.0 |
| [Boss DS-1A Distortion][preset-11] | 322.0 | 288.0 |
| [Fender Tweed Champ 5F1 - Input 1][preset-97] | 300.0 | 336.0 |
| [API 560 Graphic EQ Gyrator Model][preset-74] | 552.0 | 340.0 |
| [Sontec MES-432C-9 Circuit Model][preset-84] | 325.0 | 340.0 |
| [Pultec EQP-1A Program Equalizer][preset-81] | 353.0 | 367.0 |
| [Pultec MEQ-5 Mid-Range Equalizer][preset-82] | 337.0 | 388.0 |
| [SPL Transient Designer 9842 DET Model][preset-63] | 344.0 | 402.0 |
| [EHX Electric Mistress 9V][preset-27] | 303.0 | 435.0 |
| [Boss MT-2 Metal Zone][preset-15] | 320.0 | 450.0 |
| [dbx-160-VU][preset-69] | 346.0 | 496.0 |
| [API 550A Proportional-Q Circuit Model][preset-73] | 515.0 | 508.0 |
| [BBE 482i Sonic Maximizer Channel B][preset-71] | 367.0 | 513.0 |
| [Boss HM-2 Heavy Metal][preset-14] | 365.0 | 516.0 |
| [Boss TR-2 Tremolo][preset-19] | 330.0 | 516.0 |
| [Roland JC-120][preset-108] | 431.0 | 517.0 |
| [EMI-RS124][preset-56] | 558.0 | 534.0 |
| [API-2500][preset-53] | 238.0 | 538.0 |
| [MXR Dyna Comp CA3080][preset-35] | 478.0 | 543.0 |
| [Drawmer-DS201][preset-55] | 407.0 | 546.0 |
| [Altec-436C][preset-54] | 379.0 | 550.0 |
| [Neve 1081 Gold Label Equalizer][preset-80] | 485.0 | 560.0 |
| [Aphex Aural Exciter Type B][preset-70] | 422.0 | 566.0 |
| [UREI 545 Parametric Equalizer][preset-88] | 736.0 | 574.0 |
| [Thermionic-Culture-Vulture][preset-72] | 315.0 | 594.0 |
| [Pye-4060][preset-62] | 356.0 | 595.0 |
| [dbx 902 De-Esser][preset-68] | 403.0 | 606.0 |
| [GML 8200 Series II Circuit Model][preset-75] | 562.0 | 622.0 |
| [SSL-4000-G-Bus-Compressor][preset-64] | 390.0 | 623.0 |
| [EHX Small Clone MN3007][preset-28] | 416.0 | 625.0 |
| [Manley-Variable-Mu][preset-60] | 353.0 | 661.0 |
| [Roger Mayer Octavia Transistor][preset-48] | 214.0 | 667.0 |
| [Empirical Labs FATSO EL7][preset-57] | 359.0 | 684.0 |
| [Boss CE-2 Chorus][preset-8] | 664.0 | 689.0 |
| [MXR M108S Ten Band EQ (Rev E Reference)][preset-36] | 471.0 | 716.0 |
| [Fender Tweed Deluxe 5E3 - Instrument][preset-98] | 729.0 | 725.0 |
| [Orange Rockerverb 50w - Clean Channel][preset-4] | 661.0 | 768.0 |
| [ENGL E530 - Lead Hi Gain][preset-93] | 307.0 | 769.0 |
| [Vox AC15 No. 3 - EF86 Normal][preset-110] | 739.0 | 796.0 |
| [Diamond CPR-1 (Quartz Reference)][preset-23] | 629.0 | 830.0 |
| [Sola Sound Tone Bender Professional Mk II][preset-50] | 420.0 | 838.0 |
| [EHX Big Muff Pi Ram's Head Violet][preset-25] | 419.0 | 841.0 |
| [Neve-33609J][preset-61] | 416.0 | 845.0 |
| [Boss GE-7 Equalizer][preset-13] | 493.0 | 883.0 |
| [ADR-Compex-F760X-RS][preset-52] | 424.0 | 925.0 |
| [Boss PQ-4 Parametric EQ][preset-17] | 542.0 | 928.0 |
| [Maestro FZ-1 Fuzz-Tone 1962][preset-40] | 328.0 | 943.0 |
| [Ampeg B-15N Portaflex][preset-92] | 717.0 | 972.0 |
| [MXR Phase 90 Script][preset-39] | 621.0 | 1,001.0 |
| [EHX Deluxe Memory Man][preset-26] | 527.0 | 1,025.0 |
| [Marshall Valvestate 8100 - Boost Channel][preset-2] | 970.0 | 1,063.0 |
| [Teletronix-LA-2A][preset-65] | 598.0 | 1,116.0 |
| [Gates-Sta-Level-M5167][preset-59] | 539.0 | 1,152.0 |
| [ISP Decimator II G String (Noise Terminator Reference)][preset-31] | 841.0 | 1,155.0 |
| [Orange OR120 Graphic MkII][preset-106] | 898.0 | 1,163.0 |
| [Boss BF-2 Flanger][preset-7] | 455.0 | 1,164.0 |
| [Fender Princeton Reverb AA1164][preset-96] | 830.0 | 1,201.0 |
| [Musitronics Mu-Tron III][preset-44] | 912.0 | 1,272.0 |
| [Fairchild-660][preset-58] | 818.0 | 1,286.0 |
| [Boss DS-2 Turbo Distortion][preset-12] | 1,057.0 | 1,311.0 |
| [MXR M234 Analog Chorus][preset-37] | 877.0 | 1,394.0 |
| [Boss BD-2 Blues Driver][preset-6] | 870.0 | 1,450.0 |
| [Boss CS-3 Compression Sustainer (August 1986)][preset-9] | 1,127.0 | 1,552.0 |
| [MXR Carbon Copy Analog Delay][preset-34] | 1,057.0 | 1,582.0 |
| [Manley Massive Passive Standard Circuit Model][preset-79] | 1,188.0 | 1,616.0 |
| [Fender Bassman 5F6-A][preset-94] | 1,188.0 | 1,729.0 |
| [Orange Rockerverb 50w - Dirty Channel][preset-5] | 1,316.0 | 1,888.0 |
| [Marshall 1959 Super Lead - Jumped][preset-102] | 1,943.0 | 2,015.0 |
| [Vox AC30 - Top Boost][preset-111] | 1,525.0 | 2,211.0 |
| [Fender Deluxe Reverb AB763][preset-95] | 1,668.0 | 2,294.0 |
| [UREI-1176LN-Rev-D][preset-66] | 343.0 | 2,305.0 |
| [Boss NS-2 Noise Suppressor][preset-16] | 733.0 | 2,326.0 |
| [EHX Small Stone Issue J][preset-29] | 1,665.0 | 2,356.0 |
| [Boss DM-2 Analog Delay][preset-10] | 864.0 | 2,411.0 |
| [Shin-ei Univox Uni-Vibe 915][preset-49] | 1,486.0 | 2,489.0 |
| [Fender Twin Reverb AB763][preset-99] | 1,514.0 | 2,533.0 |
| [ZVEX Fuzz Factory][preset-51] | 236.0 | 2,539.0 |
| [Hiwatt DR103][preset-100] | 1,947.0 | 2,756.0 |
| [Marshall JCM800 2203 - High Input][preset-104] | 1,379.0 | 2,947.0 |
| [Marshall 2555 Silver Jubilee - Lead][preset-103] | 2,524.0 | 3,484.0 |
| [Soundcraft Series 600 Mono Input][preset-85] | 811.0 | 3,775.0 |
| [Mesa Boogie Dual Rectifier][preset-3] | 3,031.0 | 3,863.0 |
| [EVH 5150 III 100S Stealth - Channel 3][preset-1] | 2,590.0 | 4,575.0 |
| [Peavey 5150 - Lead][preset-107] | 2,242.0 | 5,529.0 |
| [Mesa Boogie Mark IIC+ - Lead][preset-105] | 3,036.0 | 5,836.0 |
| [Soldano SLO-100 - Overdrive][preset-109] | 2,749.0 | 6,649.0 |
| [UREI-LA-3A][preset-67] | 486.0 | 7,235.0 |
| [Laney GH100L - Drive][preset-101] | 2,539.0 | 8,353.0 |

## Benchmark method

Release build at [`b7e3572`](https://github.com/Yahiake/LiveWDF/commit/b7e3572), measured 29 November 2026 on Linux with an Intel Core Ultra 7 155H. The renderer was built with the normal CMake Release configuration (GCC 15.2, `-O3 -DNDEBUG`) and pinned at normal priority to logical CPU 9 with its performance-core sibling, CPU 8, idle. [The circuit renderer](https://github.com/Yahiake/LiveWDF/blob/b7e3572/tests/regression/render_circuit.cpp) used real-time Preview as the plugin runs it in one-core mode, mono, 1×, 48 kHz, and 128-sample blocks. Amp rows measure full amplifiers including power stage and output transformer where present.

Every preset was measured at factory controls and maxed controls. Maxed amps put volume, gain, drive, master, treble, high, and presence controls at maximum. Pedal and studio maxed controls follow the documented general-set cranked policy for level, drive, boost, dynamics, and modulation controls. Maxed is the worst case a player can dial in, not an extra input boost.

Three takes used the Guitar-TECHS Sire T7 DI excerpt starting at 6 seconds at its recorded level, with no +12 dB trim. Each take used 1,024 silent warm-up samples and discarded the first 32 audio blocks. Mean, median, and p99 pool the next 512 blocks from each take. [Recording and license](../tests/fixtures/guitar-techs-di/README.md)

Across three complete catalog runs per setting, the worst p99 repeat range was 255.0% at factory controls and 313.2% maxed. The published value for each statistic is the median of those three runs. Mean is the arithmetic average. Median is the middle block CPU time. p99 is the nearest-rank 99th percentile. The block budget at these settings is 2.67 ms. These figures measure renderer CPU time.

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
