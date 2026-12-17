# LiveWDF — Third-Party Notices

LiveWDF is licensed under the **GNU Affero General Public License v3** (see `LICENSE`).

The following third-party components are used, ported, or referenced. Each entry notes
its license and how LiveWDF uses it.

| Component | License | Upstream | Use in LiveWDF |
|---|---|---|---|
| wdf_compiler | MIT | https://github.com/Chowdhury-DSP/wdf_compiler | Techniques (SPQR contraction, R-type Weinberg solve, `.wdf`/netlist semantics, codegen structure, eqn (10)/(39) of Werner et al. 2015 diode pair wave-domain start in `wdf_lib_diode_pair.h`) re-implemented in C++ from source study; prebuilt binaries used as test oracles. MIT notice reproduced below. |
| Wright-Omega approximations (Stefano D'Angelo) | MIT | historically upstream: `chowdsp_wdf/math/omega.h`, wdf_compiler `lib/wdf_lib_omega.h` | Closed-form nonlinear diode/tube solves (D'Angelo, Gabrielli, Turchet, DAFx-19). MIT notice reproduced below. |
| Extended Shockley diode model & WDPP reference (Bernardini et al. / ATTILA) | Academic derivation + GPL-3.0 (ATTILA code reference) | https://github.com/polimi-ispl/attila ; A. Bernardini, K. J. Werner, P. Maffezzoni, A. Sarti, "Wave Digital Modeling of the Diode-Based Ring Modulator," 144th AES Conv., 2018; A. Bernardini, P. Maffezzoni, A. Sarti, IEEE/ACM TASLP 2019; A. Bernardini et al., "Wave Digital Newton-Raphson for Circuits with Multiple Nonlinearities," IEEE/ACM TASLP 2021 | Extended Shockley junction law ($R_p$ parallel + $R_s$ series resistor, Eq. (43)/(53) of TASLP 2021 / `extendedSchockleyDiodeScat.m` and `antiExtSchockleyDiodeScat.m` in ATTILA, plus 1N4148/1N914 extended parameters in `attila/Examples/DOD.txt`) and the WDPP Potra-Pták reference (`attila/Functions/getIterFunc.m`). Reimplemented from equations and reference study. |
| Quadric triode stage reference (Stefano D'Angelo et al.) | MIT (Copyright (C) 2023 Stefano D'Angelo) | https://dangelo.audio/assets/code/triode_stage_quadric.m (implementation for Giampiccolo, D'Angelo, Bernardini, Sarti, "A Quadric Surface Model of Vacuum Tubes for Virtual Analog Applications," DAFX23, pp. 296-303) | **Line-for-line port** of the authors' GNU Octave script as `tests/handbuilt/QuadricStage.h`, plus the Sec. 8 / Table 4 topology itself. Test-only: it is the hand-built reference the generic Engine is tested against, and is **not** part of the shipped signal path. The upstream notice is reproduced in that file (as MIT requires) and again below. Distinct from the 2019 Wright-Omega entry above — same author, different work. |
| Cathodyne (mmsaudio) | GNU GPLv3 | https://github.com/mmsaudio/Cathodyne | Quadric triode model; **verbatim data incorporated**: 13 of the 14 entries in `triodeTable` and `parallelTriodeTable` (name / kp / kp2 / kpg coefficients) from `src/dsp/TriodeQuadricWDF.h:19-54`, now `src/devices/QuadricTriode.h` (`kQuadricTriodeTable`, `kQuadricParallelTriodeTable`). The `12AX7` entry instead uses the DAFx-23 paper's Table 3 coefficients (see the Quadric triode stage reference row), so it is not Cathodyne data. GPLv3 code incorporated into this AGPLv3 work is combined under GPLv3 §13 terms; the combined work is distributed under AGPLv3. |
| Celine | GNU AGPLv3 | https://github.com/Celine-audio/Celine | Editor architecture patterns (component registry, union-find net extraction, diagnostics, threading). Same license as LiveWDF. |
| WaveDigitalFilters (jatinchowdhury18) | GNU GPLv3 | https://github.com/jatinchowdhury18/WaveDigitalFilters | WDF example techniques, runtime-tree (WDFPrototyper) design patterns. GPLv3 §13 combination as above. |
| JUCE | AGPLv3 (or commercial) | https://github.com/juce-framework/JUCE | Plugin/standalone shell. AGPLv3 option is used, consistent with LiveWDF's license. |
| PedalKernel op-amp element (`src/devices/OpAmp.h`) | AGPLv3-or-later + Section 7 hardware-revenue/commercial condition | https://github.com/ajmw-subs/pedalkernel | Op-amp VCVS model: the physical model was reimplemented from the public papers and SPICE documentation; only the general VCVS architecture and gain/pole/slew/rail structure common to PedalKernel's element was referenced. Source code was not copied; the comment in OpAmp.h acknowledging the PedalKernel origin is retained as provenance. Legal review of Section 7 implications is pending. |
| Catch2 (v2.13.7) | Boost Software License 1.0 | https://github.com/catchorg/Catch2 | Test framework (vendored single header in `third_party/catch2/`). |
| ngspice | BSD 3-Clause (ngspice) | https://ngspice.sourceforge.io | External accuracy oracle for tests (not linked; invoked as a separate process). |
| MiSTer-Discrete circuit-compiler | GPLv3 | https://github.com/jopdorp/MiSTer-Discrete/tree/692e777112e4a3c05a17578d9cfda1ecbc9b98d6 | Component-equation and parameter references for independently implemented LiveWDF device models. |
| GuitarJam clip 026 | CC0 1.0 | https://huggingface.co/datasets/Julian-br/GuitarJam | Unprocessed guitar DI fixture. |
| Neural Amp Modeler v3 training input, Steven Atkinson | MIT | https://github.com/sdatkinson/neural-amp-modeler | Built in as `plugin/assets/training/nam-v3-training-signal.flac` (lossless FLAC of the v3 WAV): the signal profile fits play. |
| NeuralAmpModelerCore, Steven Atkinson | MIT | https://github.com/sdatkinson/NeuralAmpModelerCore | Plays NAM captures in a slot (submodule `modules/NeuralAmpModelerCore`, with its bundled nlohmann/json, MIT). |
| nam-a2-engine, TONE3000 | MIT | https://github.com/tone-3000/nam-a2-engine | Plays standard A2 captures inside NeuralAmpModelerCore (submodule `modules/nam-a2-engine`). |
| AudioDSPTools, Steven Atkinson | MIT; its resampler from iPlug2 and Cockos WDL is Zlib | https://github.com/sdatkinson/AudioDSPTools | Resamples a capture whose rate differs from the host's (submodule `modules/AudioDSPTools`). |
| Eigen | MPL-2.0; `AlignedBox.h` also BSD-3-Clause, `BFloat16.h` Apache-2.0 | https://gitlab.com/libeigen/eigen | Linear algebra under NeuralAmpModelerCore (submodule `modules/eigen`, headers only). Source and licence texts: `modules/eigen/COPYING.*`. |
| Guitar-TECHS, Hegel Pedroza, Wallace Abreu, Ryan M. Corey, and Iran R. Roman | CC BY 4.0 | https://zenodo.org/records/14963133 | Direct guitar recordings, selected excerpts and format conversion. Details in [the fixture README](tests/fixtures/guitar-techs-di/README.md). |
| `tools/` sources (`Net.h`, `SpiceNet.h`, `Engine.h`, device headers, `verify.py`, `WavIO.h`) | Provided by the project owner for use in LiveWDF | local workspace (`C:\Code\test\try\tools`) | Network compilation (`rootTransfer`), multiport-Newton engine with keep-best, SPICE parsing patterns, verification methodology. |

## Model parameter data

The built-in JFET presets use parameter values from the LTspice `standard.jft`
library. The source file carries this notice:

```text
Copyright (c) 2000-2022 Analog Devices, Inc. All rights reserved.
```

Only the minimal supported parameter values needed by the presets are stored in
LiveWDF. The LTspice library file is not redistributed. The full cards contain
additional junction, temperature, noise, gate-current and manufacturer fields
that the simplified LiveWDF JFET model does not implement.

## Reproduced notices

### wdf_compiler (MIT)

```
MIT License

Copyright (c) 2026 Jatin Chowdhury

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

### Stefano D'Angelo — Quadric triode stage reference (MIT)

```
Copyright (C) 2023 Stefano D'Angelo

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.
```

### Stefano D'Angelo — Wright Omega approximations (MIT)

```
Copyright (c) 2019 Stefano D'Angelo

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

### NeuralAmpModelerCore and AudioDSPTools (MIT)

```
MIT License

Copyright (c) 2023 Steven Atkinson

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

### nam-a2-engine (MIT)

```
MIT License

Copyright (c) 2026 TONE3000

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

### nlohmann/json (MIT)

```
MIT License

Copyright (c) 2013-2025 Niels Lohmann

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

### iPlug 2 and Cockos WDL, in AudioDSPTools' resampler (Zlib)

Copyright (C) the iPlug 2 Developers, based on WDL-OL/iPlug by Oli Larkin and iPlug v1 by John Schwartz / Cockos;
WDL copyright (C) 2005 and later Cockos Incorporated.

```
This software is provided 'as-is', without any express or implied warranty.  In no event will the authors be held liable
for any damages arising from the use of this software.

Permission is granted to anyone to use this software for any purpose, including commercial applications, and to alter it
and redistribute it freely, subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If
you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not
required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
```

### Eigen `AlignedBox.h` (BSD-3-Clause)

```
Copyright (c) 2011-2014, Willow Garage, Inc.
Copyright (c) 2014-2015, Open Source Robotics Foundation
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:

 * Redistributions of source code must retain the above copyright
   notice, this list of conditions and the following disclaimer.
 * Redistributions in binary form must reproduce the above
   copyright notice, this list of conditions and the following
   disclaimer in the documentation and/or other materials provided
   with the distribution.
 * Neither the name of Open Source Robotics Foundation nor the names of its
   contributors may be used to endorse or promote products derived
   from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.
```

### Eigen `BFloat16.h` (Apache-2.0)

```
                                 Apache License
                           Version 2.0, January 2004
                        http://www.apache.org/licenses/

   TERMS AND CONDITIONS FOR USE, REPRODUCTION, AND DISTRIBUTION

   1. Definitions.

      "License" shall mean the terms and conditions for use, reproduction,
      and distribution as defined by Sections 1 through 9 of this document.

      "Licensor" shall mean the copyright owner or entity authorized by
      the copyright owner that is granting the License.

      "Legal Entity" shall mean the union of the acting entity and all
      other entities that control, are controlled by, or are under common
      control with that entity. For the purposes of this definition,
      "control" means (i) the power, direct or indirect, to cause the
      direction or management of such entity, whether by contract or
      otherwise, or (ii) ownership of fifty percent (50%) or more of the
      outstanding shares, or (iii) beneficial ownership of such entity.

      "You" (or "Your") shall mean an individual or Legal Entity
      exercising permissions granted by this License.

      "Source" form shall mean the preferred form for making modifications,
      including but not limited to software source code, documentation
      source, and configuration files.

      "Object" form shall mean any form resulting from mechanical
      transformation or translation of a Source form, including but
      not limited to compiled object code, generated documentation,
      and conversions to other media types.

      "Work" shall mean the work of authorship, whether in Source or
      Object form, made available under the License, as indicated by a
      copyright notice that is included in or attached to the work
      (an example is provided in the Appendix below).

      "Derivative Works" shall mean any work, whether in Source or Object
      form, that is based on (or derived from) the Work and for which the
      editorial revisions, annotations, elaborations, or other modifications
      represent, as a whole, an original work of authorship. For the purposes
      of this License, Derivative Works shall not include works that remain
      separable from, or merely link (or bind by name) to the interfaces of,
      the Work and Derivative Works thereof.

      "Contribution" shall mean any work of authorship, including
      the original version of the Work and any modifications or additions
      to that Work or Derivative Works thereof, that is intentionally
      submitted to Licensor for inclusion in the Work by the copyright owner
      or by an individual or Legal Entity authorized to submit on behalf of
      the copyright owner. For the purposes of this definition, "submitted"
      means any form of electronic, verbal, or written communication sent
      to the Licensor or its representatives, including but not limited to
      communication on electronic mailing lists, source code control systems,
      and issue tracking systems that are managed by, or on behalf of, the
      Licensor for the purpose of discussing and improving the Work, but
      excluding communication that is conspicuously marked or otherwise
      designated in writing by the copyright owner as "Not a Contribution."

      "Contributor" shall mean Licensor and any individual or Legal Entity
      on behalf of whom a Contribution has been received by Licensor and
      subsequently incorporated within the Work.

   2. Grant of Copyright License. Subject to the terms and conditions of
      this License, each Contributor hereby grants to You a perpetual,
      worldwide, non-exclusive, no-charge, royalty-free, irrevocable
      copyright license to reproduce, prepare Derivative Works of,
      publicly display, publicly perform, sublicense, and distribute the
      Work and such Derivative Works in Source or Object form.

   3. Grant of Patent License. Subject to the terms and conditions of
      this License, each Contributor hereby grants to You a perpetual,
      worldwide, non-exclusive, no-charge, royalty-free, irrevocable
      (except as stated in this section) patent license to make, have made,
      use, offer to sell, sell, import, and otherwise transfer the Work,
      where such license applies only to those patent claims licensable
      by such Contributor that are necessarily infringed by their
      Contribution(s) alone or by combination of their Contribution(s)
      with the Work to which such Contribution(s) was submitted. If You
      institute patent litigation against any entity (including a
      cross-claim or counterclaim in a lawsuit) alleging that the Work
      or a Contribution incorporated within the Work constitutes direct
      or contributory patent infringement, then any patent licenses
      granted to You under this License for that Work shall terminate
      as of the date such litigation is filed.

   4. Redistribution. You may reproduce and distribute copies of the
      Work or Derivative Works thereof in any medium, with or without
      modifications, and in Source or Object form, provided that You
      meet the following conditions:

      (a) You must give any other recipients of the Work or
          Derivative Works a copy of this License; and

      (b) You must cause any modified files to carry prominent notices
          stating that You changed the files; and

      (c) You must retain, in the Source form of any Derivative Works
          that You distribute, all copyright, patent, trademark, and
          attribution notices from the Source form of the Work,
          excluding those notices that do not pertain to any part of
          the Derivative Works; and

      (d) If the Work includes a "NOTICE" text file as part of its
          distribution, then any Derivative Works that You distribute must
          include a readable copy of the attribution notices contained
          within such NOTICE file, excluding those notices that do not
          pertain to any part of the Derivative Works, in at least one
          of the following places: within a NOTICE text file distributed
          as part of the Derivative Works; within the Source form or
          documentation, if provided along with the Derivative Works; or,
          within a display generated by the Derivative Works, if and
          wherever such third-party notices normally appear. The contents
          of the NOTICE file are for informational purposes only and
          do not modify the License. You may add Your own attribution
          notices within Derivative Works that You distribute, alongside
          or as an addendum to the NOTICE text from the Work, provided
          that such additional attribution notices cannot be construed
          as modifying the License.

      You may add Your own copyright statement to Your modifications and
      may provide additional or different license terms and conditions
      for use, reproduction, or distribution of Your modifications, or
      for any such Derivative Works as a whole, provided Your use,
      reproduction, and distribution of the Work otherwise complies with
      the conditions stated in this License.

   5. Submission of Contributions. Unless You explicitly state otherwise,
      any Contribution intentionally submitted for inclusion in the Work
      by You to the Licensor shall be under the terms and conditions of
      this License, without any additional terms or conditions.
      Notwithstanding the above, nothing herein shall supersede or modify
      the terms of any separate license agreement you may have executed
      with Licensor regarding such Contributions.

   6. Trademarks. This License does not grant permission to use the trade
      names, trademarks, service marks, or product names of the Licensor,
      except as required for reasonable and customary use in describing the
      origin of the Work and reproducing the content of the NOTICE file.

   7. Disclaimer of Warranty. Unless required by applicable law or
      agreed to in writing, Licensor provides the Work (and each
      Contributor provides its Contributions) on an "AS IS" BASIS,
      WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or
      implied, including, without limitation, any warranties or conditions
      of TITLE, NON-INFRINGEMENT, MERCHANTABILITY, or FITNESS FOR A
      PARTICULAR PURPOSE. You are solely responsible for determining the
      appropriateness of using or redistributing the Work and assume any
      risks associated with Your exercise of permissions under this License.

   8. Limitation of Liability. In no event and under no legal theory,
      whether in tort (including negligence), contract, or otherwise,
      unless required by applicable law (such as deliberate and grossly
      negligent acts) or agreed to in writing, shall any Contributor be
      liable to You for damages, including any direct, indirect, special,
      incidental, or consequential damages of any character arising as a
      result of this License or out of the use or inability to use the
      Work (including but not limited to damages for loss of goodwill,
      work stoppage, computer failure or malfunction, or any and all
      other commercial damages or losses), even if such Contributor
      has been advised of the possibility of such damages.

   9. Accepting Warranty or Additional Liability. While redistributing
      the Work or Derivative Works thereof, You may choose to offer,
      and charge a fee for, acceptance of support, warranty, indemnity,
      or other liability obligations and/or rights consistent with this
      License. However, in accepting such obligations, You may act only
      on Your own behalf and on Your sole responsibility, not on behalf
      of any other Contributor, and only if You agree to indemnify,
      defend, and hold each Contributor harmless for any liability
      incurred by, or claims asserted against, such Contributor by reason
      of your accepting any such warranty or additional liability.

   END OF TERMS AND CONDITIONS

   APPENDIX: How to apply the Apache License to your work.

      To apply the Apache License to your work, attach the following
      boilerplate notice, with the fields enclosed by brackets "[]"
      replaced with your own identifying information. (Don't include
      the brackets!)  The text should be enclosed in the appropriate
      comment syntax for the file format. We also recommend that a
      file or class name and description of purpose be included on the
      same "printed page" as the copyright notice for easier
      identification within third-party archives.

   Copyright [yyyy] [name of copyright owner]

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

       http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.
```
