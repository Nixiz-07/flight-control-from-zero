# 3D model assets: sources, changes and licences

These files are loaded by `src/d3.js` (K.drone3d) by relative URL and must be published next to the course page.
They were produced on 2026-11-30 by `tests_basics/assets/convert.py` from the downloads in `assets_candidates/`
(see `assets_candidates/LICENSES.md` for the source URLs). The course's own licence (MIT for code, CC BY 4.0 for text)
does not apply to these files; each keeps its own licence below.

| File | Source | Licence | What we changed |
|---|---|---|---|
| x500_frame.glb, motor.glb, prop_cw.glb, prop_ccw.glb | PX4-gazebo-models `models/x500_base` (https://github.com/PX4/PX4-gazebo-models), NXP HoverGames X500-class frame, 5010 motors, 1345 props. Copyright (c) 2022, Rudis Laboratories | BSD-3-Clause (full text below) | Converted from COLLADA / STL to glTF binary; placed with the poses in `model.sdf`; frame decimated by vertex clustering (179k -> 66k triangles), motor and props decimated; textures replaced by flat colours; props rescaled from 13 inch to 10 inch (0.254 m) to match the Holybro X500 V2 used in the course. |
| so101.glb | SO-ARM100 `Simulation/SO101` (https://github.com/TheRobotStudio/SO-ARM100), SO-101 arm CAD (c) TheRobotStudio | Apache-2.0 (http://www.apache.org/licenses/LICENSE-2.0) | Modified: the URDF parts assembled into one stowed pose (shoulder_lift -1 rad, elbow_flex +1 rad) mounted upside-down under the X500, decimated by vertex clustering (about 360k -> 57k triangles), merged into two flat-coloured meshes, converted from STL to glTF binary. |
| ingenuity.glb | NASA Science, "Mars Ingenuity Helicopter 3D Model" (https://science.nasa.gov/resource/mars-ingenuity-helicopter-3d-model/), file 25043_Ingenuity_v3.glb | NASA media usage guidelines (https://www.nasa.gov/nasa-brand-center/images-and-media/): not copyrighted in the US, credit requested, no endorsement implied | Unchanged copy (shown at 1/2 scale in the viewer). |

## Credits / NOTICE

- PX4 x500 model: Copyright (c) 2022, Rudis Laboratories (PX4 project). BSD-3-Clause.
- SO-101 arm: "SO-101 arm CAD (c) TheRobotStudio, licensed under the Apache License 2.0. Modified by the course authors
  (assembled in a stowed pose, decimated, recoloured, converted to glTF)."
- Ingenuity: "Model: NASA/JPL-Caltech." Use does not imply endorsement by NASA or JPL; the NASA insignia is not used.

## BSD-3-Clause licence of the PX4 x500 model

```
BSD 3-Clause License

Copyright (c) 2022, Rudis Laboratories
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
   list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its
   contributors may be used to endorse or promote products derived from
   this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
```

## Apache License 2.0 of the SO-101 model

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

## Images used by chapters 5 and 6 (assets/img/)

| File | Source | Licence | Attribution shown in the chapter | What we changed |
|---|---|---|---|---|
| img/pixhawk6c.png | PX4 User Guide, docs/assets/flight_controller/pixhawk6c/pixhawk6c_hero_upright.png (https://github.com/PX4/PX4-Autopilot) | CC BY 4.0 (PX4 docs licence; vendor product photo, see assets_candidates/LICENSES.md) | "Image: PX4 User Guide, CC BY 4.0" | Downscaled to 300 px wide (126 KB) |
| img/px4_architecture.svg | PX4 User Guide, docs/assets/diagrams/PX4_Architecture.svg | CC BY 4.0 | "Image: PX4 User Guide, CC BY 4.0" | Unchanged (checked: no script / event handlers) |
| img/px4_arch_fc_companion.svg | PX4 User Guide, docs/assets/diagrams/px4_arch_fc_companion.svg | CC BY 4.0 | "Image: PX4 User Guide, CC BY 4.0" | Unchanged (checked: no script / event handlers) |
| img/px4_mc_control_arch.jpg | PX4 User Guide, docs/assets/diagrams/mc_control_arch.jpg | CC BY 4.0 | "Image: PX4 User Guide, CC BY 4.0" | Unchanged |
| img/px4_imu_pipeline.png | PX4 User Guide, docs/assets/diagrams/px4_imu_pipeline.png | CC BY 4.0 | "Image: PX4 User Guide, CC BY 4.0" | Unchanged |

## Images in assets/img used by chapters 2 and 3 (added 2026-11-30)

| File | Source | Author | Licence | Attribution shown in the course | Changes |
|---|---|---|---|---|---|
| px4_QuadRotorX.svg | https://github.com/PX4/PX4-Autopilot/blob/main/docs/assets/airframes/types/QuadRotorX.svg | PX4 User Guide contributors (Dronecode) | CC BY 4.0 | "Image: PX4 User Guide, CC BY 4.0" | none |
| px4_mixing_overview.png | https://github.com/PX4/PX4-Autopilot/blob/main/docs/assets/diagrams/mixing_overview.png | PX4 User Guide contributors | CC BY 4.0 | "Image: PX4 User Guide, CC BY 4.0" | none |
| px4_basic_movements_multicopter.png | https://github.com/PX4/PX4-Autopilot/blob/main/docs/assets/flying/basic_movements_multicopter.png | PX4 User Guide contributors | CC BY 4.0 | "Image: PX4 User Guide, CC BY 4.0" | none |
| commons_Taitbrianzyx.svg | https://commons.wikimedia.org/wiki/File:Taitbrianzyx.svg | Juansempere | CC BY 3.0 | "Juansempere, CC BY 3.0, via Wikimedia Commons" | none |
| commons_ECEF_ENU_Longitude_Latitude_relationships.svg | https://commons.wikimedia.org/wiki/File:ECEF_ENU_Longitude_Latitude_relationships.svg | Mike1024 | Public domain | "Mike1024, public domain, via Wikimedia Commons" | none |
| gimbal_xyz.gif | https://commons.wikimedia.org/wiki/File:Rotating_gimbal-xyz.gif | Lars H. Rohwedder (RokerHRO) | Public domain | "Lars H. Rohwedder, public domain, via Wikimedia Commons" | downscaled to 180 px, every 3rd frame, 48 colours (635 KB -> 272 KB) |

## Images in assets/img used by chapters 0 and 1 (added 2026-11-30)

Chapters 0 and 1 also use img/pixhawk6c.png and img/px4_arch_fc_companion.svg (listed above).

| File | Source | Licence | Attribution shown in the course | Changes |
|---|---|---|---|---|
| x500v2_kit.jpg | PX4 User Guide, docs/assets/airframes/multicopter/x500_v2_holybro_pixhawk6c/kit_no_props.jpg (https://github.com/PX4/PX4-Autopilot) | CC BY 4.0 (PX4 docs licence; vendor product photo, see assets_candidates/LICENSES.md) | "图：PX4 User Guide，CC BY 4.0" | Downscaled from 1200x900 to 960x720 and re-encoded as JPEG quality 72 (309 KB -> 181 KB); leader-line labels are drawn over it in the page, the file itself is not annotated |

## Images in assets/img used by chapter 7 (added 2026-11-30)

| File | Source | Licence | Attribution shown in the course | Changes |
|---|---|---|---|---|
| px4_mc_velocity_diagram.png | PX4 User Guide, docs/assets/diagrams/mc_velocity_diagram.png (https://github.com/PX4/PX4-Autopilot, main branch, fetched 2026-11-30) | CC BY 4.0 | "Image: PX4 User Guide, CC BY 4.0" | none (571 x 257, 4.9 KB); shown on a white card because the line art is black on transparent |

## Chapter 9 (几何控制 SE(3)), added 2026-11-30

No new files. Chapter 9 reuses img/px4_mc_control_arch.jpg (PX4 User Guide, CC BY 4.0, listed above; credit "图：PX4 User Guide，CC BY 4.0" shown under the image) and the 3D models x500 (BSD-3-Clause, Rudis Laboratories) and, in the full build only, SO-101 (Apache-2.0, TheRobotStudio), credited on the chapter's last page.

## Images in assets/img used by chapter 8 (added 2026-12-01)

Chapter 8 also uses img/px4_mc_control_arch.jpg (listed above) and img/px4_mc_velocity_diagram.png (added by another chapter's author; same source and licence).

| File | Source | Licence | Attribution shown in the course | Changes |
|---|---|---|---|---|
| px4_mc_position_diagram.png | https://github.com/PX4/PX4-Autopilot/blob/main/docs/assets/diagrams/mc_position_diagram.png | CC BY 4.0 (PX4 User Guide) | "图：PX4 User Guide，CC BY 4.0" | none |
| px4_mc_angle_diagram.jpg | https://github.com/PX4/PX4-Autopilot/blob/main/docs/assets/diagrams/mc_angle_diagram.jpg (copied from assets_teaching/, byte-identical to upstream main) | CC BY 4.0 (PX4 User Guide) | "图：PX4 User Guide，CC BY 4.0" | none |
| px4_mc_angular_rate_diagram.jpg | https://github.com/PX4/PX4-Autopilot/blob/main/docs/assets/diagrams/mc_angular_rate_diagram.jpg | CC BY 4.0 (PX4 User Guide) | "图：PX4 User Guide，CC BY 4.0" | none |

## Chapter 9 稳定性与带宽 (new chapter, added 2026-12-01)

No new files. Every figure of the new chapter 9 (src/c9.js) is drawn by the chapter's own code from its models. It uses the 3D model
x500 (PX4-gazebo-models x500_base, © 2022 Rudis Laboratories, BSD-3-Clause), Tabler Icons (MIT) and KaTeX (MIT), all credited on the
chapter's last page. (The section "Chapter 9 (几何控制 SE(3))" above refers to the old chapter 9, now chapter 12.)

## Paper page: Adaptive INDI (assets/img/papers/adaptive-indi/, added 2026-12-02)

The two SVG files below are original course illustrations, not copies of the paper figures. Their control structure and
numeric labels are derived from: E. J. J. Smeur, Q. Chu, and G. C. H. E. de Croon, “Adaptive Incremental Nonlinear
Dynamic Inversion for Attitude Control of Micro Air Vehicles,” *Journal of Guidance, Control, and Dynamics*, 39(3),
450–461, 2016, https://doi.org/10.2514/1.G001490. The underlying paper and its original figures remain the authors’ and
publisher’s work.

| File | Source | Author | Licence | Attribution shown on the page | Changes |
|---|---|---|---|---|---|
| img/papers/adaptive-indi/synchronized-feedback.svg | Original redraw based on the control logic in paper Fig. 2–4 | Flight Control from Zero course authors | CC BY 4.0 (see `LICENSE-CONTENT`) | “图：课程作者，CC BY 4.0” | Simplified the feedback, matched-filter, delay and actuator relationships into one teaching diagram; no original artwork reproduced |
| img/papers/adaptive-indi/disturbance-recovery.svg | Original chart using values reported with paper Fig. 13–15: 0.3 s INDI recovery, 1.5 s PID recovery, 578 RPM steady compensation change | Flight Control from Zero course authors | CC BY 4.0 (see `LICENSE-CONTENT`) | “图：课程作者，CC BY 4.0” | Converted reported values into a new comparison chart; no original traces or artwork reproduced |

### Original paper figure excerpts (added 2026-12-02)

Files `img/papers/adaptive-indi/paper/fig-01.png` through `fig-27.png` are cropped figure excerpts from:

E. J. J. Smeur, Q. Chu, and G. C. H. E. de Croon, “Adaptive Incremental Nonlinear Dynamic
Inversion for Attitude Control of Micro Air Vehicles,” *Journal of Guidance, Control, and Dynamics*,
39(3), 450–461, 2016, https://doi.org/10.2514/1.G001490.

The article and its original figures are copyrighted by their authors and publisher. No Creative Commons
or open-source licence is asserted for these excerpts. They are reproduced in this educational commentary
with figure-level attribution and analytical discussion. The files were cropped from the user-provided paper
PDF; no graph traces, labels, or numerical data were substantively altered. Each figure caption on the page
identifies the paper, authors, year, and teaching-use context, and each image links to a full-size view.
