# Single-Motor Pipette End-Effector

A robot end-effector that operates both buttons of a standard manual pipette, the two-stage plunger and the tip
ejector, with a single motor. The pipette (Gilson PIPETMAN P200L, 20 to 200 µL) is not modified.

## Contributions

1. **Stacked, coupled dual four-bar linkage.** Two four-bar linkages are stacked on one motor flange and share one
   frame: turning the motor one way presses the plunger (FB1), turning it the other way presses the tip ejector
   (FB2). One motor operates both buttons without a switching mechanism.
2. **Two-step dimensional optimization for trajectory and force.** Under the space limits of the pipette, the first
   step reaches a closed-form lower bound of the press-trajectory error; the second step, within a 0.1 mm trajectory
   tolerance, lowers the largest joint force by 31% (to 125 N) and keeps the motor torque below
   3.0 N·m.
3. **Two-stage pressing as with a manual pipette.** An envelope press tip keeps the contact on the plunger axis in
   the high-force second stage. The motor current separates the two plunger stages, so the press stops at the first
   stop to take up and deliver the set volume, and the second stage blows out the liquid left in the tip.

<div class="chap">
<video controls muted playsinline preload="metadata" poster="video/pip_1.jpg" src="video/pip_1.mp4"></video>
<ol>
<li><button type="button" data-src="video/pip_1.mp4" data-poster="video/pip_1.jpg"><b>1</b> Tip pickup <span>0:11</span></button></li>
<li><button type="button" data-src="video/pip_2.mp4" data-poster="video/pip_2.jpg"><b>2</b> Aspiration <span>0:11</span></button></li>
<li><button type="button" data-src="video/pip_3.mp4" data-poster="video/pip_3.jpg"><b>3</b> Dispensing, close-up of the tip <span>0:17</span></button></li>
<li><button type="button" data-src="video/pip_4.mp4" data-poster="video/pip_4.jpg"><b>4</b> Tip ejection <span>0:11</span></button></li>
</ol>
</div>

*The end-effector on a DENSO COBOTTA running a full pipetting cycle, in four chapters (click one to jump to it; the
next one follows automatically): tip pickup, aspiration, dispensing (with a close-up of the tip), and tip ejection.
Twice the real speed, except the dispensing.*

<div class="chap">
<video controls muted playsinline preload="metadata" poster="video/qr_1.jpg" src="video/qr_1.mp4"></video>
<ol>
<li><button type="button" data-src="video/qr_1.mp4" data-poster="video/qr_1.jpg"><b>1</b> Pipette taken out <span>0:23</span></button></li>
<li><button type="button" data-src="video/qr_2.mp4" data-poster="video/qr_2.jpg"><b>2</b> Pipette put back <span>0:34</span></button></li>
</ol>
</div>

*The pipette taken out of the end-effector and put back, in two chapters; twice the real speed.*

The end-effector mounts on a robot through a flange plate, the only robot-specific part; the videos show it on a
DENSO COBOTTA. The pipette can be exchanged in about one minute.

## How it works

![Prototype with the two four-bar linkages drawn on it](img/fig_concept.png)

The two four-bar linkages drawn on the prototype: (a) the front linkage FB1 presses the plunger, (b) the rear
linkage FB2 presses the tip ejector. The crank on the motor (green) and the frame (yellow) are shared.

## CAD model

<div class="row">
<figure style="flex:600"><img src="img/onshape_ee_linkage.png" alt="Linkage side"><figcaption>Linkage side</figcaption></figure>
<figure style="flex:600"><img src="img/onshape_ee_mount.png" alt="Robot-mount side"><figcaption>Robot-mount side</figcaption></figure>
<figure style="flex:976"><img src="img/onshape_ee_cobotta.png" alt="On a COBOTTA"><figcaption>On a COBOTTA</figcaption></figure>
</div>

## Build one

1. [Bill of materials](bom.md): printed parts and purchased parts
2. [Assembly guide](assembly.md): assembly steps and the assembly video
3. [Software](software.md): motor control and linkage dimensions

## Downloads

- Printable parts (STL, `hardware/stl`) and assembly and metal parts (STEP, `hardware/step`): file list in the
  [hardware README](../hardware/README.md)
