# Single-Motor Pipette End-Effector

A robot end-effector that operates a standard manual pipette with a single motor.

![Prototype and the stacked four-bar linkages](img/fig_concept.png)

- **One motor, two buttons.** Two four-bar linkages are stacked on one motor flange and share one frame. Turning
  the motor one way presses the two-stage plunger (FB1); turning it the other way presses the tip ejector (FB2).
- **Uses the pipette you already have.** The pipette (Gilson PIPETMAN P200L, 20 to 200 µL) is not modified and can
  be exchanged in about one minute.
- **Mounts on different robots.** A flange plate on the back; shown here on a DENSO COBOTTA.

| Linkage side | Robot-mount side | On a COBOTTA (simulation) |
|---|---|---|
| ![](img/onshape_ee_linkage.png) | ![](img/onshape_ee_mount.png) | ![](img/cobotta_overall.png) |

## Build one

1. [Bill of materials](bom.md): printed parts, purchased parts and where to buy them
2. [Assembly guide](assembly.md): step-by-step instructions and videos
3. [Software](software.md): motor control and linkage dimensions

## Downloads

- Printable parts (STL): [`hardware/stl`](../hardware/stl)
- Assembly (STEP): [`hardware/step`](../hardware/step)
- Assembly guide (PDF / PPTX): TODO

## Paper

TODO: title, authors, venue and link after acceptance.
