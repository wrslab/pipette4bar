# Bill of materials

## Printed parts

Files are in `hardware/stl` (list: [hardware README](../hardware/README.md)).

| Part | File | Qty | Notes |
|---|---|---|---|
| Shared frame (fixed pivots) | `shared_frame_f.stl` | 1 | |
| Pipette holder | `pipette_holder.stl` | 1 | |
| Robot mount | `robot_adaptor_printed.stl` | 1 | or the metal version below |
| Crank (FB1 + FB2, on the motor flange) | `crank_a1_a2.stl` | 1 | |
| Coupler FB1 | `link_b1.stl` | 1 | |
| Coupler FB2 | `link_b2.stl` | 1 | |
| Rocker FB1 with press tip | `plunger_presser_c1.stl` | 1 | PLA creeps when the motor is warm; a heat-resistant material is recommended |
| Rocker FB2 | `ejector_presser_c2.stl` | 1 | |
| Pivot support (detachable) | `shaft_supporter_f.stl` | 1 | |
| Camera holder | `camera_holder_printed.stl` | 1 | or the metal version below |

## Metal alternatives (optional)

Stiffer replacements for two printed parts: STEP for machining in `hardware/step`, STL in
`hardware/stl` (see the [hardware README](../hardware/README.md)).

| Part | File | Replaces | Qty | Notes |
|---|---|---|---|---|
| Robot mount | `robot_adaptor_metal.step` | `robot_adaptor_printed.stl` | 1 | |
| Camera holder | `camera_holder_metal.step` | `camera_holder_printed.stl` | 1 | 2 mm plate |

## Purchased parts

| Item | Specification | Qty |
|---|---|---|
| Servo motor | ROBOTIS Dynamixel XM430-W350-R | 1 |
| Motor interface | RS-485 / TTL adapter for Dynamixel (e.g. ROBOTIS U2D2) | 1 |
| Camera (optional) | Intel RealSense D405 | 1 |
| Pipette | Gilson PIPETMAN P200L, 20 to 200 µL | 1 |
| Joint pins | Ø3 mm: 2 × 49 mm (crank), 1 × 23 mm (rocker pivot), 2 × 12 mm (couplers) | 5 |
| Oil-free bushings | 3 mm bore × 5 mm outer diameter × 5 mm long; pressed into the Ø5.1 holes of the two rockers (2 each) and the two couplers (1 each) | 6 |
