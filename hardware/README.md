# Hardware files

All files are in millimetres, in the assembly frame of the CAD model (the parts are not placed in a print
orientation; orient them in the slicer).

- `step/pipette_end_effector.step`: the whole end-effector as an assembly (AP214), including the purchased items
  (motor, camera, pipette) for reference. The robot is not included.
- `stl/`: one STL per printed part. The names are the part names in the STEP assembly (a = crank, b = coupler, c = rocker; 1 = plunger linkage FB1, 2 = tip-ejector linkage FB2).

| File | Part | Linkage |
|---|---|---|
| `pipette_holder.stl` | Pipette holder | frame |
| `shared_frame_f.stl` | Shared frame: fixed pivots of both linkages | FB1 + FB2 |
| `shaft_supporter_f.stl` | Pivot support (detachable), holds the rocker pivot shaft | FB1 + FB2 |
| `robot_adaptor_printed.stl` | Robot mount (flange adapter) | frame |
| `camera_holder_printed.stl` | Camera holder | frame |
| `crank_a1_a2.stl` | Crank, both crank arms (a1, a2) on the motor horn | FB1 + FB2 |
| `link_b1.stl` | Coupler | FB1 (plunger) |
| `plunger_presser_c1.stl` | Rocker with press tip | FB1 (plunger) |
| `link_b2.stl` | Coupler | FB2 (tip ejector) |
| `ejector_presser_c2.stl` | Rocker | FB2 (tip ejector) |

Metal alternatives (optional; each replaces the printed part of the same name). They are given as STEP for
machining (`step/`, AP242) and as STL (`stl/`), mm, in the part's own frame, not in the assembly frame:

| Files | Replaces | Notes |
|---|---|---|
| `robot_adaptor_metal.step` / `.stl` | `robot_adaptor_printed.stl` | Robot mount (flange adapter) |
| `camera_holder_metal.step` / `.stl` | `camera_holder_printed.stl` | Camera holder, 2 mm plate |

The joints use Ø3 mm pins (in the STEP model: 2 × 49 mm crank pins, 1 × 23 mm rocker pivot, 2 × 12 mm coupler
pins); see the [bill of materials](../docs/bom.md).

`plunger_presser_c1.stl` and `shared_frame_f.stl` have a few open mesh edges from the CAD export; common slicers repair them on import.

Licence: CC BY 4.0 (see `LICENSE` in this folder).
