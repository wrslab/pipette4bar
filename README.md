# Single-Motor Pipette End-Effector

An end-effector that lets a robot arm operate a standard manual pipette (Gilson PIPETMAN P200L) with one motor.
Two four-bar linkages are stacked on one motor flange: one presses the two-stage plunger when the motor turns one
way, the other presses the tip ejector when it turns the other way. The pipette is not modified.

| Folder | Content |
|---|---|
| [`hardware/`](hardware/README.md) | Assembly (STEP) and printed parts (STL) |
| [`software/`](software/README.md) | Motor control (Python), the linkage dimensions, and the dimensional optimization |
| [`docs/`](docs/index.md) | Project page: overview, bill of materials, assembly guide, software |

Quick start (after building; see [`docs/assembly.md`](docs/assembly.md)):

```
cd software
pip install -r requirements.txt
cd control
python calibrate.py        # once per build
python demo_cycle.py 3     # three pipetting cycles by hand, then eject the tip
```

## Licences

- Code (`software/`): MIT, see [`LICENSE`](LICENSE)
- Hardware design files (`hardware/`): CC BY 4.0, see [`hardware/LICENSE`](hardware/LICENSE)
