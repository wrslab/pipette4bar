# Software

The code is in [`software/`](../software); its [README](../software/README.md) has the details.

| Part | What it does |
|---|---|
| Motor control (`software/control`) | Dynamixel XM430 over RS-485, current-based position mode. Every press ends at a stall: the first stop at a low current cap, the full stroke at a high cap, the tip ejector in the opposite direction. One calibration per build (`calibrate.py`). |
| Linkage dimensions (`software/design`) | Final dimensions of the two four-bar linkages and their kinematics (`linkage.py`). |

Quick start:

```
cd software
pip install -r requirements.txt
cd control
python scan.py COM3
python calibrate.py
python demo_cycle.py 3
```
