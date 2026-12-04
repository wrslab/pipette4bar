# Software

The optimization of the linkage dimensions, the press-tip envelope and the scripts that reproduce the figures of
the paper are described in [OPTIMIZATION.md](OPTIMIZATION.md). Python 3.10; install the dependencies:

```
pip install -r requirements.txt
```

## control/: running the end-effector

The motor is a Dynamixel XM430-W350 on an RS-485 / TTL adapter (U2D2 or any FTDI adapter, 1 Mbps, ID 4 by default).
Run the scripts from inside `control/`.

| File | What it does |
|---|---|
| `dxl.py` | Minimal Dynamixel Protocol 2.0 driver (pyserial) |
| `scan.py` | Read-only check: finds the motor at any baud rate and prints its state |
| `calibrate.py` | Once per build: records the neutral position and the first-stop and full-stroke positions to `config.json` |
| `pipette.py` | `Pipette` class: `press_first_stop`, `aspirate`, `dispense`, `full_press`, `eject`, `release` |
| `demo_cycle.py` | Hand-held pipetting cycle with beeps telling when to move: first stop, aspirate, dispense (first stop, blow-out), tip ejection; the presses are those of the robot runs |
| `config.json` | Calibration of the prototype in the paper; replace it with your own (`calibrate.py`) |

```
python scan.py COM3            # or /dev/ttyUSB0
python calibrate.py            # no tip, no liquid
python demo_cycle.py           # one cycle, then eject the tip (--no-eject, --log)
```

How it works: the motor runs in current-based position mode. Every press is driven towards a goal beyond the
stop at a current cap and ends when the mechanism stalls, so no position limit has to be tuned: a low cap
(550 mA) stops at the pipette's first stop, a high cap (2 A) at the full stroke (blow-out), and the opposite turning
direction pushes the tip ejector (1.5 A). The first stop is checked against the calibrated position. A watchdog
switches the torque off on a hardware error or when the motor leaves the expected range.

Using it from a robot program:

```python
from pipette import Pipette

with Pipette() as p:            # moves to neutral; torque off on exit
    # robot: tip above the source liquid
    p.press_first_stop()
    # robot: tip into the liquid
    p.aspirate(release_s=3.0)
    # robot: tip at the target
    p.dispense(pause_s=0.5)
    # robot: tip over the waste
    p.eject()
```

## design/: linkage dimensions

| File | What it does |
|---|---|
| `dimensions.npy` | Final dimensions of the two four-bar linkages (18 values, see `linkage.py`), in the frame and notation of the paper: $x$ from the motor towards the pipette, buttons on $x = 30$ mm |
| `dimensions.json` | The same, readable (written by `linkage.py`) |
| `linkage.py` | Kinematics: joint positions and press-point paths over the motor sweep; plots them with matplotlib |

```
python design/linkage.py
```
