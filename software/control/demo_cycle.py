"""Pipetting cycles without a robot: hold the end-effector by hand (or move it with the robot's teach pendant).

  per cycle: first stop in the air -> (tip into the liquid) aspirate -> (tip to the target) dispense
  after the last cycle: eject the tip (skip with --no-eject)

Each step waits for Enter, or runs on a timer with --auto (dry runs without liquid).

usage: python demo_cycle.py [cycles] [--auto] [--no-eject] [--log]
"""
import argparse, time
from pipette import Pipette


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cycles', nargs='?', type=int, default=1)
    ap.add_argument('--auto', action='store_true', help='3 s between steps instead of Enter')
    ap.add_argument('--no-eject', action='store_true')
    ap.add_argument('--log', action='store_true', help='write position / current to a CSV')
    a = ap.parse_args()

    def step(msg):
        if a.auto:
            print(msg); time.sleep(3.0)
        else:
            input(msg + ' [Enter] ')

    with Pipette(log=a.log) as p:
        for n in range(a.cycles):
            print(f'--- cycle {n + 1} / {a.cycles}')
            step('tip above the liquid: press to the first stop')
            p.press_first_stop()
            step('tip in the liquid: aspirate')
            p.aspirate(release_s=3.0, settle_s=1.0)
            step('tip at the target: dispense')
            p.dispense(pause_s=1.0, hold_s=1.0)
        if not a.no_eject:
            step('tip over the waste: eject')
            p.eject()


if __name__ == '__main__':
    main()
