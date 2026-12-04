"""Hand-held pipetting cycle: hold the end-effector by hand; beeps tell you when to move it. The presses are the
same as in the robot runs.

  1. beep x1   -> press to the first stop (stall at 550 mA) and hold
  2. beep x2   -> DIP_S s: put the tip into the liquid
                  aspirate: slow release to neutral in 3 s, 1 s in the liquid
  3. beep long -> MOVE_S s: move the tip to the target (tip on the wall, not in the liquid)
  4. beep x3   -> dispense: first stop (button at constant speed over --disp-s s), 2 s there, full press at 2 A
                  (blow-out), 1 s hold, release to neutral
  5. (unless --no-eject) beep low -> EJECT_MOVE_S s: move over the waste; beep x2 -> FB2 pushes the tip off
Torque off at the end. The stall positions are printed; with --log the position / current log goes to logs/.

usage: python demo_cycle.py [cycles] [--no-eject] [--disp-s 3] [--log]      --disp-s 0: stage 1 at the push speed
"""
import argparse, sys, time
from pipette import Pipette

START_S, DIP_S, MOVE_S, EJECT_MOVE_S = 3., 3., 3., 3.
ASP_RELEASE_S, ASP_SETTLE_S = 3.0, 1.0
PAUSE_S, BOTTOM_S = 2.0, 1.0

try:
    import winsound

    def beep(n=1, ms=150, hz=1500):
        for _ in range(n):
            winsound.Beep(hz, ms); time.sleep(0.08)
except ImportError:                                   # not Windows: terminal bell
    def beep(n=1, ms=150, hz=1500):
        for _ in range(n):
            sys.stdout.write('\a'); sys.stdout.flush(); time.sleep(ms / 1000 + 0.08)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cycles', nargs='?', type=int, default=1)
    ap.add_argument('--no-eject', action='store_true')
    ap.add_argument('--disp-s', type=float, default=3.0,
                    help='first stage of the dispense over this many seconds, button at constant speed')
    ap.add_argument('--log', action='store_true', help='write position / current to logs/')
    a = ap.parse_args()
    with Pipette(log=a.log) as p:                     # goes to neutral
        print(f'at neutral; starting in {START_S:.0f} s', flush=True)
        time.sleep(START_S)
        for n in range(a.cycles):
            print(f'--- cycle {n + 1} / {a.cycles}', flush=True)
            beep(1)
            p.press_first_stop()
            beep(2)
            print(f'  dip the tip into the liquid ({DIP_S:.0f} s)', flush=True)
            p.wait(DIP_S, 'dip')
            print('  aspirating', flush=True)
            p.aspirate(ASP_RELEASE_S, ASP_SETTLE_S)
            beep(1, 600, 1000)
            print(f'  move to the target ({MOVE_S:.0f} s)', flush=True)
            p.wait(MOVE_S, 'move')
            beep(3)
            e = p.dispense(PAUSE_S, BOTTOM_S, a.disp_s or None)
            beep(1, 400, 800)
            print(f'  dispensed: full-stroke stall {e} (ref {p.END_REF}, {e - p.END_REF:+d})', flush=True)
        if not a.no_eject:
            print(f'  move over the waste ({EJECT_MOVE_S:.0f} s)', flush=True)
            p.wait(EJECT_MOVE_S, 'to_waste')
            beep(2, 300, 1200)
            p.eject()


if __name__ == '__main__':
    main()
