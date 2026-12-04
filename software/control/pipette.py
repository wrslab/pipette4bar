"""Pipette end-effector control: one Dynamixel XM430 drives both linkages.

Turning the motor one way, linkage FB1 presses the two-stage plunger; turning it the other way, linkage FB2 presses
the tip ejector. The stops are not position limits: each press drives the motor at a current cap and stops when
the mechanism stalls (first stop at a low cap, full stroke at a high cap, tip ejector at its own cap). The motion
uses the servo's own velocity / acceleration profile.

    from pipette import Pipette
    with Pipette() as p:
        p.press_first_stop()     # tip above the liquid: press to the first stop and hold
        p.aspirate()             # tip in the liquid: slow release (aspirates the set volume)
        p.dispense()             # tip at the target: first stop, pause, full press (blow-out), release
        p.eject()                # FB2 pushes the tip off

The calibration of a build (neutral position, sign, first-stop and full-stroke offsets) is read from config.json;
measure it once with calibrate.py. Torque is switched off on exit.
"""
import os, json, time, csv
import numpy as np
import serial.tools.list_ports
from dxl import Bus

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, 'config.json')
MA, DEG = 2.69, 360.0 / 4096                 # XM430: mA per current unit, degrees per position unit
U_PER_S = 0.229 * 4096 / 60                  # position units per second per velocity unit
VEL_FAST, VEL_PUSH, ACC = 11, 4, 2           # profile velocity (free travel, pressing), profile acceleration
STOP1_MA, FULL_MA, HOLD1_MA = 550., 2000., 550.   # current caps: first stop, full stroke, holding the first stop
EJECT_MA = 1500.
STALL_S, STALL_TOL, DT = 0.6, 2, 0.03        # stalled = moved < STALL_TOL units in STALL_S
MAX_EXC = 500                                # watchdog: torque off beyond this distance from neutral (units)
REF_TOL = 30                                 # first stop must be within this of its calibrated offset (units)
# button depth (mm, from first contact) vs FB1 motor position, in units from the full-stroke stall (pressing
# direction positive), from the FB1 linkage model (../design/dimensions.npy); used by dispense(slow_s=...) to press
# the first stage with the BUTTON at constant speed. Prototype: raw 2040..2440, full-stroke stall 2427.
BTN_FROM_END = np.arange(-387, 14, 20)
BTN_MM = np.array([-5.92, -4.61, -3.24, -1.82, -0.35, 1.16, 2.70, 4.28, 5.89, 7.52, 9.17, 10.83, 12.50, 14.19, 15.88,
                   17.57, 19.27, 20.97, 22.67, 24.37, 24.97])


def find_port():
    """first FTDI serial port (U2D2 / RS-485 adapters), else COM3"""
    return next((p.device for p in serial.tools.list_ports.comports() if p.vid == 0x0403), 'COM3')


def load_config():
    with open(CONFIG) as fh:
        return json.load(fh)


class Pipette:
    def __init__(self, config=None, log=False, check_refs=True):
        c = config or load_config()
        self.id, self.sign, self.NEUTRAL = c['id'], c['sign'], c['neutral']
        self.STOP1_REF = self.NEUTRAL + self.sign * c['stop1_offset'] if check_refs else None
        self.END_REF = self.NEUTRAL + self.sign * c['full_offset'] if check_refs else None
        self.bus = Bus(c.get('port') or find_port(), c.get('baud', 1000000))
        b, i = self.bus, self.id
        if b.read(i, 'hw_err'):
            b.reboot(i)
        self.orig = {k: b.read(i, k) for k in ('op_mode', 'goal_current', 'profile_vel', 'profile_acc')}
        self.cur_limit = b.read(i, 'current_limit')
        self.rows, self.t0, self.s1, self.log = [], time.time(), None, log
        print(f'pipette: present {b.read(i, "present_pos")}, {b.read(i, "voltage") / 10:.1f} V, {b.read(i, "temp")} C')
        b.write(i, 'torque', 0); b.write(i, 'op_mode', 5)          # current-based position control
        self._cap(500)
        b.write(i, 'goal_pos', b.read(i, 'present_pos')); b.write(i, 'torque', 1)
        self._ramp('to_neutral', self.NEUTRAL, 1.5)

    # ---------------------------------------------------------------- low level
    def _state(self, phase):
        b, i = self.bus, self.id
        pos, cur, err = b.read(i, 'present_pos'), b.read(i, 'present_current') * MA, b.read(i, 'hw_err')
        self.rows.append((round(time.time() - self.t0, 3), phase, pos, round(cur)))
        if err:
            b.write(i, 'torque', 0); raise RuntimeError(f'pipette hw_err 0x{err:02x}, torque off')
        if abs(pos - self.NEUTRAL) > MAX_EXC:
            b.write(i, 'torque', 0); raise RuntimeError(f'pipette watchdog pos {pos}, torque off')
        return pos, cur

    def _cap(self, ma):
        self.bus.write(self.id, 'goal_current', min(round(ma / MA), self.cur_limit))

    def _profile(self, vel):
        self.bus.write(self.id, 'profile_acc', ACC); self.bus.write(self.id, 'profile_vel', max(1, round(vel)))

    def _push(self, phase, cap, far, fast_until, sign=None):
        """drive towards a goal far beyond the stop at current cap `cap` (fast until `fast_until`, then slow) and
        return (position, current) once it stalls; the goal is then set to the stall position"""
        sign = self.sign if sign is None else sign
        self._cap(cap)
        fast = sign * (self.bus.read(self.id, 'present_pos') - fast_until) < 0
        self._profile(VEL_FAST if fast else VEL_PUSH); self.bus.write(self.id, 'goal_pos', far)
        t0, hist = time.time(), []
        while time.time() - t0 < 20:
            pos, cur = self._state(phase)
            if fast and sign * (pos - fast_until) >= 0:
                fast = False; self._profile(VEL_PUSH); self.bus.write(self.id, 'goal_pos', far)
            now = time.time(); hist.append((now, pos)); hist = [h for h in hist if h[0] >= now - STALL_S]
            if (now - t0 > STALL_S and abs(hist[-1][1] - hist[0][1]) < STALL_TOL
                    and (abs(cur) > 0.6 * cap or abs(pos - far) < 5)):
                self.bus.write(self.id, 'goal_pos', pos)
                return pos, cur
            time.sleep(DT)
        raise RuntimeError(f'pipette {phase}: no stall in 20 s')

    def _ramp(self, phase, to, secs):
        """smooth move to `to` in about `secs` (profile velocity from the distance, one goal write)"""
        a = self.bus.read(self.id, 'present_pos')
        self._profile(abs(to - a) / max(secs - 0.3, 0.3) / U_PER_S); self.bus.write(self.id, 'goal_pos', to)
        t0 = time.time()
        while time.time() - t0 < secs + 3:
            pos, _ = self._state(phase)
            if abs(pos - to) <= 3 and time.time() - t0 > 0.3:
                break
            time.sleep(DT)

    def _linear_press(self, phase, to, secs, over=0):
        """move to raw position `to` in `secs` with the BUTTON at constant linear speed (not the motor): goal
        positions streamed along the button depth of the FB1 linkage model, by time (no waiting for the position,
        which lags under the current cap). over: carry the same speed on this many units past `to`, so the motor
        (which trails the goal by ~20 units) reaches `to` without slowing down"""
        s, end = self.sign, self.END_REF if self.END_REF is not None else to
        u = lambda raw: s * (raw - end)                             # units from the full stroke, pressing positive
        a = self.bus.read(self.id, 'present_pos')
        ya, yb, ye = (float(np.interp(u(v), BTN_FROM_END, BTN_MM)) for v in (a, to, to + s * over))
        T = secs * (ye - ya) / (yb - ya)
        self.bus.write(self.id, 'profile_acc', 0); self.bus.write(self.id, 'profile_vel', 0)   # follow the stream
        t0 = time.time()
        while True:
            f = min(1.0, (time.time() - t0) / T)
            self.bus.write(self.id, 'goal_pos', int(round(end + s * np.interp(ya + f * (ye - ya), BTN_MM, BTN_FROM_END))))
            self._state(phase)
            if f >= 1.0:
                return
            time.sleep(DT)

    def wait(self, secs, phase='wait'):
        t0 = time.time()
        while time.time() - t0 < secs:
            self._state(phase); time.sleep(DT)

    # ---------------------------------------------------------------- actions
    def press_first_stop(self, slow_s=None):
        """press the plunger to the first stop (stall at STOP1_MA) and hold there; returns the stop position.
        slow_s: take this long to the first stop with the button at constant speed (default: fast, ~1.3 s)"""
        s, N = self.sign, self.NEUTRAL
        fast_until = N + s * 230
        if slow_s and self.STOP1_REF is not None:
            self._cap(STOP1_MA); self._linear_press('stop1_slow', self.STOP1_REF, slow_s, over=40)  # the cap holds it
            fast_until = self.bus.read(self.id, 'present_pos')     # rest of the way at the push speed
        s1, _ = self._push('stop1', STOP1_MA, N + s * 470, fast_until)
        if self.STOP1_REF is not None and abs(s1 - self.STOP1_REF) > REF_TOL:
            self.release(); raise RuntimeError(f'first stop {s1} far from {self.STOP1_REF}, released')
        self.s1 = s1
        self._cap(HOLD1_MA); self.bus.write(self.id, 'goal_pos', s1 + s * 10)
        print(f'pipette: first stop {s1} ({(s1 - N) * DEG:+.1f} deg), holding')
        return s1

    def aspirate(self, release_s=3.0, settle_s=1.0):
        """from the first stop: slow release to neutral (aspirates), then wait in the liquid"""
        self._cap(800); self._ramp('aspirate', self.NEUTRAL, release_s); self.wait(settle_s, 'settle')
        print('pipette: aspirated')

    def full_press(self, hold_s=1.0):
        """from the first stop: full press to the stall at FULL_MA (blow-out), hold; returns the stall position"""
        s1 = self.s1 if self.s1 is not None else (self.STOP1_REF or self.NEUTRAL)
        e, cur = self._push('full', FULL_MA, self.NEUTRAL + self.sign * 760, s1 - self.sign * 20)
        print(f'pipette: bottom {e} (ref {self.END_REF}), {cur:.0f} mA')
        self._cap(1500); self.bus.write(self.id, 'goal_pos', e + self.sign * 5); self.wait(hold_s, 'bottom_hold')
        return e

    def dispense(self, pause_s=2.0, hold_s=1.0, slow_s=None):
        """from neutral: first stop, stay pause_s, full press (blow-out), hold hold_s, release to neutral.
        slow_s: the first stage pressed out over this many seconds, button at constant speed (robot runs: 3)"""
        self.press_first_stop(slow_s)
        self.wait(pause_s, 'stop1_pause')
        e = self.full_press(hold_s)
        self.release(1.0)
        self.s1 = None
        return e

    def eject(self, cap_ma=EJECT_MA):
        """FB2 (opposite turning direction) pushes the tip ejector to the stall, then back to neutral"""
        sign = -self.sign
        self.s1 = None
        e, cur = self._push('eject', cap_ma, self.NEUTRAL + sign * 480, self.NEUTRAL + sign * 120, sign)
        print(f'pipette: eject stall {e} ({(e - self.NEUTRAL) * DEG:+.1f} deg), {cur:.0f} mA')
        self.release(1.0)
        return e

    def release(self, secs=1.5):
        """back to neutral from any position"""
        self._cap(800); self._ramp('release', self.NEUTRAL, secs)

    def close(self):
        b = self.bus
        try:
            try:
                self.release()
            finally:
                b.write(self.id, 'torque', 0)
                for k, v in self.orig.items():
                    b.write(self.id, k, v)
                print('pipette: torque off, temp', b.read(self.id, 'temp'), 'C')
        finally:
            b.close()
            if self.log:
                os.makedirs(os.path.join(HERE, 'logs'), exist_ok=True)
                out = os.path.join(HERE, 'logs', f'pipette_{time.strftime("%Y%m%d_%H%M%S")}.csv')
                with open(out, 'w', newline='') as fh:
                    w = csv.writer(fh); w.writerow(['t_s', 'phase', 'pos', 'current_mA']); w.writerows(self.rows)
                print('log ->', out)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
