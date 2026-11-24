"""Calibrate a build once (and again after any change to the mechanism or the pipette): writes config.json.

  1. Torque off. Turn the crank by hand to the neutral position, where neither press tip touches its button,
     midway between the two buttons, then press Enter.
  2. FB1 presses to the first stop at the low current cap, then to the full stroke at the high cap
     (no tip, no liquid). Both stall positions are stored as offsets from neutral.
  3. FB2 pushes the tip ejector to its stall (shown only; the ejector needs no reference).

If FB1 turns towards the tip ejector in step 2 instead of the plunger, stop (Ctrl+C), set "sign" to the other value
(+1 / -1) in config.json and run again.

usage: python calibrate.py [--id 4] [--sign 1] [--port COM3]
"""
import os, json, argparse
from dxl import Bus
import pipette as pp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--id', type=int, default=4)
    ap.add_argument('--sign', type=int, default=None, choices=(-1, 1))
    ap.add_argument('--port', default=None)
    a = ap.parse_args()
    old = pp.load_config() if os.path.exists(pp.CONFIG) else {}
    cfg = {'port': a.port or old.get('port'), 'baud': old.get('baud', 1000000), 'id': a.id,
           'sign': a.sign if a.sign is not None else old.get('sign', 1)}

    bus = Bus(cfg['port'] or pp.find_port(), cfg['baud'])
    bus.write(cfg['id'], 'torque', 0)
    input('torque off: turn the crank by hand to neutral (both press tips free), then press Enter ')
    cfg['neutral'] = bus.read(cfg['id'], 'present_pos')
    bus.close()
    print('neutral', cfg['neutral'])

    with pp.Pipette(dict(cfg, stop1_offset=0, full_offset=0), check_refs=False) as p:
        s1 = p.press_first_stop()
        e = p.full_press(hold_s=0.5)
        p.release()
        ej = p.eject()
    cfg['stop1_offset'] = cfg['sign'] * (s1 - cfg['neutral'])
    cfg['full_offset'] = cfg['sign'] * (e - cfg['neutral'])
    if not 0 < cfg['stop1_offset'] < cfg['full_offset']:
        raise SystemExit(f'unexpected stops (first {s1}, full {e} from neutral {cfg["neutral"]}): check "sign"')
    with open(pp.CONFIG, 'w') as fh:
        json.dump(cfg, fh, indent=2)
    print(f'first stop +{cfg["stop1_offset"]}, full stroke +{cfg["full_offset"]}, ejector stall {ej} '
          f'-> {pp.CONFIG}')


if __name__ == '__main__':
    main()
