"""Read-only: find servos on COM3 and dump their state. Never enables torque."""
import sys
from dxl import Bus, BAUDS, CT, DxlError

port = sys.argv[1] if len(sys.argv) > 1 else 'COM3'
for baud in BAUDS:
    bus = Bus(port, baud)
    try:
        found = bus.ping_all()
        if not found:
            continue
        print(f'baud {baud}: {found}')
        for dxl_id, model, fw in found:
            for name in CT:
                try:
                    print(f'  {name:16s} {bus.read(dxl_id, name)}')
                except DxlError as e:
                    print(f'  {name:16s} ERR {e}')
        break
    finally:
        bus.close()
else:
    print('no servo found at any baud')
