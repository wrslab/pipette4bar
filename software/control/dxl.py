"""Minimal Dynamixel Protocol 2.0 driver over pyserial (XM430 control table)."""
import struct, time
import serial


def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def stuff(payload):
    out, i = bytearray(), 0
    while i < len(payload):
        out.append(payload[i])
        if payload[i - 2:i + 1] == b'\xff\xff\xfd' and i >= 2:
            out.append(0xFD)
        i += 1
    return bytes(out)


def unstuff(payload):
    out = bytearray()
    i = 0
    while i < len(payload):
        out.append(payload[i])
        if len(out) >= 3 and out[-3:] == b'\xff\xff\xfd' and i + 1 < len(payload) and payload[i + 1] == 0xFD:
            i += 1  # skip stuffing byte
        i += 1
    return bytes(out)


# XM430 control table: name -> (address, size, signed)
CT = {
    'model': (0, 2, False), 'fw': (6, 1, False), 'id': (7, 1, False), 'baud': (8, 1, False),
    'drive_mode': (10, 1, False), 'op_mode': (11, 1, False), 'homing_offset': (20, 4, True),
    'temp_limit': (31, 1, False), 'max_volt': (32, 2, False), 'min_volt': (34, 2, False),
    'pwm_limit': (36, 2, False), 'current_limit': (38, 2, False), 'vel_limit': (44, 4, False),
    'max_pos': (48, 4, False), 'min_pos': (52, 4, False), 'shutdown': (63, 1, False),
    'torque': (64, 1, False), 'led': (65, 1, False), 'hw_err': (70, 1, False),
    'goal_current': (102, 2, True), 'profile_acc': (108, 4, False), 'profile_vel': (112, 4, False),
    'goal_pos': (116, 4, True), 'moving': (122, 1, False), 'present_current': (126, 2, True),
    'present_vel': (128, 4, True), 'present_pos': (132, 4, True), 'voltage': (144, 2, False),
    'temp': (146, 1, False),
}


class DxlError(Exception):
    pass


class Bus:
    def __init__(self, port, baud, timeout=0.05):
        self.ser = serial.Serial(port, baud, timeout=timeout)

    def close(self):
        self.ser.close()

    def _send(self, dxl_id, inst, params=b''):
        body = stuff(bytes([inst]) + params)
        length = len(body) + 2
        pkt = b'\xff\xff\xfd\x00' + bytes([dxl_id]) + struct.pack('<H', length) + body
        pkt += struct.pack('<H', crc16(pkt))
        self.ser.reset_input_buffer()
        self.ser.write(pkt)

    def _recv(self, deadline=0.1):
        buf = bytearray()
        t_end = time.time() + deadline
        while time.time() < t_end:
            buf += self.ser.read(self.ser.in_waiting or 1)
            k = buf.find(b'\xff\xff\xfd\x00')
            if k >= 0 and len(buf) >= k + 7:
                length = struct.unpack('<H', buf[k + 5:k + 7])[0]
                end = k + 7 + length
                if len(buf) >= end:
                    pkt = bytes(buf[k:end])
                    if crc16(pkt[:-2]) != struct.unpack('<H', pkt[-2:])[0]:
                        raise DxlError('crc mismatch')
                    dxl_id, inst, err = pkt[4], pkt[7], pkt[8]
                    params = unstuff(pkt[9:-2])
                    return dxl_id, err, params, bytes(buf[end:])
        return None

    def ping_all(self, wait=0.3):
        """Broadcast ping; returns list of (id, model, fw)."""
        self._send(0xFE, 0x01)
        found, t_end, buf = [], time.time() + wait, bytearray()
        while time.time() < t_end:
            buf += self.ser.read(self.ser.in_waiting or 1)
            while True:
                k = buf.find(b'\xff\xff\xfd\x00')
                if k < 0 or len(buf) < k + 14:
                    break
                pkt = buf[k:k + 14]
                buf = buf[k + 14:]
                if crc16(pkt[:-2]) == struct.unpack('<H', pkt[-2:])[0] and pkt[7] == 0x55:
                    found.append((pkt[4], struct.unpack('<H', pkt[9:11])[0], pkt[11]))
        return found

    def read(self, dxl_id, name):
        addr, size, signed = CT[name]
        self._send(dxl_id, 0x02, struct.pack('<HH', addr, size))
        r = self._recv()
        if r is None:
            raise DxlError(f'no reply reading {name}')
        _, err, params, _ = r
        if err & 0x7F:
            raise DxlError(f'status error 0x{err:02x} reading {name}')
        return int.from_bytes(params[:size], 'little', signed=signed)

    def reboot(self, dxl_id, wait=2.0):
        """Reboot instruction (0x08): clears hardware errors such as overload, like a power cycle; torque is off after"""
        self._send(dxl_id, 0x08)
        self._recv()
        time.sleep(wait)

    def write(self, dxl_id, name, value):
        addr, size, signed = CT[name]
        self._send(dxl_id, 0x03, struct.pack('<H', addr) + int(value).to_bytes(size, 'little', signed=signed))
        r = self._recv()
        if r is None:
            raise DxlError(f'no reply writing {name}')
        if r[1] & 0x7F:
            raise DxlError(f'status error 0x{r[1]:02x} writing {name}')


BAUDS = [57600, 1000000, 115200, 2000000, 3000000, 4000000, 9600, 4500000]
