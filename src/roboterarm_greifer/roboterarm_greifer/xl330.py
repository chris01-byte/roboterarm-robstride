"""DYNAMIXEL XL330-M077-T: Steuertabelle, Einheiten und Protocol 2.0. Ohne ROS.

Die Adressen stimmen mit der Modelldatei param/dxl_model/xl330_m077.model aus
ROBOTIS' Paket dynamixel_hardware_interface 1.5.2 überein. Einheiten nach dem
ROBOTIS e-Manual des XL330: Strom 1 mA, Geschwindigkeit 0,229 U/min, Lage 4096 je
Umdrehung. Vor dem ersten echten Einsatz (A7) am Servo nachprüfen.

Das Paketformat hier dient der Attrappe und dem Tischtest (tools/tischtest). Der Treiber spricht über dynamixel_sdk.
"""
import struct

MODEL_NUMBER = 1190         # XL330-M077

# Adresse, Länge
MODEL = (0, 2)
FIRMWARE = (6, 1)
ID = (7, 1)
BAUD_RATE = (8, 1)
DRIVE_MODE = (10, 1)
OPERATING_MODE = (11, 1)
HOMING_OFFSET = (20, 4)
MOVING_THRESHOLD = (24, 4)
CURRENT_LIMIT = (38, 2)
VELOCITY_LIMIT = (44, 4)
SHUTDOWN = (63, 1)
TORQUE_ENABLE = (64, 1)
LED = (65, 1)
STATUS_RETURN_LEVEL = (68, 1)
HARDWARE_ERROR = (70, 1)
BUS_WATCHDOG = (98, 1)
GOAL_CURRENT = (102, 2)
PROFILE_ACCELERATION = (108, 4)
PROFILE_VELOCITY = (112, 4)
GOAL_POSITION = (116, 4)
MOVING = (122, 1)
PRESENT_CURRENT = (126, 2)
PRESENT_VELOCITY = (128, 4)
PRESENT_POSITION = (132, 4)
PRESENT_VOLTAGE = (144, 2)
PRESENT_TEMPERATURE = (146, 1)

EEPROM_END = 64             # darunter nur bei abgeschaltetem Moment schreibbar
SIGNED = {HOMING_OFFSET, GOAL_CURRENT, PRESENT_CURRENT, PRESENT_VELOCITY, PRESENT_POSITION, GOAL_POSITION,
          BUS_WATCHDOG}

MODE_CURRENT = 0
MODE_POSITION = 3
MODE_EXTENDED = 4
MODE_CURRENT_POSITION = 5   # Lage mit Stromgrenze: so greift der Greifer

CURRENT_UNIT = 0.001        # A
VELOCITY_UNIT = 0.229       # U/min
TICKS = 4096
CURRENT_LIMIT_MAX = 1750    # mA
WATCHDOG_UNIT = 0.020       # s

# Protocol 2.0
INST_PING, INST_READ, INST_WRITE, INST_REBOOT, INST_STATUS = 0x01, 0x02, 0x03, 0x08, 0x55
BROADCAST_ID = 0xFE
ERR_INSTRUCTION, ERR_CRC, ERR_DATA_RANGE, ERR_DATA_LENGTH, ERR_DATA_LIMIT, ERR_ACCESS = 0x02, 0x03, 0x04, 0x05, 0x06, 0x07
ERR_ALERT = 0x80
HEADER = bytes([0xFF, 0xFF, 0xFD, 0x00])


def _crc_table():
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) if crc & 0x8000 else (crc << 1)
        table.append(crc & 0xFFFF)
    return table


_TABLE = _crc_table()


def crc16(data):
    crc = 0
    for b in data:
        crc = ((crc << 8) ^ _TABLE[((crc >> 8) ^ b) & 0xFF]) & 0xFFFF
    return crc


def stuff(body, before=b''):
    """Byte stuffing: after FF FF FD an extra FD. body = instruction and parameters."""
    out = bytearray()
    prev = bytearray(before[-2:])
    for b in body:
        out.append(b)
        prev = (prev + bytes([b]))[-3:]
        if len(prev) == 3 and prev[0] == 0xFF and prev[1] == 0xFF and prev[2] == 0xFD:
            out.append(0xFD)
            prev = bytearray([0xFD])
    return bytes(out)


def unstuff(body):
    out = bytearray()
    i = 0
    while i < len(body):
        out.append(body[i])
        if len(out) >= 3 and out[-3:] == b'\xff\xff\xfd' and i + 1 < len(body) and body[i + 1] == 0xFD:
            i += 1
        i += 1
    return bytes(out)


def _packet(dxl_id, body):
    length_guess = len(body) + 2
    stuffed = stuff(body, bytes([length_guess & 0xFF, length_guess >> 8]))
    length = len(stuffed) + 2
    head = HEADER + bytes([dxl_id, length & 0xFF, length >> 8])
    packet = head + stuffed
    crc = crc16(packet)
    return packet + bytes([crc & 0xFF, crc >> 8])


def status_packet(dxl_id, error, params=b''):
    return _packet(dxl_id, bytes([INST_STATUS, error]) + bytes(params))


def instruction_packet(dxl_id, instruction, params=b''):
    return _packet(dxl_id, bytes([instruction]) + bytes(params))


class PacketReader:
    """Collects bytes and yields complete packets: (id, instruction, params) or ('crc', id). A status packet has the
    instruction INST_STATUS and its error byte first in params."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            start = self.buf.find(HEADER[:3])
            if start < 0:
                self.buf = self.buf[-2:]
                return out
            del self.buf[:start]
            if len(self.buf) < 7:
                return out
            length = self.buf[5] | (self.buf[6] << 8)
            total = 7 + length
            if len(self.buf) < total:
                return out
            packet, self.buf = bytes(self.buf[:total]), self.buf[total:]
            if crc16(packet[:-2]) != (packet[-2] | (packet[-1] << 8)):
                out.append(('crc', packet[4], None))
                continue
            body = unstuff(packet[7:-2])
            out.append((packet[4], body[0], body[1:]))


def to_bytes(value, size):
    if value < 0:
        value += 1 << (8 * size)
    return int(value).to_bytes(size, 'little')


def from_bytes(data, signed=False):
    value = int.from_bytes(bytes(data), 'little')
    if signed and value >= 1 << (8 * len(data) - 1):
        value -= 1 << (8 * len(data))
    return value


def unpack_u32(data):
    return struct.unpack('<I', bytes(data))[0]
