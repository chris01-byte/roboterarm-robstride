"""Private CAN protocol of the RobStride motors, as far as this repository uses it.

29-bit extended frames, always 8 data bytes:

    bit 28..24  communication type
    bit 23..8   data area 2 (meaning depends on the type)
    bit  7..0   destination address

Sources: RS02 and RS00 user manuals, chapter 4. Cross-checked against the
frames of robstride_ros2 0.3.0 (MIT), which this repository uses as driver.
This module has no ROS dependency.
"""
import math
import struct
from dataclasses import dataclass

TYPE_GET_ID = 0
TYPE_MOTION = 1
TYPE_FEEDBACK = 2
TYPE_ENABLE = 3
TYPE_STOP = 4
TYPE_SET_ZERO = 6
TYPE_SET_CAN_ID = 7
TYPE_READ_PARAM = 17
TYPE_WRITE_PARAM = 18
TYPE_FAULT = 21
TYPE_SAVE = 22
TYPE_BAUD_RATE = 23
TYPE_ACTIVE_REPORT = 24
TYPE_PROTOCOL = 25

TYPE_NAMES = {
    TYPE_GET_ID: 'get_id', TYPE_MOTION: 'motion', TYPE_FEEDBACK: 'feedback', TYPE_ENABLE: 'enable',
    TYPE_STOP: 'stop', TYPE_SET_ZERO: 'set_zero', TYPE_SET_CAN_ID: 'set_can_id',
    TYPE_READ_PARAM: 'read_param', TYPE_WRITE_PARAM: 'write_param', TYPE_FAULT: 'fault',
    TYPE_SAVE: 'save', TYPE_BAUD_RATE: 'baud_rate', TYPE_ACTIVE_REPORT: 'active_report',
    TYPE_PROTOCOL: 'protocol',
}

MODE_RESET = 0
MODE_CALIBRATION = 1
MODE_RUN = 2

# fault bits of the feedback frame, bit 0 is bit 16 of the CAN id
FAULT_UNDERVOLTAGE = 0x01
FAULT_OVERCURRENT = 0x02
FAULT_OVERTEMPERATURE = 0x04
FAULT_ENCODER = 0x08
FAULT_STALL = 0x10
FAULT_UNCALIBRATED = 0x20

# parameter indices of the manual's table for types 17 and 18: name, wire format, writable
PARAMS = {
    0x7005: ('run_mode', 'u8', True),
    0x7006: ('iq_ref', 'f32', True),
    0x700A: ('spd_ref', 'f32', True),
    0x700B: ('limit_torque', 'f32', True),
    0x7016: ('loc_ref', 'f32', True),
    0x7017: ('limit_spd', 'f32', True),
    0x7018: ('limit_cur', 'f32', True),
    0x7019: ('mechPos', 'f32', False),
    0x701A: ('iqf', 'f32', False),
    0x701B: ('mechVel', 'f32', False),
    0x701C: ('VBUS', 'f32', False),
    0x7028: ('canTimeout', 'u32', True),
    0x7029: ('zero_sta', 'u8', True),
}
PARAM_RUN_MODE = 0x7005
PARAM_LIMIT_TORQUE = 0x700B
PARAM_LOC_REF = 0x7016
PARAM_MECH_POS = 0x7019
PARAM_MECH_VEL = 0x701B
PARAM_VBUS = 0x701C
PARAM_CAN_TIMEOUT = 0x7028
PARAM_ZERO_STA = 0x7029
WATCHDOG_TICKS_PER_SECOND = 20000

BROADCAST_REPLY = 0xFE
SAVE_DATA = bytes(range(1, 9))      # the motor stores its settings only with exactly these bytes


@dataclass(frozen=True)
class Frame:
    """One extended CAN frame with 8 data bytes."""

    can_id: int
    data: bytes = bytes(8)

    def __post_init__(self):
        if not 0 <= self.can_id < (1 << 29):
            raise ValueError('CAN id out of range')
        if len(self.data) != 8:
            raise ValueError('RobStride frames carry 8 data bytes')

    @property
    def type(self):
        return (self.can_id >> 24) & 0x1F

    @property
    def area(self):
        return (self.can_id >> 8) & 0xFFFF

    @property
    def destination(self):
        return self.can_id & 0xFF


@dataclass(frozen=True)
class Profile:
    """Value ranges a motor model uses to scale 16-bit fields. Not operating limits."""

    name: str
    position: float
    velocity: float
    torque: float
    kp_max: float
    kd_max: float


POSITION_STEP = 8 * math.pi / 65535     # one step of the 16-bit position field, rad. All motor models count to 4 pi
PROFILES = {
    'RS00': Profile('RS00', 4 * math.pi, 33.0, 14.0, 500.0, 5.0),
    'RS02': Profile('RS02', 4 * math.pi, 44.0, 17.0, 500.0, 5.0),
}


@dataclass(frozen=True)
class Feedback:
    motor_id: int
    host_id: int
    mode: int
    faults: int
    position: float
    velocity: float
    torque: float
    temperature: float


@dataclass(frozen=True)
class Motion:
    motor_id: int
    position: float
    velocity: float
    torque: float
    kp: float
    kd: float


def _id(frame_type, area, destination):
    return ((frame_type & 0x1F) << 24) | ((area & 0xFFFF) << 8) | (destination & 0xFF)


def encode_u16(value, low, high):
    value = min(max(value, low), high)
    return int(math.floor((value - low) / (high - low) * 65535.0 + 0.5))


def decode_u16(raw, low, high):
    return low + raw / 65535.0 * (high - low)


ZERO_VELOCITY = struct.pack('>H', encode_u16(0.0, -1.0, 1.0))       # the same for every motor model


def param_pack(index, value):
    """Four data bytes of a parameter value, low byte first."""
    kind = PARAMS[index][1]
    if kind == 'f32':
        return struct.pack('<f', value)
    return struct.pack('<I', int(value) & {'u8': 0xFF, 'u16': 0xFFFF, 'u32': 0xFFFFFFFF}[kind])


def param_unpack(index, raw):
    kind = PARAMS[index][1] if index in PARAMS else 'u32'
    if kind == 'f32':
        return struct.unpack('<f', raw)[0]
    return struct.unpack('<I', raw)[0] & {'u8': 0xFF, 'u16': 0xFFFF, 'u32': 0xFFFFFFFF}[kind]


# ---- host to motor -------------------------------------------------------------------------

def make_get_id(motor_id, host_id):
    return Frame(_id(TYPE_GET_ID, host_id, motor_id))


def make_read_param(motor_id, host_id, index):
    return Frame(_id(TYPE_READ_PARAM, host_id, motor_id), struct.pack('<H', index) + bytes(6))


def make_write_param(motor_id, host_id, index, value):
    return Frame(_id(TYPE_WRITE_PARAM, host_id, motor_id),
                 struct.pack('<H', index) + bytes(2) + param_pack(index, value))


def make_enable(motor_id, host_id):
    return Frame(_id(TYPE_ENABLE, host_id, motor_id))


def make_stop(motor_id, host_id, clear_fault=False):
    return Frame(_id(TYPE_STOP, host_id, motor_id), bytes([1 if clear_fault else 0]) + bytes(7))


def make_set_zero(motor_id, host_id):
    return Frame(_id(TYPE_SET_ZERO, host_id, motor_id), bytes([1]) + bytes(7))


def make_set_can_id(motor_id, host_id, new_id):
    """Takes effect at once. The motor answers from its new number, like to make_get_id."""
    return Frame(_id(TYPE_SET_CAN_ID, new_id << 8 | host_id, motor_id))


def make_save(motor_id, host_id):
    """Store the settings so that they survive without power. In old manuals type 22 sets the baud rate instead;
    these bytes then ask for 1 Mbit/s, the factory value."""
    return Frame(_id(TYPE_SAVE, host_id, motor_id), SAVE_DATA)


def make_motion(motor_id, profile, position, velocity, torque, kp, kd):
    area = encode_u16(torque, -profile.torque, profile.torque)
    data = struct.pack('>HHHH',
                       encode_u16(position, -profile.position, profile.position),
                       encode_u16(velocity, -profile.velocity, profile.velocity),
                       encode_u16(kp, 0.0, profile.kp_max),
                       encode_u16(kd, 0.0, profile.kd_max))
    return Frame(_id(TYPE_MOTION, area, motor_id), data)


def decode_motion(frame, profile):
    if frame.type != TYPE_MOTION:
        return None
    p, v, kp, kd = struct.unpack('>HHHH', frame.data)
    return Motion(frame.destination,
                  decode_u16(p, -profile.position, profile.position),
                  decode_u16(v, -profile.velocity, profile.velocity),
                  decode_u16(frame.area, -profile.torque, profile.torque),
                  decode_u16(kp, 0.0, profile.kp_max),
                  decode_u16(kd, 0.0, profile.kd_max))


def holds_position(frame):
    """True if a motion frame asks for a position with any gain. Without gain the motor lets go."""
    return frame.type == TYPE_MOTION and (frame.data[4] | frame.data[5]) != 0


def standing(frame):
    """The same motion frame, but the target does not move: velocity zero."""
    return Frame(frame.can_id, frame.data[:2] + ZERO_VELOCITY + frame.data[4:])


# ---- motor to host -------------------------------------------------------------------------

def make_feedback(motor_id, host_id, profile, mode, faults, position, velocity, torque, temperature):
    area = ((mode & 0x03) << 14) | ((faults & 0x3F) << 8) | (motor_id & 0xFF)
    data = struct.pack('>HHHH',
                       encode_u16(position, -profile.position, profile.position),
                       encode_u16(velocity, -profile.velocity, profile.velocity),
                       encode_u16(torque, -profile.torque, profile.torque),
                       min(max(int(round(temperature * 10.0)), 0), 65535))
    return Frame(_id(TYPE_FEEDBACK, area, host_id), data)


def decode_feedback(frame, profile):
    if frame.type != TYPE_FEEDBACK:
        return None
    p, v, t, temp = struct.unpack('>HHHH', frame.data)
    area = frame.area
    return Feedback(area & 0xFF, frame.destination, (area >> 14) & 0x03, (area >> 8) & 0x3F,
                    decode_u16(p, -profile.position, profile.position),
                    decode_u16(v, -profile.velocity, profile.velocity),
                    decode_u16(t, -profile.torque, profile.torque),
                    temp * 0.1)


def make_param_reply(motor_id, host_id, index, value):
    return Frame(_id(TYPE_READ_PARAM, motor_id, host_id),
                 struct.pack('<H', index) + bytes(2) + param_pack(index, value))


def make_param_refusal(motor_id, host_id, index):
    """Reply of a motor that does not know a parameter: status 1 in bits 16 to 23."""
    return Frame(_id(TYPE_READ_PARAM, 1 << 8 | motor_id, host_id), struct.pack('<H', index) + bytes(6))


def decode_param_reply(frame):
    """(motor id, host id, index, value) of a successful parameter reply, else None."""
    if frame.type != TYPE_READ_PARAM or (frame.area >> 8) != 0:
        return None
    index = struct.unpack('<H', frame.data[:2])[0]
    return frame.area & 0xFF, frame.destination, index, param_unpack(index, frame.data[4:8])


def make_id_reply(motor_id, unique_id):
    return Frame(_id(TYPE_GET_ID, motor_id, BROADCAST_REPLY), struct.pack('<Q', unique_id))


def decode_id_reply(frame):
    if frame.type != TYPE_GET_ID or frame.destination != BROADCAST_REPLY:
        return None
    return frame.area & 0xFF, struct.unpack('<Q', frame.data)[0]
