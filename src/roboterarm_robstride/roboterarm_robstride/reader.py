"""Read joint angles without releasing a motor. No ROS dependency.

The reader asks every motor for single parameters (type 17) and nothing else.
Every outgoing frame passes ReadOnlyGate, which refuses all other frame types.
A motor is never enabled, never commanded and never written to from here.
"""
from dataclasses import dataclass, field

from . import protocol as p

ALLOWED_TYPES = frozenset({p.TYPE_GET_ID, p.TYPE_READ_PARAM})


class NotReadOnly(Exception):
    pass


class ReadOnlyGate:
    """The only way out to the bus for the reader. Counts what it lets through."""

    def __init__(self, send):
        self._send = send
        self.sent = {}

    def send(self, frame):
        if frame.type not in ALLOWED_TYPES:
            raise NotReadOnly(f'frame type {frame.type} ({p.TYPE_NAMES.get(frame.type, "?")}) is not a read')
        self.sent[frame.type] = self.sent.get(frame.type, 0) + 1
        self._send(frame)


@dataclass
class JointReading:
    position: float = float('nan')
    velocity: float = float('nan')
    voltage: float = float('nan')
    position_time: float = float('-inf')
    velocity_time: float = float('-inf')
    replies: int = 0


@dataclass
class Reader:
    config: object
    send: object
    readings: dict = field(default_factory=dict)

    def __post_init__(self):
        self.gate = self.send if isinstance(self.send, ReadOnlyGate) else ReadOnlyGate(self.send)
        self.readings = {j.name: JointReading() for j in self.config.joints}
        self._cycle = 0

    def poll(self):
        """Ask every motor for its angle and speed; every 25th round also for the supply voltage."""
        host = self.config.reader_host_id
        for joint in self.config.joints:
            self.gate.send(p.make_read_param(joint.can_id, host, p.PARAM_MECH_POS))
            self.gate.send(p.make_read_param(joint.can_id, host, p.PARAM_MECH_VEL))
            if self._cycle % 25 == 0:
                self.gate.send(p.make_read_param(joint.can_id, host, p.PARAM_VBUS))
        self._cycle += 1

    def on_frame(self, frame, now):
        """Take a frame from the bus. Returns True if it was a reply for this reader."""
        reply = p.decode_param_reply(frame)
        if reply is None:
            return False
        motor_id, host_id, index, value = reply
        joint = self.config.by_can_id(motor_id)
        if joint is None or host_id != self.config.reader_host_id:
            return False
        reading = self.readings[joint.name]
        reading.replies += 1
        if index == p.PARAM_MECH_POS:
            reading.position, reading.position_time = joint.joint_position(value), now
        elif index == p.PARAM_MECH_VEL:
            reading.velocity, reading.velocity_time = joint.joint_velocity(value), now
        elif index == p.PARAM_VBUS:
            reading.voltage = value
        return True

    def stale(self, now, max_age):
        """Names of the joints without a fresh angle."""
        return [name for name, r in self.readings.items() if now - r.position_time > max_age]
