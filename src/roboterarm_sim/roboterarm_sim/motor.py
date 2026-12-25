"""One simulated RobStride motor on the bus: protocol, modes, watchdog. No ROS dependency.

The motor answers the frames the driver and the reader send. It does not move
by itself: FakeArm sets position and velocity and asks for the motor torque.

After power-on it knows its angle only within one turn, like the real one, and counts on from there.
Where that turn begins is zero_sta: 0 (factory) 0 to 360 degrees, 1 -180 to 180 degrees.
A new FakeMotor has had power since the arm hung at zero, so it still knows its turns.

Number, zero and written parameters apply at once, but without power only what the save command stored survives.

Assumptions that the manual does not settle and hardware has to confirm:
  - with a fault set the motor is in Reset and an enable frame does not start it
  - number, zero and written parameters are lost at power-off, the watchdog is then off again
  - the save command stores all of them, also a lowered torque limit
  - only the operation control mode (run_mode 0) is modelled
  - zero_sta works as the manual describes it (A2 measures how the motor counts)
"""
import math

from roboterarm_robstride import protocol as p


class FakeMotor:
    def __init__(self, can_id, profile, temperature=30.0, voltage=48.0, unique_id=None, zero_sta=1):
        self.can_id = can_id
        self.profile = profile
        self.temperature = temperature
        self.voltage = voltage
        self.unique_id = unique_id if unique_id is not None else 0x5253000000000000 | can_id
        self.powered = True
        self.position = 0.0        # motor output angle as the encoder sees it, rad
        self.velocity = 0.0
        self.torque = 0.0          # torque applied in the last physics step, Nm
        self.lost = 0.0            # whole turns the motor forgot when it was switched off, rad
        self.stored_id = can_id    # these three survive without power
        self.stored_zero = 0.0     # encoder angle that is reported as zero
        self.stored = {p.PARAM_CAN_TIMEOUT: 0, p.PARAM_LIMIT_TORQUE: profile.torque, p.PARAM_ZERO_STA: zero_sta}
        self.counts = {}
        self._reset_volatile()

    def _reset_volatile(self):
        self.mode = p.MODE_RESET
        self.faults = 0
        self.command = None
        self.last_host = 0xFD
        self.last_command_time = 0.0
        self.can_id, self.zero = self.stored_id, self.stored_zero
        self.params = {p.PARAM_RUN_MODE: 0, **self.stored}

    # ---- what the test bench can do to the motor ---------------------------------------

    def set_power(self, on):
        if on and not self.powered:
            self._reset_volatile()
            turns = (self.position - self.zero) / math.tau
            self.lost = math.tau * math.floor(turns + (0.5 if self.stored[p.PARAM_ZERO_STA] else 0.0))
            self.params[p.PARAM_LOC_REF] = self.reported_position       # as the real motor does, seen on 2026-12-25
        if not on:
            self.mode = p.MODE_RESET
            self.command = None
        self.powered = on

    def set_fault(self, bits):
        self.faults = bits & 0x3F
        if self.faults:
            self.mode = p.MODE_RESET
            self.command = None

    @property
    def reported_position(self):
        return self.position - self.zero - self.lost

    # ---- bus ---------------------------------------------------------------------------

    def feedback(self):
        return p.make_feedback(self.can_id, self.last_host, self.profile, self.mode, self.faults,
                               self.reported_position, self.velocity, self.torque, self.temperature)

    def handle(self, frame, now):
        """Frames the motor sends in reply to one frame from the bus."""
        if not self.powered or frame.destination != self.can_id:
            return []
        kind = frame.type
        self.counts[kind] = self.counts.get(kind, 0) + 1
        host = frame.area & 0xFF
        if kind == p.TYPE_GET_ID:
            return [p.make_id_reply(self.can_id, self.unique_id)]
        if kind == p.TYPE_READ_PARAM:
            index = int.from_bytes(frame.data[:2], 'little')
            if index not in p.PARAMS:
                return [p.make_param_refusal(self.can_id, host, index)]
            return [p.make_param_reply(self.can_id, host, index, self._read(index))]
        if kind == p.TYPE_MOTION:
            if self.mode == p.MODE_RUN:
                self.command = p.decode_motion(frame, self.profile)
                self.last_command_time = now
            return [self.feedback()]
        self.last_host = host
        if kind == p.TYPE_ENABLE:
            if not self.faults:
                self.mode = p.MODE_RUN
                self.command = None
                self.last_command_time = now
        elif kind == p.TYPE_STOP:
            self.mode = p.MODE_RESET
            self.command = None
            if frame.data[0] == 1:
                self.faults = 0
        elif kind == p.TYPE_SET_ZERO:
            self.zero, self.lost = self.position, 0.0
        elif kind == p.TYPE_SET_CAN_ID:
            self.can_id = frame.area >> 8
            return [p.make_id_reply(self.can_id, self.unique_id)]
        elif kind == p.TYPE_SAVE:
            if frame.data == p.SAVE_DATA:
                self.stored_id, self.stored_zero = self.can_id, self.zero
                self.stored = {index: self.params[index] for index in self.stored}
        elif kind == p.TYPE_WRITE_PARAM:
            index = int.from_bytes(frame.data[:2], 'little')
            if index in p.PARAMS and p.PARAMS[index][2]:
                self.params[index] = p.param_unpack(index, frame.data[4:8])
        else:
            return []
        return [self.feedback()]

    def _read(self, index):
        if index == p.PARAM_MECH_POS:
            return self.reported_position
        if index == p.PARAM_MECH_VEL:
            return self.velocity
        if index == p.PARAM_VBUS:
            return self.voltage
        return self.params.get(index, 0)

    def tick(self, now):
        """Watchdog: without a fresh command the motor leaves Run. Returns the frames it then sends."""
        timeout = self.params[p.PARAM_CAN_TIMEOUT]
        if self.powered and self.mode == p.MODE_RUN and timeout and \
                now - self.last_command_time >= timeout / p.WATCHDOG_TICKS_PER_SECOND:
            self.mode = p.MODE_RESET
            self.command = None
            return [self.feedback()]
        return []

    def drive_torque(self):
        """Torque the motor produces right now at its output, Nm."""
        if not self.powered or self.mode != p.MODE_RUN or self.command is None:
            return 0.0
        c = self.command
        torque = c.kp * (c.position - self.reported_position) + c.kd * (c.velocity - self.velocity) + c.torque
        limit = min(self.params[p.PARAM_LIMIT_TORQUE], self.profile.torque)
        return min(max(torque, -limit), limit)
