"""Motorless simulation of the gripper with an XL330 in current-based position mode.

Quasi-static model: the servo moves towards its goal at the profile velocity as long as
the available force at the goal current exceeds the load. Against an object, the pads
or the open end stop it stalls and reports its goal current. The Tr8x2 screw is
self-locking, so a lower goal current never lets the fingers spring back.

The simulated "true" drive uses a different screw efficiency than the driver's default
model on purpose, so tests see a realistic uncalibrated error.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, List, Optional

from .backend import MAX_CURRENT_LIMIT_MA, ServoState
from .force_model import DriveParameters, model_force_per_finger
from .kinematics import (LEAD_MM, PULSES_PER_REV, S_MAX_MECH, S_MIN_MECH, S_STOP, EncoderMap,
                         mechanical_advantage)


class SimClock:
    """Virtual time; ``sleep`` advances the registered simulations."""

    def __init__(self) -> None:
        self._t = 0.0
        self._listeners: List[Callable[[float], None]] = []

    def attach(self, step: Callable[[float], None]) -> None:
        self._listeners.append(step)

    def now(self) -> float:
        return self._t

    def sleep(self, seconds: float) -> None:
        self._t += seconds
        for step in self._listeners:
            step(seconds)


@dataclass
class SimWorld:
    object_width_mm: Optional[float] = None
    object_stiffness: float = 60.0      # N per mm and finger
    pad_stiffness: float = 40.0         # pads pressing each other, N/mm per finger
    stop_stiffness: float = 2000.0      # open end stop
    stop_enabled: bool = True
    temperature_c: int = 35
    voltage_v: float = 5.0

    def load(self, s: float) -> float:
        """Force per finger that resists closing (+) or opening (-) at finger travel s."""
        force = 0.0
        if self.object_width_mm is not None and s < self.object_width_mm / 2:
            force += self.object_stiffness * (self.object_width_mm / 2 - s)
        if s < 0:
            force += self.pad_stiffness * -s
        if self.stop_enabled and s > S_STOP:
            force -= self.stop_stiffness * (s - S_STOP)
        return force


TRUE_DRIVE = DriveParameters(screw_efficiency=0.38)


class SimServo:
    """Implements :class:`homemy_gripper.backend.ServoBackend` without hardware."""

    def __init__(self, clock: SimClock, world: Optional[SimWorld] = None, *,
                 drive: DriveParameters = TRUE_DRIVE, close_sign: int = -1,
                 stop_position: int = 12345, start_finger_travel: float = 20.0,
                 quiescent_ma: float = 25.0, free_running_ma: float = 80.0) -> None:
        self.world = world or SimWorld()
        self.drive = drive
        self._map = EncoderMap(stop_position, close_sign)
        self.stop_position = stop_position
        self.s = start_finger_travel
        self.quiescent_ma = quiescent_ma
        self.free_running_ma = free_running_ma
        self.hardware_error = 0
        self.mode_configured = False
        self.torque = False
        self.current_limit = MAX_CURRENT_LIMIT_MA
        self.goal_current = 0.0
        self.goal_position = self._map.position_for_finger_travel(self.s)
        self.rpm = 30.0
        self._current = quiescent_ma
        self._velocity = 0.0
        self._moving = False
        clock.attach(self.step)

    # --- physics ---------------------------------------------------------------------
    def available_force(self, s: float) -> float:
        return model_force_per_finger(min(self.goal_current, self.current_limit), s, self.drive,
                                      self.world.voltage_v, self.quiescent_ma)

    def true_force(self) -> float:
        """Force per finger the object (or pads) currently feel; the 'scale' reading."""
        return max(self.world.load(self.s), 0.0)

    def step(self, dt: float) -> None:
        old_position = self._map.position_for_finger_travel(self.s)
        if not self.torque or self.hardware_error:
            self._current, self._velocity, self._moving = self.quiescent_ma, 0.0, False
            return
        target = min(max(self._map.finger_travel(self.goal_position), S_MIN_MECH), S_MAX_MECH)
        direction = -1.0 if target < self.s else 1.0
        nut_speed = self.rpm / 60.0 * LEAD_MM                       # mm/s
        ds_max = nut_speed / mechanical_advantage(self.s) * dt
        step = min(ds_max, abs(target - self.s))
        candidate = self.s + direction * step
        available = self.available_force(candidate)
        # load against the motion: closing is resisted by +load, opening by -load
        resisting = self.world.load(candidate) if direction < 0 else -self.world.load(candidate)
        stalled = False
        if step <= 1e-9:
            pass
        elif resisting <= available:
            self.s = candidate
        else:
            lo, hi = self.s, candidate                                 # find equilibrium
            for _ in range(40):
                mid = 0.5 * (lo + hi)
                load = self.world.load(mid) if direction < 0 else -self.world.load(mid)
                if load <= available:
                    lo = mid
                else:
                    hi = mid
            self.s = lo
            stalled = True
        new_position = self._map.position_for_finger_travel(self.s)
        self._velocity = (new_position - old_position) / PULSES_PER_REV / dt * 60.0
        self._moving = abs(self._velocity) > 0.5
        load_now = max(self.world.load(self.s) if direction < 0 else -self.world.load(self.s), 0.0)
        if stalled or (load_now > 0 and not self._moving and abs(target - self.s) > 0.01):
            self._current = self.goal_current
        elif self._moving:
            self._current = self.free_running_ma
        else:
            self._current = self.quiescent_ma

    # --- ServoBackend ----------------------------------------------------------------
    def configure(self, current_limit_ma: int) -> None:
        self.torque = False
        self.mode_configured = True
        self.current_limit = current_limit_ma

    def set_torque(self, enabled: bool) -> None:
        if enabled and not self.mode_configured:
            raise RuntimeError("configure() must run before torque on")
        self.torque = enabled

    def set_goal_current(self, current_ma: int) -> None:
        self.goal_current = float(current_ma)

    def set_profile_velocity(self, rpm: float) -> None:
        self.rpm = rpm

    def set_goal_position(self, position: int) -> None:
        self.goal_position = position

    def read_state(self) -> ServoState:
        return ServoState(position=self._map.position_for_finger_travel(self.s),
                          velocity_rpm=self._velocity, current_ma=self._current,
                          moving=self._moving, voltage_v=self.world.voltage_v,
                          temperature_c=self.world.temperature_c,
                          hardware_error=self.hardware_error)

    def reboot(self) -> None:
        self.hardware_error = 0
        self.torque = False

    def close(self) -> None:
        pass
