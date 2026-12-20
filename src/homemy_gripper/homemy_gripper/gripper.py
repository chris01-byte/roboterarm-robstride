"""Grasp check with sensorless force feedback for the 85 mm XL330 gripper.

The servo runs in current-based position mode: the goal position is "closed", the goal
current limits the grip force. After the servo stops, position and current tell
whether the gripper holds something (see :class:`GripState`). The result fields mirror
``control_msgs/action/GripperCommand`` (position, effort, stalled, reached_goal).
"""

from __future__ import annotations

import statistics
from dataclasses import dataclass, replace
from enum import Enum
from typing import List, Optional

from .backend import Clock, RealClock, ServoBackend, ServoState, describe_hardware_error
from .force_model import ForceEstimator
from .kinematics import PULSES_PER_REV, TRAVEL, EncoderMap


class GripState(str, Enum):
    UNREFERENCED = "unreferenced"   # encoder not yet tied to the open end stop
    IDLE = "idle"                   # referenced, open or at rest, nothing held
    EMPTY = "empty"                 # closed without an object: pads touch each other
    GRASPED = "grasped"             # stopped before closing, current at the limit
    LOST = "lost"                   # closed further while holding: object slipped out
    ERROR = "error"                 # blocked, timeout, servo hardware error, overtemperature


class GripperError(RuntimeError):
    pass


@dataclass(frozen=True)
class GripperConfig:
    close_sign: int                          # +1/-1, verify on the real gripper first
    max_current_ma: int = 1000
    homing_current_ma: int = 250
    open_current_ma: int = 300
    hold_current_ma: int = 150               # after grasping; the screw is self-locking
    min_grasp_current_ma: int = 100
    approach_velocity_rpm: float = 60.0
    homing_velocity_rpm: float = 30.0
    open_opening_mm: float = 85.0
    empty_opening_mm: float = 1.5            # at or below: pads touch each other
    close_target_finger_travel: float = -1.0  # aim past pad contact so an empty grasp stalls
    grasp_current_ratio: float = 0.6         # stalled with current >= ratio * goal => loaded
    slip_opening_mm: float = 3.0             # closing further while holding => lost
    position_tolerance_pulses: int = 40
    settle_s: float = 0.15
    min_motion_s: float = 0.3
    move_timeout_s: float = 15.0
    homing_max_revolutions: float = 8.0
    poll_s: float = 0.01
    still_rpm: float = 0.5
    max_temperature_c: int = 65

    def __post_init__(self) -> None:
        if self.close_sign not in (-1, 1):
            raise ValueError("close_sign must be +1 or -1 (determine it with the 'richtung' check)")
        if not 0 < self.hold_current_ma <= self.max_current_ma <= 1470:
            raise ValueError("currents must satisfy 0 < hold <= max <= 1470 mA")


@dataclass(frozen=True)
class GripStatus:
    state: GripState
    opening_mm: Optional[float]
    force_n: Optional[float]           # estimated force per finger at the moment of grasping
    grasp_current_ma: Optional[float]  # settled current at that moment
    force_calibrated: bool
    goal_current_ma: float
    current_ma: float
    stalled: bool                      # GripperCommand: stopped by the object
    reached_goal: bool                 # GripperCommand: reached the commanded position
    temperature_c: int
    detail: str = ""


class Gripper:
    def __init__(self, servo: ServoBackend, config: GripperConfig,
                 estimator: Optional[ForceEstimator] = None, clock: Optional[Clock] = None) -> None:
        self.servo = servo
        self.config = config
        self.estimator = estimator or ForceEstimator()
        self.clock = clock or RealClock()
        self.encoder: Optional[EncoderMap] = None
        self.state = GripState.UNREFERENCED
        self._goal_current = 0.0
        self._grip_opening: Optional[float] = None
        self._grip_force: Optional[float] = None
        self._grip_current: Optional[float] = None
        self._quiescent_ma = 0.0
        self._detail = ""

    # --- helpers ---------------------------------------------------------------------
    def _opening(self, st: ServoState) -> Optional[float]:
        return self.encoder.opening_mm(st.position) if self.encoder else None

    def _set_goal_current(self, current_ma: float) -> None:
        current = int(round(min(max(current_ma, 1), self.config.max_current_ma)))
        self.servo.set_goal_current(current)
        self._goal_current = current

    def _fail(self, detail: str) -> GripStatus:
        self.state = GripState.ERROR
        self._detail = detail
        return self.status()

    def _wait_until_stopped(self, goal: int, timeout_s: float) -> tuple:
        """Poll until the servo stands still (or reached ``goal``). Returns (ok, samples)."""
        cfg = self.config
        start = self.clock.now()
        still_since: Optional[float] = None
        samples: List[ServoState] = []
        while True:
            self.clock.sleep(cfg.poll_s)
            st = self.servo.read_state()
            samples.append(st)
            if st.hardware_error:
                return False, samples
            now = self.clock.now()
            reached = abs(st.position - goal) <= cfg.position_tolerance_pulses
            still = abs(st.velocity_rpm) <= cfg.still_rpm and not st.moving
            if not still:
                still_since = None
            elif still_since is None:
                still_since = now
            if now - start >= cfg.min_motion_s and still_since is not None \
                    and (reached or now - still_since >= cfg.settle_s):
                return True, samples
            if now - start > timeout_s:
                return False, samples

    def _settled_current(self, samples: List[ServoState]) -> float:
        tail = samples[-max(3, int(self.config.settle_s / self.config.poll_s)):]
        return statistics.median(s.current_ma for s in tail)

    def _require_reference(self) -> None:
        if self.encoder is None:
            raise GripperError("gripper is not referenced; run reference() first")

    # --- public API ------------------------------------------------------------------
    def start(self) -> None:
        """Configure the servo (current-based position mode) and enable torque."""
        self.servo.configure(self.config.max_current_ma)
        self.servo.set_profile_velocity(self.config.homing_velocity_rpm)
        st = self.servo.read_state()
        self.servo.set_goal_position(st.position)       # hold where it is
        self._set_goal_current(self.config.homing_current_ma)
        self.servo.set_torque(True)

    def reference(self) -> GripStatus:
        """Drive to the open end stop with low current and tie the encoder to it."""
        cfg = self.config
        self.encoder = None
        self.state = GripState.UNREFERENCED
        st = self.servo.read_state()
        if st.hardware_error:
            return self._fail(f"servo hardware error: {describe_hardware_error(st.hardware_error)}")
        travel = int(cfg.homing_max_revolutions * PULSES_PER_REV)
        goal = st.position - cfg.close_sign * travel
        self.servo.set_profile_velocity(cfg.homing_velocity_rpm)
        self._set_goal_current(cfg.homing_current_ma)
        self.servo.set_goal_position(goal)
        timeout = cfg.homing_max_revolutions / (cfg.homing_velocity_rpm / 60.0) + 3.0
        ok, samples = self._wait_until_stopped(goal, timeout)
        last = samples[-1]
        if not ok or abs(last.position - goal) <= cfg.position_tolerance_pulses:
            self.servo.set_goal_position(last.position)
            return self._fail("open end stop not found (no stall within the homing travel)")
        if self._settled_current(samples) < cfg.grasp_current_ratio * self._goal_current:
            self.servo.set_goal_position(last.position)
            return self._fail("stopped without load while homing (not the end stop)")
        # Note: a wrong close_sign is not detectable here, because the pads and the
        # open end stop are both hard ends of the same stroke. The CLI asks a person
        # to confirm that the gripper stands wide open after referencing.
        self.encoder = EncoderMap(last.position, cfg.close_sign)
        self.state = GripState.IDLE
        self._detail = "referenced at the open end stop"
        return self.open(cfg.open_opening_mm)

    def open(self, opening_mm: Optional[float] = None) -> GripStatus:
        self._require_reference()
        cfg = self.config
        opening = cfg.open_opening_mm if opening_mm is None else opening_mm
        s = min(max(opening / 2.0, 0.0), TRAVEL)
        goal = self.encoder.position_for_finger_travel(s)
        self.servo.set_profile_velocity(cfg.approach_velocity_rpm)
        self._set_goal_current(cfg.open_current_ma)
        self.servo.set_goal_position(goal)
        ok, samples = self._wait_until_stopped(goal, cfg.move_timeout_s)
        last = samples[-1]
        if last.hardware_error:
            return self._fail(f"servo hardware error: {describe_hardware_error(last.hardware_error)}")
        if not ok or abs(last.position - goal) > cfg.position_tolerance_pulses:
            self.servo.set_goal_position(last.position)
            return self._fail("could not reach the open position (blocked, or wrong close_sign)")
        self.state = GripState.IDLE
        self._grip_opening = None
        self._grip_force = None
        self._detail = f"open {2 * s:.1f} mm"
        return self.status()

    def grasp(self, force_n: Optional[float] = None, current_ma: Optional[float] = None) -> GripStatus:
        """Close until the object stops the fingers. Give a force per finger (N) or a current."""
        self._require_reference()
        if self.state == GripState.ERROR:
            raise GripperError("gripper is in ERROR; open or re-reference first")
        cfg = self.config
        rest = [self.servo.read_state() for _ in range(5)]
        if self.state in (GripState.IDLE, GripState.EMPTY):
            self._quiescent_ma = statistics.median(s.current_ma for s in rest)
        voltage = rest[-1].voltage_v
        if current_ma is None:
            if force_n is None or force_n <= 0:
                raise ValueError("give a positive force_n or current_ma")
            current_ma = self.estimator.current_for_force(force_n, voltage_v=voltage,
                                                          quiescent_ma=self._quiescent_ma)
        note = ""
        if current_ma < cfg.min_grasp_current_ma:
            current_ma, note = cfg.min_grasp_current_ma, " (raised to the minimum grasp current)"
        if current_ma > cfg.max_current_ma:
            current_ma, note = cfg.max_current_ma, " (limited to the maximum current)"
        goal = self.encoder.position_for_finger_travel(cfg.close_target_finger_travel)
        self.servo.set_profile_velocity(cfg.approach_velocity_rpm)
        self._set_goal_current(current_ma)
        self.servo.set_goal_position(goal)
        ok, samples = self._wait_until_stopped(goal, cfg.move_timeout_s)
        last = samples[-1]
        if last.hardware_error:
            return self._fail(f"servo hardware error: {describe_hardware_error(last.hardware_error)}")
        if not ok:
            self.servo.set_goal_position(last.position)
            return self._fail("timeout while closing")
        opening = self._opening(last)
        current = self._settled_current(samples)
        if opening <= cfg.empty_opening_mm:
            self.state = GripState.EMPTY
            self._detail = "closed without an object" + note
            self._grip_force = None
            self._set_goal_current(min(cfg.hold_current_ma, self._goal_current))
            return self.status()
        if current < cfg.grasp_current_ratio * self._goal_current:
            self.servo.set_goal_position(last.position)
            return self._fail("stopped before closing without load (jammed?)")
        s = self.encoder.finger_travel(last.position)
        self._grip_force = self.estimator.force_per_finger(current, s, last.voltage_v, self._quiescent_ma)
        self._grip_current = current
        self._grip_opening = opening
        self.state = GripState.GRASPED
        self._detail = "object held" + note
        self._set_goal_current(min(cfg.hold_current_ma, self._goal_current))
        return self.status()

    def monitor(self) -> GripStatus:
        """Call periodically while holding: detects a lost object, errors and overtemperature."""
        st = self.servo.read_state()
        if st.hardware_error:
            return self._fail(f"servo hardware error: {describe_hardware_error(st.hardware_error)}")
        if st.temperature_c >= self.config.max_temperature_c:
            self.servo.set_torque(False)       # the self-locking screw keeps the grip
            return self._fail(f"servo too hot ({st.temperature_c} C); torque off")
        if self.state == GripState.GRASPED and self.encoder is not None:
            opening = self._opening(st)
            if opening <= self.config.empty_opening_mm or \
                    opening < self._grip_opening - self.config.slip_opening_mm:
                self.state = GripState.LOST
                self._detail = f"object lost: closed from {self._grip_opening:.1f} to {opening:.1f} mm"
        return self.status()

    def status(self) -> GripStatus:
        st = self.servo.read_state()
        holding = self.state == GripState.GRASPED
        return GripStatus(
            state=self.state,
            opening_mm=self._opening(st),
            force_n=self._grip_force if holding else None,
            grasp_current_ma=self._grip_current if holding else None,
            force_calibrated=self.estimator.calibrated,
            goal_current_ma=self._goal_current,
            current_ma=st.current_ma,
            stalled=holding,
            reached_goal=self.state in (GripState.EMPTY, GripState.IDLE),
            temperature_c=st.temperature_c,
            detail=self._detail,
        )

    def stop(self) -> None:
        """Torque off. The self-locking screw keeps fingers and grip where they are."""
        self.servo.set_torque(False)


def with_close_sign(config: GripperConfig, close_sign: int) -> GripperConfig:
    return replace(config, close_sign=close_sign)


__all__ = ["Gripper", "GripperConfig", "GripperError", "GripState", "GripStatus", "with_close_sign"]
