"""Grip-force estimate from the XL330 current (sensorless, no extra hardware).

Chain: servo current -> motor torque -> Tr8x2 axial force -> linkage -> force per finger.

The XL330 measures current at its supply input, not in the motor phases. While the
gripper is stalled against an object the motor delivers no mechanical power, so the
supply current is roughly ``I_phase**2 * R / V``. Torque follows the phase current, so
torque grows with the square root of the reported current, not linearly. Which model
fits the real servo is an assumption until a calibration (see :class:`Calibration`)
replaces it with measured values.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import List, Optional, Tuple

from .kinematics import LEAD_MM, TRAVEL, mechanical_advantage

STALL_MODEL_INPUT = "input"     # XL330: current measured at the supply input
STALL_MODEL_PHASE = "phase"     # current proportional to torque (other X-series servos)


@dataclass(frozen=True)
class DriveParameters:
    """Servo and screw parameters. Defaults: XL330-M077-T at 5 V, greased Tr8x2."""

    stall_torque_nm: float = 0.215
    stall_current_a: float = 1.47
    nominal_voltage_v: float = 5.0
    screw_efficiency: float = 0.41       # 0.36 (mu 0.15) .. 0.46 (mu 0.10)
    linkage_efficiency: float = 0.90
    lead_mm: float = LEAD_MM
    current_sensing: str = STALL_MODEL_INPUT

    @property
    def torque_constant(self) -> float:
        return self.stall_torque_nm / self.stall_current_a

    @property
    def winding_resistance(self) -> float:
        return self.nominal_voltage_v / self.stall_current_a


def model_force_per_finger(current_ma: float, finger_travel: float, drive: DriveParameters,
                           voltage_v: Optional[float] = None, quiescent_ma: float = 0.0) -> float:
    """Force per finger (N) while the motor stalls at ``current_ma``."""
    voltage = voltage_v or drive.nominal_voltage_v
    i_in = max(current_ma - quiescent_ma, 0.0) / 1000.0
    if drive.current_sensing == STALL_MODEL_INPUT:
        i_phase = min(math.sqrt(i_in * voltage / drive.winding_resistance),
                      voltage / drive.winding_resistance)
    else:
        i_phase = i_in
    torque = drive.torque_constant * i_phase
    axial = 2.0 * math.pi * drive.screw_efficiency * torque / (drive.lead_mm / 1000.0)
    return axial * mechanical_advantage(finger_travel) / 2.0 * drive.linkage_efficiency


def model_current_for_force(force_n: float, finger_travel: float, drive: DriveParameters,
                            voltage_v: Optional[float] = None, quiescent_ma: float = 0.0) -> float:
    """Inverse of :func:`model_force_per_finger` (mA)."""
    voltage = voltage_v or drive.nominal_voltage_v
    axial = 2.0 * max(force_n, 0.0) / (mechanical_advantage(finger_travel) * drive.linkage_efficiency)
    torque = axial * (drive.lead_mm / 1000.0) / (2.0 * math.pi * drive.screw_efficiency)
    i_phase = torque / drive.torque_constant
    if drive.current_sensing == STALL_MODEL_INPUT:
        i_in = i_phase ** 2 * drive.winding_resistance / voltage
    else:
        i_in = i_phase
    return quiescent_ma + i_in * 1000.0


@dataclass
class Calibration:
    """Measured force per finger against stall current, taken with a scale between the pads.

    ``points`` are ``(current_ma, force_per_finger_n)``. ``finger_travel`` is the finger
    travel at which they were measured; other openings are scaled with the linkage ratio.
    """

    points: List[Tuple[float, float]]
    finger_travel: float
    note: str = ""
    model: str = field(default="piecewise-linear")

    def __post_init__(self) -> None:
        pts = sorted((float(c), float(f)) for c, f in self.points)
        if len(pts) < 2:
            raise ValueError("a calibration needs at least two points")
        for (c0, f0), (c1, f1) in zip(pts, pts[1:]):
            if c1 <= c0 or f1 <= f0:
                raise ValueError("force must rise strictly with current; repeat the measurement")
        self.points = pts

    def _scale(self, finger_travel: float) -> float:
        return mechanical_advantage(finger_travel) / mechanical_advantage(self.finger_travel)

    def force(self, current_ma: float, finger_travel: float) -> float:
        return max(_interp(current_ma, self.points), 0.0) * self._scale(finger_travel)

    def current(self, force_n: float, finger_travel: float) -> float:
        inverse = [(f, c) for c, f in self.points]
        return _interp(force_n / self._scale(finger_travel), inverse)

    def save(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(asdict(self), indent=2) + "\n", encoding="utf-8")

    @classmethod
    def load(cls, path: Path) -> "Calibration":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls(points=[tuple(p) for p in data["points"]], finger_travel=data["finger_travel"],
                   note=data.get("note", ""), model=data.get("model", "piecewise-linear"))


def _interp(x: float, pts: List[Tuple[float, float]]) -> float:
    """Piecewise-linear interpolation with linear extrapolation at both ends."""
    if x <= pts[0][0]:
        (x0, y0), (x1, y1) = pts[0], pts[1]
    elif x >= pts[-1][0]:
        (x0, y0), (x1, y1) = pts[-2], pts[-1]
    else:
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            if x0 <= x <= x1:
                break
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


class ForceEstimator:
    """Uses the calibration when present, otherwise the physical model."""

    def __init__(self, drive: Optional[DriveParameters] = None,
                 calibration: Optional[Calibration] = None) -> None:
        self.drive = drive or DriveParameters()
        self.calibration = calibration

    @property
    def calibrated(self) -> bool:
        return self.calibration is not None

    def force_per_finger(self, current_ma: float, finger_travel: float,
                         voltage_v: Optional[float] = None, quiescent_ma: float = 0.0) -> float:
        if self.calibration:
            return self.calibration.force(current_ma, finger_travel)
        return model_force_per_finger(current_ma, finger_travel, self.drive, voltage_v, quiescent_ma)

    def current_for_force(self, force_n: float, finger_travel: float = TRAVEL / 2,
                          voltage_v: Optional[float] = None, quiescent_ma: float = 0.0) -> float:
        if self.calibration:
            return self.calibration.current(force_n, finger_travel)
        return model_current_for_force(force_n, finger_travel, self.drive, voltage_v, quiescent_ma)
