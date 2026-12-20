"""Calibration with a scale clamped between the pads.

The scale sees the force of one pad, i.e. the force per finger. Each step grasps the
scale with a fixed goal current, reads the scale, and reopens a little.
"""

from __future__ import annotations

import statistics
from typing import Callable, List, Sequence, Tuple

from .force_model import Calibration
from .gripper import Gripper, GripperError, GripState, GripStatus

GRAMS_TO_NEWTON = 9.81 / 1000.0
DEFAULT_CURRENTS_MA = (200, 400, 600, 800, 1000)


def run_calibration(gripper: Gripper, currents_ma: Sequence[float],
                    read_force_per_finger: Callable[[float, GripStatus], float],
                    reopen_margin_mm: float = 10.0, note: str = "") -> Calibration:
    """Grasp at each current, ask ``read_force_per_finger`` for the scale value (N)."""
    points: List[Tuple[float, float]] = []
    travels: List[float] = []
    for current in currents_ma:
        status = gripper.grasp(current_ma=current)
        if status.state != GripState.GRASPED:
            raise GripperError(f"no grasp at {current} mA: {status.state.value} ({status.detail})")
        force = read_force_per_finger(current, status)
        points.append((status.grasp_current_ma, force))
        travels.append(status.opening_mm / 2.0)
        gripper.open(status.opening_mm + reopen_margin_mm)
    return Calibration(points=points, finger_travel=statistics.mean(travels), note=note)
