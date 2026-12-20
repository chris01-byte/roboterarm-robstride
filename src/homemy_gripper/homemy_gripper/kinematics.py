"""Kinematics of the 85 mm two-finger gripper (hardware/gripper/85mm-xl330).

Pure functions without hardware access. The values mirror ``Skripte/greifer_modell.py``
(Tr8x2 state). Conventions:

* ``s`` is the travel of each finger from closed (0) towards open, in mm. The opening
  between the pads is ``2 * s``. Negative ``s`` means the pads press into each other.
* The nut carriage height ``C_z`` rises while the gripper closes.
* The servo drives a Tr8x2 lead screw directly: one revolution moves the nut 2 mm.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# Linkage geometry (mm, rad), identical to greifer_modell.py
LINK_LENGTH = 48.0
PIVOT_INNER = (20.5, 0.0)
LEVER_ARM = 14.0
LEVER_ANGLE_MID = math.radians(180.0)
LUG_X = 9.5
ROD_LENGTH = 13.5
FINGER_JOINT_X_CLOSED = 7.9
TRAVEL = 42.5            # finger travel for 85 mm opening
S_MIN_MECH = -2.5        # pads pressed together
S_MAX_MECH = 46.5        # beyond the open end stop
S_STOP = 45.5            # outer link rests on the housing: end stop "open"

LEAD_MM = 2.0
PULSES_PER_REV = 4096

_THETA_CLOSED = math.asin((FINGER_JOINT_X_CLOSED - PIVOT_INNER[0]) / LINK_LENGTH)
_THETA_OPEN = math.asin((FINGER_JOINT_X_CLOSED + TRAVEL - PIVOT_INNER[0]) / LINK_LENGTH)
_GAMMA = LEVER_ANGLE_MID + math.pi / 2 - 0.5 * (_THETA_CLOSED + _THETA_OPEN)


def nut_height(s: float) -> float:
    """Carriage height C_z (mm) for finger travel ``s`` (mm)."""
    theta = math.asin((FINGER_JOINT_X_CLOSED + s - PIVOT_INNER[0]) / LINK_LENGTH)
    psi = theta - math.pi / 2 + _GAMMA
    ex = PIVOT_INNER[0] + LEVER_ARM * math.cos(psi)
    ez = PIVOT_INNER[1] + LEVER_ARM * math.sin(psi)
    dx = LUG_X - ex
    return ez + math.sqrt(ROD_LENGTH ** 2 - dx ** 2)


_CZ_HIGH = nut_height(S_MIN_MECH)
_CZ_LOW = nut_height(S_MAX_MECH)


def finger_travel_from_nut(cz: float) -> float:
    """Inverse of :func:`nut_height`; clamps to the mechanical range."""
    if cz >= _CZ_HIGH:
        return S_MIN_MECH
    if cz <= _CZ_LOW:
        return S_MAX_MECH
    lo, hi = S_MIN_MECH, S_MAX_MECH          # nut_height falls monotonically with s
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if nut_height(mid) > cz:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def mechanical_advantage(s: float) -> float:
    """Nut travel per finger travel, -dC_z/ds (about 0.29 to 0.31)."""
    h = 0.01
    lo, hi = max(s - h, S_MIN_MECH), min(s + h, S_MAX_MECH)
    return -(nut_height(hi) - nut_height(lo)) / (hi - lo)


@dataclass(frozen=True)
class EncoderMap:
    """Maps servo encoder pulses to the gripper after referencing at the open end stop.

    ``stop_position``: encoder value at the open end stop (s = S_STOP).
    ``close_sign``: +1 if increasing encoder values close the gripper, otherwise -1.
    It depends on motor orientation and must be verified on the real gripper.
    """

    stop_position: int
    close_sign: int

    def __post_init__(self) -> None:
        if self.close_sign not in (-1, 1):
            raise ValueError("close_sign must be +1 or -1")

    def nut_travel_mm(self, position: int) -> float:
        """Nut rise from the open end stop in mm (positive = towards closed)."""
        return (position - self.stop_position) * self.close_sign * LEAD_MM / PULSES_PER_REV

    def finger_travel(self, position: int) -> float:
        return finger_travel_from_nut(nut_height(S_STOP) + self.nut_travel_mm(position))

    def opening_mm(self, position: int) -> float:
        return 2.0 * self.finger_travel(position)

    def position_for_finger_travel(self, s: float) -> int:
        s = min(max(s, S_MIN_MECH), S_MAX_MECH)
        dz = nut_height(s) - nut_height(S_STOP)
        return self.stop_position + round(self.close_sign * dz * PULSES_PER_REV / LEAD_MM)
