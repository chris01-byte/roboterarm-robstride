"""Narrow servo adapter: the gripper logic only sees :class:`ServoBackend`.

:class:`DynamixelBackend` talks to a real XL330 over Protocol 2.0 (``dynamixel_sdk``,
imported only when it is used). The simulation in :mod:`homemy_gripper.sim` implements
the same interface for motorless tests.
"""

from __future__ import annotations

import time
from dataclasses import dataclass

try:  # Python 3.8+: typing.Protocol
    from typing import Protocol
except ImportError:  # pragma: no cover
    Protocol = object  # type: ignore

# XL330-M077-T control table (Protocol 2.0), ROBOTIS e-manual
ADDR_OPERATING_MODE = 11
ADDR_CURRENT_LIMIT = 38
ADDR_TORQUE_ENABLE = 64
ADDR_HARDWARE_ERROR = 70
ADDR_GOAL_CURRENT = 102
ADDR_PROFILE_ACCELERATION = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION = 116
ADDR_MOVING = 122                 # block read 122..146
ADDR_PRESENT_CURRENT = 126
ADDR_PRESENT_VELOCITY = 128
ADDR_PRESENT_POSITION = 132
ADDR_PRESENT_INPUT_VOLTAGE = 144
ADDR_PRESENT_TEMPERATURE = 146

MODE_CURRENT_BASED_POSITION = 5
CURRENT_UNIT_MA = 1.0
VELOCITY_UNIT_RPM = 0.229
MAX_CURRENT_LIMIT_MA = 1750

HARDWARE_ERROR_BITS = {
    0x01: "input voltage",
    0x04: "overheating",
    0x10: "electrical shock",
    0x20: "overload",
}


@dataclass(frozen=True)
class ServoState:
    position: int            # pulses, multi-turn
    velocity_rpm: float
    current_ma: float        # XL330: supply-side current
    moving: bool
    voltage_v: float
    temperature_c: int
    hardware_error: int


def describe_hardware_error(code: int) -> str:
    names = [name for bit, name in HARDWARE_ERROR_BITS.items() if code & bit]
    return ", ".join(names) if names else "none"


class ServoBackend(Protocol):
    def configure(self, current_limit_ma: int) -> None:
        """Torque off, current-based position mode, current limit. Leaves torque off."""

    def set_torque(self, enabled: bool) -> None: ...

    def set_goal_current(self, current_ma: int) -> None: ...

    def set_profile_velocity(self, rpm: float) -> None: ...

    def set_goal_position(self, position: int) -> None: ...

    def read_state(self) -> ServoState: ...

    def reboot(self) -> None: ...

    def close(self) -> None: ...


class Clock(Protocol):
    def now(self) -> float: ...

    def sleep(self, seconds: float) -> None: ...


class RealClock:
    def now(self) -> float:
        return time.monotonic()

    def sleep(self, seconds: float) -> None:
        time.sleep(seconds)


class DynamixelError(RuntimeError):
    pass


def _signed(value: int, bits: int) -> int:
    return value - (1 << bits) if value >= 1 << (bits - 1) else value


class DynamixelBackend:
    """XL330 on a TTL bus via U2D2 or OpenRB-150 (Protocol 2.0)."""

    def __init__(self, port: str, dxl_id: int = 1, baudrate: int = 57600) -> None:
        try:
            import dynamixel_sdk as sdk  # noqa: WPS433 (optional dependency)
        except ImportError as error:  # pragma: no cover - depends on the host
            raise DynamixelError(
                "dynamixel_sdk is missing: pip install dynamixel-sdk (or ros-<distro>-dynamixel-sdk)"
            ) from error
        self._sdk = sdk
        self._id = dxl_id
        self._port = sdk.PortHandler(port)
        self._packet = sdk.PacketHandler(2.0)
        if not self._port.openPort():
            raise DynamixelError(f"cannot open {port}")
        if not self._port.setBaudRate(baudrate):
            self._port.closePort()
            raise DynamixelError(f"cannot set baud rate {baudrate}")

    # --- low level -------------------------------------------------------------------
    def _check(self, result: int, error: int, what: str) -> None:
        if result != self._sdk.COMM_SUCCESS:
            raise DynamixelError(f"{what}: {self._packet.getTxRxResult(result)}")
        if error and not error & 0x80:          # 0x80 = hardware alert, read via register 70
            raise DynamixelError(f"{what}: {self._packet.getRxPacketError(error)}")

    def _write(self, address: int, size: int, value: int) -> None:
        write = {1: self._packet.write1ByteTxRx, 2: self._packet.write2ByteTxRx,
                 4: self._packet.write4ByteTxRx}[size]
        result, error = write(self._port, self._id, address, int(value) & ((1 << (8 * size)) - 1))
        self._check(result, error, f"write {address}")

    # --- ServoBackend ----------------------------------------------------------------
    def configure(self, current_limit_ma: int) -> None:
        if not 0 < current_limit_ma <= MAX_CURRENT_LIMIT_MA:
            raise ValueError("current limit out of range")
        self._write(ADDR_TORQUE_ENABLE, 1, 0)
        self._write(ADDR_OPERATING_MODE, 1, MODE_CURRENT_BASED_POSITION)
        self._write(ADDR_CURRENT_LIMIT, 2, current_limit_ma)
        self._write(ADDR_PROFILE_ACCELERATION, 4, 0)

    def set_torque(self, enabled: bool) -> None:
        self._write(ADDR_TORQUE_ENABLE, 1, 1 if enabled else 0)

    def set_goal_current(self, current_ma: int) -> None:
        self._write(ADDR_GOAL_CURRENT, 2, round(current_ma / CURRENT_UNIT_MA))

    def set_profile_velocity(self, rpm: float) -> None:
        self._write(ADDR_PROFILE_VELOCITY, 4, max(1, round(rpm / VELOCITY_UNIT_RPM)))

    def set_goal_position(self, position: int) -> None:
        self._write(ADDR_GOAL_POSITION, 4, position)

    def read_state(self) -> ServoState:
        length = ADDR_PRESENT_TEMPERATURE + 1 - ADDR_MOVING
        data, result, error = self._packet.readTxRx(self._port, self._id, ADDR_MOVING, length)
        self._check(result, error, "read state")
        hw, result, error = self._packet.read1ByteTxRx(self._port, self._id, ADDR_HARDWARE_ERROR)
        self._check(result, error, "read hardware error")

        def field(address: int, size: int) -> int:
            offset = address - ADDR_MOVING
            return int.from_bytes(bytes(data[offset:offset + size]), "little")

        return ServoState(
            position=_signed(field(ADDR_PRESENT_POSITION, 4), 32),
            velocity_rpm=_signed(field(ADDR_PRESENT_VELOCITY, 4), 32) * VELOCITY_UNIT_RPM,
            current_ma=_signed(field(ADDR_PRESENT_CURRENT, 2), 16) * CURRENT_UNIT_MA,
            moving=bool(field(ADDR_MOVING, 1)),
            voltage_v=field(ADDR_PRESENT_INPUT_VOLTAGE, 2) / 10.0,
            temperature_c=field(ADDR_PRESENT_TEMPERATURE, 1),
            hardware_error=hw,
        )

    def reboot(self) -> None:
        result, error = self._packet.reboot(self._port, self._id)
        self._check(result, error, "reboot")

    def close(self) -> None:
        self._port.closePort()
