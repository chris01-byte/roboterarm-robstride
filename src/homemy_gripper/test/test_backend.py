"""DynamixelBackend against a fake dynamixel_sdk: addresses, signs and byte order."""

import sys
import types

import pytest

from homemy_gripper import backend as b


class FakePacket:
    def __init__(self, block, hw_error=0):
        self.writes = []
        self.block = block
        self.hw_error = hw_error

    def _w(self, size):
        def write(port, dxl_id, address, value):
            self.writes.append((address, size, value))
            return 0, 0
        return write

    def __getattr__(self, name):
        sizes = {"write1ByteTxRx": 1, "write2ByteTxRx": 2, "write4ByteTxRx": 4}
        if name in sizes:
            return self._w(sizes[name])
        raise AttributeError(name)

    def readTxRx(self, port, dxl_id, address, length):
        assert (address, length) == (b.ADDR_MOVING, 25)
        return self.block, 0, 0

    def read1ByteTxRx(self, port, dxl_id, address):
        assert address == b.ADDR_HARDWARE_ERROR
        return self.hw_error, 0, 0

    def reboot(self, port, dxl_id):
        return 0, 0

    def getTxRxResult(self, result):
        return "fail"

    def getRxPacketError(self, error):
        return "error"


def install_fake_sdk(monkeypatch, packet):
    port = types.SimpleNamespace(openPort=lambda: True, setBaudRate=lambda baud: True,
                                 closePort=lambda: None)
    sdk = types.SimpleNamespace(COMM_SUCCESS=0, PortHandler=lambda name: port,
                                PacketHandler=lambda version: packet)
    monkeypatch.setitem(sys.modules, "dynamixel_sdk", sdk)


def make_block(position, velocity_raw, current_ma, moving, voltage_dv, temperature):
    block = bytearray(25)

    def put(address, size, value):
        offset = address - b.ADDR_MOVING
        block[offset:offset + size] = (value & ((1 << (8 * size)) - 1)).to_bytes(size, "little")

    put(b.ADDR_MOVING, 1, moving)
    put(b.ADDR_PRESENT_CURRENT, 2, current_ma)
    put(b.ADDR_PRESENT_VELOCITY, 4, velocity_raw)
    put(b.ADDR_PRESENT_POSITION, 4, position)
    put(b.ADDR_PRESENT_INPUT_VOLTAGE, 2, voltage_dv)
    put(b.ADDR_PRESENT_TEMPERATURE, 1, temperature)
    return list(block)


def test_read_state_decodes_signed_values(monkeypatch):
    packet = FakePacket(make_block(-70000, -100, -321, 1, 51, 37), hw_error=0x20)
    install_fake_sdk(monkeypatch, packet)
    servo = b.DynamixelBackend("/dev/fake")
    st = servo.read_state()
    assert st.position == -70000
    assert st.velocity_rpm == pytest.approx(-22.9)
    assert st.current_ma == -321
    assert st.moving is True
    assert st.voltage_v == pytest.approx(5.1)
    assert st.temperature_c == 37
    assert b.describe_hardware_error(st.hardware_error) == "overload"


def test_configure_and_commands_write_the_right_registers(monkeypatch):
    packet = FakePacket(make_block(0, 0, 0, 0, 50, 30))
    install_fake_sdk(monkeypatch, packet)
    servo = b.DynamixelBackend("/dev/fake")
    servo.configure(1000)
    servo.set_goal_current(250)
    servo.set_profile_velocity(60.0)
    servo.set_goal_position(-5000)
    servo.set_torque(True)
    assert packet.writes[:3] == [(b.ADDR_TORQUE_ENABLE, 1, 0),
                                 (b.ADDR_OPERATING_MODE, 1, b.MODE_CURRENT_BASED_POSITION),
                                 (b.ADDR_CURRENT_LIMIT, 2, 1000)]
    assert (b.ADDR_GOAL_CURRENT, 2, 250) in packet.writes
    assert (b.ADDR_PROFILE_VELOCITY, 4, 262) in packet.writes          # 60 rpm / 0.229
    assert (b.ADDR_GOAL_POSITION, 4, (-5000) & 0xFFFFFFFF) in packet.writes
    assert packet.writes[-1] == (b.ADDR_TORQUE_ENABLE, 1, 1)
    with pytest.raises(ValueError):
        servo.configure(5000)
