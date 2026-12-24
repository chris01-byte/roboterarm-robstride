"""Prüft das Protokoll-Modul gegen das Handbuch. Braucht kein ROS und keine Hardware."""
import math
import struct

import pytest
import yaml

from roboterarm_robstride import joints
from roboterarm_robstride import protocol as p
from roboterarm_robstride.reader import ALLOWED_TYPES, NotReadOnly, ReadOnlyGate, Reader

RS02, RS00 = p.PROFILES['RS02'], p.PROFILES['RS00']


def test_id_layout():
    frame = p.make_enable(5, 0xFD)
    assert frame.can_id == 0x0300FD05
    assert (frame.type, frame.area, frame.destination) == (p.TYPE_ENABLE, 0x00FD, 5)
    assert p.make_stop(5, 0xFD).can_id == 0x0400FD05 and p.make_stop(5, 0xFD).data == bytes(8)
    assert p.make_stop(5, 0xFD, clear_fault=True).data[0] == 1
    assert p.make_set_zero(5, 0xFD).can_id == 0x0600FD05 and p.make_set_zero(5, 0xFD).data[0] == 1
    assert p.make_set_can_id(127, 0xFD, 2) == p.Frame(0x0702FD7F)
    assert p.make_save(2, 0xFD) == p.Frame(0x1600FD02, bytes.fromhex('0102030405060708'))
    assert p.make_get_id(5, 0xFD).can_id == 0x0000FD05


def test_frames_have_eight_bytes_and_29_bit_ids():
    with pytest.raises(ValueError):
        p.Frame(1 << 29)
    with pytest.raises(ValueError):
        p.Frame(1, bytes(7))


def test_motion_frame_scaling():
    """Typ 1: Moment im Kopf, Winkel, Drehzahl, Kp, Kd in den Daten, hohes Byte zuerst."""
    frame = p.make_motion(2, RS02, 0.0, 0.0, 0.0, 0.0, 0.0)
    assert frame.type == p.TYPE_MOTION and frame.destination == 2
    assert frame.area == 0x8000 and frame.data == bytes.fromhex('8000800000000000')
    frame = p.make_motion(2, RS02, 4 * math.pi, -44.0, 17.0, 500.0, 5.0)
    assert frame.area == 0xFFFF and frame.data == bytes.fromhex('FFFF0000FFFFFFFF')
    m = p.decode_motion(p.make_motion(2, RS02, 1.25, -3.0, 2.5, 150.0, 2.0), RS02)
    assert m.position == pytest.approx(1.25, abs=4e-4) and m.velocity == pytest.approx(-3.0, abs=2e-3)
    assert m.torque == pytest.approx(2.5, abs=6e-4) and m.kp == pytest.approx(150.0, abs=8e-3)
    assert m.kd == pytest.approx(2.0, abs=1e-4)


def test_values_outside_the_range_are_clipped():
    assert p.encode_u16(1e9, -1.0, 1.0) == 65535 and p.encode_u16(-1e9, -1.0, 1.0) == 0


def test_feedback_frame():
    """Typ 2: Motornummer, Fehlerbits und Betriebsart im Kopf, Ziel ist der Rechner."""
    frame = p.make_feedback(3, 0xFD, RS00, p.MODE_RUN, p.FAULT_OVERTEMPERATURE | p.FAULT_UNDERVOLTAGE,
                            -2.0, 1.5, -0.7, 41.5)
    assert frame.type == p.TYPE_FEEDBACK and frame.destination == 0xFD
    assert frame.can_id & 0xFF00 == 0x0300
    assert (frame.can_id >> 22) & 0x3 == p.MODE_RUN
    assert (frame.can_id >> 16) & 0x3F == 0b000101          # Bit 16 Unterspannung, Bit 18 Übertemperatur
    assert struct.unpack('>H', frame.data[6:8])[0] == 415
    f = p.decode_feedback(frame, RS00)
    assert (f.motor_id, f.host_id, f.mode, f.faults) == (3, 0xFD, p.MODE_RUN, 0b000101)
    assert f.position == pytest.approx(-2.0, abs=4e-4) and f.velocity == pytest.approx(1.5, abs=2e-3)
    assert f.torque == pytest.approx(-0.7, abs=5e-4) and f.temperature == pytest.approx(41.5)


def test_parameter_frames():
    """Typ 17 und 18: Index und Wert mit dem niedrigen Byte zuerst."""
    ask = p.make_read_param(4, 0xFC, p.PARAM_MECH_POS)
    assert ask.can_id == 0x1100FC04 and ask.data == bytes.fromhex('1970000000000000')
    reply = p.make_param_reply(4, 0xFC, p.PARAM_MECH_POS, 1.5)
    assert reply.can_id == 0x110004FC and reply.data == bytes.fromhex('19700000') + struct.pack('<f', 1.5)
    assert p.decode_param_reply(reply) == (4, 0xFC, p.PARAM_MECH_POS, 1.5)
    write = p.make_write_param(4, 0xFD, p.PARAM_CAN_TIMEOUT, 4000)
    assert write.can_id == 0x1200FD04 and write.data == bytes.fromhex('28700000A00F0000')
    assert p.make_write_param(4, 0xFD, p.PARAM_RUN_MODE, 0).data == bytes.fromhex('0570000000000000')
    failed = p.Frame(reply.can_id | (1 << 16), reply.data)
    assert p.decode_param_reply(failed) is None


def test_id_reply():
    reply = p.make_id_reply(6, 0x1122334455667788)
    assert reply.can_id == 0x000006FE
    assert p.decode_id_reply(reply) == (6, 0x1122334455667788)


def test_motor_config_matches_the_contract():
    """config/motoren.yaml nennt die sechs Gelenke mit den Grenzen aus contracts/gelenke.md."""
    cfg = joints.load()
    assert [j.name for j in cfg.joints] == [f'arm_j{i}' for i in range(1, 7)]
    limits = {'arm_j1': (-120, 10), 'arm_j2': (0, 105), 'arm_j3': (-30, 150),
              'arm_j4': (-118, 118), 'arm_j5': (-10, 200), 'arm_j6': (-119, 100)}
    for j in cfg.joints:
        assert (math.degrees(j.lower), math.degrees(j.upper)) == pytest.approx(limits[j.name])
        assert 0 < j.velocity <= 0.5
    assert [j.model for j in cfg.joints] == ['RS02'] * 4 + ['RS00'] * 2
    assert [j.gear_ratio for j in cfg.joints] == [1, 5, 1, 1, 1, 1]
    assert cfg.host_id != cfg.reader_host_id
    assert [j.name for j in cfg.joints if j.sinks] == ['arm_j2', 'arm_j4', 'arm_j6']


@pytest.mark.parametrize('wert, meldung', [
    ({'watchdog_ticks': 4000}, 'watchdog_ticks must stay 0'),
    ({'absenken': {'drehzahl': 0.35, 'gelenke': ['arm_j7']}}, 'unknown joints'),
    ({'absenken': {'drehzahl': 2.0, 'gelenke': ['arm_j2']}}, 'at most 0.5 rad/s'),
    ({'temperatur_c': {'warnung': 80, 'absenken': 130}}, 'absenken <= 110')])
def test_settings_that_would_drop_the_arm_are_refused(wert, meldung, tmp_path):
    raw = yaml.safe_load(joints.default_path().read_text(encoding='utf-8'))
    (tmp_path / 'motoren.yaml').write_text(yaml.safe_dump({**raw, **wert}), encoding='utf-8')
    with pytest.raises(ValueError, match=meldung):
        joints.load(tmp_path / 'motoren.yaml')


def test_a_target_without_gain_lets_go_and_a_standing_target_keeps_all_but_the_speed():
    for profil in p.PROFILES.values():
        f = p.make_motion(3, profil, 1.0, 4.0, 2.0, 150.0, 2.0)
        assert p.holds_position(f) and p.holds_position(p.make_motion(3, profil, 1.0, 0.0, 0.0, 0.01, 0.0))
        assert not p.holds_position(p.make_motion(3, profil, 1.0, 4.0, 2.0, 0.0, 5.0)) and not p.holds_position(p.make_stop(3, 1))
        vorher, nachher = p.decode_motion(f, profil), p.decode_motion(p.standing(f), profil)
        assert nachher.velocity == pytest.approx(0.0, abs=1e-3)
        assert [nachher.position, nachher.torque, nachher.kp, nachher.kd] == \
            [vorher.position, vorher.torque, vorher.kp, vorher.kd]


def test_torque_limits():
    """A4: Momentgrenze je Motor über null und höchstens beim Dauermoment."""
    cfg = joints.load()
    assert [j.limit_torque for j in cfg.joints] == [3.0, 4.0, 6.0, 6.0, 3.0, 3.0]
    continuous = {'RS02': 6.0, 'RS00': 3.6}                     # Dauermoment laut Armprüfung
    assert all(0 < j.limit_torque <= continuous[j.model] for j in cfg.joints)


@pytest.mark.parametrize('change, problem', [
    (('arm_j3', 'limit_torque', 0.0), 'limit_torque'),
    (('arm_j5', 'limit_torque', 20.0), 'limit_torque'),           # mehr als der Bereich des RS00
])
def test_config_rejects_unsafe_limits(tmp_path, change, problem):
    raw = yaml.safe_load(joints.default_path().read_text(encoding='utf-8'))
    joint, key, value = change
    (raw['joints'][joint] if joint else raw)[key] = value
    path = tmp_path / 'motoren.yaml'
    path.write_text(yaml.safe_dump(raw), encoding='utf-8')
    with pytest.raises(ValueError, match=problem):
        joints.load(path)


def test_joint_transform_matches_the_driver():
    """Motorwinkel = Richtung * (Gelenkwinkel - Versatz) * Übersetzung, wie in robstride_ros2."""
    j2 = joints.load().by_can_id(2)
    assert j2.motor_position(math.radians(30)) == pytest.approx(math.radians(150))
    assert j2.joint_position(j2.motor_position(0.7)) == pytest.approx(0.7)
    assert j2.joint_effort(6.0) == pytest.approx(30.0)
    flipped = joints.Joint('x', 9, 'RS02', 5.0, -1, 0.2, -1.0, 1.0, 0.5, 6.0, 1.0, 1.0)
    assert flipped.motor_position(0.5) == pytest.approx(-1.5)
    assert flipped.joint_position(-1.5) == pytest.approx(0.5)


@pytest.mark.parametrize('frame_type', range(32))
def test_gate_lets_only_reads_through(frame_type):
    """Regel 6: Das Lesewerkzeug kann keine Freigabe, keinen Sollwert und keinen Schreibbefehl senden."""
    sent = []
    gate = ReadOnlyGate(sent.append)
    frame = p.Frame((frame_type << 24) | 0xFC01)
    if frame_type in (p.TYPE_GET_ID, p.TYPE_READ_PARAM):
        gate.send(frame)
        assert sent == [frame]
    else:
        with pytest.raises(NotReadOnly):
            gate.send(frame)
        assert sent == []


def test_reader_sends_only_reads():
    assert ALLOWED_TYPES == {p.TYPE_GET_ID, p.TYPE_READ_PARAM}
    sent = []
    reader = Reader(joints.load(), sent.append)
    for _ in range(60):
        reader.poll()
    assert sent and {f.type for f in sent} == {p.TYPE_READ_PARAM}
    asked = {int.from_bytes(f.data[:2], 'little') for f in sent}
    assert asked == {p.PARAM_MECH_POS, p.PARAM_MECH_VEL, p.PARAM_VBUS}
    assert all(f.data[2:] == bytes(6) for f in sent)


def test_reader_ignores_replies_for_other_hosts():
    cfg = joints.load()
    reader = Reader(cfg, lambda frame: None)
    assert not reader.on_frame(p.make_param_reply(1, cfg.host_id, p.PARAM_MECH_POS, 1.0), 0.0)
    assert reader.on_frame(p.make_param_reply(2, cfg.reader_host_id, p.PARAM_MECH_POS, 1.0), 0.0)
    assert reader.readings['arm_j2'].position == pytest.approx(0.2)
    assert reader.stale(0.1, 0.5) == ['arm_j1', 'arm_j3', 'arm_j4', 'arm_j5', 'arm_j6']
