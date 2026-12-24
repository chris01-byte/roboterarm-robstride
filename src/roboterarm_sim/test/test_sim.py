"""Prüft die Attrappe für Motor und Arm. Braucht xacro, numpy und pytest, kein ROS und keine Hardware."""
import math
from pathlib import Path

import numpy as np
import pytest
import xacro
import yaml

from roboterarm_robstride import joints
from roboterarm_robstride import protocol as p
from roboterarm_robstride.reader import Reader
from roboterarm_robstride.waechter import Waechter, momentgrenzen_rahmen, ohne_strom, unbestaetigt, winkel_einwand
from roboterarm_sim.arm import FakeArm
from roboterarm_sim.motor import FakeMotor

SRC = Path(__file__).resolve().parents[2]
URDF = xacro.process_file(str(SRC / 'roboterarm_description' / 'urdf' / 'roboterarm.urdf.xacro')).toxml()
SIM = yaml.safe_load((SRC / 'roboterarm_sim' / 'config' / 'sim.yaml').read_text(encoding='utf-8'))
CFG = joints.load()
HOST = CFG.host_id
RS02 = p.PROFILES['RS02']
DT = 0.001


def deg(*values):
    return [math.radians(v) for v in values]


def make_arm(start=None, cfg=CFG):
    return FakeArm(cfg, URDF, SIM, start)


def run(arm, seconds, hold=None):
    """Lässt die Zeit laufen. Mit hold sendet der Rechner alle 10 ms Sollwerte wie der Treiber."""
    out = []
    for step in range(int(round(seconds / DT))):
        if hold is not None and step % 10 == 0:
            for joint, target in zip(arm.joints, hold):
                out += arm.handle(p.make_motion(joint.can_id, joint.profile, joint.motor_position(target),
                                                0.0, 0.0, joint.kp, joint.kd))
        out += arm.step(DT)
    return out


def enable_all(arm, watchdog=CFG.watchdog_ticks):
    for joint in arm.joints:
        arm.handle(p.make_write_param(joint.can_id, HOST, p.PARAM_CAN_TIMEOUT, watchdog))
        arm.handle(p.make_enable(joint.can_id, HOST))


# ---- ein Motor ---------------------------------------------------------------------------

def test_motor_starts_in_reset_and_gives_no_torque():
    m = FakeMotor(1, RS02)
    assert m.mode == p.MODE_RESET
    reply = m.handle(p.make_motion(1, RS02, 1.0, 0.0, 5.0, 100.0, 1.0), 0.0)
    assert p.decode_feedback(reply[0], RS02).mode == p.MODE_RESET
    assert m.drive_torque() == 0.0, 'ohne Freigabe wirkt kein Sollwert'


def test_motor_ignores_frames_for_other_motors():
    m = FakeMotor(1, RS02)
    assert m.handle(p.make_enable(2, HOST), 0.0) == []
    assert m.mode == p.MODE_RESET


def test_enable_command_stop():
    m = FakeMotor(1, RS02)
    fb = p.decode_feedback(m.handle(p.make_enable(1, HOST), 0.0)[0], RS02)
    assert (fb.motor_id, fb.host_id, fb.mode) == (1, HOST, p.MODE_RUN)
    assert m.drive_torque() == 0.0, 'nach der Freigabe ohne Sollwert kein Moment'
    m.handle(p.make_motion(1, RS02, 0.02, 0.0, 0.5, 100.0, 1.0), 0.0)
    assert m.drive_torque() == pytest.approx(100.0 * 0.02 + 0.5, abs=0.05)
    fb = p.decode_feedback(m.handle(p.make_stop(1, HOST), 0.0)[0], RS02)
    assert fb.mode == p.MODE_RESET and m.drive_torque() == 0.0


def test_torque_is_limited():
    m = FakeMotor(1, RS02)
    m.handle(p.make_enable(1, HOST), 0.0)
    m.handle(p.make_motion(1, RS02, 3.0, 0.0, 0.0, 500.0, 0.0), 0.0)
    assert m.drive_torque() == pytest.approx(17.0)
    m.handle(p.make_write_param(1, HOST, p.PARAM_LIMIT_TORQUE, 2.0), 0.0)
    assert m.drive_torque() == pytest.approx(2.0)


def test_watchdog_puts_motor_into_reset():
    m = FakeMotor(1, RS02)
    m.handle(p.make_write_param(1, HOST, p.PARAM_CAN_TIMEOUT, 4000), 0.0)
    assert p.decode_param_reply(m.handle(p.make_read_param(1, HOST, p.PARAM_CAN_TIMEOUT), 0.0)[0])[3] == 4000
    m.handle(p.make_enable(1, HOST), 0.0)
    m.handle(p.make_motion(1, RS02, 0.0, 0.0, 0.0, 10.0, 1.0), 0.1)
    assert m.tick(0.29) == [] and m.mode == p.MODE_RUN
    sent = m.tick(0.31)
    assert m.mode == p.MODE_RESET and p.decode_feedback(sent[0], RS02).mode == p.MODE_RESET
    assert m.drive_torque() == 0.0


def test_parameter_reads_do_not_feed_the_watchdog():
    m = FakeMotor(1, RS02)
    m.handle(p.make_write_param(1, HOST, p.PARAM_CAN_TIMEOUT, 4000), 0.0)
    m.handle(p.make_enable(1, HOST), 0.0)
    m.handle(p.make_read_param(1, HOST, p.PARAM_MECH_POS), 0.19)
    m.tick(0.21)
    assert m.mode == p.MODE_RESET


def test_fault_blocks_enable_until_cleared():
    m = FakeMotor(1, RS02)
    m.handle(p.make_enable(1, HOST), 0.0)
    m.set_fault(p.FAULT_OVERTEMPERATURE)
    assert m.mode == p.MODE_RESET
    fb = p.decode_feedback(m.handle(p.make_enable(1, HOST), 0.0)[0], RS02)
    assert fb.mode == p.MODE_RESET and fb.faults == p.FAULT_OVERTEMPERATURE
    m.handle(p.make_stop(1, HOST, clear_fault=True), 0.0)
    assert m.faults == 0 and m.mode == p.MODE_RESET, 'Fehler löschen gibt nicht frei'
    m.handle(p.make_enable(1, HOST), 0.0)
    assert m.mode == p.MODE_RUN


def test_power_off_is_silent_and_forgets_settings():
    m = FakeMotor(1, RS02)
    m.handle(p.make_write_param(1, HOST, p.PARAM_CAN_TIMEOUT, 4000), 0.0)
    m.handle(p.make_enable(1, HOST), 0.0)
    m.set_power(False)
    assert m.handle(p.make_read_param(1, HOST, p.PARAM_MECH_POS), 0.0) == []
    assert m.drive_torque() == 0.0
    m.set_power(True)
    assert m.mode == p.MODE_RESET, 'Einschalten gibt nicht frei'
    assert m.params[p.PARAM_CAN_TIMEOUT] == 0


def test_read_only_parameters_cannot_be_written():
    m = FakeMotor(1, RS02)
    m.position = 0.5
    m.handle(p.make_write_param(1, HOST, p.PARAM_MECH_POS, 9.0), 0.0)
    assert p.decode_param_reply(m.handle(p.make_read_param(1, HOST, p.PARAM_MECH_POS), 0.0)[0])[3] == pytest.approx(0.5)


def test_set_zero_and_id():
    m = FakeMotor(1, RS02)
    m.position = 0.5
    m.handle(p.make_set_zero(1, HOST), 0.0)
    assert m.reported_position == 0.0
    assert p.decode_id_reply(m.handle(p.make_get_id(1, HOST), 0.0)[0])[0] == 1


@pytest.mark.parametrize('data, stored', [(p.SAVE_DATA, True), (bytes(8), False), (None, False)])
def test_settings_survive_without_power_only_after_saving(data, stored):
    m = FakeMotor(127, RS02, unique_id=99, zero_sta=0)
    m.position = 0.5
    m.handle(p.make_set_zero(127, HOST), 0.0)
    m.handle(p.make_write_param(127, HOST, p.PARAM_ZERO_STA, 1), 0.0)
    m.handle(p.make_write_param(127, HOST, p.PARAM_LIMIT_TORQUE, 4.0), 0.0)
    answer, = m.handle(p.make_set_can_id(127, HOST, 2), 0.0)
    assert p.decode_id_reply(answer) == (2, 99) and m.handle(p.make_get_id(127, HOST), 0.0) == []
    if data is not None:
        m.handle(p.Frame(p.make_save(2, HOST).can_id, data), 0.0)
    m.set_power(False)
    m.set_power(True)
    assert (m.can_id, m.params[p.PARAM_ZERO_STA], m.params[p.PARAM_LIMIT_TORQUE]) == \
        ((2, 1, 4.0) if stored else (127, 0, 17.0))
    assert m.reported_position == pytest.approx(0.0 if stored else 0.5)


def test_an_unknown_parameter_is_refused():
    m = FakeMotor(1, RS02)
    answer, = m.handle(p.make_read_param(1, HOST, 0x2005), 0.0)
    assert p.decode_param_reply(answer) is None and answer.area >> 8 == 1 and answer.area & 0xFF == 1


@pytest.mark.parametrize('zero_sta, expected', [(1, -2.5), (0, 357.5)])
def test_after_power_on_the_motor_knows_only_the_angle_within_one_turn(zero_sta, expected):
    m = FakeMotor(2, RS02, zero_sta=zero_sta)
    m.position = math.radians(2 * 360 - 2.5)
    assert math.degrees(m.reported_position) == pytest.approx(717.5), 'solange er Strom hat, zählt er die Umdrehungen'
    m.set_power(False)
    m.set_power(True)
    assert math.degrees(m.reported_position) == pytest.approx(expected)
    m.position += math.radians(400)
    assert math.degrees(m.reported_position) == pytest.approx(expected + 400), 'danach zählt er weiter'


# ---- der Arm -----------------------------------------------------------------------------

def test_hanging_arm_stays_at_zero():
    arm = make_arm()
    run(arm, 2.0)
    assert np.abs(arm.q).max() < math.radians(0.5)
    assert arm.modes() == [p.MODE_RESET] * 6


def test_arm_drops_without_release():
    """Regel 8: Ohne Freigabe fallen J2, J4 und J6 in die Hängestellung."""
    arm = make_arm(deg(0, 60, 0, 45, 90, 30))
    run(arm, 6.0)
    q = np.degrees(arm.q)
    assert abs(q[1]) < 10 and abs(q[3]) < 6 and abs(q[5]) < 12, q
    assert np.abs(arm.qd).max() < 1e-3, 'der Arm kommt zur Ruhe'
    assert abs(q[0]) < 1 and abs(q[4] - 90) < 1, 'senkrechte Achsen bleiben stehen'


def test_commands_without_release_do_not_move_the_arm():
    arm = make_arm()
    run(arm, 1.0, hold=deg(0, 40, 0, 40, 0, 0))
    assert np.abs(arm.q).max() < math.radians(0.5)
    assert arm.modes() == [p.MODE_RESET] * 6


def test_released_arm_holds_a_pose():
    start = deg(0, 60, 0, 45, 90, 30)
    arm = make_arm(start)
    enable_all(arm)
    run(arm, 3.0, hold=start)
    assert arm.modes() == [p.MODE_RUN] * 6
    assert np.degrees(np.abs(arm.q - start)).max() < 1.0, 'Abweichung unter Schwerkraft bleibt unter 1 Grad'


def test_arm_follows_a_slow_move():
    arm = make_arm()
    enable_all(arm)
    target = np.array(deg(0, 35, 0, 90, 90, -20))
    for i in range(400):
        run(arm, 0.01, hold=list(target * min(1.0, i / 300)))
    run(arm, 1.0, hold=list(target))
    assert np.degrees(np.abs(arm.q - target)).max() < 1.0


def test_with_a_watchdog_the_arm_drops_when_commands_stop():
    """So war es bis zum 24.12.2026. Seitdem ist die Überwachung in den Motoren aus, siehe test_halten.py."""
    start = deg(0, 60, 0, 45, 0, 0)
    arm = make_arm(start)
    enable_all(arm, watchdog=4000)
    run(arm, 1.0, hold=start)
    sent = run(arm, 0.3)
    assert arm.modes() == [p.MODE_RESET] * 6
    assert sum(1 for f in sent if f.type == p.TYPE_FEEDBACK) == 6, 'jeder Motor meldet den Wechsel'
    run(arm, 6.0)
    assert abs(math.degrees(arm.q[1])) < 10 and abs(math.degrees(arm.q[3])) < 6


def test_power_loss_drops_the_arm_and_silences_the_bus():
    start = deg(0, 60, 0, 45, 0, 0)
    arm = make_arm(start)
    enable_all(arm)
    run(arm, 0.5, hold=start)
    arm.set_power(False)
    sent = run(arm, 6.0, hold=start)
    assert sent == []
    assert abs(math.degrees(arm.q[1])) < 10
    arm.set_power(True)
    assert arm.modes() == [p.MODE_RESET] * 6


def test_bus_loss_triggers_the_watchdog():
    start = deg(0, 60, 0, 45, 0, 0)
    arm = make_arm(start)
    enable_all(arm, watchdog=4000)
    run(arm, 0.5, hold=start)
    arm.bus_connected = False
    assert run(arm, 0.5, hold=start) == []
    assert arm.modes() == [p.MODE_RESET] * 6


def test_end_stops():
    arm = make_arm()
    enable_all(arm)
    j4 = arm.joints[3]
    for _ in range(3000):
        arm.handle(p.make_motion(j4.can_id, j4.profile, 0.0, 0.0, 6.0, 0.0, 0.0))
        arm.step(DT)
    assert math.degrees(arm.q[3]) == pytest.approx(math.degrees(j4.upper) + SIM['hard_stop_margin_deg'], abs=0.01)


def test_holding_torques_are_plausible():
    """Unterarm waagrecht: Das Haltemoment an J4 passt zur Armprüfung (0,85 kg Dauerlast bei 6 Nm)."""
    arm = make_arm(deg(0, 0, 0, 90, 90, 0))
    empty = -arm.gravity_and_inertia()[0][3]
    arm.payload = 0.85
    loaded = -arm.gravity_and_inertia()[0][3]
    assert 1.2 < empty < 2.2 and 4.0 < loaded < 6.0, (empty, loaded)
    stretched = make_arm(deg(0, 90, 0, 0, 0, 0))
    assert 5.0 < -stretched.gravity_and_inertia()[0][1] < 9.0


def test_gravity_signs():
    """Die Schwerkraft zieht jedes gehobene Gelenk zurück nach unten."""
    assert make_arm(deg(0, 30, 0, 0, 0, 0)).gravity_and_inertia()[0][1] < 0
    assert make_arm(deg(0, 0, 0, -30, 0, 0)).gravity_and_inertia()[0][3] > 0
    assert make_arm(deg(0, 0, 0, 0, 0, 30)).gravity_and_inertia()[0][5] < 0
    hanging = make_arm().gravity_and_inertia()[0]
    assert max(abs(t) for t in hanging) < 0.05


def test_reverse_direction_gives_the_same_arm():
    import dataclasses
    flipped = dataclasses.replace(CFG, joints=tuple(dataclasses.replace(j, direction=-1) for j in CFG.joints))
    start = deg(0, 60, 0, 45, 90, 30)
    a, b = make_arm(start), make_arm(start, flipped)
    for arm in (a, b):
        for joint in arm.joints:
            arm.handle(p.make_enable(joint.can_id, HOST))
        run(arm, 1.0, hold=start)
    assert a.q == pytest.approx(b.q, abs=1e-4), 'bis auf die Rundung der 16-Bit-Werte gleich'
    assert b.motors[1].position == pytest.approx(-a.motors[1].position, abs=1e-3)


# ---- Lesewerkzeug gegen die Attrappe -------------------------------------------------------

def test_reader_shows_the_arm_and_never_releases_it():
    """Regel 6 am ganzen Weg: Die Attrappe sieht vom Lesewerkzeug nur Lesefragen und bleibt in Reset."""
    truth = deg(-20, 30, 40, 50, 60, -70)
    arm = make_arm(truth)
    arm.qd[:] = 0
    inbox = []
    reader = Reader(CFG, lambda frame: inbox.extend(arm.handle(frame)))
    for _ in range(30):
        reader.poll()
        for frame in inbox:
            reader.on_frame(frame, arm.time)
        inbox.clear()
    got = [reader.readings[j.name].position for j in CFG.joints]
    assert got == pytest.approx(truth, abs=1e-6)
    assert reader.stale(arm.time, 0.5) == []
    assert reader.readings['arm_j1'].voltage == pytest.approx(SIM['supply_voltage'])
    for name, counts in arm.counts().items():
        assert set(counts) == {'read_param'}, (name, counts)
    assert arm.modes() == [p.MODE_RESET] * 6


def test_reader_notices_a_silent_motor():
    arm = make_arm()
    inbox = []
    reader = Reader(CFG, lambda frame: inbox.extend(arm.handle(frame)))
    arm.motors[2].set_power(False)
    reader.poll()
    for frame in inbox:
        reader.on_frame(frame, 0.0)
    assert reader.stale(0.1, 0.5) == ['arm_j3']


def test_zero_error_shifts_what_the_motor_reports():
    """Ein eingebauter Nullpunktfehler: Der Motor meldet den wahren Winkel minus den Fehler."""
    sim = dict(SIM, nullpunktfehler_deg=[0.0, 0.5, 0.0, -0.3, 0.0, 0.0])
    arm = FakeArm(CFG, URDF, sim, deg(0, 20, 0, 30, 0, 0))
    arm.qd[:] = 0
    reported = [j.joint_position(m.position) for j, m in zip(arm.joints, arm.motors)]
    assert math.degrees(reported[1]) == pytest.approx(19.5)
    assert math.degrees(reported[3]) == pytest.approx(30.3)
    enable_all(arm)
    run(arm, 2.0, hold=deg(0, 20, 0, 30, 0, 0))
    assert math.degrees(arm.q[1]) == pytest.approx(20.5, abs=0.3), 'der Regler bringt den gemeldeten Winkel ans Ziel'


# ---- A4: Momentgrenze im Motor und Geschwindigkeit ------------------------------------------

LIMITS = {j.can_id: j.limit_torque for j in CFG.joints}
BEREIT = deg(0, 35, 0, 90, 90, -20)


def write_torque_limits(arm):
    """Wie der Wächter vor jeder Freigabe: schreiben und zurücklesen. Gibt die gelesenen Werte zurück."""
    read = {}
    for frame in momentgrenzen_rahmen(LIMITS, HOST):
        for reply in arm.handle(frame):
            r = p.decode_param_reply(reply)
            if r and r[2] == p.PARAM_LIMIT_TORQUE:
                read[r[0]] = r[3]
    return read


def test_every_motor_confirms_its_torque_limit_and_forgets_it_without_power():
    arm = make_arm()
    assert unbestaetigt(LIMITS, write_torque_limits(arm)) == []
    assert [m.params[p.PARAM_LIMIT_TORQUE] for m in arm.motors] == pytest.approx([3.0, 4.0, 6.0, 6.0, 3.0, 3.0])
    arm.set_power(False)
    arm.set_power(True)
    factory = {m.can_id: m.params[p.PARAM_LIMIT_TORQUE] for m in arm.motors}
    assert unbestaetigt(LIMITS, factory) == [1, 2, 3, 4, 5, 6], 'deshalb schreibt der Wächter vor jeder Freigabe'


def read_all(arm, index):
    """Was der Wächter vor einer Freigabe liest: {Motor: Wert}."""
    out = {}
    for m in arm.motors:
        motor, _host, _index, value = p.decode_param_reply(arm.handle(p.make_read_param(m.can_id, HOST, index))[0])
        out[motor] = value
    return out


def judged(arm):
    """(Einwand des Wächters, gemeldete Gelenkwinkel)"""
    seen = {j.can_id: j.joint_position(v) for j, v in zip(arm.joints, read_all(arm, p.PARAM_MECH_POS).values())}
    return winkel_einwand(CFG.joints, seen, ohne_strom(CFG.joints, read_all(arm, p.PARAM_LIMIT_TORQUE))), seen


def switched_off_at(arm, q_off, q_on, factory=False):
    """Der Strom kommt bei q_off wieder, danach kommt der Arm bei q_on zur Ruhe. Beides in Grad."""
    write_torque_limits(arm)
    arm.count_like_factory(factory)
    arm.q = np.radians(q_off)
    arm._sync_motors()
    arm.set_power(False)
    arm.set_power(True)
    arm.q = np.radians(q_on)
    arm._sync_motors()


@pytest.mark.parametrize('factory', [False, True])
def test_after_power_loss_the_watchdog_believes_only_true_angles(factory):
    """Zufällige Stellungen, in denen der Strom wiederkommt, danach hängt der Arm. Was durchgeht, muss stimmen."""
    rng, arm, passed = np.random.default_rng(3), make_arm(), 0
    lower, upper = (np.degrees([getattr(j, k) for j in CFG.joints]) for k in ('lower', 'upper'))
    for _ in range(400):
        q_off, q_on = rng.uniform(lower, upper), rng.uniform(lower, upper)
        q_on[[1, 3]] = rng.uniform((-5, -8), (8, 8))         # so weit hält die Reibung J2 und J4 neben null
        switched_off_at(arm, q_off, q_on, factory)
        text, seen = judged(arm)
        if text is None:
            passed += 1
            assert np.degrees(list(seen.values())) == pytest.approx(q_on, abs=1e-3), (q_off, q_on)
    assert passed > (100 if not factory else 0), 'die Prüfung darf nicht einfach alles ablehnen'


def test_switched_on_while_hanging_the_arm_is_always_believed():
    """So wird der Arm eingerichtet und eingeschaltet: zero_sta 1, Strom an, während er hängt."""
    rng, arm = np.random.default_rng(5), make_arm()
    lower, upper = (np.degrees([getattr(j, k) for j in CFG.joints]) for k in ('lower', 'upper'))
    for _ in range(200):
        q = rng.uniform(lower, upper)
        q[[1, 3]] = rng.uniform((-5, -8), (8, 8))
        switched_off_at(arm, q, q)
        text, seen = judged(arm)
        assert text is None and np.degrees(list(seen.values())) == pytest.approx(q, abs=1e-3), (q, text)


def test_factory_counting_is_noticed_in_the_rest_position():
    """Vergisst jemand, zero_sta umzustellen, fällt das bei der ersten Freigabe auf, weil J5 dann -90° am Motor hat."""
    arm = make_arm()
    switched_off_at(arm, [0.0] * 6, [0.0] * 6, factory=True)
    text, _ = judged(arm)
    assert 'arm_j5' in text and 'zero_sta' in text


def test_known_gap_a_straight_arm_lying_near_72_degrees_looks_like_hanging():
    """Eine Motorumdrehung von J2 sind 72°. Kommt der Strom wieder, während der Arm gestreckt so hoch aufliegt, meldet
    J2 etwa 0°, und das ist von Hängen nicht zu unterscheiden. Erst ein zweiter Geber an J2 (Nonius, A2) kann das."""
    arm = make_arm()
    lying = [0.0, 72.0, 0.0, 0.0, 0.0, 0.0]
    switched_off_at(arm, lying, lying)
    text, seen = judged(arm)
    assert text is None and math.degrees(seen[2]) == pytest.approx(0.0, abs=1e-3)
    bent = [0.0, 72.0, 0.0, 60.0, 0.0, 0.0]
    switched_off_at(arm, bent, bent)
    assert 'hängt nicht frei' in judged(arm)[0], 'mit gebeugtem Ellenbogen fällt es auf'


# ungünstigste Stellungen mit 0,85 kg am Greifpunkt, gerechnet für motoren.yaml
WORST = {'arm_j2': (-76, 90, 10, 0, 99, -1), 'arm_j3': (9, 90, 90, 90, 47, -1), 'arm_j4': (-13, 83, 0, 7, -8, -1)}


@pytest.mark.parametrize('joint', sorted(WORST))
def test_0_85_kg_are_held_below_the_torque_limits(joint):
    start = deg(*WORST[joint])
    arm = make_arm(start)
    write_torque_limits(arm)
    enable_all(arm)
    arm.payload = 0.85
    run(arm, 3.0, hold=start)
    assert np.degrees(np.abs(arm.q - start)).max() < 2.5
    for j, m in zip(arm.joints, arm.motors):
        assert abs(m.torque) < j.limit_torque - 0.3, f'{j.name} an seiner Grenze: {m.torque:.2f} Nm'


@pytest.mark.parametrize('limits', [True, False])
def test_an_overload_makes_the_arm_give_way_instead_of_straining_the_motors(limits):
    """3 kg am Greifpunkt in Bereit: J4 bräuchte 10,7 Nm, J6 5,6 Nm. Mit den Momentgrenzen geben beide nach,
    kein Motor gibt mehr als seine Grenze. Ab Werk hielte der Arm die Last, J4 aber mit 17 Nm Spitzenmoment."""
    arm = make_arm(BEREIT)
    if limits:
        write_torque_limits(arm)
    enable_all(arm)
    run(arm, 1.0, hold=BEREIT)
    arm.payload = 3.0
    strongest = np.zeros(6)
    for step in range(3000):
        if step % 10 == 0:
            for joint, target in zip(arm.joints, BEREIT):
                arm.handle(p.make_motion(joint.can_id, joint.profile, joint.motor_position(target), 0.0, 0.0,
                                         joint.kp, joint.kd))
        arm.step(DT)
        strongest = np.maximum(strongest, [abs(m.torque) for m in arm.motors])
    deviation = np.degrees(np.abs(arm.q - BEREIT))
    if limits:
        assert all(t <= j.limit_torque + 1e-6 for t, j in zip(strongest, arm.joints)), strongest
        assert deviation[3] > 45.0, 'J4 gibt nach'
    else:
        assert deviation.max() < 8.0 and strongest[3] > 16.0, 'ab Werk hält J4 mit dem Spitzenmoment'


def drive_like_the_driver(arm, targets, seconds, w=None):
    """Alle 10 ms Sollwerte wie der Treiber, mit w durch den Wächter."""
    for step in range(int(round(seconds / DT))):
        if step % 10 == 0:
            for joint, target in zip(arm.joints, targets):
                frame = p.make_motion(joint.can_id, joint.profile, joint.motor_position(target), 0.0, 0.0,
                                      joint.kp, joint.kd)
                for f in (w.weiter(frame) if w else [frame]):
                    arm.handle(f)
        arm.step(DT)


@pytest.mark.parametrize('guard', [False, True])
def test_after_a_fault_the_old_target_pulls_the_arm_unless_the_watchdog_takes_its_torque(guard):
    """Nach einem Stromausfall hängt der Arm. Nach der neuen Freigabe schickt der Treiber noch den alten
    Sollwinkel Bereit. Ohne Wächter springt der Arm dorthin. Mit Wächter bleibt er hängen, bis der Bahnregler
    läuft, und hält dann die gemessene Stellung."""
    arm = make_arm(BEREIT)
    write_torque_limits(arm)
    enable_all(arm)
    run(arm, 1.0, hold=BEREIT)
    arm.set_power(False)
    run(arm, 4.0)
    arm.set_power(True)
    hanging = arm.q.copy()
    write_torque_limits(arm)
    enable_all(arm)
    w = None
    if guard:
        w = Waechter(CFG)
        w.oeffnen()                                     # eine Person gibt neu frei
    drive_like_the_driver(arm, BEREIT, 2.0, w)
    moved = np.degrees(np.abs(arm.q - hanging)).max()
    if not guard:
        assert moved > 30.0, 'ohne Sperre fährt der Arm zum alten Sollwinkel'
        return
    assert moved < 2.0 and w.ohne_moment > 0
    counted = w.ohne_moment
    w.regler_laeuft()
    drive_like_the_driver(arm, list(arm.q), 1.0, w)      # Bahnregler hält die gemessene Stellung
    assert w.ohne_moment == counted and np.degrees(np.abs(arm.q - hanging)).max() < 2.0
    assert arm.modes() == [p.MODE_RUN] * 6
