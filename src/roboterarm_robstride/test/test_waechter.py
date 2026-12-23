"""Prüft den Wächter für Freigabebefehle (A4) ohne ROS."""
import math

import pytest
import yaml

from roboterarm_robstride import joints
from roboterarm_robstride import protocol as p
from roboterarm_robstride.waechter import Waechter, momentgrenzen_rahmen, ohne_strom, unbestaetigt, winkel_einwand

HOST = 253
MOTOREN = (1, 2, 3, 4, 5, 6)
RS02 = p.PROFILES['RS02']


class Uhr:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


@pytest.fixture
def uhr():
    return Uhr()


@pytest.fixture
def w(uhr):
    return Waechter(MOTOREN, clock=uhr, fenster_max_s=15.0, stopp_pause_s=0.1)


def test_everything_but_enable_passes_unchanged(w):
    frames = [p.make_stop(3, HOST), p.make_stop(3, HOST, clear_fault=True), p.make_read_param(2, HOST, 0x7019),
              p.make_write_param(2, HOST, 0x7028, 4000), p.make_set_zero(5, HOST), p.make_get_id(1, HOST),
              p.make_motion(1, p.PROFILES['RS02'], 0.1, 0.0, 0.0, 50.0, 1.0)]
    for f in frames:
        assert w.weiter(f) == [f]
    assert w.zustand() == {'fenster_offen': False, 'durchgelassen': 0, 'gesperrt': 0, 'letzte_sperre_motor': None,
                           'ohne_moment_bis_regler': False, 'ohne_moment': 0, 'momentgrenzen': None}


def test_enable_passes_only_while_a_person_releases(w):
    w.oeffnen()
    for m in MOTOREN:
        assert w.weiter(p.make_enable(m, HOST)) == [p.make_enable(m, HOST)]
    w.schliessen()
    assert w.durchgelassen == 6 and not w.sperren


def test_an_enable_outside_the_window_never_reaches_the_motor_and_stops_all(w):
    out = w.weiter(p.make_enable(4, HOST))
    assert p.make_enable(4, HOST) not in out
    assert [f.type for f in out] == [p.TYPE_STOP] * 6
    assert sorted(f.destination for f in out) == list(MOTOREN)
    assert all(f.area & 0xFF == HOST for f in out), 'die Motoren antworten dem Treiber'
    assert all(f.data[0] == 0 for f in out), 'Halt ohne Fehler zu löschen'
    assert w.zustand()['gesperrt'] == 1 and w.zustand()['letzte_sperre_motor'] == 4


def test_the_drivers_retries_are_all_blocked_and_stops_are_not_flooded(w, uhr):
    first = w.weiter(p.make_enable(2, HOST))
    uhr.t += 0.03
    again = w.weiter(p.make_enable(2, HOST))                 # der Treiber versucht es nach 30 ms erneut
    uhr.t += 0.03
    other = w.weiter(p.make_enable(5, HOST))
    uhr.t += 0.2
    later = w.weiter(p.make_enable(2, HOST))
    assert len(first) == 6 and again == [] and other == [] and len(later) == 6
    assert len(w.sperren) == 4 and w.durchgelassen == 0


def test_the_window_closes_by_itself(w, uhr):
    w.oeffnen()
    uhr.t += 14.9
    assert w.fenster_offen
    uhr.t += 0.2
    assert not w.fenster_offen
    assert p.make_enable(1, HOST) not in w.weiter(p.make_enable(1, HOST))


def test_closing_ends_the_window_at_once(w):
    w.oeffnen()
    w.schliessen()
    assert not w.fenster_offen
    assert len(w.weiter(p.make_enable(6, HOST))) == 6


def test_a_wachter_needs_motors():
    with pytest.raises(ValueError):
        Waechter([])


# ---- Momentgrenze ---------------------------------------------------------------------------

def test_torque_limit_is_written_and_read_back_for_every_motor():
    out = momentgrenzen_rahmen({2: 4.0, 1: 3.0}, HOST)
    assert [(f.type, f.destination) for f in out] == [(p.TYPE_WRITE_PARAM, 1), (p.TYPE_READ_PARAM, 1),
                                                      (p.TYPE_WRITE_PARAM, 2), (p.TYPE_READ_PARAM, 2)]
    assert all(f.area & 0xFF == HOST for f in out), 'mit der Absendernummer des Treibers'
    assert all(int.from_bytes(f.data[:2], 'little') == p.PARAM_LIMIT_TORQUE for f in out)
    assert p.param_unpack(p.PARAM_LIMIT_TORQUE, out[2].data[4:8]) == pytest.approx(4.0)
    assert not any(f.type == p.TYPE_ENABLE for f in out)


def test_a_missing_or_different_answer_is_not_confirmed():
    grenzen = {1: 3.0, 2: 4.0, 3: 6.0}
    assert unbestaetigt(grenzen, {1: 3.0, 2: 4.0, 3: 6.0}) == []
    assert unbestaetigt(grenzen, {1: 3.0, 2: 17.0}) == [2, 3]
    assert unbestaetigt(grenzen, {}) == [1, 2, 3]


# ---- Winkel vor der Freigabe ----------------------------------------------------------------

CFG = joints.load()


def winkel(*grad):
    return {j.can_id: math.radians(g) for j, g in zip(CFG.joints, grad)}


def einwand(*grad, stromlos=MOTOREN, davor=None):
    return winkel_einwand(CFG.joints, winkel(*grad), set(stromlos), davor and winkel(*davor))


def test_a_freely_hanging_arm_is_believed():
    assert einwand(0, 0, 0, 0, 0, 0) is None
    assert einwand(-100, 6.9, 150, -7.0, 200, -19) is None, 'J1, J3, J5 und J6 zieht die Schwerkraft nicht auf null'


@pytest.mark.parametrize('j2', [70.5, -73.5])
def test_j2_one_motor_turn_off_is_refused(j2):
    text = einwand(8, j2, 28.6, 1.2, 87.4, 4.9)
    assert 'arm_j2' in text and 'vermutlich bei -1,5°' in text and 'Motorstrom aus- und wieder einschalten' in text


def test_a_direct_joint_one_turn_off_is_refused_even_without_power_loss():
    text = einwand(0, 0, 0, 358.8, 0, 0, stromlos=())
    assert 'arm_j4' in text and '-1,2°' in text and 'arm_j2' not in text


@pytest.mark.parametrize('j2, j4', [(40, 62), (0, 62), (40, 0), (-20, 0)])
def test_after_power_loss_the_arm_must_hang(j2, j4):
    assert 'hängt nicht frei' in einwand(0, j2, 0, j4, 0, 0)


def test_with_power_since_the_last_release_the_arm_may_lie_anywhere():
    assert einwand(0, 71.5, 0, 62, 0, 0, stromlos=()) is None
    assert einwand(0, 71.5, 0, 62, 0, 0, stromlos=(4, 5)) is None, 'J2 kennt seine Umdrehungen noch'


def test_a_joint_behind_its_limit_is_refused():
    assert 'arm_j3 meldet -35,0°, erlaubt sind -33,0° bis 153,0°. Von Hand' in einwand(0, 0, -35, 0, 0, 0)


def test_a_swinging_arm_is_refused():
    assert 'bewegt sich noch' in einwand(0, 2, 0, 1, 0, 0, davor=(0, 7, 0, 1, 0, 0))
    assert einwand(0, 2, 0, 1, 0, 0, davor=(0, 2.5, 0, 1, 40, 0)) is None


def test_a_power_loss_shows_in_the_torque_limit():
    grenzen = {j.can_id: j.limit_torque for j in CFG.joints}
    assert ohne_strom(CFG.joints, grenzen) == set()
    assert ohne_strom(CFG.joints, {**grenzen, 2: RS02.torque}) == {2}
    assert ohne_strom(CFG.joints, {}) == set(MOTOREN)


@pytest.mark.parametrize('joint, change', [('arm_j2', {'hang_tol_deg': None}), ('arm_j2', {'hang_tol_deg': 40.0}),
                                           ('arm_j5', {'position_offset': 0.0})])
def test_a_motor_whose_angle_stays_ambiguous_is_refused_in_the_config(joint, change, tmp_path):
    raw = yaml.safe_load(joints.default_path().read_text(encoding='utf-8'))
    raw['joints'][joint].update(change)
    raw['joints'][joint] = {k: v for k, v in raw['joints'][joint].items() if v is not None}
    path = tmp_path / 'motoren.yaml'
    path.write_text(yaml.safe_dump(raw), encoding='utf-8')
    with pytest.raises(ValueError, match=joint):
        joints.load(path)


# ---- Ohne Moment, bis der Bahnregler läuft -------------------------------------------------------


@pytest.fixture
def sperre(uhr):
    return Waechter(MOTOREN, clock=uhr, profile={m: RS02 for m in MOTOREN})


def ziel(motor, winkel, kp=150.0, kd=2.0):
    return p.make_motion(motor, RS02, winkel, 0.0, 0.0, kp, kd)


def test_after_a_release_targets_go_on_without_torque_until_the_controller_runs(sperre):
    """Wie nach einem Busaussetzer: Der Treiber schickt nach der neuen Freigabe noch den alten Sollwinkel 1,57."""
    f = ziel(4, 1.57)
    assert sperre.weiter(f) == [f], 'vor der ersten Freigabe ändert der Wächter nichts'
    sperre.oeffnen()
    out = sperre.weiter(f)
    assert len(out) == 1 and out[0].destination == 4 and out[0].type == p.TYPE_MOTION
    m = p.decode_motion(out[0], RS02)
    assert m.kp == 0.0 and m.velocity == pytest.approx(0.0, abs=2e-3) and m.torque == pytest.approx(0.0, abs=1e-3)
    assert m.kd == pytest.approx(2.0, abs=1e-3), 'die Dämpfung bleibt'
    sperre.schliessen()
    assert p.decode_motion(sperre.weiter(f)[0], RS02).kp == 0.0, 'auch nach dem Fenster, bis der Bahnregler läuft'
    sperre.regler_laeuft()
    assert sperre.weiter(f) == [f]
    z = sperre.zustand()
    assert z['ohne_moment'] == 2 and z['ohne_moment_bis_regler'] is False


def test_targets_without_position_gain_pass_unchanged(sperre):
    sperre.oeffnen()
    neutral = ziel(1, 0.0, kp=0.0)                     # so schickt der Treiber ohne Bahnregler
    assert sperre.weiter(neutral) == [neutral] and sperre.ohne_moment == 0


def test_every_release_starts_without_torque_again(sperre):
    sperre.oeffnen()
    sperre.regler_laeuft()
    sperre.oeffnen()                                   # nach einem Fehler gibt eine Person neu frei
    assert p.decode_motion(sperre.weiter(ziel(2, 0.3))[0], RS02).kp == 0.0


def test_without_profiles_targets_are_not_read(w):
    w.oeffnen()
    f = ziel(1, 3.0)
    assert w.weiter(f) == [f]


def test_the_watchdog_runs_on_the_wall_clock_even_in_lockstep():
    """Eine Startdatei darf ihn nicht auf Simulationszeit stellen, das bremste die Sollwerte (21.12.2026)."""
    rclpy = pytest.importorskip('rclpy')
    import threading
    from types import SimpleNamespace
    from roboterarm_robstride import waechter_node as wn
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    try:
        weg = wn.Weiterleitung(Waechter(MOTOREN), threading.Lock())
        dienst = wn.WaechterNode(weg.w, weg.lock, weg, SimpleNamespace(joints=()))
        for node in (weg, dienst):
            assert node.get_parameter('use_sim_time').value is False, node.get_name()
            node.destroy_node()
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize('erlaubt', [False, True])
@pytest.mark.parametrize('lage, wort', [(['move_group (Prozess 7)'], 'move_group (Prozess 7)'),
                                        (OSError('keine Tabelle'), 'nicht feststellen (keine Tabelle)'), ([], None)])
def test_no_release_while_another_computer_could_reach_the_arm(monkeypatch, erlaubt, lage, wort):
    """Auch wenn es sich nicht feststellen lässt. Nur eine Simulation darf das mit heimnetz_erlaubt übergehen."""
    rclpy = pytest.importorskip('rclpy')
    import threading
    from types import SimpleNamespace
    from std_srvs.srv import SetBool
    from roboterarm_robstride import waechter_node as wn

    def erreichbare(domaene):
        if isinstance(lage, OSError):
            raise lage
        return lage
    monkeypatch.setattr(wn.netz, 'erreichbare', erreichbare)
    rclpy.init(args=['--ros-args', '-p', f'heimnetz_erlaubt:={str(erlaubt).lower()}'])
    try:
        weg = wn.Weiterleitung(Waechter(MOTOREN), threading.Lock())
        dienst = wn.WaechterNode(weg.w, weg.lock, weg, SimpleNamespace(joints=()))
        angefasst = []
        dienst.cm = SimpleNamespace(wait_for_service=lambda timeout_sec: angefasst.append('controller_manager'))
        for freigeben in (True, False):
            angefasst.clear()
            antwort = dienst.on_release(SetBool.Request(data=freigeben), SetBool.Response())
            gesperrt = freigeben and wort is not None and not erlaubt
            assert antwort.success is False and (wort is not None and wort in antwort.message) == gesperrt
            assert angefasst == ([] if gesperrt else ['controller_manager']), 'abschalten geht immer'
        for node in (weg, dienst):
            node.destroy_node()
    finally:
        rclpy.shutdown()
