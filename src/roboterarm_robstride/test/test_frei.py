"""Wann darf der Arm den Strom behalten, wenn der Rechner ausfällt (contracts/frei.md)? Ohne ROS."""
import json
from types import SimpleNamespace

import pytest

from roboterarm_robstride import joints
from roboterarm_robstride import protocol as p
from roboterarm_robstride.frei import NEBEN, FreierWeg
from roboterarm_robstride.waechter import AUS, FREI, GEREGELT, HAELT, HITZE, PAUSE, SENKT, UNKLAR, Waechter

CFG = joints.load()
HOST = CFG.host_id
A, B, C = [0.0] * 6, [0.0, 0.5, 0.0, 0.5, 0.0, 0.0], [-0.4, 0.5, 0.0, 0.5, 0.0, 0.0]
WEIT = 1.5 * NEBEN


def zwischen(a, b, t):
    return [x + (y - x) * t for x, y in zip(a, b)]


def daneben(q, um=WEIT, gelenk=2):
    return [v + (um if i == gelenk else 0.0) for i, v in enumerate(q)]


# ---- der Weg -----------------------------------------------------------------------------------------------------------

@pytest.fixture
def weg():
    w = FreierWeg()
    w.setzen([A, B, C])
    return w


def test_only_on_the_way_there_is_clearance(weg):
    assert not FreierWeg().frei(A), 'ohne Weg nirgends'
    for q in (A, zwischen(A, B, 0.3), daneben(zwischen(A, B, 0.6), 0.9 * NEBEN), B, zwischen(B, C, 0.5), C, C):
        assert weg.frei(q)


@pytest.mark.parametrize('gelenk', range(6))
def test_who_leaves_the_way_is_not_free_even_when_it_comes_back(weg, gelenk):
    mitte = zwischen(A, B, 0.5)                             # entlang des Wegs drehen sich J2 und J4 gemeinsam
    assert weg.frei(mitte) and not weg.frei(daneben(mitte, 3 * NEBEN, gelenk)) and not weg.frei(mitte)


def test_behind_the_arm_and_past_its_end_the_way_no_longer_counts(weg):
    assert weg.frei(zwischen(B, C, 0.5)) and not weg.frei(zwischen(A, B, 0.5)), 'zurück nur mit einem neuen Weg'
    weg.setzen([A, B])
    assert weg.frei(B) and not weg.frei(zwischen(A, B, 0.9)), 'am Ende gilt nur noch das Ende: Der Roboter fährt weiter'


def test_the_first_part_of_a_way_may_be_without_clearance(weg):
    weg.setzen([A, B, C], frei_ab=1)
    assert [weg.frei(q) for q in (A, zwischen(A, B, 0.9), zwischen(B, C, 0.2), C)] == [False, False, True, True]
    weg.setzen([A, B, C], frei_ab=1)
    assert not weg.frei(A) and not weg.frei(daneben(A)) and not weg.frei(zwischen(B, C, 0.2)), 'verlassen ist verlassen'


@pytest.mark.parametrize('text', ['', 'nix', '[]', '{}', '{"weg": 3}', '{"weg": [[0, 0, 0]]}', '{"weg": [[0, 0, 0, 0, 0, "x"]]}',
                                  '{"weg": [[0, 0, 0, 0, 0, NaN]]}', '{"weg": [[0, 0, 0, 0, 0, 0]], "frei_ab": -1}',
                                  '{"weg": [[0, 0, 0, 0, 0, 0]], "frei_ab": null}'])
def test_what_cannot_be_read_means_no_clearance(weg, text):
    assert not weg.lesen(text, 6) and not weg.frei(A) and weg.gesagt


def test_a_program_names_the_way(weg):
    assert weg.lesen(json.dumps({'weg': [C, B], 'frei_ab': 0}), 6) and weg.frei(C) and not weg.frei(A)
    assert weg.lesen('{"weg": []}', 6) and not weg.frei(C), 'ein leerer Weg heißt: Der Arm arbeitet'


# ---- der Wächter -------------------------------------------------------------------------------------------------------

@pytest.fixture
def w():
    uhr = SimpleNamespace(t=100.0)
    out = Waechter(CFG, clock=lambda: uhr.t)
    out.uhr = uhr
    return out


def ziele(w, q, regler=True):
    """Der Treiber schickt jedem Motor seinen Sollwert."""
    for j, v in zip(CFG.joints, q):
        w.weiter(p.make_motion(j.can_id, j.profile, j.motor_position(v), 0.0, 0.0, j.kp if regler else 0.0, j.kd))


def meldet(j, betriebsart=p.MODE_RUN, moment=0.0):
    return SimpleNamespace(mode=betriebsart, torque=moment, position=0.0, temperature=30.0)


def freigegeben(w, q=A):
    w.oeffnen()
    w.schliessen()
    w.regler_laeuft()
    ziele(w, q)
    assert w.stufe == GEREGELT
    return w


def unterwegs(w):
    """Auf einem angesagten Weg, in der Mitte."""
    freigegeben(w)
    w.weg.lesen(json.dumps({'weg': [A, B]}), 6)
    ziele(w, zwischen(A, B, 0.5))
    assert w.nicht_frei() is None
    return w


def test_without_torque_the_arm_cannot_press(w):
    assert w.stufe == AUS and w.nicht_frei() is None
    w.oeffnen()
    assert w.stufe == FREI and w.nicht_frei() is None
    w.stufe = UNKLAR
    assert 'weiß noch nicht' in w.nicht_frei()


def test_off_counts_only_once_every_motor_has_confirmed_it(w):
    freigegeben(w)
    w.stufe = FREI
    w.anhalten()
    assert w.stufe == AUS and 'bestätigt' in w.nicht_frei()
    w.takt()
    w.uhr.t += 2.0
    w.takt()
    assert not w.haelt_an and w.nicht_bestaetigt and 'bestätigt' in w.nicht_frei(), 'er hat aufgegeben, sicher ist es nicht'
    w.anhalten()
    for j in CFG.joints:
        w.lage[j.can_id] = w.uhr.t, meldet(j, p.MODE_RESET)
    w.takt()
    assert w.nicht_frei() is None


@pytest.mark.parametrize('q, frei', [(A, True), ([0.0, 0.2, 0.0, -0.2, 0.5, 0.0], True), ([0.0, 0.7, 0.0, 0.9, 0.0, 0.0], False)])
def test_after_a_release_an_arm_that_hangs_is_free_until_it_moves(w, q, frei):
    """Eben hing er noch lose dort. Lag er dagegen auf, drückt er vielleicht, sobald er hält."""
    freigegeben(w, q)
    assert (w.nicht_frei() is None) == frei
    ziele(w, daneben(q))
    assert 'arbeitet' in w.nicht_frei()


def test_while_the_controller_takes_over_the_arm_is_not_free(w):
    w.oeffnen()
    w.schliessen()
    w.regler_laeuft()
    j = CFG.joints[0]
    w.weiter(p.make_motion(j.can_id, j.profile, 0.0, 0.0, 0.0, j.kp, j.kd))
    assert 'übernimmt' in w.nicht_frei()


def test_whoever_says_that_the_arm_works_is_believed_at_once(w):
    freigegeben(w)
    assert w.nicht_frei() is None
    w.weg.lesen('{"weg": []}', 6)
    assert 'arbeitet' in w.nicht_frei()
    w.oeffnen()                                             # eine neue Freigabe beginnt von vorn
    w.stufe = FREI
    w.schliessen()
    w.weg.lesen('{"weg": []}', 6)                           # gleich nach der Freigabe gesagt zählt es auch
    w.regler_laeuft()
    ziele(w, A)
    assert 'arbeitet' in w.nicht_frei()


def test_a_way_nobody_named_is_not_free(w):
    """Fährt ein Programm los, ohne etwas zu sagen, fällt es nach einem Grad auf."""
    unterwegs(w)
    ziele(w, daneben(zwischen(A, B, 0.5)))
    assert 'arbeitet' in w.nicht_frei()
    ziele(w, zwischen(A, B, 0.5))
    assert 'arbeitet' in w.nicht_frei(), 'er könnte inzwischen etwas halten'


@pytest.mark.parametrize('stufe', [PAUSE, HAELT])
def test_a_free_arm_stays_free_when_the_driver_fails(w, stufe):
    unterwegs(w)
    if stufe == PAUSE:
        w.uhr.t += 1.0
        w.takt()
    else:
        w.halten('Test')
    assert w.stufe == stufe and w.nicht_frei() is None
    if stufe == HAELT:                                      # eine Person gibt neu frei, der Bahnregler läuft wieder
        w.oeffnen()
        w.schliessen()
        w.regler_laeuft()
    haengt = [v + 0.03 for v in zwischen(A, B, 0.5)]        # er beginnt dort, wo der Arm wirklich hängt
    ziele(w, haengt)
    assert w.stufe == GEREGELT and w.nicht_frei() is None
    ziele(w, daneben(haengt))
    assert w.nicht_frei() is not None


@pytest.mark.parametrize('stufe', [PAUSE, HAELT])
@pytest.mark.parametrize('warum', ['arbeitet', 'zu weit'])
def test_a_working_arm_does_not_become_free_when_the_driver_comes_back(w, stufe, warum):
    unterwegs(w)
    if warum == 'arbeitet':
        w.weg.lesen('{"weg": []}', 6)
    w.stufe = stufe
    w.oeffnen()
    w.schliessen()
    w.regler_laeuft()
    ziele(w, [v + (0.0 if warum == 'arbeitet' else 0.1) for v in zwischen(A, B, 0.5)])
    assert w.stufe == GEREGELT and 'arbeitet' in w.nicht_frei()


def test_a_motor_that_presses_or_lets_go_ends_it(w):
    unterwegs(w)
    j2, j4 = CFG.joints[1], CFG.joints[3]
    w.gesehen = {j.can_id: (w.uhr.t, meldet(j, moment=0.8 * j.limit_torque)) for j in CFG.joints}
    assert w.nicht_frei() is None, 'so viel braucht er auch, wenn er nur 0,85 kg trägt'
    w.gesehen[j2.can_id] = w.uhr.t, meldet(j2, moment=-0.95 * j2.limit_torque)
    assert w.nicht_frei() == 'arm_j2 drückt mit aller erlaubten Kraft'
    w.gesehen[j2.can_id] = w.uhr.t, meldet(j2)
    assert w.nicht_frei() is None
    w.gesehen[j4.can_id] = w.uhr.t, meldet(j4, p.MODE_RESET)
    assert w.nicht_frei() == 'arm_j4 hält nicht'
    w.uhr.t += 1.0
    assert w.nicht_frei() is None, 'der Bus ist weg: Die Motoren halten ihren letzten Sollwert, und der liegt auf dem Weg'


def test_going_down_is_not_free(w):
    unterwegs(w)
    assert w.senken('Test', HITZE) and w.stufe == SENKT and 'senkt sich' in w.nicht_frei()
    w.stufe = HAELT                                         # der Bus fiel dabei aus, der Arm hält unterwegs
    assert 'arbeitet' in w.nicht_frei()


def test_the_old_way_ends_with_the_next_release(w):
    unterwegs(w)
    w._aus('Test')
    freigegeben(w, zwischen(A, B, 0.8))                     # er liegt irgendwo auf, nicht zufällig wieder auf dem alten Weg
    assert abs(zwischen(A, B, 0.8)[1]) > CFG.joints[1].hang_tol and 'arbeitet' in w.nicht_frei()


def test_the_board_hears_it_ten_times_a_second_and_at_every_change(w):
    rclpy = pytest.importorskip('rclpy')
    import threading
    import time
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool, String

    from roboterarm_robstride import waechter_node as wn
    rclpy.init()
    try:
        w.clock = time.monotonic
        weg = wn.Weiterleitung(w, threading.Lock())
        dienst = wn.WaechterNode(w, weg.lock, weg, CFG)
        platine = rclpy.create_node('platine')
        gehoert = []
        platine.create_subscription(Bool, 'arm/frei', lambda m: gehoert.append((time.monotonic(), m.data)), 10)
        sagen = platine.create_publisher(String, 'arm/freier_weg', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        ex = SingleThreadedExecutor()
        ex.add_node(dienst)
        ex.add_node(platine)
        threading.Thread(target=dienst.halteschleife, daemon=True).start()

        def warte(sekunden, bis=lambda: False):
            ende = time.monotonic() + sekunden
            while time.monotonic() < ende and not bis():
                ex.spin_once(timeout_sec=0.01)
        warte(1.0, lambda: gehoert)
        gehoert.clear()
        warte(1.0)
        assert 8 <= len(gehoert) <= 12 and all(frei for _, frei in gehoert), 'aus und ohne Kraft'
        freigegeben(w)
        for text, soll in (('{"weg": []}', False), (json.dumps({'weg': [A, B]}), True), ('kaputt', False)):
            ab = time.monotonic()
            sagen.publish(String(data=text))
            warte(1.0, lambda: gehoert[-1][1] == soll)
            assert gehoert[-1][1] == soll and gehoert[-1][0] - ab < 0.2, f'{text}: {gehoert[-1][0] - ab:.2f} s'
            warte(0.15)
            dienst.publish()
            assert (dienst.nicht_frei is None) == soll
        for node in (weg, dienst, platine):
            node.destroy_node()
    finally:
        rclpy.shutdown()
