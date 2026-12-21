"""Prüft den Wächter für Freigabebefehle (A4) ohne ROS."""
import pytest

from roboterarm_robstride import protocol as p
from roboterarm_robstride.waechter import Waechter

HOST = 253
MOTOREN = (1, 2, 3, 4, 5, 6)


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
    assert w.zustand() == {'fenster_offen': False, 'durchgelassen': 0, 'gesperrt': 0, 'letzte_sperre_motor': None}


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
