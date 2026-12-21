"""Prüft den Gleichtakt der Attrappe ohne ROS."""
import threading
import time

import pytest

from roboterarm_sim.takt import Takt


class Uhr:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def test_without_a_running_motor_the_next_step_does_not_wait():
    takt = Takt(warte_max_s=5.0)
    takt.tick([])
    start = time.monotonic()
    assert takt.warten()
    assert time.monotonic() - start < 0.5


def test_it_waits_until_every_running_motor_has_its_set_point():
    takt = Takt(warte_max_s=5.0)
    takt.tick([1, 2, 3])

    def treiber():
        for motor in (3, 1, 2):
            time.sleep(0.01)
            takt.sollwert(motor)

    threading.Thread(target=treiber).start()
    assert takt.warten()
    assert takt.unvollstaendig == 0
    assert len(takt.latenz_ms) == 1 and takt.latenz_ms[0] >= 20.0


def test_a_silent_driver_does_not_stop_the_time():
    takt = Takt(warte_max_s=0.05)
    takt.tick([1, 2])
    takt.sollwert(1)
    start = time.monotonic()
    assert not takt.warten()
    assert 0.04 <= time.monotonic() - start < 1.0
    assert takt.unvollstaendig == 1
    assert takt.statistik()['unvollstaendig'] == 1


def test_set_points_of_the_last_step_do_not_count_for_the_next():
    takt = Takt(warte_max_s=0.05)
    takt.tick([1])
    takt.sollwert(1)
    assert takt.warten()
    takt.tick([1])
    assert not takt.warten()


def test_the_longest_gap_counts_only_while_a_motor_runs():
    uhr = Uhr()
    takt = Takt(uhr=uhr)
    for pause in (0.01, 0.12, 0.01):
        takt.tick([1])
        uhr.t += pause
        takt.sollwert(1)
    assert takt.statistik()['luecke_ms'] == pytest.approx(120.0)
    takt.tick([])                                      # Motor 1 ist aus Run: die Pause danach zählt nicht
    uhr.t += 5.0
    takt.tick([1])
    takt.sollwert(1)
    assert takt.statistik()['luecke_ms'] == pytest.approx(120.0)


def test_the_simulation_never_runs_ahead_of_the_wall_clock():
    uhr = Uhr()
    takt = Takt(takt_s=0.01, echtzeit_max=1.0, uhr=uhr)
    assert takt.bremse() == 0.0
    assert takt.bremse() == pytest.approx(0.01)        # gleich danach: einen Takt warten
    uhr.t += 0.01
    assert takt.bremse() == pytest.approx(0.01)


def test_a_slow_simulation_does_not_race_to_catch_up():
    uhr = Uhr()
    takt = Takt(takt_s=0.01, echtzeit_max=1.0, uhr=uhr)
    takt.bremse()
    uhr.t += 2.0                                       # der Rechner hing 2 s
    assert takt.bremse() == 0.0
    assert takt.bremse() == pytest.approx(0.01), 'danach wieder im Takt, ohne die 2 s nachzuholen'


def test_half_real_time_spaces_the_steps_twice_as_far():
    uhr = Uhr()
    takt = Takt(takt_s=0.01, echtzeit_max=0.5, uhr=uhr)
    takt.bremse()
    assert takt.bremse() == pytest.approx(0.02)


@pytest.mark.parametrize('kwargs', [{'takt_s': 0}, {'echtzeit_max': 0}, {'warte_max_s': -1}])
def test_nonsense_settings_are_refused(kwargs):
    with pytest.raises(ValueError):
        Takt(**kwargs)
