"""Fällt der Arm? Jede Ausfallursache einzeln am Armmodell mit Schwerkraft, mit dem Wächter dazwischen. Ohne ROS."""
import copy
import functools
import math
from pathlib import Path

import numpy as np
import pytest
import xacro
import yaml

from roboterarm_robstride import joints
from roboterarm_robstride import protocol as p
from roboterarm_robstride.waechter import (AUS, FREI, GEREGELT, HAELT, PAUSE, PERSON, SENKT, UNKLAR, Waechter, momentgrenzen_rahmen,
                                           ueberwachung_rahmen)
from roboterarm_sim.arm import FakeArm

SRC = Path(__file__).resolve().parents[2]
URDF = xacro.process_file(str(SRC / 'roboterarm_description' / 'urdf' / 'roboterarm.urdf.xacro')).toxml()
SIM = yaml.safe_load((SRC / 'roboterarm_sim' / 'config' / 'sim.yaml').read_text(encoding='utf-8'))
CFG = joints.load()
HOST = CFG.host_id
RS02 = p.PROFILES['RS02']
GRENZEN = {j.can_id: j.limit_torque for j in CFG.joints}
BEREIT = (0, 35, 0, 90, 90, -20)
GEHOBEN = (0, 85, 0, 60, 45, 0)         # J2 wie bei den Kamerablicken am Tisch
SEITLICH = (-60, 60, 90, 90, 90, 0)
NACHGEBEN = 0.6                         # so viel darf ein Gelenk bei einem Aussetzer nachgeben, Grad


class Treiber:
    """Was robstride_ros2 0.3.0 sendet, soweit es den Arm halten oder fallen lässt (driver.cpp)."""

    def __init__(self, ziel):
        self.ziel, self.regler, self.lebt = list(ziel), True, True

    def takt(self):
        if not self.lebt:
            return []
        if not self.regler:
            return [p.make_motion(j.can_id, j.profile, 0, 0, 0, 0, 0) for j in CFG.joints]
        return [p.make_motion(j.can_id, j.profile, j.motor_position(math.radians(q)), 0, 0, j.kp, j.kd)
                for j, q in zip(CFG.joints, self.ziel)]

    @staticmethod
    def abschalten():
        """disable_all(): dreimal ein Sollwert ohne Kraft und ein Halt an jeden Motor."""
        return [f for _ in range(3) for j in CFG.joints
                for f in (p.make_motion(j.can_id, j.profile, 0, 0, 0, 0, 0), p.make_stop(j.can_id, HOST))]

    @staticmethod
    def starten():
        """start(): Überwachung und Betriebsart schreiben und zurücklesen, dann freigeben."""
        out = []
        for j in CFG.joints:
            out += [*ueberwachung_rahmen([j.can_id], HOST, 4000), p.make_write_param(j.can_id, HOST, p.PARAM_RUN_MODE, 0),
                    p.make_read_param(j.can_id, HOST, p.PARAM_RUN_MODE)]
        for j in CFG.joints:
            out += [p.make_enable(j.can_id, HOST), p.make_motion(j.can_id, j.profile, 0, 0, 0, 0, 0)]
        return out


class Anlage:
    """Treiber, Wächter und Arm, alle in derselben Zeit."""

    def __init__(self, pose=BEREIT, last=0.0, freigeben=True):
        self.arm = FakeArm(CFG, URDF, SIM, [math.radians(q) for q in pose])
        self.arm.payload = last
        self.w = Waechter(CFG, clock=lambda: self.arm.time)
        self.treiber = Treiber(pose)
        self.zum_treiber, self.n = [], 0
        if freigeben:                   # die Stellung hält hier von Anfang an jemand von Hand
            fest = self.arm.q.copy()
            self.freigabe()
            for _ in range(300):
                self.arm.q, self.arm.qd = fest.copy(), np.zeros(6)
                self.laufen(0.001)
            self.laufen(1.0)
            assert self.w.stufe == GEREGELT and self.arm.modes() == [p.MODE_RUN] * 6
        self.merken()

    @staticmethod
    @functools.lru_cache(maxsize=None)
    def _vorlage(pose, last):
        return Anlage(pose, last)

    @classmethod
    def haltend(cls, pose=BEREIT, last=0.0):
        """Freigegeben und in Ruhe. Einmal gerechnet, dann kopiert."""
        a = copy.deepcopy(cls._vorlage(pose, last))
        a.w.clock = lambda: a.arm.time
        return a

    def merken(self):
        self.q0, self.vmax, self.weg = self.arm.q.copy(), 0.0, 0.0

    def zum_bus(self, rahmen):
        for f in rahmen:
            for antwort in self.arm.handle(f):
                if self.w is not None and self.w.hoert_zu and antwort.type == p.TYPE_FEEDBACK:
                    self.w.rueckmeldung(antwort)

    def vom_treiber(self, rahmen):
        """Nur über den Wächter erreicht etwas den Bus."""
        for f in rahmen if self.w is not None else []:
            if (antwort := self.w.antwort(f)) is not None:
                self.zum_treiber.append(antwort)
            self.zum_bus(self.w.weiter(f))

    def freigabe(self):
        """Wie arm/freigeben mit true und danach der Bahnregler."""
        self.zum_bus(momentgrenzen_rahmen(GRENZEN, HOST) + ueberwachung_rahmen(GRENZEN, HOST))
        self.w.oeffnen()
        self.vom_treiber(self.treiber.starten())
        self.w.schliessen()
        self.w.regler_laeuft()

    def laufen(self, sekunden):
        for _ in range(int(round(sekunden * 1000))):
            if self.n % 10 == 0:
                self.vom_treiber(self.treiber.takt())
                if self.w is not None:
                    self.zum_bus(self.w.takt())
            if self.n % 100 == 0 and self.w is not None:
                self.w.pruefen()
            self.arm.step(0.001)
            self.n += 1
            if self.n % 5 == 0 and hasattr(self, 'q0'):
                self.vmax = max(self.vmax, float(np.abs(self.arm.qd).max()))
                self.weg = max(self.weg, math.degrees(np.abs(self.arm.q - self.q0).max()))

    def haelt(self, grad=NACHGEBEN):
        assert self.weg < grad, f'nachgegeben um {self.weg:.2f} Grad, bis {self.vmax:.2f} rad/s, Stufe {self.w and self.w.stufe}'


# ---- Der Motor hält ohne Bus, und nur ohne Überwachung -----------------------------------------------------------------

@pytest.mark.parametrize('pose, last', [(BEREIT, 0.0), (GEHOBEN, 0.85), (SEITLICH, 0.85)])
def test_the_arm_stays_up_when_the_bus_dies(pose, last):
    a = Anlage.haltend(pose, last)
    a.arm.bus_connected = False
    a.laufen(4.0)
    a.haelt()
    a.arm.bus_connected = True
    a.laufen(1.0)
    a.haelt()
    assert a.w.stufe == GEREGELT, 'es geht von selbst weiter, kein Motor hat losgelassen'


def test_with_the_watchdog_of_the_motors_it_would_fall():
    """Gegenprobe: So war es bis zum 24.12.2026."""
    a = Anlage.haltend()
    a.zum_bus(ueberwachung_rahmen(GRENZEN, HOST, 4000))
    a.arm.bus_connected = False
    a.laufen(2.0)
    assert a.weg > 30.0 and a.vmax > 5.0


def test_the_watchdog_of_the_driver_never_reaches_a_motor():
    a = Anlage.haltend()
    assert [m.params[p.PARAM_CAN_TIMEOUT] for m in a.arm.motors] == [0] * 6
    geantwortet = [p.decode_param_reply(f) for f in a.zum_treiber]
    assert geantwortet == [(m, HOST, p.PARAM_CAN_TIMEOUT, 4000) for m in GRENZEN], 'der Treiber bekommt, was er erwartet'


# ---- Programme fallen aus --------------------------------------------------------------------------------------------

def test_the_driver_dies():
    a = Anlage.haltend()
    a.treiber.lebt = False
    a.laufen(5.0)
    a.haelt()
    assert a.w.stufe == PAUSE and 'keine Sollwerte' in a.w.grund
    a.treiber.lebt = True
    a.laufen(1.0)
    a.haelt()
    assert a.w.stufe == GEREGELT, 'er hing nur, es geht ohne Person weiter'


def test_the_driver_gives_up_and_wants_to_switch_everything_off():
    a = Anlage.haltend()
    a.treiber.lebt = False
    a.vom_treiber(a.treiber.abschalten())
    a.laufen(5.0)
    a.haelt()
    assert a.w.stufe == HAELT and 'aufgegeben' in a.w.grund and a.w.aufgehalten == 18
    a.treiber.lebt = True
    a.laufen(1.0)
    assert a.w.stufe == HAELT, 'erst eine Person entscheidet'
    a.haelt()


def test_somebody_switches_the_controller_off_and_on():
    a = Anlage.haltend()
    a.treiber.regler = False
    a.laufen(3.0)
    a.haelt()
    assert a.w.stufe == PAUSE and 'Bahnregler' in a.w.grund
    a.treiber.regler = True
    a.laufen(1.0)
    a.haelt()
    assert a.w.stufe == GEREGELT


@pytest.mark.parametrize('art', [p.TYPE_STOP, p.TYPE_SET_ZERO, p.TYPE_SET_CAN_ID, p.TYPE_WRITE_PARAM, p.TYPE_SAVE])
def test_no_command_of_the_driver_takes_the_force_from_a_raised_arm(art):
    a = Anlage.haltend()
    vorher = a.arm.counts()
    for motor in GRENZEN:
        a.vom_treiber([p.Frame(art << 24 | HOST << 8 | motor, bytes([1]) + bytes(7))])
    assert all(a.arm.counts()[j].get(p.TYPE_NAMES[art], 0) == vorher[j].get(p.TYPE_NAMES[art], 0) for j in vorher)
    a.laufen(1.0)
    a.haelt()


def test_the_guard_dies_and_takes_over_again():
    a = Anlage.haltend(GEHOBEN, 0.85)
    a.w = None
    a.laufen(3.0)
    a.haelt()
    a.w = Waechter(CFG, clock=lambda: a.arm.time, stufe=UNKLAR)
    a.vom_treiber(a.treiber.abschalten())
    a.laufen(0.5)
    a.haelt()
    assert a.w.stufe == UNKLAR and a.w.soll == {}, 'bis er es weiß, lässt er nichts durch'
    for f in momentgrenzen_rahmen(GRENZEN, HOST):
        for antwort in a.arm.handle(f):
            if antwort.type == p.TYPE_FEEDBACK:
                a.w.rueckmeldung(antwort)
    a.w.uebernehmen()
    assert a.w.stufe == HAELT and 'neu gestartet' in a.w.grund
    a.laufen(3.0)
    a.haelt()


def test_after_a_restart_a_hanging_arm_is_simply_off():
    a = Anlage((0,) * 6, freigeben=False)
    a.w = Waechter(CFG, clock=lambda: a.arm.time, stufe=UNKLAR)
    a.w.uebernehmen()
    assert a.w.stufe == AUS and a.w.grund is None


# ---- ein einzelner Motor, Hitze, Strom -------------------------------------------------------------------------------

@pytest.mark.parametrize('name', ['arm_j3', 'arm_j4', 'arm_j6'])
def test_one_motor_fails_and_the_others_hold(name):
    a = Anlage.haltend()
    a.arm.set_fault(name, p.FAULT_OVERTEMPERATURE)
    nummer = next(j.can_id for j in CFG.joints if j.name == name)
    a.vom_treiber([p.make_enable(nummer, HOST)])        # seine Wiederfreigabe
    a.treiber.lebt = False
    a.vom_treiber(a.treiber.abschalten())
    a.laufen(3.0)
    andere = [i for i, j in enumerate(CFG.joints) if j.name != name]
    assert math.degrees(np.abs(a.arm.q - a.q0)[andere].max()) < 2.0
    assert a.w.stufe == HAELT and name in a.w.grund and a.w.zustand()['ohne_kraft'] == [name]
    assert a.arm.counts()[name].get('enable') == 1, 'niemand gibt ihn von selbst wieder frei'


@pytest.mark.parametrize('ab', ['arm_j2', 'arm_j3', 'arm_j5'])
def test_a_loose_cable_inside_the_arm(ab):
    """Ab diesem Gelenk hört kein Motor mehr etwas. Sie halten von selbst, und was noch hört, geht auf Wunsch nach unten."""
    a = Anlage.haltend(BEREIT, 0.85)
    a.arm.loosen_bus_cable(ab)
    a.laufen(5.0)
    a.treiber.lebt = False                              # nach 5 s ohne Rückmeldung gibt er auf
    a.vom_treiber(a.treiber.abschalten())
    a.laufen(2.0)
    a.haelt()
    stumm = [j.name for j in CFG.joints if j.name >= ab]
    assert a.w.stufe == HAELT and a.w.zustand()['stumm'] == stumm
    a.merken()
    assert a.w.senken('Eine Person schaltet ab.', PERSON)
    a.laufen(20.0)
    unten = {'arm_j2': [], 'arm_j3': [1], 'arm_j5': [1, 3]}[ab]
    assert all(abs(math.degrees(a.arm.q[i])) < 15.0 for i in unten)
    andere = [round(math.degrees(a.arm.q[i] - a.q0[i]), 1) for i in (1, 3, 5) if i not in unten]
    assert max(map(abs, andere)) < 6.0, f'{andere}: Die Last drückt anders, wenn der Arm unten ist, mehr nicht'
    haengt = ab == 'arm_j5'                             # J2 und J4 sind unten, tiefer geht es nicht
    assert a.vmax < 0.6 and (a.w.stufe == AUS) == haengt
    assert a.arm.modes() == ([p.MODE_RESET] * 4 if haengt else [p.MODE_RUN] * 4) + [p.MODE_RUN] * 2
    assert a.w.nicht_bestaetigt == ([5, 6] if haengt else [])
    a.arm.loosen_bus_cable('')                          # jemand steckt es wieder ein
    if haengt:
        a.w.anhalten()                                  # und schaltet noch einmal ab
    a.laufen(15.0)
    assert a.w.stufe == AUS and a.arm.modes() == [p.MODE_RESET] * 6
    assert a.vmax < (1.5 if haengt else 1.0), f'{a.vmax:.2f} rad/s'     # dort schwingt nur noch die Hand aus, um 20 Grad


def test_a_hot_motor_makes_the_arm_go_down_before_it_switches_off():
    a = Anlage.haltend()
    a.w.temperatur[4] = CFG.warm + 1
    a.laufen(1.0)
    a.haelt()
    assert a.w.stufe == GEREGELT and list(a.w.zustand()['zu_warm']) == ['arm_j4']
    a.w.temperatur[4] = CFG.hot
    a.laufen(14.0)
    assert a.w.stufe == AUS and f'arm_j4 ist {CFG.hot:.0f} °C heiß' in a.w.grund
    assert a.vmax < 0.6 and a.arm.modes() == [p.MODE_RESET] * 6


def test_without_power_it_falls_and_the_guard_says_so():
    a = Anlage.haltend()
    a.arm.set_power(False)
    a.treiber.lebt = False
    a.laufen(3.0)
    assert a.weg > 30.0 and a.vmax > 5.0, 'nur dann fällt er'
    a.arm.set_power(True)
    a.vom_treiber([p.make_enable(2, HOST)])
    a.laufen(1.0)
    assert a.w.stufe == AUS and 'Strom' in a.w.grund and a.arm.modes() == [p.MODE_RESET] * 6


# ---- absenken --------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize('pose, last', [(BEREIT, 0.85), (GEHOBEN, 0.0), (GEHOBEN, 0.85), (SEITLICH, 0.85),
                                        ((0, 100, 0, -30, 0, 40), 0.0), ((0,) * 6, 0.0)])
def test_lowering_is_slow_and_ends_hanging(pose, last):
    a = Anlage.haltend(pose, last)
    assert a.w.senken('Eine Person schaltet ab.', PERSON)
    dauer = 0.0
    while a.w.stufe == SENKT and dauer < 20.0:
        a.laufen(0.1)
        dauer += 0.1
    assert a.w.stufe == AUS and dauer < 12.0, f'{dauer:.1f} s'
    assert a.vmax < 0.6, f'{a.vmax:.2f} rad/s'
    q = a.arm.q.copy()
    assert abs(math.degrees(q[1])) < 3.0 and abs(math.degrees(q[3])) < 4.0 and abs(math.degrees(q[5])) < 8.0
    a.laufen(1.5)
    assert a.arm.modes() == [p.MODE_RESET] * 6 and a.w.nicht_bestaetigt == []
    assert math.degrees(np.abs(a.arm.q - q).max()) < 3.0, 'beim Ausschalten ruckt nichts'


def test_the_driver_cannot_disturb_the_lowering():
    a = Anlage.haltend()
    a.w.senken('Eine Person schaltet ab.', PERSON)
    a.laufen(2.0)
    a.vom_treiber(a.treiber.abschalten() + a.treiber.starten())
    a.laufen(12.0)
    assert a.w.stufe == AUS and a.vmax < 0.6 and a.arm.modes() == [p.MODE_RESET] * 6


def auf_dem_tisch():
    """J2 kommt nur bis 50 Grad, darunter liegt der Arm auf."""
    a = Anlage((0, 80, 0, 90, 90, 0), 0.85)
    a.arm.stops[1] = (math.radians(50), a.arm.stops[1][1])
    a.w.senken('Eine Person schaltet ab.', PERSON)
    druck = 0.0
    while not a.w.liegt_auf and a.n < 40000:
        a.laufen(0.01)
        if a.arm.q[1] <= math.radians(50.01):
            druck = max(druck, abs(a.arm.motors[1].torque))
    assert a.w.stufe == SENKT and 'folgt nicht' in a.w.absenkung.warum_weich
    assert druck <= GRENZEN[2] + 1e-6 and a.vmax < 1.0, 'mit 0,85 kg bremst J4 nicht unter 0,9 rad/s'
    assert math.degrees(a.arm.q[1]) == pytest.approx(50.0, abs=0.1) and a.arm.modes() == [p.MODE_RUN] * 6
    return a


def test_an_arm_lying_on_a_table_does_not_fall_when_the_table_goes_away():
    a = auf_dem_tisch()
    a.merken()
    a.laufen(3.0)
    a.haelt(0.1)
    assert a.w.zustand()['liegt_auf'] and all(p.decode_motion(f, RS02).kp == 0.0 for f in a.w.takt())
    a.arm.stops[1] = (math.radians(-5), a.arm.stops[1][1])          # der Roboter fährt weg
    a.merken()
    while a.w.stufe == SENKT and a.n < 80000:
        a.laufen(0.1)
    assert a.w.stufe == AUS and a.vmax < 1.0, f'{a.vmax:.2f} rad/s'
    assert abs(math.degrees(a.arm.q[1])) < 15.0


def test_an_arm_lying_on_a_table_can_be_picked_up_again():
    a = auf_dem_tisch()
    a.w.aufnehmen()
    a.merken()
    assert a.w.stufe == HAELT and len(a.w.soll) == 6
    a.laufen(1.0)
    a.haelt(1.0)
    a.arm.stops[1] = (math.radians(-5), a.arm.stops[1][1])
    a.laufen(2.0)
    a.haelt(2.5)


def test_the_bus_dies_while_the_arm_goes_down():
    a = Anlage.haltend(GEHOBEN)
    a.w.senken('Eine Person schaltet ab.', PERSON)
    a.laufen(3.0)
    a.arm.bus_connected = False
    a.laufen(0.2)
    a.merken()
    a.laufen(1.5)
    a.haelt(1.0)
    a.arm.bus_connected = True
    a.laufen(0.5)
    assert a.w.stufe == SENKT and a.weg > 1.0, 'nach einem kurzen Aussetzer geht es weiter'
    a.arm.bus_connected = False
    a.laufen(4.0)
    assert a.w.stufe == HAELT and 'Absenken' in a.w.grund
    a.arm.bus_connected = True
    a.merken()
    a.laufen(3.0)
    a.haelt(1.0)
    assert a.w.stufe == HAELT, 'nach einem langen erst, wenn es wieder jemand verlangt'
    a.w.senken('Eine Person schaltet ab.', PERSON)
    a.laufen(12.0)
    assert a.w.stufe == AUS and a.vmax < 0.8, 'ein kleiner Ruck, wenn der Bus wiederkommt'


def test_nothing_to_lower_when_nothing_holds():
    assert not Anlage((0,) * 6, freigeben=False).w.senken('Eine Person schaltet ab.', PERSON)


# ---- weitermachen, ohne loszulassen ----------------------------------------------------------------------------------

def test_a_person_releases_again_and_the_arm_stays_up():
    a = Anlage.haltend(GEHOBEN, 0.85)
    a.treiber.lebt = False
    a.vom_treiber(a.treiber.abschalten())
    a.laufen(2.0)
    enables = a.arm.counts()['arm_j2']['enable']
    a.w.oeffnen()
    a.vom_treiber(a.treiber.starten())
    a.w.schliessen()
    a.treiber.lebt, a.treiber.regler = True, False
    a.laufen(2.0)
    a.haelt()
    assert a.w.stufe == HAELT, 'bis der Bahnregler läuft, hält der Wächter'
    a.treiber.ziel = [math.degrees(q) for q in a.arm.q]      # der Bahnregler hält beim Einschalten die gemessene Stellung
    a.treiber.regler = True
    a.laufen(0.2)
    assert a.w.stufe == HAELT
    a.w.regler_laeuft()
    a.laufen(2.0)
    a.haelt(2.5)                                             # einmal so viel, wie die Last den Arm ohnehin durchdrückt
    assert a.w.stufe == GEREGELT and a.arm.counts()['arm_j2']['enable'] == enables
    assert [m.params[p.PARAM_CAN_TIMEOUT] for m in a.arm.motors] == [0] * 6


def test_a_release_from_the_hanging_arm_gives_no_force_before_the_controller():
    a = Anlage((0,) * 6, freigeben=False)
    a.treiber.ziel = list(BEREIT)                            # der alte Sollwinkel von vor dem Fehler
    a.zum_bus(momentgrenzen_rahmen(GRENZEN, HOST) + ueberwachung_rahmen(GRENZEN, HOST))
    a.w.oeffnen()
    a.vom_treiber(a.treiber.starten())
    a.w.schliessen()
    a.laufen(2.0)
    a.haelt(1.0)
    assert a.w.stufe == FREI and a.w.ohne_moment > 0 and a.arm.modes() == [p.MODE_RUN] * 6
    a.treiber.lebt = False
    a.vom_treiber(a.treiber.abschalten())
    assert a.w.stufe == AUS and a.arm.modes() == [p.MODE_RESET] * 6, 'ein kraftloser Arm darf ausgehen'
