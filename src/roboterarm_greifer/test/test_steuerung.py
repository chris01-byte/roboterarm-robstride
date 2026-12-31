"""Prüft, was der Greifer nach einem Aussetzer tut: Kabel, Adapter, Strom des Servos, hängender Rechner. Ohne ROS.

Hinter der Steuerung stehen der echte Treiber über dynamixel_sdk und die Attrappe des Servos am Pseudo-Terminal.
"""
import copy
import dataclasses
import threading
import time
from pathlib import Path

import pytest
import yaml

pytest.importorskip('dynamixel_sdk')
from homemy_gripper.backend import DynamixelError  # noqa: E402
from homemy_gripper.gripper import GripperError, GripState  # noqa: E402

from roboterarm_greifer import anbindung, attrappe, steuerung as st, xl330 as x  # noqa: E402
from test_greifer import SPECS, TABLE, side_grasp  # noqa: E402

CFG = yaml.safe_load((Path(__file__).parents[1] / 'config' / 'greifer.yaml').read_text(encoding='utf-8'))
WEITER_S = 1.5          # statt 5 s, damit die Prüfungen kurz bleiben
UNTEN, OBEN = side_grasp(0.40, 0.0, TABLE + 0.06), side_grasp(0.40, 0.0, TABLE + 0.09)


class Aufbau:
    """Steuerung, Servo-Attrappe und eine Dose vor den Fingern. takten() ist der Zeitgeber des Knotens."""

    def __init__(self, link, kabel=True, dose=True, datei=None):
        self.cfg = copy.deepcopy(CFG)
        self.cfg['attrappe']['start_oeffnung_m'] = 0.088        # fast am Anschlag: kurze Referenzfahrt
        self.greifer = attrappe.Greifer(self.cfg, close_dir=self.cfg['servo']['richtung'])
        self.welt = attrappe.Welt(SPECS, self.cfg, TABLE)
        self.welt.place([('dose', 'd', 0.40, 0.0, 0.0)] if dose else [])
        self.lage = UNTEN
        self.fake = attrappe.Attrappe(self.greifer, self.welt, link=str(link), pose=lambda: self.lage)
        self.fake.kabel = kabel
        while (self.fake.master is not None) != kabel:
            time.sleep(0.01)
        self.link, self.datei, self.meldungen = str(link), datei, []
        self.starten()

    def starten(self):
        """Das Programm des Greifers beginnt neu, der Greifer davor bleibt derselbe."""
        schnell = dataclasses.replace(anbindung.gripper_config(self.cfg), homing_velocity_rpm=90.0, approach_velocity_rpm=100.0)
        self.s = st.Steuerung(anbindung.oeffner(self.cfg, self.link), schnell, weiter_s=WEITER_S,
                              melden=lambda text, gut: self.meldungen.append((text, gut)), datei=self.datei)

    @property
    def servo(self):
        return self.greifer.servo

    def takten(self, sekunden, bis=lambda: False):
        ende = time.monotonic() + sekunden
        while time.monotonic() < ende and not bis():
            self.s.takt()
            time.sleep(0.05)
        return bis()

    def bereit(self):
        assert self.takten(3.0, lambda: self.s.servo is not None), self.s.fehler
        self.s.freigeben(True)
        self.s.referenz()
        self.s.befehl(80.0, 0.0)
        return self

    def haelt(self):
        """Dose gegriffen und 3 cm angehoben."""
        self.bereit()
        stand, gelungen = self.s.befehl(65.0, 20.0)
        assert gelungen, stand.detail
        self.lage = OBEN
        time.sleep(0.05)
        self.s.takt()
        assert self.welt.held == 'd' and self.s.zustand()['haelt'] is True
        return self

    def ziehen(self, sekunden):
        """USB-Kabel ab und nach so vielen Sekunden wieder dran, dann bis zu 2 s, bis er wieder verbunden ist."""
        self.fake.kabel = False
        assert self.takten(1.0, lambda: self.s.servo is None), 'der Aussetzer fällt auf'
        self.takten(max(0.0, sekunden - 0.1))
        self.fake.kabel = True
        assert self.takten(2.0, lambda: self.s.servo is not None), self.s.fehler
        self.takten(0.3)

    def strom_weg(self, dazwischen=lambda servo: None):
        """Dem Servo die 5 V nehmen, bis es auffällt, und wieder geben. dazwischen(servo): was solange geschieht."""
        with self.fake.lock:
            self.servo.power_off()
        assert self.takten(2.0, lambda: self.s.servo is None), 'der Adapter steckt, aber der Servo schweigt'
        with self.fake.lock:
            dazwischen(self.servo)
            self.servo.power_on()
        assert self.takten(2.0, lambda: self.s.servo is not None)
        self.takten(0.2)

    def einschaltungen(self):
        return self.servo.writes.count((x.TORQUE_ENABLE[0], 1))


@pytest.fixture
def aufbau(tmp_path):
    alle = []

    def bauen(**mehr):
        alle.append(Aufbau(tmp_path / f'greifer{len(alle)}', **mehr))
        return alle[-1]
    yield bauen
    for a in alle:
        a.fake.close()


def test_a_pulled_cable_heals_by_itself_and_the_object_stays(aufbau):
    a = aufbau().haelt()
    kraft, moment = a.greifer.finger_force(), a.einschaltungen()
    a.fake.kabel = False
    assert a.takten(1.0, lambda: a.s.servo is None)
    z = a.s.zustand()
    assert z['verbunden'] is False and z['freigegeben'] is None and z['haelt'] is None, 'ohne Verbindung weiß es niemand'
    assert 'USB-Kabel' in z['fehler'] and z['zustand'] == 'grasped'
    a.takten(0.7)
    assert a.servo.watchdog_tripped and a.welt.held == 'd', 'der Servo steht, die Spindel hält'
    a.fake.kabel = True
    assert a.takten(2.0, lambda: a.s.servo is not None)
    a.takten(0.3)
    z = a.s.zustand()
    assert z['verbunden'] and z['freigegeben'] and z['haelt'] and z['fehler'] == '' and z['aussetzer'] == 1, z
    assert not a.servo.watchdog_tripped and a.servo.get(x.BUS_WATCHDOG) == 25, 'der Watchdog ist wieder scharf'
    assert a.einschaltungen() == moment, 'niemand hat dafür ein Moment eingeschaltet'
    assert a.greifer.finger_force() == pytest.approx(kraft, rel=0.01) and a.welt.held == 'd'
    a.lage = side_grasp(0.40, 0.0, TABLE + 0.0605)
    time.sleep(0.05)
    assert a.s.befehl(80.0, 0.0)[1] and a.welt.objects['d'].state == 'steht', 'und er kann ihn wieder absetzen'


def test_after_a_long_outage_a_person_releases_again_and_the_reference_still_holds(aufbau):
    a = aufbau().haelt()
    a.ziehen(WEITER_S + 0.3)
    z = a.s.zustand()
    assert z['verbunden'] and z['freigegeben'] is False and 'Eine Person' in z['fehler'] and 'nicht erreichbar' in z['fehler']
    assert not a.servo.torque and a.welt.held == 'd'
    with pytest.raises(GripperError, match='freigeben'):
        a.s.befehl(80.0, 0.0)
    assert 'Referenz gilt' in a.s.freigeben(True)
    a.takten(0.3)
    z = a.s.zustand()
    assert z['haelt'] is True and z['fehler'] == '' and z['referenziert'], z
    assert a.welt.lose() and a.takten(3.0, lambda: a.s.zustand()['verloren']), 'auch danach fällt ein Verlust auf'


@pytest.mark.parametrize('befehl, gegriffen', [((65.0, 20.0), False), ((80.0, 0.0), True)],
                         ids=['beim Schließen', 'beim Öffnen'])
def test_an_interrupted_move_stops_and_can_be_repeated(aufbau, befehl, gegriffen):
    a = aufbau().haelt() if gegriffen else aufbau().bereit()
    a.lage = side_grasp(0.40, 0.0, TABLE + 0.0605)
    threading.Timer(0.25, lambda: setattr(a.fake, 'kabel', False)).start()
    with pytest.raises(GripperError, match='Keine Verbindung'):
        a.s.befehl(*befehl)
    time.sleep(0.6)                                         # so lange fährt er höchstens weiter, dann steht er
    stand = a.greifer.opening()
    a.fake.kabel = True
    assert a.takten(2.0, lambda: a.s.servo is not None)
    a.takten(0.5)
    assert a.greifer.opening() == pytest.approx(stand, abs=3e-4), 'er setzt die Fahrt nicht von selbst fort'
    z = a.s.zustand()
    assert z['freigegeben'] and z['zustand'] == 'idle' and z['haelt'] is None and 'wiederholen' in z['fehler'], z
    assert z['wiederholen'] is True
    assert a.s.befehl(*befehl)[1] and a.s.zustand()['fehler'] == '' and a.s.zustand()['wiederholen'] is False


def test_a_command_that_never_reached_the_servo_can_be_repeated(aufbau):
    """Die Verbindung war schon weg, als der Befehl kam. Was er hält, hält er weiter."""
    a = aufbau().haelt()
    a.fake.kabel = False
    assert a.takten(1.0, lambda: a.s.servo is None) and a.s.zustand()['wiederholen'] is False
    with pytest.raises(GripperError, match='Keine Verbindung'):
        a.s.befehl(80.0, 0.0)
    assert a.s.zustand()['wiederholen'] is False, 'erst wenn er wieder da ist'
    a.fake.kabel = True
    assert a.takten(3.0, lambda: a.s.servo is not None)
    z = a.s.zustand()
    assert z['wiederholen'] is True and z['haelt'] is True and z['freigegeben'] is True, z
    assert a.s.befehl(80.0, 0.0)[1] and a.s.zustand()['wiederholen'] is False


def test_after_a_long_gap_nothing_is_to_be_repeated(aufbau):
    """Dann gibt eine Person ihn neu frei, und der alte Befehl gilt nicht mehr."""
    a = aufbau().bereit()
    a.fake.kabel = False
    with pytest.raises(GripperError):
        a.s.befehl(65.0, 20.0)
    a.takten(WEITER_S + 0.3)
    a.fake.kabel = True
    assert a.takten(3.0, lambda: a.s.servo is not None)
    z = a.s.zustand()
    assert z['freigegeben'] is False and z['wiederholen'] is False, z
    a.s.freigeben(True)
    assert a.s.zustand()['wiederholen'] is False


def test_an_object_taken_out_meanwhile_is_noticed(aufbau):
    a = aufbau().haelt()
    a.fake.kabel = False
    a.takten(0.8)
    assert a.welt.lose()
    a.fake.kabel = True
    assert a.takten(4.0, lambda: a.s.zustand()['verloren']), a.s.zustand()
    assert a.s.zustand()['haelt'] is False


def test_a_hanging_computer_is_treated_like_a_pulled_cable(aufbau):
    a = aufbau().haelt()
    moment = a.einschaltungen()
    time.sleep(0.8)                                         # niemand fragt: Der Watchdog des Servos löst aus
    assert a.servo.watchdog_tripped
    a.takten(0.3)
    assert a.s.zustand()['haelt'] is True and a.s.zustand()['fehler'] == '' and a.einschaltungen() == moment
    time.sleep(WEITER_S + 0.2)
    a.takten(0.3)
    assert a.s.zustand()['freigegeben'] is False and 'Eine Person' in a.s.fehler


def test_a_computer_hanging_while_closing_interrupts_the_move(aufbau):
    """Der Servo stand mitten auf dem Weg. Das ist kein Griff und kein Klemmen, der Befehl lässt sich wiederholen."""
    a = aufbau().bereit()
    lesen, anzahl = a.s.servo.read_state, [0]

    def einmal_haengen():
        anzahl[0] += 1
        if anzahl[0] == 25:
            time.sleep(0.8)
        return lesen()
    a.s.servo.read_state = einmal_haengen
    with pytest.raises(GripperError, match='wiederholen'):
        a.s.befehl(65.0, 20.0)
    assert anzahl[0] >= 25 and not a.servo.watchdog_tripped
    z = a.s.zustand()
    assert a.s.servo is not None and z['freigegeben'] is True and z['wiederholen'] is True
    assert a.s.befehl(65.0, 20.0)[1] and a.s.zustand()['fehler'] == ''


def test_a_loose_contact_does_not_restart_the_clock(aufbau):
    """Das Kabel wackelt: Es kommt immer wieder für Augenblicke. Die Zeit läuft seit dem ersten Abriss."""
    a = aufbau().haelt()
    a.fake.kabel = False
    a.takten(0.5)
    echt, reste = a.s.oeffnen, []

    def gleich_wieder_weg():
        servo = echt()
        servo.set_goal_position = lambda _: (_ for _ in ()).throw(OSError('weg'))
        reste.append(servo)
        return servo
    a.s.oeffnen = gleich_wieder_weg
    a.fake.kabel = True
    a.takten(WEITER_S)
    assert len(reste) > 1 and a.s.servo is None or a.s.zustand()['freigegeben'] is False
    a.s.oeffnen = echt
    a.takten(1.0)
    assert a.s.zustand()['freigegeben'] is False and 'nicht erreichbar' in a.s.fehler


def test_single_lost_answers_disturb_nothing(aufbau):
    a = aufbau().bereit()
    ende = threading.Event()

    def verschlucken():
        while not ende.wait(0.15):
            a.fake.verschluckt = 1
    threading.Thread(target=verschlucken, daemon=True).start()
    try:
        stand, gelungen = a.s.befehl(65.0, 20.0)
        assert gelungen and stand.state == GripState.GRASPED, stand.detail
        a.takten(1.0)
    finally:
        ende.set()
    assert a.s.aussetzer == 0 and a.s.fehler == ''


def test_switched_off_while_the_cable_was_out_stays_off(aufbau):
    a = aufbau().haelt()
    a.fake.kabel = False
    a.takten(0.5)
    with pytest.raises(GripperError, match='geht sein Moment aus'):
        a.s.freigeben(False)
    a.fake.kabel = True
    assert a.takten(2.0, lambda: a.s.servo is not None)
    assert not a.servo.torque and a.s.zustand()['freigegeben'] is False and a.welt.held == 'd'


def test_the_adapter_may_be_plugged_in_after_the_start(aufbau):
    a = aufbau(kabel=False)
    a.takten(0.7)
    z = a.s.zustand()
    assert not z['verbunden'] and z['freigegeben'] is False and 'nicht gefunden' in z['fehler']
    assert sum('nicht gefunden' in text for text, _ in a.meldungen) == 1, 'nicht jede halbe Sekunde dieselbe Meldung'
    a.fake.kabel = True
    a.bereit()
    assert a.s.zustand()['fehler'] == '' and a.s.aussetzer == 0


def test_with_two_adapters_it_never_goes_on_by_itself(aufbau):
    a = aufbau().haelt()
    echt = a.s.oeffnen

    def einer_von_zweien():
        servo = echt()
        servo.eindeutig = False
        return servo
    a.s.oeffnen, vorher = einer_von_zweien, len(a.servo.writes)
    a.ziehen(0.3)
    z = a.s.zustand()
    assert z['freigegeben'] is False and z['referenziert'] is False and 'by-id' in z['fehler']
    assert len(a.servo.writes) == vorher, 'womöglich ist es der andere Greifer: nichts schreiben'


@pytest.mark.parametrize('geraet, stecken, erwartet', [
    ('/dev/ttyACM0', ['/dev/ttyACM1'], ('/dev/ttyACM1', True)),
    ('/dev/ttyACM0', [], ('/dev/ttyACM0', True)),
    ('/dev/ttyACM0', ['/dev/ttyACM1', '/dev/ttyACM2'], ('/dev/ttyACM0', False)),
    ('/dev/serial/by-id/usb-links', ['/dev/ttyACM1', '/dev/ttyACM2'], ('/dev/serial/by-id/usb-links', True)),
    ('/tmp/roboterarm_greifer_attrappe', ['/dev/ttyACM0'], ('/tmp/roboterarm_greifer_attrappe', True))])
def test_where_the_adapter_is_now(geraet, stecken, erwartet):
    """Aus der Simulation heraus wird nie ein echter Servo gesucht."""
    liste = [(g, anbindung.WAVESHARE, 'USB') for g in stecken] + [('/dev/ttyUSB0', (0x1A86, 0x7523), 'RobStride-Board')]
    assert anbindung.geraet_jetzt(geraet, liste) == erwartet


def test_a_servo_fault_is_not_mistaken_for_a_lost_link(aufbau):
    a = aufbau().bereit()
    with pytest.raises(DynamixelError) as fehler:
        a.s.servo.set_goal_current(1500)                    # über der Stromgrenze im Servo
    assert not isinstance(fehler.value, anbindung.LeitungWeg)
