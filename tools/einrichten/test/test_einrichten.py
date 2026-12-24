"""Prüft das Einrichtprogramm ohne Hardware: Motor-Attrappen am nachgebildeten Board und eine nachgebildete Person,
die den Arm bewegt und den Strom schaltet."""
import importlib.util
import json
import math
import random
import re
import subprocess
import sys
from pathlib import Path

import pytest

pytest.importorskip('serial')
import motor as m
import schritte as s
from dialog import Dialog
from gelenke import lade
from roboterarm_robstride import joints
from roboterarm_robstride import protocol as p
from roboterarm_robstride.reader import NotReadOnly
from roboterarm_robstride.waechter import ohne_strom, winkel_einwand
from roboterarm_sim.board import Board
from roboterarm_sim.motor import FakeMotor
from sperre import Einrichtsperre, Verboten

ORDNER = Path(__file__).resolve().parents[1]
REPO = ORDNER.parents[1]
spec = importlib.util.spec_from_file_location('einrichten_main', ORDNER / '__main__.py')
haupt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(haupt)

GELENKE = lade()
HOST = s.ABSENDER
SCHREIBEN = {p.TYPE_SET_ZERO, p.TYPE_SET_CAN_ID, p.TYPE_WRITE_PARAM, p.TYPE_SAVE}
# So bewegt die Person jedes Gelenk, Grad laut Vertrag. Bewusst nicht aus schritte.py übernommen.
HAND = {'J1': -20, 'J2': 20, 'J3': -20, 'J4': 20, 'J5': 90, 'J6': -20}


@pytest.fixture(autouse=True)
def schnell(monkeypatch):
    for modul, name, wert in ((m, 'ANLAUF', 0.0), (m, 'TAKT', 0.002), (s, 'ANTWORT', 0.05), (s, 'SPEICHERN', 0.0),
                              (s, 'LAUSCHEN', 0.05), (s, 'RUHE', 0.01), (s, 'DREHZEIT', 0.3)):
        monkeypatch.setattr(modul, name, wert)
    monkeypatch.setattr(m.Motor.suchen, '__defaults__', (range(128), 0.0003))


# ---- die Sperre --------------------------------------------------------------------------------------------------

def sperre():
    raus = []
    return Einrichtsperre(raus.append), raus


ERLAUBT = [p.make_set_can_id(127, HOST, 2), p.make_set_zero(5, HOST), p.make_save(5, HOST),
           p.make_write_param(5, HOST, p.PARAM_ZERO_STA, 1), p.make_write_param(5, HOST, p.PARAM_LIMIT_TORQUE, 3.0)]
NIE = [p.make_enable(5, HOST), p.make_stop(5, HOST, clear_fault=True),
       p.make_motion(5, p.PROFILES['RS00'], 0.0, 0.0, 0.0, 0.0, 0.0),
       p.make_set_can_id(127, HOST, 0), p.make_set_can_id(127, HOST, 200),
       p.Frame(p.make_save(5, HOST).can_id), p.Frame(p.make_set_zero(5, HOST).can_id),
       *(p.make_write_param(5, HOST, p.PARAM_LIMIT_TORQUE, nm) for nm in (0.0, -1.0, 17.1, math.nan)),
       p.make_write_param(5, HOST, p.PARAM_ZERO_STA, 2),
       *(p.make_write_param(5, HOST, index, 1) for index in p.PARAMS
         if index not in (p.PARAM_ZERO_STA, p.PARAM_LIMIT_TORQUE))]


def test_only_questions_and_a_plain_stop_pass_without_permission():
    tor, raus = sperre()
    frei = [p.make_get_id(5, HOST), p.make_read_param(5, HOST, p.PARAM_MECH_POS), p.make_stop(5, HOST)]
    for rahmen in frei:
        tor.send(rahmen)
    assert raus == frei
    for rahmen in ERLAUBT + NIE:
        with pytest.raises(Verboten):
            tor.send(rahmen)
    assert raus == frei


def test_a_permission_covers_one_message_and_ends_with_its_block():
    for erlaubt in ERLAUBT:
        tor, raus = sperre()
        with tor.erlaubt(erlaubt):
            tor.send(erlaubt)
            for andere in set(ERLAUBT + NIE) - {erlaubt}:
                with pytest.raises(Verboten):
                    tor.send(andere)
        with pytest.raises(Verboten):
            tor.send(erlaubt)
        assert raus == [erlaubt]


@pytest.mark.parametrize('rahmen', NIE)
def test_releasing_and_everything_else_cannot_even_be_permitted(rahmen):
    tor, raus = sperre()
    with pytest.raises(Verboten):
        with tor.erlaubt(rahmen):
            pass
    assert raus == []


@pytest.mark.parametrize('art', sorted(set(range(32)) - SCHREIBEN))
def test_no_other_message_type_can_be_permitted(art):
    for daten in (bytes(8), bytes([1]) + bytes(7), p.SAVE_DATA, b'\xff' * 8):
        tor, _ = sperre()
        with pytest.raises(Verboten):
            with tor.erlaubt(p.Frame(art << 24 | HOST << 8 | 5, daten)):
                pass


# ---- Tabellen ----------------------------------------------------------------------------------------------------

def test_joint_table_agrees_with_the_one_source():
    cfg = joints.load()
    assert cfg.watchdog_ticks == 0 and HOST == cfg.host_id and list(GELENKE) == ['J1', 'J2', 'J3', 'J4', 'J5', 'J6']
    for g, j in zip(GELENKE.values(), cfg.joints):
        assert (f'arm_{g.name.lower()}', g.nummer, g.typ, g.getriebe, g.richtung, g.grenze) == \
            (j.name, j.can_id, j.model, j.gear_ratio, j.direction, j.limit_torque)
        assert g.null == pytest.approx(math.degrees(j.position_offset), abs=0.01)
    assert [g.nummer for g in lade(True).values()] == [11, 12, 13, 14, 15, 16]


def test_the_described_movements_have_the_sign_of_the_arm_model():
    """In der Nullstellung stehen alle Achsen im Rahmen des Arms: x vorn, y innen (rechter Arm), z oben."""
    xacro = (REPO / 'src/roboterarm_description/urdf/roboterarm.xacro').read_text(encoding='utf-8')
    kamera, unten = (0, 1, 0), (0, 0, -1)
    vorn, aussen = (1, 0, 0), (0, -1, 0)
    worte = {'J1': (kamera, vorn, 'Kamera von innen ein Stück nach vorn'), 'J2': (unten, vorn, 'Oberarm nach vorn'),
             'J3': (kamera, vorn, 'Kamera von innen ein Stück nach vorn'), 'J4': (unten, vorn, 'Unterarm nach vorn'),
             'J5': (kamera, vorn, 'Kamera genau nach vorn'), 'J6': (unten, aussen, 'Greifer nach außen, von der Kamera weg')}
    for name, (punkt, ziel, wort) in worte.items():
        teil = re.search(rf'name="\$\{{prefix\}}{name.lower()}" type="revolute">(.*?)</joint>', xacro, re.S)[1]
        assert 'rpy="0 0 0"' in teil
        a = [int(x) for x in re.search(r'<axis xyz="([^"]+)"', teil)[1].split()]
        weg = (a[1] * punkt[2] - a[2] * punkt[1], a[2] * punkt[0] - a[0] * punkt[2], a[0] * punkt[1] - a[1] * punkt[0])
        text, sinn = s.BEWEGUNG[name]
        assert tuple(sinn * w for w in weg) == ziel and wort in text, name
        assert (HAND[name] > 0) == (sinn > 0), name


# ---- ein Arm und eine Person -------------------------------------------------------------------------------------

class Arm:
    """Motoren am Bus und was die Person mit ihnen macht. Mit jeder Frage am Bus geht eine Bewegung ein Stück weiter.

    sinn: wie herum jeder Motor eingebaut ist. versatz: wo sein Nullpunkt beim Einbau steht, Grad am Motor.
    """

    def __init__(self, namen=GELENKE, sinn=None, versatz=None, zero_sta=1, nummern=None, klasse=FakeMotor, links=False):
        self.gelenke = {n: lade(links)[n] for n in namen}
        self.sinn = {n: (sinn or {}).get(n, 1) for n in namen}
        self.versatz = {n: (versatz or {}).get(n, 0.0) for n in namen}
        self.motoren = {n: klasse((nummern or {}).get(n, g.nummer), p.PROFILES[g.typ], voltage=26.0, zero_sta=zero_sta,
                                  unique_id=0xABC000 + g.nummer) for n, g in self.gelenke.items()}
        self.grad = {n: 0.0 for n in namen}             # wahre Gelenkwinkel laut Vertrag
        self.bahn, self.verstoss = [], []
        self.beim_schreiben = None                      # wird beim ersten Schreibbefehl gerufen
        self.stellen()
        self.strom(False)

    def stellen(self):
        for n, motor in self.motoren.items():
            motor.position = math.radians(self.sinn[n] * self.grad[n] * self.gelenke[n].getriebe + self.versatz[n])

    def strom(self, an):
        for motor in self.motoren.values():
            motor.set_power(an)

    def antwort(self, rahmen):
        if self.bahn:
            name, ziel = self.bahn[0]
            rest = ziel - self.grad[name]
            schritt = max(min(rest, 0.5), -0.5)
            self.grad[name] += schritt
            if name == 'J2' and 'J4' in self.grad:      # hebt sich der Oberarm, pendelt der Unterarm mit
                self.grad['J4'] -= schritt
            self.stellen()
            if schritt == rest:
                self.bahn.pop(0)
        if rahmen.type in SCHREIBEN and self.beim_schreiben:
            self.beim_schreiben()
            self.beim_schreiben = None
        if rahmen.type in (p.TYPE_ENABLE, p.TYPE_MOTION, p.TYPE_BAUD_RATE, p.TYPE_ACTIVE_REPORT, p.TYPE_PROTOCOL):
            self.verstoss.append(rahmen)
        return [r for motor in self.motoren.values() for r in motor.handle(rahmen, 0.0)]

    @property
    def geschrieben(self):
        return {n: sum(motor.counts.get(art, 0) for art in SCHREIBEN) for n, motor in self.motoren.items()}

    def meldet(self, name):
        return math.degrees(self.motoren[name].reported_position)


class Person(Dialog):
    def __init__(self, arm, **antworten):
        self.arm, self.text, self.antworten, self.hand = arm, [], antworten, dict(HAND)
        self.dreht = True

    def sagen(self, text=''):
        self.text.append(text)
        if 'Lass den Arm wieder' in text:
            self.arm.bahn = [(name, 0.0) for name in self.arm.grad]

    def weiter(self, text):
        self.text.append(text)
        if 'einschalten' in text:
            self.arm.strom(True)
        elif s.NULLSTELLUNG in text:
            self.arm.bahn = []
            self.arm.grad = dict.fromkeys(self.arm.grad, 0.0)
            self.arm.stellen()

    def frage(self, text, antworten):
        self.text.append(text)
        antwort = next((wert for stichwort, wert in self.antworten.items() if stichwort in text), 'ja')
        assert antwort in antworten, text
        return antwort

    def bewegen(self, text, gelenk=None):
        self.text.append(text)
        if gelenk is None:
            motor, = self.arm.motoren.values()
            motor.position += math.radians(-90.0 - self.arm.meldet(motor_name(self.arm))) * self.dreht
        else:
            self.arm.bahn = [(gelenk.name, self.hand[gelenk.name])]         # und hält es dort fest

    def ausschalten(self, text):
        self.text.append(text)
        self.arm.strom(False)

    def einschalten(self, text):
        self.text.append(text)
        self.arm.strom(True)

    @property
    def alles(self):
        return '\n'.join(self.text)


def motor_name(arm):
    name, = arm.motoren
    return name


@pytest.fixture
def start(tmp_path):
    offen = []

    def lauf(arm, *argumente, person=None, dazwischen=(), **antworten):
        """Startet das Programm. (Rückgabe, {Name: (Text, Urteil)}, Person, letzte Datei)."""
        board = Board(arm)
        offen.append(board)
        board.dazwischen = list(dazwischen)
        person = person or Person(arm, **antworten)
        vorher = set(tmp_path.glob('*.json'))
        code = haupt.main([*argumente, '--anschluss', board.pfad, '--ordner', str(tmp_path)], person)
        assert arm.verstoss == [], 'keine Freigabe, kein Sollwert, keine Baudrate'
        assert all(motor.mode == p.MODE_RESET for motor in arm.motoren.values())
        dateien = sorted(set(tmp_path.glob('*.json')) - vorher)
        daten = json.loads(dateien[0].read_text(encoding='utf-8')) if dateien else {}
        return code, {n: (text, urteil) for n, text, urteil in daten.get('zeilen', [])}, person, daten
    yield lauf
    for board in offen:
        board.close()


def werksneu(typ='J2', **mehr):
    """Ein Motor, wie er geliefert wird: Nummer 127, zählt von 0 bis 360 Grad."""
    return Arm([typ], nummern={typ: 127}, zero_sta=0, **mehr)


# ---- nummer ------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize('name, links, nummer', [('J2', False, 2), ('J6', False, 6), ('J2', True, 12), ('J5', True, 15)])
@pytest.mark.parametrize('versatz', [40.0, 300.0, 181.0])
def test_a_new_motor_gets_its_number_and_counts_from_minus_180(start, tmp_path, name, links, nummer, versatz):
    arm = werksneu(name, versatz={name: versatz})
    motor = arm.motoren[name]
    arm.beim_schreiben = lambda: [json.loads(d.read_text(encoding='utf-8'))['vorher']['0x7029'] for d in
                                  tmp_path.glob('*.json')] == ['00000000'] or pytest.fail('erst sichern, dann schreiben')
    code, z, person, daten = start(arm, 'nummer', name.lower(), *(['--links'] if links else []))
    assert code == 0, person.alles
    assert z['CAN-Nummer'] == (str(nummer), 'gut')
    assert z['Zählung nach dem Einschalten'][1] == z['Momentgrenze'][1] == z['Andere Einstellungen'][1] == 'gut'
    assert z['Zählung nach dem Einschalten'][0].startswith('-180 bis 180°, nachgemessen bei -')
    assert (motor.stored_id, motor.stored[p.PARAM_ZERO_STA]) == (nummer, 1)
    assert motor.stored[p.PARAM_LIMIT_TORQUE] == motor.params[p.PARAM_LIMIT_TORQUE] == motor.profile.torque
    assert set(daten['gesendet']) == {'get_id', 'read_param', 'stop', 'write_param', 'set_can_id', 'save'}
    assert daten['alt'] == [127, 0] and daten['neu'] == [nummer, 1]
    assert f'„{name} {"links" if links else "rechts"}“' in person.alles


class SpeichertNicht(FakeMotor):
    """Alte Firmware: Typ 22 stellt dort die Baudrate ein."""

    def handle(self, frame, now):
        return [self.feedback()] if frame.type == p.TYPE_SAVE else super().handle(frame, now)


class VergisstNichts(FakeMotor):
    """Jeder geschriebene Wert bleibt auch ohne Strom."""

    def handle(self, frame, now):
        antwort = super().handle(frame, now)
        self.stored = {index: self.params[index] for index in self.stored}
        return antwort


class HaeltNichtAn(FakeMotor):
    """Meldet auch nach dem Halt noch Run."""

    def feedback(self):
        return p.Frame(super().feedback().can_id | p.MODE_RUN << 22, bytes(8))


class ZaehltTrotzdem(FakeMotor):
    """Speichert zero_sta 1 und zählt trotzdem wie ab Werk."""

    def set_power(self, on):
        super().set_power(on)
        self.lost = math.tau * math.floor((self.position - self.zero) / math.tau)


class OhneZaehlung(FakeMotor):
    """Firmware, die zero_sta nicht kennt."""

    def handle(self, frame, now):
        if self.powered and frame.type == p.TYPE_READ_PARAM and frame.data[:2] == b'\x29\x70':
            return [p.make_param_refusal(self.can_id, frame.area & 0xFF, p.PARAM_ZERO_STA)]
        return super().handle(frame, now)


def test_a_motor_that_does_not_store_is_noticed(start):
    code, z, person, _ = start(werksneu(klasse=SpeichertNicht), 'nummer', 'J2')
    assert code == 1 and 'Kleb ein Schild' not in person.alles
    assert z['CAN-Nummer'][0].startswith('127 statt 2, nicht gespeichert. Firmware')
    assert z['Zählung nach dem Einschalten'][0].startswith('0 bis 360° statt -180 bis 180°, nicht gespeichert')


def test_a_torque_limit_that_survives_without_power_is_noticed(start):
    code, z, *_ = start(werksneu(klasse=VergisstNichts), 'nummer', 'J2')
    assert code == 1 and z['Momentgrenze'][1] == 'schlecht' and 'noch auf 4,0 Nm' in z['Momentgrenze'][0]
    assert z['CAN-Nummer'][1] == 'gut'


def test_storing_the_setting_is_not_enough(start):
    code, z, *_ = start(werksneu(klasse=ZaehltTrotzdem), 'nummer', 'J2')
    text, urteil = z['Zählung nach dem Einschalten']
    assert code == 1 and urteil == 'schlecht' and text.startswith('0 bis 360°, obwohl -180 bis 180° gespeichert ist')


def test_an_output_turned_meanwhile_is_noticed(start):
    arm = werksneu()

    class DrehtWeiter(Person):
        def einschalten(self, text):
            arm.motoren['J2'].position += math.radians(25)
            super().einschalten(text)
    code, z, *_ = start(arm, 'nummer', 'J2', person=DrehtWeiter(arm))
    assert code == 1 and 'Hat sich der Abtrieb gedreht?' in z['Zählung nach dem Einschalten'][0]


def test_pulling_the_data_cable_is_not_a_power_cycle(start):
    """Die Person zieht nur das Datenkabel: Der Motor schweigt, war aber nie stromlos."""
    arm = werksneu()

    class NurDatenkabel(Person):
        def ausschalten(self, text):
            arm.antwort, self.alt = (lambda rahmen: []), arm.antwort

        def einschalten(self, text):
            arm.antwort = self.alt
    code, z, *_ = start(arm, 'nummer', 'J2', person=NurDatenkabel(arm))
    assert code == 1 and 'War der Motor wirklich stromlos?' in z['Momentgrenze'][0]


@pytest.mark.parametrize('zweiter', [127, 3])
def test_only_one_motor_may_be_plugged_in(start, zweiter):
    arm = Arm(['J2', 'J3'], nummern={'J2': 127, 'J3': zweiter}, zero_sta=0)
    code, _, person, _ = start(arm, 'nummer', 'J2')
    assert code == 1 and 'Es antworten 2 Motoren' in person.alles and set(arm.geschrieben.values()) == {0}


@pytest.mark.parametrize('haelt', ['J2', 'J6'])
def test_an_arm_that_still_holds_is_not_dropped(tmp_path, haelt):
    """Der Wächter hat freigegeben, dann sind alle Programme beendet: Die Motoren halten den Arm weiter, und am Bus ist
    es still. Ein Halt vom Einrichtprogramm ließe ihn fallen."""
    arm = Arm()

    class Dabei(Person):
        def weiter(self, text):
            self.text.append(text)
            if 'einschalten' in text:
                arm.strom(True)
                motor = arm.motoren[haelt]
                motor.params[p.PARAM_LIMIT_TORQUE], motor.mode = arm.gelenke[haelt].grenze, p.MODE_RUN
    board, person = Board(arm), Dabei(arm)
    try:
        code = haupt.main(['nullpunkt', '--anschluss', board.pfad, '--ordner', str(tmp_path)], person)
    finally:
        board.close()
    assert code == 1 and 'zuerst absenken' in person.alles and arm.motoren[haelt].mode == p.MODE_RUN
    assert all(p.TYPE_STOP not in motor.counts for motor in arm.motoren.values()) and arm.verstoss == []


@pytest.mark.parametrize('was, meldung', [
    (dict(argument='J5'), 'Das ist ein RS02, J5 braucht einen RS00'),
    (dict(fehler=p.FAULT_ENCODER | p.FAULT_UNCALIBRATED), 'meldet einen Fehler: Encoder, nicht kalibriert'),
    (dict(klasse=OhneZaehlung), 'kennt zero_sta nicht'),
    (dict(klasse=HaeltNichtAn), 'lässt sich nicht anhalten'),
    (dict(werte={p.PARAM_LIMIT_TORQUE: 4.0}), 'Werte aus dem Betrieb (limit_torque)'),
    (dict(werte={p.PARAM_CAN_TIMEOUT: 4000}), 'ist eine Überwachung eingestellt (canTimeout)'),
    (dict(antworten={'So einrichten?': 'nein'}), 'Nichts geändert'),
    (dict(werte={p.PARAM_LIMIT_TORQUE: 12.0}, antworten={'Typenschild': 'nein'}), 'Nichts geändert'),
    (dict(dazwischen=[p.make_motion(1, p.PROFILES['RS02'], 0, 0, 0, 0, 0)]), 'spricht schon ein anderes Programm'),
])
def test_in_doubt_nothing_is_written(start, was, meldung):
    arm = werksneu(klasse=was.get('klasse', FakeMotor))
    motor = arm.motoren['J2']
    einschalten = arm.strom

    def strom(an):
        einschalten(an)
        motor.set_fault(was.get('fehler', 0))
        motor.params.update(was.get('werte', {}))
    arm.strom = strom
    code, _, person, _ = start(arm, 'nummer', was.get('argument', 'J2'), dazwischen=was.get('dazwischen', ()),
                               **was.get('antworten', {}))
    assert code == 1 and meldung in person.alles and arm.geschrieben == {'J2': 0}
    if 'dazwischen' in was:
        assert motor.counts == {}, 'nicht einmal gefragt'


def test_an_unusual_factory_limit_needs_the_name_plate(start):
    arm = werksneu()
    motor = arm.motoren['J2']
    motor.stored[p.PARAM_LIMIT_TORQUE] = 12.0
    code, z, person, _ = start(arm, 'nummer', 'J2')
    assert code == 0 and 'Steht auf dem Typenschild RS02?' in person.alles and z['Momentgrenze'][1] == 'gut'
    assert motor.params[p.PARAM_LIMIT_TORQUE] == 12.0


def test_without_turning_the_counting_stays_open(start):
    arm = werksneu(versatz={'J2': 40.0})
    person = Person(arm)
    person.dreht = False
    code, z, *_ = start(arm, 'nummer', 'J2', person=person)
    assert code == 0 and z['Zählung nach dem Einschalten'] == ('-180 bis 180° eingestellt, aber nicht nachgemessen', 'offen')


def test_a_second_run_only_checks(start):
    arm = Arm(['J3'], versatz={'J3': 250.0})
    code, z, person, daten = start(arm, 'nummer', 'J3')
    assert code == 0 and 'stimmen schon' in person.alles and all(urteil == 'gut' for _, urteil in z.values())
    assert 'save' not in daten['gesendet'] and 'set_can_id' not in daten['gesendet']


def test_yes_asks_nothing(start):
    class NiemandDa(Person):
        def weiter(self, text):
            raise AssertionError(text)

        def frage(self, text, antworten):
            raise AssertionError(text)
    arm = werksneu()
    arm.strom(True)
    code, z, *_ = start(arm, 'nummer', 'J2', '--ja', person=NiemandDa(arm))
    assert code == 0 and z['CAN-Nummer'] == ('2', 'gut')


def test_the_old_settings_come_back(start, tmp_path):
    arm = werksneu(versatz={'J2': 250.0})
    motor = arm.motoren['J2']
    assert start(arm, 'nummer', 'J2')[0] == 0 and motor.stored_id == 2
    datei, = tmp_path.glob('*_nummer_J2.json')
    anderer = Arm(['J2'])
    code, _, person, _ = start(anderer, 'zurueck', str(datei))
    anderer.motoren['J2'].unique_id = 1
    code, _, person, _ = start(anderer, 'zurueck', str(datei))
    assert code == 1 and 'gehört zu einem anderen Motor' in person.alles
    code, z, person, _ = start(arm, 'zurueck', str(datei))
    assert code == 0 and (motor.stored_id, motor.stored[p.PARAM_ZERO_STA]) == (127, 0), person.alles
    assert z['CAN-Nummer'] == ('127', 'gut') and z['Zählung nach dem Einschalten'][0].startswith('0 bis 360°, nachgemessen')


# ---- nullpunkt ---------------------------------------------------------------------------------------------------

def eingebaut(seed, links=False, **mehr):
    """Ein Arm, dessen Motoren zufällig herum zählen und deren Nullpunkte irgendwo stehen."""
    zufall = random.Random(seed)
    return Arm(sinn={n: zufall.choice((1, -1)) for n in GELENKE},
               versatz={n: zufall.uniform(-179, 179) for n in GELENKE}, links=links, **mehr)


@pytest.mark.parametrize('seed, links', [(1, False), (2, False), (3, True), (4, False)])
def test_the_hanging_arm_reads_zero_everywhere_afterwards(start, seed, links):
    arm = eingebaut(seed, links)
    code, z, person, daten = start(arm, 'nullpunkt', *(['--links'] if links else []))
    assert code == 0, person.alles
    assert daten['richtung'] == arm.sinn
    anders = [n for n in GELENKE if arm.sinn[n] == -1]
    assert z['Drehrichtung'][1] == ('offen' if anders else 'gut') and all(f'arm_{n.lower()} -1' in z['Drehrichtung'][0]
                                                                          for n in anders)
    assert [z[n][0].split('°')[0] for n in GELENKE] == ['meldet 0,0'] * 4 + ['meldet 90,0', 'meldet 0,0']
    assert z['Andere Einstellungen'] == ('unverändert', 'gut')
    assert all(motor.counts[p.TYPE_STOP] for motor in arm.motoren.values()), 'vor dem Bewegen jeden Motor anhalten'

    # Gegenprobe mit den Programmen des Arms: hängen lassen, Strom aus und an, und der Wächter glaubt den Winkeln.
    arm.grad = {**dict.fromkeys(GELENKE, 0.0), 'J2': 3.0, 'J4': -4.0}
    arm.stellen()
    arm.strom(False)
    arm.strom(True)
    cfg = joints.load()
    paare = [(j, arm.motoren[n], n) for j, n in zip(cfg.joints, GELENKE)]
    winkel = {j.can_id: joints.Joint(**{**vars(j), 'direction': daten['richtung'][n]}).joint_position(motor.reported_position)
              for j, motor, n in paare}
    grenzen = {j.can_id: motor.params[p.PARAM_LIMIT_TORQUE] for j, motor, _ in paare}
    assert [round(math.degrees(w), 1) for w in winkel.values()] == [0.0, 3.0, 0.0, -4.0, 0.0, 0.0]
    assert ohne_strom(cfg.joints, grenzen) == set(winkel), 'der Wächter merkt den Stromausfall'
    assert winkel_einwand(cfg.joints, winkel, ohne_strom(cfg.joints, grenzen)) is None


@pytest.mark.parametrize('a, b', [('J3', 'J4'), ('J2', 'J4'), ('J5', 'J6'), ('J1', 'J2')])
def test_mixed_up_motors_are_found_before_anything_is_written(start, a, b):
    """Zwei Motoren gleichen Typs sitzen am falschen Gelenk."""
    arm = Arm(nummern={a: GELENKE[b].nummer, b: GELENKE[a].nummer})
    code, _, person, daten = start(arm, 'nullpunkt')
    assert code == 1 and 'die Nummern sind vertauscht' in person.alles, person.alles
    assert set(arm.geschrieben.values()) == {0} and daten['zeilen'] == []


def test_one_slip_does_not_end_the_run(start):
    """Erst das falsche Gelenk bewegt, dann einmal in die falsche Richtung."""
    arm = Arm()

    class Ungeschickt(Person):
        mal = 0

        def bewegen(self, text, gelenk=None):
            super().bewegen(text, gelenk)
            self.mal += gelenk.name == 'J3'
            if gelenk.name == 'J3' and self.mal < 3:
                self.arm.bahn = [('J4', 25.0)] if self.mal == 1 else [('J3', 20.0)]
    code, z, person, daten = start(arm, 'nullpunkt', person=Ungeschickt(arm))
    assert code == 0 and daten['richtung'] == arm.sinn, person.alles
    assert 'das wäre J4' in person.alles and 'In motoren.yaml steht es andersherum' in person.alles
    assert 'Eben war es andersherum' in person.alles


def test_the_camera_must_turn_by_ninety_degrees(start):
    arm = Arm(sinn={'J5': -1})

    class ErstZuWenig(Person):
        mal = 0

        def bewegen(self, text, gelenk=None):
            self.mal += gelenk.name == 'J5'
            self.hand['J5'] = {1: 40, 2: 82}.get(self.mal, 87)
            super().bewegen(text, gelenk)
    code, z, person, daten = start(arm, 'nullpunkt', person=ErstZuWenig(arm))
    assert code == 0 and [f'J5 hat sich um {g}° gedreht' in person.alles for g in (40, 82, 87)] == [True] * 3
    assert person.alles.count('Es sollen 90° sein') == 2
    assert daten['richtung']['J5'] == -1 and arm.meldet('J5') == pytest.approx(0.0, abs=0.1)


def test_a_single_joint_leaves_the_others_alone(start):
    arm = eingebaut(7)
    code, z, person, daten = start(arm, 'nullpunkt', 'J5')
    assert code == 0 and {n for n, zahl in arm.geschrieben.items() if zahl} == {'J5'}
    assert set(daten['richtung']) == {'J5'} and z['J5'][0].startswith('meldet 90,0°')
    assert all(motor.counts[p.TYPE_STOP] for motor in arm.motoren.values()), 'auch die anderen haben keine Kraft'


@pytest.mark.parametrize('arm, meldung', [
    (dict(zero_sta=0), 'zählt noch von 0 bis 360°. Erst „nummer J1“'),
    (dict(nummern={'J4': 127}), 'Es antwortet nicht: J4 (Nummer 4). Am Bus sind die Nummern 1, 2, 3, 5, 6, 127'),
    (dict(nummern={'J4': 3}), 'Nummer 3 haben zwei Motoren'),
])
def test_an_unprepared_arm_is_refused(start, arm, meldung):
    arm = Arm(**arm)
    code, _, person, _ = start(arm, 'nullpunkt')
    assert code == 1 and meldung in person.alles and set(arm.geschrieben.values()) == {0}


def test_a_zero_that_is_not_stored_is_noticed(start):
    arm = eingebaut(5, klasse=SpeichertNicht)
    code, z, *_ = start(arm, 'nullpunkt')
    assert code == 1 and all(z[n][1] == 'schlecht' and 'nicht gespeichert' in z[n][0] for n in GELENKE)


def test_a_motor_that_kept_its_power_proves_nothing(start):
    arm = Arm()
    motor = arm.motoren['J3']
    schalten = motor.set_power

    def ohne_stromausfall(an):
        """Schweigt ohne Strom wie die anderen, vergisst aber nichts."""
        if an and not motor.powered and motor.params[p.PARAM_LIMIT_TORQUE] == GELENKE['J3'].grenze:
            motor.powered = True
        else:
            schalten(an)
    motor.set_power = ohne_stromausfall
    code, z, *_ = start(arm, 'nullpunkt')
    assert code == 1 and z['J3'] == ('Motor 3 war nicht stromlos, also ist nichts bewiesen. Noch einmal', 'schlecht')
    assert z['J4'][1] == 'gut'


def test_a_loose_plug_is_named(start):
    """Beim Bewegen des Arms rutscht ein Stecker heraus."""
    arm = Arm()

    class Wackelkontakt(Person):
        def bewegen(self, text, gelenk=None):
            super().bewegen(text, gelenk)
            if gelenk.name == 'J3':
                arm.motoren['J4'].handle = lambda rahmen, jetzt: []
    code, _, person, _ = start(arm, 'nullpunkt', person=Wackelkontakt(arm))
    assert code == 1 and 'Motor 4 hat aufgehört zu antworten' in person.alles and set(arm.geschrieben.values()) == {0}


def test_impatience_only_adds_hints(start, monkeypatch):
    monkeypatch.setattr(s, 'GEDULD', 0.0)
    arm = eingebaut(6)
    code, _, person, daten = start(arm, 'nullpunkt')
    assert code == 0 and daten['richtung'] == arm.sinn
    for hinweis in ('hat sich noch nicht genug bewegt', 'Der Arm bewegt sich noch', 'Ein Motor antwortet noch',
                    'Noch keine Antwort von Motor'):
        assert hinweis in person.alles


def test_a_pulled_usb_cable_does_not_count_as_switched_off():
    class Kabel:
        folge = [None, None, None, None, {(2, 99)}, set(), set(), set()]

        def sicher(self, frage):
            return self.folge.pop(0)
    kabel = Kabel()
    s._strom(kabel, Dialog(), False, {99: (2,)})
    assert kabel.folge == []


# ---- pruefen und Bedienung ---------------------------------------------------------------------------------------

def test_the_overview_only_asks(start):
    arm = Arm(sinn={'J5': 1}, nummern={'J4': 127})
    arm.motoren['J2'].stored[p.PARAM_ZERO_STA] = 0
    arm.motoren['J5'].stored_zero = arm.motoren['J5'].position = 1.0        # hängend genullt statt mit der Kamera vorn
    arm.strom(False)
    arm.strom(True)
    code, z, person, daten = start(arm, 'pruefen')
    assert code == 1 and set(daten['gesendet']) == {'get_id', 'read_param'} and set(arm.geschrieben.values()) == {0}
    assert not any(p.TYPE_STOP in motor.counts for motor in arm.motoren.values())
    assert z['J1, Nummer 1'][1] == 'gut' and z['J1, Nummer 1'][0].endswith('meldet 0,0°')
    assert z['J2, Nummer 2'][1] == 'schlecht' and z['J5, Nummer 5'][0].endswith('meldet 90,0°')
    assert z['Nummer 127'][1] == 'offen'


def test_the_overview_has_no_way_to_write(start, monkeypatch):
    leser, pruefen = [], s.pruefen
    monkeypatch.setattr(s, 'pruefen', lambda bus, *rest: leser.append(bus) or pruefen(bus, *rest))
    arm = Arm(['J1'])
    arm.strom(True)
    assert start(arm, 'pruefen')[0] == 0
    for rahmen in ERLAUBT + NIE:
        with pytest.raises(NotReadOnly):
            leser[0].sperre.send(rahmen)


def test_the_menu_leads_to_the_same_place(start):
    arm = werksneu('J6')
    code, z, person, _ = start(arm, **{'Was möchtest du tun?': '1', 'Rechter oder linker': 'l', 'welches Gelenk': 'j6'})
    assert code == 0 and z['CAN-Nummer'] == ('16', 'gut'), person.alles


@pytest.mark.parametrize('argumente, meldung', [(['nummer', 'J7'], 'J7 gibt es nicht'), (['nummer', 'J1', 'J2'], 'genau eine'),
                                                (['zurueck'], 'genau eine'), (['zurueck', '/fehlt.json'], 'No such file')])
def test_wrong_arguments_say_what_is_wrong(start, argumente, meldung):
    arm = Arm(['J1'])
    code, _, person, daten = start(arm, *argumente)
    assert code == 1 and meldung in person.alles and daten == {} and arm.motoren['J1'].counts == {}


def test_single_file_contains_everything(tmp_path):
    """Die gepackte Datei läuft ohne das Repo und ohne Zusatzpakete und kennt motoren.yaml."""
    import packen
    ziel = tmp_path / 'einrichten.pyz'
    packen.packen(ziel, 'einrichten')

    def lauf(*argumente):
        return subprocess.run([sys.executable, '-I', '-S', str(ziel), *argumente, '--anschluss', str(tmp_path / 'fehlt'),
                               '--ordner', str(tmp_path)], cwd=tmp_path, capture_output=True, text=True, timeout=30)
    ein = lauf('nummer', 'J5', '--links')
    assert ein.returncode == 1 and 'RS00 mit der Nummer 15' in ein.stdout and 'Steckt das Kabel' in ein.stdout, ein.stderr
