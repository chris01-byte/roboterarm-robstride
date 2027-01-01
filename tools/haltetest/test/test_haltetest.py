"""Prüft den Haltetest ohne Hardware: ein Motor mit Feder und Bremse am nachgebildeten Board und eine nachgebildete Person,
die dreht, das Kabel zieht und das Netzteil schaltet."""
import importlib.util
import json
import math
import subprocess
import sys
import time
import zipfile
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip('serial')
import halten as h
import haltsperre as hs
import motor as m
from dialog import Dialog
from roboterarm_robstride import protocol as p
from roboterarm_sim.board import Board
from roboterarm_sim.motor import FakeMotor

ORDNER = Path(__file__).resolve().parents[1]
REPO = ORDNER.parents[1]
spec = importlib.util.spec_from_file_location('haltetest_main', ORDNER / '__main__.py')
haupt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(haupt)
RS02, HOST = p.PROFILES['RS02'], h.ABSENDER


@pytest.fixture(autouse=True)
def schnell(monkeypatch):
    for modul, name, wert in ((m, 'ANLAUF', 0.0), (h, 'TAKT', 0.002), (h, 'OHNE_KABEL', 0.1), (h, 'GEDULD', 1.0),
                              (h, 'OHNE_STROM', 0.05), (h, 'LANGE', 0.6), (h, 'STUMM', 0.3), (h, 'KURZ', 0.01)):
        monkeypatch.setattr(modul, name, wert)
    monkeypatch.setattr(m.Motor.suchen, '__defaults__', (range(128), 0.0003))


# ---- die Sperre ------------------------------------------------------------------------------------------------------

def sperre(frei=None):
    raus = []
    tor = hs.Haltsperre(raus.append)
    if frei is not None:
        tor.freigeben(RS02, frei)
    return tor, raus


def halten(winkel=0.5, drehzahl=0.0, moment=0.0, kp=hs.KP, kd=hs.KD):
    return p.make_motion(2, RS02, winkel, drehzahl, moment, kp, kd)


IMMER = [p.make_get_id(2, HOST), p.make_read_param(2, HOST, p.PARAM_MECH_POS), p.make_stop(2, HOST),
         p.make_write_param(2, HOST, p.PARAM_LIMIT_TORQUE, hs.GRENZE), p.make_write_param(2, HOST, p.PARAM_CAN_TIMEOUT, 0),
         p.make_write_param(2, HOST, p.PARAM_RUN_MODE, 0)]
FREIGEGEBEN = [p.make_enable(2, HOST), halten(), halten(kp=0.0, kd=hs.BREMSE), halten(winkel=3.0, kp=0.0)]
NIE = [p.make_stop(2, HOST, clear_fault=True), p.make_set_zero(2, HOST), p.make_save(2, HOST), p.make_set_can_id(2, HOST, 3),
       *(p.make_write_param(2, HOST, p.PARAM_LIMIT_TORQUE, nm) for nm in (0.9, 1.1, 17.0)),
       p.make_write_param(2, HOST, p.PARAM_CAN_TIMEOUT, 4000), p.make_write_param(2, HOST, p.PARAM_RUN_MODE, 1),
       p.make_write_param(2, HOST, p.PARAM_ZERO_STA, 1), p.Frame(p.make_enable(2, HOST).can_id, b'\x01' + bytes(7)),
       halten(winkel=0.55), halten(drehzahl=1.0), halten(moment=0.5), halten(kp=30.0), halten(kp=0.0, kd=2.0)]


def test_before_the_release_nothing_with_force_gets_through():
    tor, raus = sperre()
    for rahmen in IMMER:
        tor.send(rahmen)
    assert raus == IMMER
    for rahmen in FREIGEGEBEN + NIE:
        with pytest.raises(hs.Verboten):
            tor.send(rahmen)
    assert raus == IMMER


def test_after_the_release_only_holding_right_there():
    tor, raus = sperre(frei=0.5)
    for rahmen in FREIGEGEBEN:
        tor.send(rahmen)
    assert raus == FREIGEGEBEN
    for rahmen in NIE:
        with pytest.raises(hs.Verboten):
            tor.send(rahmen)
    tor.sperren()
    for rahmen in FREIGEGEBEN:
        with pytest.raises(hs.Verboten):
            tor.send(rahmen)


@pytest.mark.parametrize('art', sorted(set(range(32)) - {p.TYPE_GET_ID, p.TYPE_READ_PARAM, p.TYPE_STOP, p.TYPE_ENABLE,
                                                         p.TYPE_MOTION, p.TYPE_WRITE_PARAM}))
def test_no_other_message_type_ever(art):
    tor, raus = sperre(frei=0.0)
    with pytest.raises(hs.Verboten):
        tor.send(p.Frame(art << 24 | HOST << 8 | 2))
    assert raus == []


# ---- Motor und Person ------------------------------------------------------------------------------------------------

class AmBoard(FakeMotor):
    def antwort(self, rahmen):
        return self.handle(rahmen, 0.0)


class Tischmotor(AmBoard):
    """Hält wie eine Feder und bremst. hand: das Moment der Person in Nm, oder beim Bremsen ihre Drehzahl in rad/s.

    laesst_los: beim wievielten Ziehen des Kabels. rutscht: beim wievielten, um so viel Grad. geduld: Hört er so lange nichts,
    geht er aus, s, bei gestecktem und bei gezogenem Kabel.
    """

    def __init__(self, typ=RS02, laesst_los=0, bremst=True, uebernimmt=True, grenze_gilt=True, laeuft_an=False, rutscht=(0, 0.0),
                 geduld=(math.inf, math.inf), **mehr):
        super().__init__(127, typ, voltage=mehr.pop('volt', 24.1), **mehr)
        self.laesst_los, self.bremst, self.uebernimmt, self.rutscht, self.geduld = laesst_los, bremst, uebernimmt, rutscht, geduld
        self.grenze_gilt, self.laeuft_an = grenze_gilt, laeuft_an
        self.position, self.hand, self.bekam, self.gezogen, self.gehoert = 1.2, [], [], 0, time.monotonic()
        self.set_power(False)

    def kabel_war_ab(self):
        """Was in der Lücke mit ihm geschah, kurz bevor das Kabel wieder steckt."""
        self.gezogen += 1
        if self.gezogen == self.laesst_los or self.still() > self.geduld[1]:
            self.mode, self.command = p.MODE_RESET, None
        if self.gezogen == self.rutscht[0]:
            self.position += math.radians(self.rutscht[1])
        self.gehoert = time.monotonic()

    def still(self):
        return time.monotonic() - self.gehoert

    def handle(self, rahmen, jetzt):
        if self.still() > self.geduld[0]:
            self.mode, self.command = p.MODE_RESET, None
        self.gehoert = time.monotonic()
        if rahmen.type == p.TYPE_WRITE_PARAM and not self.uebernimmt:
            return [self.feedback()] if self.powered else []
        if rahmen.type not in (p.TYPE_GET_ID, p.TYPE_READ_PARAM):
            self.bekam.append(rahmen)
        antwort = super().handle(rahmen, jetzt)
        self.velocity = self.torque = 0.0
        if self.mode == p.MODE_RUN and self.command and rahmen.type == p.TYPE_MOTION:
            hand = self.hand.pop(0) if self.hand else 0.0
            if self.command.kp:
                self.position = self.command.position + hand / self.command.kp
                self.torque = -min(hand, self.params[p.PARAM_LIMIT_TORQUE] if self.grenze_gilt else hand)
            else:
                self.velocity = hand
                self.position += hand * 0.02
                self.torque = -self.command.kd * hand * self.bremst
            antwort = [self.feedback()]
        return antwort


class Person(Dialog):
    def __init__(self, motor, board, **antworten):
        self.motor, self.board, self.text, self.antworten = motor, board, [], antworten
        self.faul, self.bis = antworten.pop('faul', False), antworten.pop('bis', None)      # bis: so oft zieht sie das Kabel

    def sagen(self, text=''):
        self.text.append(text)
        if self.faul:
            return
        if 'Dreh den Abtrieb von Hand' in text:
            self.motor.hand = [0.1 * i for i in range(10)] + [0.0]
        elif 'seine Kraftgrenze' in text:
            self.motor.hand = [0.2 * i for i in range(12)] + [2.4] * 200
        elif 'Zieh das USB-Kabel' in text:
            if self.motor.gezogen == self.bis:
                return
            self.board.kabel = False
        elif 'steck das Kabel wieder ein' in text or 'Steck es wieder ein' in text:
            self.motor.kabel_war_ab()
            self.board.kabel = True
        elif 'er bremst nur noch' in text:
            self.motor.hand = [2.0] * 60
        elif 'Er ist aus.' in text:
            self.motor.set_power(self.motor.laeuft_an)

    def weiter(self, text):
        self.text.append(text)
        self.motor.set_power(True)

    def ausschalten(self, text):
        self.text.append(text)
        self.motor.set_power(self.faul)

    def frage(self, text, antworten):
        self.text.append(text)
        antwort = next((wert for stichwort, wert in self.antworten.items() if stichwort in text), antworten[0])
        assert antwort in antworten
        return antwort


@pytest.fixture
def start(tmp_path):
    offen = []

    def lauf(motor, *dazu, lang=False, **antworten):
        board = Board(motor, *dazu, gebremst=True, halbduplex=True, link=tmp_path / 'board')
        offen.append(board)
        person = Person(motor, board, **antworten)
        code = haupt.main(['--anschluss', str(tmp_path / 'board'), '--ordner', str(tmp_path)] + ['--lang'] * lang, person)
        dateien = list(tmp_path.glob('*.json'))
        daten = json.loads(dateien[0].read_text(encoding='utf-8')) if dateien else {}
        return code, {n: (text, urteil) for n, text, urteil in daten.get('zeilen', [])}, '\n'.join(person.text), daten
    yield lauf
    for board in offen:
        board.close()


HAELT, OHNE, KRAFT, BREMST, AUS, STROMLOS = (
    'Hält der Motor seine Stellung?', 'Hält er auch ohne USB-Kabel?', 'Drückt er höchstens mit 1 Nm?',
    'Bremst er auf Befehl nur noch?', 'Geht er danach aus?', 'Bremst er ohne Strom, wenn man ihn schnell dreht?')
STUMM, ZEHN = 'Hält er, wenn das Programm schweigt?', 'Hält er bei 10 kurzen Aussetzern?'


@pytest.mark.parametrize('typ', ['RS02', 'RS00'])
def test_a_motor_that_holds_without_the_bus(start, typ):
    motor = Tischmotor(p.PROFILES[typ])
    code, z, text, daten = start(motor)
    assert code == 0, text
    assert [z[name][1] for name in (HAELT, OHNE, KRAFT, BREMST, AUS)] == ['gut'] * 5
    assert ' s ohne Sollwert, danach 0,0° daneben, noch in Betrieb, ' in z[OHNE][0] and 'an der Hand genauso' in z[OHNE][0]
    assert STUMM not in z and ZEHN not in z and daten['lang'] is False
    assert '0,30 statt 0,30' in z[BREMST][0]
    assert z[KRAFT][0] == 'ja: 1,00 Nm bei 6,9°, ohne Grenze wären es 2,4 Nm'
    assert z[STROMLOS] == ('ja, seine Elektronik blieb dabei aus', 'offen')
    assert daten['ohne_strom'] == 'ja' and daten['motor']['typ'] == typ and motor.mode == p.MODE_RESET
    gab = [p.decode_motion(r, motor.profile) for r in motor.bekam if r.type == p.TYPE_MOTION]
    assert max(abs(s.position - 1.2) for s in gab if s.kp) < 1e-3, 'nur die Stellung, in der er stand'
    arten = [r.type for r in motor.bekam]
    assert arten.count(p.TYPE_ENABLE) == 1 and arten.index(p.TYPE_ENABLE) > arten.index(p.TYPE_WRITE_PARAM)


def test_a_motor_that_lets_go_is_the_bad_news(start):
    motor = Tischmotor(laesst_los=1)
    code, z, text, _ = start(motor, gewehrt='nein')
    assert code == 1 and z[OHNE][1] == 'schlecht' and 'ausgeschaltet' in z[OHNE][0] and BREMST not in z
    assert motor.mode == p.MODE_RESET


# ---- der lange Test: So lange lässt die Stromplatine des HomeMy den Armen Strom, wenn der Rechner ausfällt ---------------

def test_the_long_test_checks_silence_ten_minutes_and_ten_gaps(start):
    motor = Tischmotor(p.PROFILES['RS00'])
    code, z, text, daten = start(motor, lang=True)
    assert code == 0, text
    assert list(z) == [HAELT, STUMM, OHNE, ZEHN, KRAFT, BREMST, AUS, STROMLOS] and {z[n][1] for n in list(z)[:-1]} == {'gut'}
    assert motor.gezogen == 11 and len(daten['aussetzer']) == 10 and all(b['haelt'] for b in daten['aussetzer'])
    assert daten['ohne_kabel']['sekunden'] >= 0.5 and daten['stumm']['sekunden'] >= 0.3
    assert {'vorher', 'nachher'} <= set(daten['ohne_kabel']) and '°C (vorher ' in z[OHNE][0]
    gab = [p.decode_motion(r, motor.profile) for r in motor.bekam if r.type == p.TYPE_MOTION]
    assert max(abs(s.position - 1.2) for s in gab if s.kp) < 1e-3, 'auch nach jeder Lücke nur die alte Stellung'


@pytest.mark.parametrize('fehler, wo, text', [
    (dict(geduld=(math.inf, 0.45)), OHNE, 'ausgeschaltet'),         # eine Zeitgrenze im Motor, länger als eine Minute
    (dict(geduld=(0.25, math.inf)), STUMM, 'ausgeschaltet'),        # nur, wenn der Bus noch da ist
    (dict(laesst_los=8), ZEHN, 'nein, beim 7. nicht'),
    (dict(rutscht=(1, 1.5)), OHNE, '1,5° daneben'), (dict(rutscht=(4, 1.5)), ZEHN, 'nein, beim 3. nicht')])
def test_what_only_the_long_test_can_find(start, fehler, wo, text):
    """Der kurze Test hält alle bis auf den vierten für gut."""
    motor = Tischmotor(**fehler)
    code, z, _, _ = start(motor, lang=True)
    assert code == 1 and z[wo][1] == 'schlecht' and text in z[wo][0], z
    assert motor.mode == p.MODE_RESET
    schlecht = [n for n, (_, urteil) in z.items() if urteil == 'schlecht']
    assert schlecht == [wo], 'nur dort, wo er versagt hat'


def test_the_short_test_does_not_notice_a_time_limit(start):
    assert start(Tischmotor(geduld=(math.inf, 0.45)))[0] == 0


def test_whoever_stops_pulling_the_cable_leaves_it_open(start):
    code, z, _, daten = start(Tischmotor(), lang=True, bis=5)
    assert code == 0 and z[ZEHN] == ('nur 4 ausprobiert, dann blieb das Kabel stecken', 'offen') and len(daten['aussetzer']) == 4


def test_while_waiting_it_says_how_long(monkeypatch):
    uhr, gesagt = [100.0], []
    monkeypatch.setattr(h, 'time', SimpleNamespace(monotonic=lambda: uhr[0], sleep=lambda s: uhr.__setitem__(0, uhr[0] + s)))
    h.warten(SimpleNamespace(sagen=gesagt.append), 540.0, danach=60.0)      # zehn Minuten, in der letzten dreht die Person
    assert uhr[0] == 640.0 and gesagt == [f'Noch {n} Minuten.' for n in range(9, 1, -1)]
    gesagt.clear()
    h.warten(SimpleNamespace(sagen=gesagt.append), 120.0)
    assert gesagt == ['Noch 1 Minute.']


def test_a_mac_stays_awake_during_the_long_test(start, monkeypatch):
    """Sonst ginge nach ein paar Minuten ohne Eingabe der Bildschirm aus, und niemand sähe die Ansagen."""
    gestartet = []
    monkeypatch.setattr(haupt.sys, 'platform', 'darwin')
    monkeypatch.setattr(haupt.subprocess, 'Popen', gestartet.append)
    haupt.wach_bleiben()
    assert gestartet == [['caffeinate', '-d', '-i', '-w', str(haupt.os.getpid())]]


def test_a_motor_that_ignores_its_limit_is_the_bad_news(start):
    motor = Tischmotor(grenze_gilt=False)
    code, z, _, _ = start(motor)
    assert code == 1 and z[KRAFT] == ('nein: 2,40 Nm bei 6,9°, ohne Grenze wären es 2,4 Nm', 'schlecht')
    assert motor.mode == p.MODE_RESET


def test_past_the_limit_it_goes_soft_at_once(start):
    """Hinter der Grenze gedreht und dann losgelassen, schnellte er zurück. Deshalb folgt sofort das Bremsen."""
    motor = Tischmotor()
    start(motor)
    kp = [p.decode_motion(r, RS02).kp for r in motor.bekam if r.type == p.TYPE_MOTION]
    ab = kp.index(0.0)
    assert not any(kp[ab:]) and motor.position > 1.2 + math.radians(h.UEBER)


def test_turned_fast_without_power_it_can_wake_up_by_itself(start):
    _, z, _, daten = start(Tischmotor(laeuft_an=True), ruckartigen='unklar')
    assert z[STROMLOS] == ('unklar, seine Elektronik lief dabei von selbst an', 'offen') and daten['angelaufen'] is True


def test_what_the_hand_feels_counts_too(start):
    code, z, _, _ = start(Tischmotor(), gewehrt='nein')
    assert code == 1 and z[OHNE] [1] == 'schlecht' and 'an der Hand nicht mehr' in z[OHNE][0]


def test_without_release_the_motor_gets_no_force(start):
    motor = Tischmotor()
    code, z, text, _ = start(motor, frei='nein')
    assert code == 1 and 'Nicht freigegeben' in text and z == {}
    assert {r.type for r in motor.bekam} == {p.TYPE_STOP}


def test_a_person_who_does_nothing_leaves_it_open_and_the_motor_off(start):
    motor = Tischmotor()
    code, z, _, _ = start(motor, faul=True)
    assert code == 0 and [z[name][1] for name in (HAELT, OHNE, KRAFT, BREMST, STROMLOS)] == ['offen'] * 5
    assert z[AUS][1] == 'gut' and 'das Netzteil blieb an' in z[STROMLOS][0]
    assert motor.mode == p.MODE_RESET


def test_a_weak_brake_is_not_called_good(start):
    _, z, _, _ = start(Tischmotor(bremst=False))
    assert z[BREMST][1] == 'offen'


@pytest.mark.parametrize('art, dazu, meldung', [
    (dict(), (AmBoard(3, RS02),), 'Es antworten 2 Motoren'),
    (dict(volt=12.0), (), 'nur 12,0 V'),
    (dict(uebernimmt=False), (), 'übernimmt den Wert limit_torque nicht')])
def test_in_doubt_no_release(start, art, dazu, meldung):
    motor = Tischmotor(**art)
    code, _, text, _ = start(motor, *dazu)
    assert code == 1 and meldung in text and p.TYPE_ENABLE not in {r.type for r in motor.bekam}


def test_a_motor_with_a_fault_is_refused(start):
    motor = Tischmotor()
    ein = motor.set_power

    def einschalten(an):
        ein(an)
        if an:
            motor.set_fault(p.FAULT_ENCODER)
    motor.set_power = einschalten
    code, _, text, _ = start(motor)
    assert code == 1 and 'meldet einen Fehler: Encoder' in text and p.TYPE_ENABLE not in {r.type for r in motor.bekam}


def test_the_packed_program_starts_without_anything_installed(tmp_path):
    ziel = tmp_path / 'haltetest.pyz'
    subprocess.run([sys.executable, str(REPO / 'tools/tischtest/packen.py'), str(ziel)], check=True)
    assert 'haltsperre.py' in zipfile.ZipFile(ziel).namelist()
    lauf = subprocess.run([sys.executable, '-I', '-S', str(ziel), '--help'], capture_output=True, text=True)
    assert lauf.returncode == 0 and 'Hält ein RobStride-Motor ohne Bus' in lauf.stdout, lauf.stderr
