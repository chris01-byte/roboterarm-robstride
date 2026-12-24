"""Prüft den Tischtest ohne Hardware: Ein nachgebildetes Board am Pseudo-Terminal, dahinter ein Motor am Tisch, den
eine nachgebildete Person dreht und ein- und ausschaltet. Beim Servo ist es die Greifer-Attrappe."""
import copy
import errno
import importlib.util
import json
import math
import struct
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

pytest.importorskip('serial')
import motor as m
import servo
from roboterarm_robstride import anschluss
from roboterarm_robstride import protocol as p
from roboterarm_robstride import usb_board
from roboterarm_robstride.reader import NotReadOnly
from roboterarm_sim.board import Board

ORDNER = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('tischtest_main', ORDNER / '__main__.py')
haupt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(haupt)


class TischMotor:
    """Ein Motor, wie ihn die Handbücher beschreiben. Merkt sich jede Nachricht, die keine Frage ist."""

    def __init__(self, uebersetzung=7.75, null=141.0, zero_sta=0, nummer=127, sinn=1, roh=True, absolut=True,
                 stumm=False, merkt_umdrehungen=False, fehler=0, an_wen=0xFE):
        self.k, self.null, self.zero_sta, self.nummer, self.sinn = uebersetzung, null, zero_sta, nummer, sinn
        self.roh, self.absolut, self.stumm, self.merkt, self.fehler = roh, absolut, stumm, merkt_umdrehungen, fehler
        self.an_wen = an_wen                # an wen die Kennung geht
        self.winkel = 0.0                   # wahrer Winkel am Abtrieb, gegen den Uhrzeigersinn, Grad
        self.versatz, self.an, self.verboten = None, False, []

    def strom(self, an):
        if an and not self.an and not (self.merkt and self.versatz is not None):
            wahr = self.sinn * self.winkel - self.null if self.absolut else 0.0
            self.versatz = (m.rest(wahr) if self.zero_sta else wahr % 360.0) - self.sinn * self.winkel
        self.an = an

    def werte(self):
        mech = math.radians(self.sinn * self.winkel + self.versatz)
        werte = {0x7005: bytes(4), 0x700B: struct.pack('<f', 17.0), 0x7019: struct.pack('<f', mech),
                 0x701B: bytes(4), 0x701C: struct.pack('<f', 24.1), 0x7028: bytes(4), 0x7029: bytes([self.zero_sta, 0, 0, 0])}
        if self.roh:
            vorn = (self.sinn * self.k * self.winkel / 360.0 + 0.3) % 1.0
            werte |= {0x3004: struct.pack('<HH', int(vorn * 16384), 0), 0x3005: struct.pack('<hH', 312, 0),
                      0x3006: struct.pack('<hH', 254, 0), 0x3015: struct.pack('<f', vorn * math.tau),
                      0x3016: struct.pack('<f', mech), 0x3022: struct.pack('<I', self.fehler)}
        return werte

    def antwort(self, rahmen):
        if rahmen.type not in (p.TYPE_GET_ID, p.TYPE_READ_PARAM):
            self.verboten.append(rahmen.type)
        if not self.an or rahmen.destination != self.nummer:
            return []
        if rahmen.type == p.TYPE_GET_ID:
            return [p.Frame(self.nummer << 8 | self.an_wen, struct.pack('<Q', 0x1122334455667788))]
        index = int.from_bytes(rahmen.data[:2], 'little')
        wert = self.werte().get(index)
        if wert is None and self.stumm:
            return []
        kopf = p.TYPE_READ_PARAM << 24 | (wert is None) << 16 | self.nummer << 8 | rahmen.area & 0xFF
        return [p.Frame(kopf, struct.pack('<HH', index, 0) + (wert or bytes(4)))]


class Person(haupt.Dialog):
    """Dreht auf etwa ein Grad genau und schaltet das Netzteil, wie das Programm es sagt."""

    def __init__(self, motor=None, daneben=0.0):
        self.motor, self.daneben, self.text, self.fragen = motor, daneben, [], 0

    def sagen(self, text=''):
        self.text.append(text)

    def weiter(self, text):
        self.text.append(text)
        if self.motor and 'einschalten' in text:
            self.motor.strom(True)

    def frage(self, text, antworten):
        self.text.append(text)
        self.fragen += 1
        assert self.fragen < 30, 'das Programm fragt immer wieder dasselbe'
        return 'u' if 'u' in antworten else antworten[0]

    def drehen(self, text, soll, ein=False):
        self.text.append(text)
        self.motor.winkel = 0.0 if soll == 0 and ein else soll + math.sin(soll) + self.daneben * (soll == 180)
        if ein:
            self.motor.strom(True)

    def ausschalten(self, text):
        self.text.append(text)
        self.motor.strom(False)


@pytest.fixture(autouse=True)
def schnell(monkeypatch):
    monkeypatch.setattr(m, 'ANLAUF', 0.0)
    monkeypatch.setattr(m, 'TAKT', 0.002)
    monkeypatch.setattr(m, 'LAST_S', 0.1)
    monkeypatch.setattr(m, 'PAARE', 5)


@pytest.fixture
def board():
    offen = []

    def bau(*motoren, **art):
        offen.append(Board(*motoren, **art))
        return offen[-1]
    yield bau
    for b in offen:
        b.close()


def lauf(board, tmp_path, motor, geraet='rs02', **person):
    """Der ganze Ablauf: (Rückgabe, {Frage: (Antwort, Urteil)}, Person, gespeicherte Datei)."""
    person = Person(motor, **person)
    code = haupt.main([geraet, '--anschluss', board(motor).pfad, '--ordner', str(tmp_path)], person)
    assert motor.verboten == [], 'nur Fragen dürfen am Motor ankommen'
    dateien = list(tmp_path.glob('*.json'))
    daten = json.loads(dateien[0].read_text(encoding='utf-8')) if dateien else None
    return code, {name: (text, urteil) for name, text, urteil in (daten or {}).get('zeilen', [])}, person, daten


# ---- Format des Boards ---------------------------------------------------------------------------------------------

BEISPIEL = bytes.fromhex('41 54 90 07 e8 0c 08 05 70 00 00 01 00 00 00 0d 0a')     # aus den Handbüchern RS00 und RS02


def test_board_format_matches_the_manual():
    rahmen = p.Frame(0x1200FD01, bytes.fromhex('0570000001000000'))
    assert usb_board.pack(rahmen) == BEISPIEL
    assert usb_board.Unpacker().feed(BEISPIEL) == [rahmen]


def test_unpacker_survives_noise_and_split_messages():
    rahmen = [p.make_param_reply(5, 252, p.PARAM_MECH_POS, w) for w in (0.1, -3.0, 700.5)]
    rahmen.append(p.Frame(0x1100FC41, b'AT\r\nAT\r\n'))            # Daten, die wie ein Rahmen aussehen
    strom = b'\r\nATAT' + b'xAT\x00'.join(usb_board.pack(r) for r in rahmen)
    for schritt in (1, 3, 7, 1000):
        entpacker, da = usb_board.Unpacker(), []
        for i in range(0, len(strom), schritt):
            da += entpacker.feed(strom[i:i + schritt])
        assert da == rahmen
    standard = b'AT' + (0x123 << 21).to_bytes(4, 'big') + b'\x02ab\r\n'       # 11-Bit-Rahmen: nicht unserer
    assert usb_board.Unpacker().feed(standard + BEISPIEL) == [p.Frame(0x1200FD01, bytes.fromhex('0570000001000000'))]


def test_first_question_is_harmless_even_if_the_board_shifts_differently():
    """Die Suche fragt nur nach der Kennung. Auch ohne das Schieben um 3 Bit bliebe das Typ 0 ohne Daten."""
    for nummer in range(128):
        rahmen = p.make_get_id(nummer, m.ABSENDER)
        assert (rahmen.can_id << 3 | 7) >> 24 == 0 and rahmen.data == bytes(8)


class Mitschrift:
    """Ein Anschluss, der nur festhält, was gesendet wird."""

    def __init__(self):
        self.gesendet = []
        self.senden = self.gesendet.append


@pytest.mark.parametrize('art', range(32))
def test_nothing_but_questions_leaves_the_program(art):
    leser = m.Motor(Mitschrift)
    if art in (p.TYPE_GET_ID, p.TYPE_READ_PARAM):
        leser.sperre.send(p.Frame(art << 24))
        assert len(leser.anschluss.gesendet) == 1
    else:
        with pytest.raises(NotReadOnly):
            leser.sperre.send(p.Frame(art << 24))
        assert leser.anschluss.gesendet == []


# ---- Motor -----------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize('null', [141.0, 0.4, 200.0, 300.0])
def test_rs02_as_described_in_the_manual(board, tmp_path, null):
    code, z, person, daten = lauf(board, tmp_path, TischMotor(null=null))
    assert code == 0 and not person.fragen
    assert z['Stimmt der Winkel am Abtrieb?'][1] == 'gut'
    assert z['Welche Drehrichtung zählt plus?'][0] == 'gegen den Uhrzeigersinn'
    assert z['Zählt er mit Strom ganze Umdrehungen mit?'][0] == 'ja, über vier Umdrehungen'
    assert z['Kennt er seinen Winkel nach dem Einschalten?'][1] == 'gut'
    assert z['Vergisst er ohne Strom ganze Umdrehungen?'][0] == 'ja'
    assert z['Wie zählt er nach dem Einschalten?'][0].startswith('0 bis 360° (zero_sta 0)')
    antwort, urteil = z['Ist der Encoder vor dem Getriebe lesbar?']
    assert urteil == 'gut' and '0x3004 (14 Bit)' in antwort and '0x3015 (rad)' in antwort and '7,75' in antwort
    assert z['Erkennt der Nonius die Umdrehung nach dem Einschalten?'] == ('5 von 5 Halten richtig', 'gut')
    assert z['Meldet der Motor Fehler?'] == ('nein', 'gut')
    assert z['Spannung am Motor'] == ('24,1 V', 'gut') and z['Momentgrenze ab Werk'][1] == 'gut'
    antwort, urteil = z[LASTFRAGE]
    assert urteil == 'gut' and antwort.startswith('ja: 60 Nachrichten in 0 s, 10 davon an diesen Motor, alle beantwortet')
    assert z[ABSTANDFRAGE] == ('ohne Abstand, es kommt alles an', 'gut')
    assert set(daten['gesendet']) == {'get_id', 'read_param'}
    assert len(daten['mit_strom']) == 10 and len(daten['nach_pause']) == 5
    assert daten['mit_strom'][0]['roh']['0x3016'] == daten['mit_strom'][0]['roh']['0x7019']


def test_rs00_needs_no_vernier(board, tmp_path):
    code, z, _, _ = lauf(board, tmp_path, TischMotor(uebersetzung=10.0, zero_sta=1), 'rs00')
    assert z['Ist der Encoder vor dem Getriebe lesbar?'][1] == 'gut'
    assert z['Wie zählt er nach dem Einschalten?'] == ('-180 bis 180° (zero_sta 1)', 'gut')
    assert not any('Nonius' in frage for frage in z)
    assert z['Momentgrenze ab Werk'][1] == 'offen' and code == 0        # die Attrappe meldet 17, erwartet sind 14


def test_motor_that_counts_the_other_way(board, tmp_path):
    code, z, person, _ = lauf(board, tmp_path, TischMotor(sinn=-1))
    assert code == 0 and not person.fragen
    assert z['Welche Drehrichtung zählt plus?'][0] == 'im Uhrzeigersinn'
    assert z['Erkennt der Nonius die Umdrehung nach dem Einschalten?'][1] == 'gut'


def test_raw_values_may_be_missing(board, tmp_path, monkeypatch):
    """Schweigt der Motor zu unbekannten Werten, dauert es länger, bleibt aber richtig."""
    monkeypatch.setattr(m, 'BEREICHE', (range(0x3004, 0x3007), range(0x7019, 0x702B)))
    code, z, _, _ = lauf(board, tmp_path, TischMotor(roh=False, stumm=True))
    assert code == 0
    assert z['Ist der Encoder vor dem Getriebe lesbar?'] == ('nicht über die Leseanfrage', 'offen')
    assert z['Meldet der Motor Fehler?'][1] == 'offen' and z['Kennt er seinen Winkel nach dem Einschalten?'][1] == 'gut'


def test_a_motor_without_absolute_angle_fails(board, tmp_path):
    code, z, person, _ = lauf(board, tmp_path, TischMotor(absolut=False))
    assert code == 1 and person.fragen
    assert z['Kennt er seinen Winkel nach dem Einschalten?'][1] == 'schlecht'


def test_a_motor_that_keeps_its_turns_and_reports_a_fault(board, tmp_path):
    code, z, _, _ = lauf(board, tmp_path, TischMotor(merkt_umdrehungen=True, fehler=0x80))
    assert z['Vergisst er ohne Strom ganze Umdrehungen?'][0].startswith('nein')
    assert z['Meldet der Motor Fehler?'] == ('ja: 0x00000080', 'schlecht') and code == 1


def test_a_wrong_pointer_is_noticed_at_once(board, tmp_path):
    code, z, person, _ = lauf(board, tmp_path, TischMotor(), daneben=20.0)
    assert person.fragen == 1 and any('neben dem Zeiger' in t for t in person.text)
    assert z['Stimmt der Winkel am Abtrieb?'][1] == 'schlecht' and code == 1


def test_only_one_motor_at_a_time(board, tmp_path):
    eins, zwei = TischMotor(nummer=1), TischMotor(nummer=2)
    zwei.strom(True)
    person = Person(eins)
    assert haupt.main(['rs02', '--anschluss', board(eins, zwei).pfad, '--ordner', str(tmp_path)], person) == 1
    assert 'Es antworten 2 Motoren' in person.text[-1] and not list(tmp_path.iterdir())


def test_a_silent_motor_gets_a_checklist(board, tmp_path):
    motor = TischMotor()

    class Erst_vergessen(Person):
        def weiter(self, text):
            self.text.append(text)
            motor.strom('noch einmal' in text)
    person = Erst_vergessen(motor)
    assert haupt.main(['rs02', '--anschluss', board(motor).pfad, '--ordner', str(tmp_path)], person) == 0
    assert m.STUMM in person.text


@pytest.mark.parametrize('an_wen', [0xFE, 0xFC])
def test_search_finds_the_motor_and_ignores_an_echo(board, an_wen):
    motor = TischMotor(nummer=5, an_wen=an_wen)
    motor.strom(True)
    antwort, b = motor.antwort, board(motor)
    motor.antwort = lambda rahmen: [rahmen, *antwort(rahmen)]           # das Board wiederholt jede Frage
    leser = m.Motor(lambda: anschluss.Anschluss(b.pfad, usb_board.BAUD))
    assert leser.suchen() == {(5, 0x1122334455667788)}
    leser.nummer = 5
    assert leser.winkel() == pytest.approx(219.0)
    leser.anschluss.schliessen()


def test_moving_while_measuring_is_refused(board):
    motor = TischMotor()
    motor.strom(True)
    b = board(motor)
    leser = m.Motor(lambda: anschluss.Anschluss(b.pfad, usb_board.BAUD))
    leser.nummer = motor.nummer
    werte = motor.werte

    def dreht():
        motor.winkel += 0.2
        return werte()
    assert leser.halt('D1', 0, [0x3004]) is not None
    motor.werte = dreht
    assert leser.halt('D1', 0, [0x3004]) is None
    leser.anschluss.schliessen()


def test_pointer_instructions():
    texte = [m.zeigertext(s, v) for s, v in zip(m.MIT_STROM, (None, *m.MIT_STROM))]
    assert texte[:2] == ['Zeiger auf 0°', 'Zeiger auf 10°'] and texte[5] == 'Zeiger auf 0°, eine Umdrehung ist voll'
    assert texte[6] == 'Noch eine ganze Umdrehung, Zeiger wieder auf 0°'
    assert texte[9] == '4 ganze Umdrehungen ZURÜCK, Zeiger wieder auf 0°'
    assert m.zeigertext(0, 0) == 'Zeiger bleibt auf 0°'


class Stumm(haupt.Dialog):
    """Niemand da, der antwortet."""

    def sagen(self, text=''):
        pass

    def weiter(self, text):
        raise AssertionError('der kurze Lauf darf nicht nachfragen')


def test_short_run_asks_nothing(board, tmp_path):
    motor = TischMotor()
    motor.strom(True)
    b = board(motor)
    assert haupt.main(['rs02', '--kurz', '--anschluss', b.pfad, '--ordner', str(tmp_path)], Stumm()) == 0
    daten = json.loads(next(tmp_path.glob('*.json')).read_text(encoding='utf-8'))
    assert daten['mit_strom'] == [] and dict((n, t) for n, t, _ in daten['zeilen'])['Winkel beim Start'] == '219,00°'
    assert set(daten['gesendet']) == {'get_id', 'read_param'} and motor.verboten == []
    assert sum(daten['dauerlast']['beantwortet']) == 10 and [x['beide'] for x in daten['paare']] == [5] * 6
    motor.strom(False)
    assert haupt.main(['rs02', '--kurz', '--anschluss', b.pfad, '--ordner', str(tmp_path)], Stumm()) == 1


# ---- Dauerlast -------------------------------------------------------------------------------------------------------

LASTFRAGE = 'Schafft das Board die Last von sechs Motoren?'
ABSTANDFRAGE = 'Wie dicht dürfen zwei Nachrichten an einen Motor folgen?'


class Engpass:
    """Nimmt nach einer Nachricht 0,5 ms lang keine an. So ähnlich sah es am 24.12.2026 an RS02 und RS00 aus: Von sechs
    Fragen direkt hintereinander kamen im Schnitt 2,86 Antworten. Offen war, ob es am Motor liegt oder am Board."""

    def __init__(self, motor, am_board):
        self.motor, self.am_board, self.zuletzt, self.board = motor, am_board, 0.0, None

    def antwort(self, rahmen):
        if self.am_board or rahmen.destination == self.motor.nummer:
            if self.board.jetzt - self.zuletzt < 0.0005:
                return []
            self.zuletzt = self.board.jetzt
        return self.motor.antwort(rahmen)


@pytest.mark.parametrize('am_board', [False, True])
def test_load_tells_the_motor_from_the_board(board, tmp_path, monkeypatch, am_board):
    monkeypatch.setattr(m, 'LAST_S', 0.6)
    motor = TischMotor()
    motor.strom(True)
    engpass = Engpass(motor, am_board)
    engpass.board = board(engpass, gebremst=True)       # so schnell wie echt, sonst folgen schon einzelne Fragen zu dicht
    code = haupt.main(['rs02', '--last', '--anschluss', engpass.board.pfad, '--ordner', str(tmp_path)], Stumm())
    daten = json.loads(next(tmp_path.glob('*.json')).read_text(encoding='utf-8'))
    z = {n: (t, u) for n, t, u in daten['zeilen']}
    assert motor.verboten == [] and set(daten['gesendet']) == {'get_id', 'read_param'}
    if am_board:                            # von sechs Nachrichten gehen nur die erste und die vierte durch
        assert code == 1 and daten['dauerlast']['beantwortet'] == [10, 0, 0, 10, 0, 0]
        assert z[LASTFRAGE][1] == 'schlecht' and '1 bis 6 im Stoß 0 %, 100 %, 100 %, 0 %, 100 %, 100 %' in z[LASTFRAGE][0]
        assert ABSTANDFRAGE not in z
    else:                                   # im Betrieb bekommt jeder Motor nur eine, das geht
        assert code == 0 and z[LASTFRAGE][1] == 'gut' and daten['dauerlast']['beantwortet'] == [10] * 6
        assert [x['beide'] for x in daten['paare']] == [0, 0, 5, 5, 5, 5]
        assert z[ABSTANDFRAGE] == ('mit 0,6 ms Abstand kommt alles an. Direkt hintereinander kommen nur 0 % der Paare '
                                   'ganz an, sonst gilt die erste', 'gut')


def test_load_is_the_one_of_six_motors():
    """Sechs Sollwerte alle 10 ms, wie controllers.yaml und motoren.yaml es vorgeben."""
    regler = yaml.safe_load((ORDNER.parents[1] / 'src/roboterarm_bringup/config/controllers.yaml').read_text(encoding='utf-8'))
    motoren = yaml.safe_load((ORDNER.parents[1] / 'src/roboterarm_robstride/config/motoren.yaml').read_text(encoding='utf-8'))
    assert m.LAST_TAKT == 1 / regler['controller_manager']['ros__parameters']['update_rate']
    assert m.LAST_JE_TAKT == len(motoren['joints'])


@pytest.mark.parametrize('fehlen, luecke, urteil', [
    (0, 12.0, 'gut'), (2, 40.0, 'gut'),     # einzelne dürfen fehlen, der nächste Sollwert kommt nach 10 ms
    (3, 30.0, 'schlecht'), (0, 80.0, 'schlecht'), (2000, None, 'schlecht')])
def test_load_is_judged(fehlen, luecke, urteil):
    da = [2000 // 6] * 6
    da[0] += 2000 - sum(da)
    last = {'gefragt': list(da), 'beantwortet': [0] * 6 if fehlen == 2000 else [*da[:5], da[5] - fehlen],
            'dauer_s': 20.0, 'meist': 2.0, 'hoechstens': 6.0, 'luecke': luecke}
    assert m.last_zeile(last)[2] == urteil


def test_spacing_is_judged():
    def paar(beide, erste, zweite, keine=0):
        return {'beide': beide, 'nur_erste': erste, 'nur_zweite': zweite, 'keine': keine}
    text, urteil = m.abstand_zeile([paar(74, 0, 126), paar(150, 0, 50), paar(199, 1, 0), paar(200, 0, 0)])[1:]
    assert urteil == 'gut' and text == 'mit 0,6 ms Abstand kommt alles an. Direkt hintereinander kommen nur 37 % der ' \
        'Paare ganz an, sonst gilt die zweite'
    text, urteil = m.abstand_zeile([paar(100, 80, 0, 20), paar(200, 0, 0), paar(150, 50, 0)])[1:]
    assert urteil == 'offen' and text.endswith('sonst gilt die erste')


# ---- Servo -----------------------------------------------------------------------------------------------------------

@pytest.fixture
def servo_attrappe():
    from roboterarm_greifer import attrappe
    cfg = yaml.safe_load((ORDNER.parents[1] / 'src/roboterarm_greifer/config/greifer.yaml').read_text(encoding='utf-8'))
    a = attrappe.Attrappe(attrappe.Greifer(copy.deepcopy(cfg)))
    yield a
    a.close()


def test_servo_is_found_and_read(servo_attrappe, tmp_path):
    person = Person()
    code = haupt.main(['xl330', '--anschluss', servo_attrappe.device, '--ordner', str(tmp_path)], person)
    daten = json.loads(next(tmp_path.glob('*.json')).read_text(encoding='utf-8'))
    z = {name: (text, urteil) for name, text, urteil in daten['zeilen']}
    assert code == 0 and z['Modell'] == ('XL330-M077', 'gut') and z['Nummer und Baudrate'] == ('1 bei 57600', 'gut')
    assert z['Spannung'][1] == z['Temperatur'][1] == z['Fehler'][1] == z['Moment'][1] == 'gut'
    assert servo_attrappe.greifer.servo.writes == [], 'nichts darf geschrieben werden'
    assert person.text[-1] == servo.NACHHER, 'der Servo muss ab, bevor das Netzteil auf 26 V geht'
    assert haupt.main(['xl330', '--kurz', '--anschluss', servo_attrappe.device, '--ordner', str(tmp_path)], Stumm()) == 0


def test_servo_ignores_damaged_packets():
    from roboterarm_greifer import xl330 as x
    gut, daten = x.status_packet(1, 0, b'\x05'), []
    kaputt = bytearray(x.status_packet(0x55, 0, b'\x05'))
    kaputt[-1] ^= 0xFF

    class Leitung:
        def lesen(self, frist):
            return daten.pop(0) if daten else b''
    daten += [bytes(kaputt), gut]
    assert list(servo._antworten(Leitung(), 0.02)) == [(1, b'\x05')]


def test_servo_values_are_judged():
    gut = {'modell': 1190, 'firmware': 46, 'spannung': 50, 'temperatur': 27, 'fehler': 0, 'moment': 0, 'stellung': 5}

    def urteil(name, **anders):
        return {n: u for n, _, u in servo.auswerten(57600, 1, {**gut, **anders})}[name]
    assert urteil('Modell', modell=1200) == 'schlecht' and urteil('Fehler', fehler=0x20) == 'schlecht'
    assert [urteil('Spannung', spannung=v) for v in (50, 45, 65)] == ['gut', 'offen', 'schlecht']
    assert urteil('Moment', moment=1) == 'schlecht' and urteil('Temperatur', temperatur=60) == 'schlecht'


@pytest.mark.parametrize('art', range(256))
def test_servo_commands_can_only_read(art):
    if art in (0x01, 0x02):
        assert servo.befehl(1, art)[7] == art
    else:
        with pytest.raises(servo.NurLesen):
            servo.befehl(1, art, b'\x40\x00\x01')


# ---- Anschluss -------------------------------------------------------------------------------------------------------

def port(device, vid, pid=None, location=None, product='USB'):
    return SimpleNamespace(device=device, vid=vid, pid=pid, location=location, product=product)


BOARD_PORT = port('/dev/cu.usbserial-1410', 0x1A86, 0x7523, '20-1')
WAVESHARE = port('/dev/cu.usbmodem575E0031751', 0x1A86, 0x55D3, '20-3')
U2D2 = port('/dev/cu.usbserial-FT1', 0x0403, 0x6014, '20-2')


@pytest.mark.parametrize('servo_port', [WAVESHARE, U2D2])
def test_adapters_are_told_apart(monkeypatch, servo_port):
    # wie am Mac: zwei Treiber melden dasselbe Board an, dazu der Adapter des Servos und ein Anschluss ohne USB
    ports = [servo_port, port('/dev/cu.wchusbserial1410', 0x1A86, 0x7523, '20-1'), BOARD_PORT,
             port('/dev/cu.Bluetooth-Incoming-Port', None)]
    monkeypatch.setattr(anschluss.list_ports, 'comports', lambda: ports)
    assert len(anschluss.gefunden()) == 2
    assert anschluss.suche(anschluss.BOARD_CHIPS, 'Board') == BOARD_PORT.device
    assert anschluss.suche(anschluss.SERVO_CHIPS, 'Adapter') == servo_port.device


@pytest.mark.parametrize('ports, meldung', [([], 'kein USB'), ([WAVESHARE], 'nicht gefunden'), ([U2D2], 'nicht gefunden'),
                                            ([BOARD_PORT, port('/dev/cu.usbserial-1420', 0x1A86, 0x7523, '20-4')], 'Mehrere')])
def test_the_motor_program_never_takes_another_adapter(monkeypatch, ports, meldung):
    monkeypatch.setattr(anschluss.list_ports, 'comports', lambda: ports)
    with pytest.raises(anschluss.AnschlussFehler, match=meldung):
        anschluss.suche(anschluss.BOARD_CHIPS, 'Board')


def test_the_servo_program_never_takes_the_motor_board(monkeypatch):
    monkeypatch.setattr(anschluss.list_ports, 'comports', lambda: [BOARD_PORT])
    with pytest.raises(anschluss.AnschlussFehler, match='nicht gefunden'):
        anschluss.suche(anschluss.SERVO_CHIPS, 'Adapter')


@pytest.mark.parametrize('nummer, meldung', [(errno.EACCES, 'dialout'), (errno.EBUSY, 'belegt'), (errno.EAGAIN, 'belegt'),
                                             (errno.ENOENT, 'Steckt das Kabel')])
def test_errors_say_what_to_do(monkeypatch, nummer, meldung):
    def geht_nicht(*_, **__):
        raise anschluss.serial.SerialException(nummer, 'x')
    monkeypatch.setattr(anschluss.serial, 'Serial', geht_nicht)
    with pytest.raises(anschluss.AnschlussFehler, match=meldung):
        anschluss.Anschluss('/dev/ttyUSB0', 57600)


def test_a_port_is_used_only_once(board):
    b = board()
    erster = anschluss.Anschluss(b.pfad, usb_board.BAUD)
    with pytest.raises(anschluss.AnschlussFehler, match='belegt'):
        anschluss.Anschluss(b.pfad, usb_board.BAUD)
    erster.schliessen()


def test_single_file_contains_everything(tmp_path):
    """Die gepackte Datei läuft ohne das Repo, in einem fremden Ordner und ohne Zusatzpakete."""
    import subprocess
    import sys
    sys.path.insert(0, str(ORDNER))
    import packen
    assert [packen.programm_zu(n) for n in ('einrichten.pyz', '/x/einrichten2.pyz', 'tisch.pyz')] == \
        ['einrichten', 'einrichten', None]
    ziel = tmp_path / 'tischtest3.pyz'
    packen.packen(ziel, packen.programm_zu(ziel))
    lauf = subprocess.run([sys.executable, '-I', '-S', str(ziel), 'rs02', '--anschluss', str(tmp_path / 'fehlt'),
                           '--ordner', str(tmp_path)], cwd=tmp_path, capture_output=True, text=True, timeout=30)
    assert lauf.returncode == 1 and 'Steckt das Kabel' in lauf.stdout, lauf.stderr
