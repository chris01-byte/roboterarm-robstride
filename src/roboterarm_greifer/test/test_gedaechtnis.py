"""Prüft, ob der Greifer nach einem Stromausfall oder Neustart noch weiß, wo er steht, und wann er es nicht glauben darf.

Aufbau wie in test_steuerung.py. Die Attrappe vergisst beim Einschalten ihre Umdrehungen wie der echte XL330.
"""
import json
import random
import time

import pytest

pytest.importorskip('dynamixel_sdk')
from homemy_gripper.gripper import GripperError  # noqa: E402

from roboterarm_greifer import gedaechtnis as gd  # noqa: E402
from test_steuerung import TABLE, Aufbau, side_grasp  # noqa: E402

ZETTEL = gd.Zettel(1, 10_000, 14_096, 'idle')


@pytest.fixture
def aufbau(tmp_path):
    alle = []

    def bauen(**mehr):
        alle.append(Aufbau(tmp_path / f'greifer{len(alle)}', datei=tmp_path / 'ordner' / f'stellung{len(alle)}.json', **mehr))
        return alle[-1]
    yield bauen
    for a in alle:
        a.fake.close()


def absetzen(a):
    a.lage = side_grasp(0.40, 0.0, TABLE + 0.0605)
    time.sleep(0.05)
    return a.s.befehl(80.0, 0.0)[1] and a.welt.objects['d'].state == 'steht'


# ---- der Vergleich ---------------------------------------------------------------------------------------------------

def test_the_angle_within_one_turn_is_enough():
    wuerfel = random.Random(3)
    for _ in range(2000):
        auf, weg = wuerfel.randrange(-30_000, 30_000), wuerfel.randrange(-28_000, 28_000)
        zettel = gd.Zettel(1, auf, auf + weg, 'idle')
        rest = wuerfel.randrange(-2048, 2048)
        jetzt = (auf + weg + rest) % 4096                   # so zählt der Servo nach dem Einschalten
        neu = zettel.auf_jetzt(jetzt, True)
        if abs(rest) <= gd.TOLERANZ:
            assert (jetzt - neu) == weg + rest, 'dieselbe Strecke ab dem Anschlag, bis auf den Rest'
        else:
            assert neu is None


def test_without_a_power_loss_whole_turns_count_too():
    """Der Servo lief durch. Steht er eine ganze Umdrehung weiter, hat ihn jemand bewegt."""
    assert ZETTEL.auf_jetzt(14_096, False) == 10_000 and ZETTEL.auf_jetzt(14_130, False) == 10_000
    assert ZETTEL.auf_jetzt(14_096 - 4096, False) is None and ZETTEL.auf_jetzt(14_096 - 4096, True) == 10_000 - 4096


def test_every_port_has_its_own_file():
    geraete = ['/dev/ttyACM0', '/dev/serial/by-id/usb-1a86_links-if00', '/dev/serial/by-id/usb-1a86_rechts-if00',
               '/tmp/roboterarm_greifer_attrappe']
    dateien = {gd.standarddatei(g) for g in geraete}
    assert len(dateien) == 4 and all(d.name.startswith('greifer_') and '/' not in d.name for d in dateien)


# ---- Strom weg -------------------------------------------------------------------------------------------------------

def test_after_a_power_loss_it_can_put_the_object_down_without_a_reference_run(aufbau):
    a = aufbau().haelt()
    a.takten(0.3)
    kraft, oeffnung = a.greifer.finger_force(), a.s.zustand()['oeffnung_m']
    a.strom_weg()
    z = a.s.zustand()
    assert z['verbunden'] and z['freigegeben'] is False and z['referenziert'] and z['zustand'] == 'grasped', z
    assert z['haelt'] is None, 'ohne Moment merkt er nicht, ob noch etwas dazwischen ist'
    assert 'steht noch, wo er war' in z['fehler'] and z['oeffnung_m'] == pytest.approx(oeffnung, abs=3e-4)
    assert not a.servo.torque, 'kein Programm gibt ihn frei'
    with pytest.raises(GripperError, match='freigeben'):
        a.s.befehl(80.0, 0.0)
    assert a.s.freigeben(True) == 'Greifer freigegeben, Referenz gilt. Er drückt wieder zu.'
    a.takten(0.3)
    assert a.s.zustand()['haelt'] is True and a.greifer.finger_force() == pytest.approx(kraft, rel=0.02)
    assert absetzen(a) and a.greifer.opening() * 1000 == pytest.approx(80.0, abs=1.0), 'und die Öffnung stimmt'


@pytest.mark.parametrize('gedreht, gilt', [(0, True), (30, True), (-30, True), (60, False), (-900, False), (2048, False)])
def test_a_screw_that_moved_meanwhile_is_not_trusted(aufbau, gedreht, gilt):
    a = aufbau(dose=False).bereit()
    a.takten(0.3)
    a.strom_weg(lambda servo: setattr(servo, 'shaft', servo.shaft + gedreht))
    z = a.s.zustand()
    assert z['referenziert'] is gilt and z['freigegeben'] is False, z
    assert ('steht noch, wo er war' if gilt else 'Bitte nachsehen') in z['fehler']
    assert ('Referenzfahrt' in z['fehler']) is not gilt
    assert a.datei.exists() is gilt


def test_power_lost_in_the_middle_of_a_move_needs_a_reference_run(aufbau):
    a = aufbau().bereit()
    a.takten(0.3)
    assert a.datei.exists()
    schliessen, da = a.s.greifer.grasp, []

    def mittendrin(**mehr):
        da.append(a.datei.exists())
        with a.fake.lock:
            a.servo.power_off()
        return schliessen(**mehr)
    a.s.greifer.grasp = mittendrin
    with pytest.raises(GripperError, match='Keine Verbindung'):
        a.s.befehl(65.0, 20.0)
    assert da == [False], 'vor der Fahrt ist der Zettel weg'
    with a.fake.lock:
        a.servo.power_on()
    assert a.takten(2.0, lambda: a.s.servo is not None)
    z = a.s.zustand()
    assert z['referenziert'] is False and 'unklar' in z['fehler'] and not a.datei.exists(), z


def test_a_dip_between_two_questions_is_noticed(aufbau):
    """So kurz ohne Strom, dass jede Frage beantwortet wird. Früher rechnete er danach mit der falschen Umdrehung weiter."""
    a = aufbau().haelt()
    a.takten(0.3)
    oeffnung = a.s.zustand()['oeffnung_m']
    with a.fake.lock:
        a.servo.power_off()
        a.servo.power_on()
    a.takten(0.2)
    z = a.s.zustand()
    assert a.s.aussetzer == 0 and z['freigegeben'] is False and 'ohne Strom' in z['fehler'], z
    assert z['oeffnung_m'] == pytest.approx(oeffnung, abs=3e-4) and not z['verloren']


# ---- Neustart --------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize('strom_weg', [False, True], ids=['nur das Programm', 'der ganze Roboter'])
def test_a_restart_does_not_need_a_reference_run(aufbau, strom_weg):
    a = aufbau().haelt()
    a.takten(0.3)
    a.s.beenden()
    if strom_weg:
        with a.fake.lock:
            a.servo.power_off()
            a.servo.power_on()
    a.starten()
    assert a.takten(2.0, lambda: a.s.servo is not None)
    z = a.s.zustand()
    assert z['referenziert'] and z['freigegeben'] is False and z['zustand'] == 'grasped' and z['fehler'] == '', z
    assert 'steht noch, wo er war' in a.meldungen[-1][0] and not a.servo.torque
    assert 'Referenz gilt' in a.s.freigeben(True)
    a.takten(0.3)
    assert a.s.zustand()['haelt'] is True and absetzen(a)


def test_after_a_crash_in_the_middle_of_a_move_the_new_program_knows_nothing(aufbau):
    a = aufbau().bereit()
    a.takten(0.3)
    a.s.gedaechtnis.vergessen()                             # so weit kam befehl(), dann stürzte das Programm ab
    a.starten()
    assert a.takten(2.0, lambda: a.s.servo is not None)
    assert a.s.zustand()['referenziert'] is False and 'danach die Referenzfahrt' in a.meldungen[-1][0]


def test_someone_moved_it_with_another_program(aufbau):
    """Der Servo hatte durchgehend Strom und steht genau eine Umdrehung weiter."""
    a = aufbau(dose=False).bereit()
    a.takten(0.3)
    a.s.beenden()
    with a.fake.lock:
        a.servo.shaft += 4096
    time.sleep(0.05)                                        # bis der Servo es selbst sieht
    a.starten()
    assert a.takten(2.0, lambda: a.s.servo is not None)
    assert a.s.zustand()['referenziert'] is False and not a.datei.exists()


def test_after_a_fault_nothing_is_remembered(aufbau):
    a = aufbau().bereit()
    a.takten(0.3)
    a.servo.set(attr_temperatur(), 70)
    a.takten(0.3)
    assert a.s.zustand()['zustand'] == 'error' and not a.datei.exists()


def attr_temperatur():
    from roboterarm_greifer import xl330
    return xl330.PRESENT_TEMPERATURE


# ---- die Datei -------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize('inhalt', [
    '', 'kein json', '[]', '{}', '{"format": 1}', '{"format": 2, "zettel": {}}', '{"format": 1, "zettel": {"richtung": 1}}',
    json.dumps({'format': 1, 'zettel': {'richtung': 0, 'auf': 1, 'stellung': 2, 'zustand': 'idle'}}),
    json.dumps({'format': 1, 'zettel': {'richtung': 1, 'auf': 1.5, 'stellung': 2, 'zustand': 'idle'}}),
    json.dumps({'format': 1, 'zettel': {'richtung': 1, 'auf': 1, 'stellung': 2, 'zustand': 'error'}}),
    json.dumps({'format': 1, 'zettel': {'richtung': 1, 'auf': 1, 'stellung': 2, 'zustand': 'grasped'}}),
    '{"format": 1, "zettel": {"richtung": 1, "auf": 1, "stellung": 2, "zustand": "grasped", "oeffnung_mm": NaN, '
    '"kraft_n": 1, "strom_ma": 1}}'])
def test_a_damaged_file_counts_as_none(tmp_path, inhalt):
    datei = tmp_path / 'stellung.json'
    datei.write_text(inhalt)
    assert gd.Gedaechtnis(datei).lesen() is None


def test_what_is_written_comes_back_and_goes_before_a_move(tmp_path):
    datei = tmp_path / 'neu' / 'stellung.json'
    zettel = gd.Zettel(-1, -5000, 9000, 'grasped', 63.5, 20.0, 427.0)
    gd.Gedaechtnis(datei).merken(zettel)
    neu = gd.Gedaechtnis(datei)
    assert neu.lesen() == zettel and [d.name for d in datei.parent.iterdir()] == ['stellung.json']
    neu.vergessen()
    assert not datei.exists() and neu.zettel is None


def test_an_old_file_goes_even_if_nobody_read_it(tmp_path):
    """Sonst läge sie noch da, wenn mitten in der Fahrt der Strom ausfällt."""
    datei = tmp_path / 'stellung.json'
    datei.write_text('alt')
    gd.Gedaechtnis(datei).vergessen()
    assert not datei.exists()


def test_without_a_place_to_write_it_goes_on_as_before(aufbau, tmp_path):
    (tmp_path / 'ordner').write_text('hier ist kein Ordner')
    a = aufbau(dose=False).bereit()
    a.takten(0.5)
    assert sum('aufschreiben' in text for text, _ in a.meldungen) == 1 and a.s.fehler == ''
    a.strom_weg()
    assert a.s.zustand()['referenziert'], 'im Speicher weiß er es trotzdem'


def test_it_does_not_write_all_the_time(aufbau, monkeypatch):
    a = aufbau().haelt()
    a.takten(0.3)
    geschrieben = []
    monkeypatch.setattr(gd.os, 'replace', lambda *w: geschrieben.append(w))
    a.takten(1.0)
    assert geschrieben == [], 'in Ruhe steht schon alles da'


def test_another_closing_direction_is_not_the_same_gripper(aufbau):
    a = aufbau(dose=False).bereit()
    a.takten(0.3)
    inhalt = json.loads(a.datei.read_text())
    inhalt['zettel']['richtung'] = -1
    a.s.beenden()
    a.datei.write_text(json.dumps(inhalt))
    a.starten()
    assert a.takten(2.0, lambda: a.s.servo is not None)
    assert a.s.zustand()['referenziert'] is False
