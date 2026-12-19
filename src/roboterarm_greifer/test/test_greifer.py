"""Prüft Kinematik, Protokoll, Attrappe und Treiber des Greifers (Meilenstein A7, Stufe gerechnet).

Der Treiber spricht über dynamixel_sdk mit der Attrappe an einem Pseudo-Terminal.
Kein echter Servo ist beteiligt.
"""
import copy
import math
import random
import time
from pathlib import Path

import numpy as np
import pytest
import yaml

from roboterarm_greifer import attrappe, kinematik as kin, xl330 as x

dynamixel_sdk = pytest.importorskip('dynamixel_sdk')
from roboterarm_greifer import treiber  # noqa: E402

CFG = yaml.safe_load((Path(__file__).parents[1] / 'config' / 'greifer.yaml').read_text(encoding='utf-8'))
SPECS = {'dose': {'form': 'zylinder', 'durchmesser': 0.065, 'hoehe': 0.115},
         'schachtel': {'form': 'quader', 'breite': 0.060, 'tiefe': 0.040, 'hoehe': 0.100}}
TABLE = 0.75


def fast_cfg():
    cfg = copy.deepcopy(CFG)
    cfg['fahren']['zeit_voller_hub_s'] = 2.0        # schneller als echt, damit die Prüfung kurz bleibt
    return cfg


def side_grasp(px, py, pz):
    """Greifpunkt waagerecht in +x, Backen quer in y, Kamera oben."""
    m = np.eye(4)
    m[:3, :3] = np.column_stack([[0, 0, 1.0], [0, -1.0, 0], [1.0, 0, 0]])
    m[:3, 3] = [px, py, pz]
    return m


class Rig:
    def __init__(self, cfg=None, placements=(), pose=None):
        self.cfg = cfg or fast_cfg()
        self.greifer = attrappe.Greifer(self.cfg)
        self.welt = attrappe.Welt(SPECS, self.cfg, TABLE)
        self.welt.place(list(placements))
        self.grasp = pose
        self.fake = attrappe.Attrappe(self.greifer, self.welt, pose=lambda: self.grasp)
        self.driver = treiber.Greifer(self.cfg, self.fake.device)
        self.driver.verbinden()

    def ready(self):
        self.driver.freigeben()
        self.driver.referenzfahrt()
        return self

    def close(self):
        try:
            self.driver.abschalten()
        finally:
            self.driver.trennen()
            self.fake.close()


@pytest.fixture
def rig():
    rigs = []

    def make(**kw):
        r = Rig(**kw)
        rigs.append(r)
        return r
    yield make
    for r in rigs:
        r.close()


# ---- Kinematik gegen die Kennwerte der Konstruktion

def test_stroke_and_encoder_counts_match_the_design():
    turns = kin.turns_from_stop(0.0) - kin.turns_from_stop(kin.TRAVEL)
    assert turns == pytest.approx(6.33, abs=0.01)
    assert round(turns * 4096) == 25921
    assert kin.turns_from_stop(kin.TRAVEL) == pytest.approx(0.48, abs=0.01)


def test_force_and_ratio_match_the_design():
    s = np.linspace(0, kin.TRAVEL, 50)
    r = [kin.ratio(v) for v in s]
    assert min(r) == pytest.approx(0.285, abs=0.002) and max(r) == pytest.approx(0.314, abs=0.002)
    f1 = [kin.force_per_finger(1.0, v) for v in s]
    assert min(f1) == pytest.approx(27.2, abs=0.2) and max(f1) == pytest.approx(30.0, abs=0.2)
    f2 = [kin.force_per_finger(1.47, v) for v in s]
    assert min(f2) == pytest.approx(40.1, abs=0.2) and max(f2) == pytest.approx(44.2, abs=0.2)
    assert kin.current_for_force(kin.force_per_finger(0.6, 20.0), 20.0) == pytest.approx(0.6)


def test_fingertips_travel_10_mm_and_the_inverse_is_exact():
    assert kin.tip_rise() == pytest.approx(0.0105, abs=0.0002)
    for s in (-2.0, 0.0, 12.6, 30.0, 45.5):
        assert kin.s_from_turns(kin.turns_from_stop(s)) == pytest.approx(s, abs=1e-6)


# ---- Protokoll

def test_checksum_and_stuffing_match_the_sdk():
    ph = dynamixel_sdk.PacketHandler(2.0)
    rng = random.Random(1)
    for _ in range(100):
        data = [rng.randrange(256) for _ in range(rng.randrange(1, 40))]
        assert x.crc16(data) == ph.updateCRC(0, data, len(data))
    body = bytes([0x55, 0, 0xFF, 0xFF, 0xFD, 0x01])
    assert x.unstuff(x.stuff(body)) == body
    assert x.stuff(body) == bytes([0x55, 0, 0xFF, 0xFF, 0xFD, 0xFD, 0x01])


def test_fake_servo_guards_its_eeprom_and_current_limit():
    sv = attrappe.Servo(1, shaft=5000.0)
    assert sv.present() == 5000 - 4096                       # nach dem Einschalten: Umdrehungen vergessen
    sv._write(x.TORQUE_ENABLE[0], b'\x01')
    assert sv._write(x.OPERATING_MODE[0], b'\x05') == x.ERR_ACCESS
    sv._write(x.TORQUE_ENABLE[0], b'\x00')
    assert sv._write(x.CURRENT_LIMIT[0], x.to_bytes(1000, 2)) == 0
    assert sv._write(x.GOAL_CURRENT[0], x.to_bytes(1200, 2)) == x.ERR_DATA_LIMIT


# ---- Treiber gegen die Attrappe

def test_connecting_switches_torque_off_and_nothing_moves_without_release(rig):
    cfg = fast_cfg()
    r = rig(cfg=cfg)
    assert not r.driver.lesen().moment
    shaft = r.greifer.servo.shaft
    with pytest.raises(treiber.Fehler, match='nicht freigegeben'):
        r.driver.referenzfahrt()
    with pytest.raises(treiber.Fehler, match='nicht freigegeben'):
        r.driver.fahren(0.05)
    time.sleep(0.3)
    assert r.greifer.servo.shaft == shaft
    assert (x.TORQUE_ENABLE[0], 1) not in r.greifer.servo.writes


def test_a_restart_finds_the_torque_on_and_switches_it_off(rig):
    r = rig()
    r.driver.freigeben()
    assert r.greifer.servo.torque
    again = treiber.Greifer(r.cfg, r.fake.device)
    again.verbinden()
    assert not r.greifer.servo.torque


def test_reference_run_finds_the_open_stop_and_openings_are_within_1_mm(rig):
    r = rig().ready()
    assert r.greifer.opening() == pytest.approx(kin.opening(kin.S_STOP), abs=2e-4)
    for target in (0.085, 0.060, 0.030, 0.070):
        reached = r.driver.fahren(target)
        assert reached == pytest.approx(target, abs=0.001)
        assert r.greifer.opening() == pytest.approx(target, abs=0.001)
    assert r.greifer.servo.get(x.CURRENT_LIMIT) == 1000      # die Stromgrenze steht im Servo


@pytest.mark.parametrize('offset', [0.0, 0.008, -0.010])
def test_a_can_is_centred_and_held_with_the_set_force(rig, offset):
    pad = side_grasp(0.40, 0.0, TABLE + 0.06)
    r = rig(placements=[('dose', 'd', 0.40, offset, 0.0)], pose=pad).ready()
    r.driver.fahren(0.080)
    result = r.driver.greifen(0.065, kraft=20.0)
    assert result.gegriffen, result.grund
    assert result.breite == pytest.approx(0.065, abs=0.002)
    assert result.kraft == pytest.approx(20.0, rel=0.15)
    assert r.greifer.finger_force() == pytest.approx(20.0, rel=0.15)
    o = r.welt.objects['d']
    assert o.state == 'gehalten'
    assert o.y == pytest.approx(0.0, abs=5e-4)               # zur Mitte geschoben
    assert r.driver.haelt()
    # die Spindel hält: weniger Strom, gleiche Kraft
    time.sleep(0.2)
    assert abs(r.greifer.servo.current) <= CFG['greifen']['haltestrom_a'] + 1e-6
    assert r.greifer.finger_force() == pytest.approx(20.0, rel=0.15)


def test_lifted_can_moves_with_the_gripper_and_is_put_down_again(rig):
    r = rig(placements=[('dose', 'd', 0.40, 0.0, 0.0)], pose=side_grasp(0.40, 0.0, TABLE + 0.06)).ready()
    r.driver.fahren(0.080)
    assert r.driver.greifen(0.065).gegriffen
    r.grasp = side_grasp(0.42, 0.01, TABLE + 0.09)           # 30 mm anheben, etwas versetzt
    time.sleep(0.1)
    o = r.welt.objects['d']
    assert o.z == pytest.approx(TABLE + 0.03, abs=1e-3) and o.x == pytest.approx(0.42, abs=1e-3)
    assert r.welt.held_mass() == pytest.approx(0.40)
    assert r.driver.haelt()
    r.grasp = side_grasp(0.42, 0.01, TABLE + 0.0605)         # absetzen, 0,5 mm über dem Tisch
    time.sleep(0.1)
    r.driver.loslassen(0.080)
    assert o.state == 'steht' and o.z == TABLE
    assert (o.x, o.y) == pytest.approx((0.42, 0.01), abs=1e-3)


def test_opening_in_the_air_drops_the_can(rig):
    r = rig(placements=[('dose', 'd', 0.40, 0.0, 0.0)], pose=side_grasp(0.40, 0.0, TABLE + 0.06)).ready()
    r.driver.fahren(0.080)
    assert r.driver.greifen(0.065).gegriffen
    r.grasp = side_grasp(0.40, 0.0, TABLE + 0.09)
    time.sleep(0.1)
    r.driver.loslassen(0.080)
    assert r.welt.objects['d'].state == 'gefallen'


def test_closing_on_nothing_is_reported(rig):
    r = rig(pose=side_grasp(0.40, 0.0, TABLE + 0.06)).ready()
    r.driver.fahren(0.080)
    empty = r.driver.greifen(0.065)
    assert not empty.gegriffen and 'kein Widerstand' in empty.grund
    shut = r.driver.greifen(0.008)
    assert not shut.gegriffen and 'ganz geschlossen' in shut.grund


def test_a_lost_object_is_noticed(rig):
    r = rig(placements=[('dose', 'd', 0.40, 0.0, 0.0)], pose=side_grasp(0.40, 0.0, TABLE + 0.06)).ready()
    r.driver.fahren(0.080)
    assert r.driver.greifen(0.065).gegriffen
    assert r.welt.lose()
    end = time.time() + 1.0
    while time.time() < end:                                  # der Knoten fragt laufend ab
        r.driver.lesen()
        time.sleep(0.05)
    assert r.driver.haelt() is False


def test_too_little_force_lets_the_can_slip_when_lifted(rig):
    r = rig(placements=[('dose', 'd', 0.40, 0.0, 0.0)], pose=side_grasp(0.40, 0.0, TABLE + 0.06)).ready()
    r.driver.fahren(0.080)
    assert r.driver.greifen(0.065, kraft=2.5).gegriffen       # 2 x 0,6 x 2,5 N < 0,4 kg x 9,81
    r.grasp = side_grasp(0.40, 0.0, TABLE + 0.09)
    time.sleep(0.1)
    assert r.welt.objects['d'].state == 'gefallen'


def test_force_is_capped(rig):
    r = rig(placements=[('dose', 'd', 0.40, 0.0, 0.0)], pose=side_grasp(0.40, 0.0, TABLE + 0.06)).ready()
    r.driver.fahren(0.080)
    result = r.driver.greifen(0.065, kraft=100.0)
    assert result.gegriffen
    assert r.greifer.finger_force() <= CFG['greifen']['kraft_max_n'] * 1.15


def test_the_bus_watchdog_stops_the_servo_when_the_driver_is_silent(rig):
    r = rig().ready()
    r.driver.write(x.GOAL_POSITION, r.driver.ticks_of(0.020))   # fährt los ...
    time.sleep(CFG['servo']['watchdog_s'] + 0.3)                  # ... und der Treiber schweigt
    stopped = r.greifer.opening()
    time.sleep(0.3)
    assert r.greifer.opening() == pytest.approx(stopped, abs=1e-6)
    assert stopped > 0.025
    with pytest.raises(treiber.Fehler, match='Watchdog'):
        r.driver.lesen()
    assert not r.driver.freigegeben


def test_a_box_is_measured_across_its_narrow_side(rig):
    r = rig(placements=[('schachtel', 's', 0.40, 0.0, math.radians(90))],
            pose=side_grasp(0.40, 0.0, TABLE + 0.05)).ready()
    r.driver.fahren(0.080)
    result = r.driver.greifen(0.040)
    assert result.gegriffen
    assert result.breite == pytest.approx(0.040, abs=0.002)
