"""Prüft Kinematik, Protokoll und Attrappe des Greifers und homemy_gripper an der Attrappe (A7, Stufe gerechnet).

Der Treiber ist `homemy_gripper` mit der Anbindung dieses Repos. Er spricht über dynamixel_sdk mit der
Attrappe an einem Pseudo-Terminal, so wie später mit dem U2D2. Kein echter Servo ist beteiligt.
"""
import copy
import dataclasses
import math
import random
import time
from pathlib import Path

import numpy as np
import pytest
import yaml

from roboterarm_greifer import attrappe, kinematik as kin, xl330 as x

dynamixel_sdk = pytest.importorskip('dynamixel_sdk')
from homemy_gripper.backend import DynamixelError  # noqa: E402
from homemy_gripper.gripper import Gripper, GripperError, GripState  # noqa: E402

from roboterarm_greifer import anbindung  # noqa: E402

CFG = yaml.safe_load((Path(__file__).parents[1] / 'config' / 'greifer.yaml').read_text(encoding='utf-8'))
SPECS = {'dose': {'form': 'zylinder', 'durchmesser': 0.065, 'hoehe': 0.115},
         'schachtel': {'form': 'quader', 'breite': 0.060, 'tiefe': 0.040, 'hoehe': 0.100}}
TABLE = 0.75


def side_grasp(px, py, pz):
    """Greifpunkt waagerecht in +x, Backen quer in y, Kamera oben."""
    m = np.eye(4)
    m[:3, :3] = np.column_stack([[0, 0, 1.0], [0, -1.0, 0], [1.0, 0, 0]])
    m[:3, 3] = [px, py, pz]
    return m


class Rig:
    """Attrappe am Pseudo-Terminal, davor homemy_gripper mit der Anbindung. Schneller als echt."""

    def __init__(self, cfg=None, placements=(), pose=None):
        self.cfg = cfg or copy.deepcopy(CFG)
        self.greifer = attrappe.Greifer(self.cfg, close_dir=self.cfg['servo']['richtung'])
        self.welt = attrappe.Welt(SPECS, self.cfg, TABLE)
        self.welt.place(list(placements))
        self.grasp = pose
        self.fake = attrappe.Attrappe(self.greifer, self.welt, pose=lambda: self.grasp)
        s = self.cfg['servo']
        self.servo = anbindung.ArmServo(self.fake.device, s['id'], s['baud'], s['watchdog_s'])
        self.servo.set_torque(False)
        self.settings = dataclasses.replace(anbindung.gripper_config(self.cfg), homing_velocity_rpm=90.0,
                                            approach_velocity_rpm=100.0)
        self.gripper = Gripper(self.servo, self.settings)

    def ready(self):
        self.gripper.start()
        st = self.gripper.reference()
        assert st.state == GripState.IDLE, st.detail
        return self

    def close(self):
        try:
            self.servo.set_torque(False)
        finally:
            self.servo.close()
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


# ---- homemy_gripper mit der Anbindung gegen die Attrappe

def test_connecting_leaves_the_torque_off_and_nothing_moves(rig):
    r = rig()
    shaft = r.greifer.servo.shaft
    assert not r.greifer.servo.torque
    with pytest.raises(GripperError, match='not referenced'):
        r.gripper.grasp(force_n=10.0)
    time.sleep(0.3)
    assert r.greifer.servo.shaft == shaft
    assert (x.TORQUE_ENABLE[0], 1) not in r.greifer.servo.writes


def test_a_servo_of_another_model_is_refused():
    cfg = copy.deepcopy(CFG)
    greifer = attrappe.Greifer(cfg, close_dir=cfg['servo']['richtung'])
    greifer.servo.set(x.MODEL, 1200)
    fake = attrappe.Attrappe(greifer, attrappe.Welt(SPECS, cfg, TABLE))
    try:
        with pytest.raises(DynamixelError, match='XL330-M077'):
            anbindung.ArmServo(fake.device, cfg['servo']['id'], cfg['servo']['baud'])
    finally:
        fake.close()


def test_start_sets_mode_limit_and_bus_watchdog(rig):
    r = rig()
    assert r.servo.watchdog_value() == 0, 'nach dem Einschalten steht der Watchdog auf 0'
    r.gripper.start()
    sv = r.greifer.servo
    assert sv.get(x.OPERATING_MODE) == x.MODE_CURRENT_POSITION
    assert sv.get(x.CURRENT_LIMIT) == 1000, 'die Stromgrenze steht im Servo'
    assert sv.get(x.BUS_WATCHDOG) == round(CFG['servo']['watchdog_s'] / x.WATCHDOG_UNIT)
    assert sv.torque and r.servo.torque_enabled()


def test_reference_run_finds_the_open_stop_and_openings_are_within_1_mm(rig):
    r = rig().ready()
    assert r.greifer.opening() == pytest.approx(0.085, abs=0.001), 'nach der Referenz 85 mm offen'
    for target in (60.0, 30.0, 70.0):
        st = r.gripper.open(target)
        assert st.state == GripState.IDLE, st.detail
        assert st.opening_mm == pytest.approx(target, abs=1.0)
        assert r.greifer.opening() * 1000 == pytest.approx(target, abs=1.0)


@pytest.mark.parametrize('offset', [0.0, 0.008, -0.010])
def test_a_can_is_centred_and_held_with_the_set_force(rig, offset):
    r = rig(placements=[('dose', 'd', 0.40, offset, 0.0)], pose=side_grasp(0.40, 0.0, TABLE + 0.06)).ready()
    r.gripper.open(80.0)
    st = r.gripper.grasp(force_n=20.0)
    assert st.state == GripState.GRASPED, st.detail
    assert st.opening_mm == pytest.approx(65.0, abs=2.0)
    assert st.force_n == pytest.approx(20.0, rel=0.05), 'die eigene Schätzung trifft die Vorgabe'
    true_force = r.greifer.finger_force()
    assert true_force == pytest.approx(20.0, rel=0.20), 'Modell und Attrappe weichen im Wirkungsgrad ab'
    o = r.welt.objects['d']
    assert o.state == 'gehalten'
    assert o.y == pytest.approx(0.0, abs=5e-4)               # zur Mitte geschoben
    time.sleep(0.2)                                          # die Spindel hält: weniger Strom, gleiche Kraft
    assert abs(r.greifer.servo.current) <= CFG['greifen']['haltestrom_a'] + 1e-6
    assert r.greifer.finger_force() == pytest.approx(true_force, rel=0.01)
    assert r.gripper.monitor().state == GripState.GRASPED


def test_lifted_can_moves_with_the_gripper_and_is_put_down_again(rig):
    r = rig(placements=[('dose', 'd', 0.40, 0.0, 0.0)], pose=side_grasp(0.40, 0.0, TABLE + 0.06)).ready()
    r.gripper.open(80.0)
    assert r.gripper.grasp(force_n=20.0).state == GripState.GRASPED
    r.grasp = side_grasp(0.42, 0.01, TABLE + 0.09)           # 30 mm anheben, etwas versetzt
    time.sleep(0.1)
    o = r.welt.objects['d']
    assert o.z == pytest.approx(TABLE + 0.03, abs=1e-3) and o.x == pytest.approx(0.42, abs=1e-3)
    assert r.welt.held_mass() == pytest.approx(0.40)
    assert r.gripper.monitor().state == GripState.GRASPED
    r.grasp = side_grasp(0.42, 0.01, TABLE + 0.0605)         # absetzen, 0,5 mm über dem Tisch
    time.sleep(0.1)
    assert r.gripper.open(80.0).state == GripState.IDLE
    assert o.state == 'steht' and o.z == TABLE
    assert (o.x, o.y) == pytest.approx((0.42, 0.01), abs=1e-3)


def test_opening_in_the_air_drops_the_can(rig):
    r = rig(placements=[('dose', 'd', 0.40, 0.0, 0.0)], pose=side_grasp(0.40, 0.0, TABLE + 0.06)).ready()
    r.gripper.open(80.0)
    assert r.gripper.grasp(force_n=20.0).state == GripState.GRASPED
    r.grasp = side_grasp(0.40, 0.0, TABLE + 0.09)
    time.sleep(0.1)
    r.gripper.open(80.0)
    assert r.welt.objects['d'].state == 'gefallen'


def test_closing_on_nothing_is_reported_as_empty(rig):
    r = rig(pose=side_grasp(0.40, 0.0, TABLE + 0.06)).ready()
    r.gripper.open(80.0)
    st = r.gripper.grasp(force_n=20.0)
    assert st.state == GripState.EMPTY and not st.stalled
    assert st.opening_mm <= 1.5


def test_a_lost_object_is_noticed(rig):
    r = rig(placements=[('dose', 'd', 0.40, 0.0, 0.0)], pose=side_grasp(0.40, 0.0, TABLE + 0.06)).ready()
    r.gripper.open(80.0)
    assert r.gripper.grasp(force_n=20.0).state == GripState.GRASPED
    assert r.welt.lose()
    end = time.time() + 2.0
    while time.time() < end and r.gripper.monitor().state != GripState.LOST:   # der Knoten fragt mit 5 Hz ab
        time.sleep(0.2)
    assert r.gripper.state == GripState.LOST


def test_a_heavy_can_slips_when_lifted_with_the_least_force(rig):
    cfg = copy.deepcopy(CFG)
    cfg['attrappe']['massen_kg']['dose'] = 2.0               # 2 x 0,25 x Kraft < 2 kg x 9,81 N/kg
    r = rig(cfg=cfg, placements=[('dose', 'd', 0.40, 0.0, 0.0)], pose=side_grasp(0.40, 0.0, TABLE + 0.06)).ready()
    r.gripper.open(80.0)
    st = r.gripper.grasp(force_n=2.0)
    assert st.state == GripState.GRASPED and 'minimum grasp current' in st.detail
    r.grasp = side_grasp(0.40, 0.0, TABLE + 0.09)
    time.sleep(0.1)
    assert r.welt.objects['d'].state == 'gefallen'


def test_silicone_grips_cardboard_better_than_a_smooth_can():
    """Der Reibwert gilt je Art. Was nicht in reibwert_je_art steht, gilt als glatt, und ohne den Schlüssel gilt einer für alles."""
    dose, schachtel, fremd = (attrappe.reibwert(CFG, art) for art in ('dose', 'schachtel', 'vase'))
    assert 0.0 < dose == fremd < schachtel < 1.0
    alt = copy.deepcopy(CFG)
    del alt['attrappe']['reibwert_je_art']
    assert attrappe.reibwert(alt, 'schachtel') == alt['attrappe']['reibwert']


def test_an_object_can_weigh_something_else_than_its_kind(rig):
    grasp = side_grasp(0.40, 0.0, TABLE + 0.06)
    for platz, kg in ((('dose', 'd', 0.40, 0.0, 0.0), 0.40), (('dose', 'd', 0.40, 0.0, 0.0, None, 1.2), 1.2)):
        r = rig(placements=[platz], pose=grasp).ready()
        assert r.welt.objects['d'].z == TABLE and r.welt.held_mass() == 0.0
        r.gripper.open(80.0)
        r.gripper.grasp(force_n=20.0)
        assert r.welt.held_mass() == kg


def test_force_is_capped_by_the_current_limit(rig):
    r = rig(placements=[('dose', 'd', 0.40, 0.0, 0.0)], pose=side_grasp(0.40, 0.0, TABLE + 0.06)).ready()
    r.gripper.open(80.0)
    st = r.gripper.grasp(force_n=100.0)
    assert st.state == GripState.GRASPED and 'limited to the maximum current' in st.detail
    assert r.greifer.servo.get(x.GOAL_CURRENT) <= 1000
    assert abs(r.greifer.servo.current) <= 1.0 + 1e-6


def test_the_bus_watchdog_stops_the_servo_when_the_driver_is_silent(rig):
    r = rig().ready()
    r.servo.set_goal_position(r.gripper.encoder.position_for_finger_travel(10.0))   # fährt los ...
    time.sleep(CFG['servo']['watchdog_s'] + 0.3)                                      # ... und alles schweigt
    stopped = r.greifer.opening()
    time.sleep(0.3)
    assert r.greifer.opening() == pytest.approx(stopped, abs=1e-6)
    assert stopped > 0.025
    assert r.servo.watchdog_tripped()


def test_a_power_cycle_shows_in_the_watchdog_register(rig):
    r = rig().ready()
    assert r.servo.watchdog_value() == round(CFG['servo']['watchdog_s'] / x.WATCHDOG_UNIT)
    r.greifer.servo.power_on()                               # Strom weg und wieder da: Umdrehungen vergessen
    assert r.servo.watchdog_value() == 0
    assert not r.servo.torque_enabled()


def test_overtemperature_switches_the_torque_off(rig):
    r = rig().ready()
    r.greifer.servo.set(x.PRESENT_TEMPERATURE, CFG['greifen']['temperatur_max_c'])
    st = r.gripper.monitor()
    assert st.state == GripState.ERROR and 'too hot' in st.detail
    assert not r.servo.torque_enabled()


def test_a_box_is_measured_across_its_narrow_side(rig):
    r = rig(placements=[('schachtel', 's', 0.40, 0.0, math.radians(90))],
            pose=side_grasp(0.40, 0.0, TABLE + 0.05)).ready()
    r.gripper.open(80.0)
    st = r.gripper.grasp(force_n=15.0)
    assert st.state == GripState.GRASPED, st.detail
    assert st.opening_mm == pytest.approx(40.0, abs=2.0)
