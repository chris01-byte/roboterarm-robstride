"""Der gemeinsame Knoten (M3): dieselben Namen, Themen und Dienste wie die beiden Attrappen, dahinter eine Welt.

Braucht mujoco und eine ROS-Umgebung, keine Hardware. Die Knoten sprechen nur innerhalb dieses Prozesses
(ROS_AUTOMATIC_DISCOVERY_RANGE=OFF) und in einem eigenen Namensraum. So trifft hier nie etwas einen echten Bus.
"""
import json
import math
import os
import threading
import time
from pathlib import Path

import pytest

pytest.importorskip('mujoco')
rclpy = pytest.importorskip('rclpy')
pytest.importorskip('can_msgs')

import xacro  # noqa: E402
import yaml  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from roboterarm_greifer.attrappe_node import LATCHED, GreiferAttrappeNode  # noqa: E402
from roboterarm_mujoco.welt_node import WeltNode  # noqa: E402
from roboterarm_sim.fake_bus_node import FakeBusNode  # noqa: E402

SRC = Path(__file__).resolve().parents[2]
URDF = xacro.process_file(str(SRC / 'roboterarm_description' / 'urdf' / 'roboterarm.urdf.xacro')).toxml()


@pytest.fixture
def geraet(tmp_path, monkeypatch, request):
    """ROS nur für diesen Prozess, mit den Parametern, die sonst die Startdatei setzt."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    pfad = str(tmp_path / 'servo')
    werte = tmp_path / 'werte.yaml'
    werte.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
        'robot_description': URDF, 'geraet': pfad, 'gleichtakt': True, 'use_sim_time': False,
        **getattr(request, 'param', {})}}}), encoding='utf-8')
    rclpy.init(args=['--ros-args', '-r', '__ns:=/pruefung', '--params-file', str(werte)])
    yield pfad
    rclpy.try_shutdown()


def namen(*knoten):
    return ({k.get_name() for k in knoten}, {p.topic_name for k in knoten for p in k.publishers},
            {s.topic_name for k in knoten for s in k.subscriptions}, {s.srv_name for k in knoten for s in k.services})


def test_namen_themen_und_dienste_wie_die_beiden_attrappen(geraet):
    motor, greifer = FakeBusNode(), GreiferAttrappeNode()
    knoten, schreibt, liest, dienste = namen(motor, greifer)
    greifer.close()
    greifer.destroy_node()
    motor.destroy_node()
    welt = WeltNode()
    try:
        assert namen(welt, welt.greifer_seite) == (
            knoten, schreibt - {'/pruefung/sim/nutzlast'} | {'/pruefung/sim/gegenstaende_lage', '/pruefung/sim/stoesse'},
            liest, dienste)
        assert os.path.islink(geraet), 'der Greifer-Treiber findet den Servo am selben Pfad'
    finally:
        welt.destroy_node()
    assert not os.path.lexists(geraet) and not welt._faden.is_alive(), 'nach dem Ende bleibt nichts zurück'


@pytest.mark.parametrize('geraet, tisch', [({}, True), ({'tisch': False}, False)], indirect=['geraet'])
def test_tisch_laesst_sich_weglassen_der_koerper_bleibt(geraet, tisch):
    welt = WeltNode()
    try:
        namen_ = {welt.arm.model.geom(i).name for i in range(welt.arm.model.ngeom)}
        assert ('szene_tisch' in namen_) == tisch and {'szene_boden', 'szene_koerper_saeule'} <= namen_
    finally:
        welt.destroy_node()


class Betrieb:
    """WeltNode im Gleichtakt, wie ihn das Programm startet, dazu ein Knoten, der zuhört und Gegenstände setzt."""

    def __init__(self):
        self.welt, self.hoerer, self.zuletzt = WeltNode(), rclpy.create_node('hoerer'), {}
        for thema, qos in (('sim/gegenstaende', LATCHED), ('sim/gegenstaende_lage', LATCHED), ('sim/greifer', 10)):
            self.hoerer.create_subscription(String, thema, lambda m, t=thema: self.zuletzt.__setitem__(
                t, json.loads(m.data)), qos)
        self.setzen = self.hoerer.create_publisher(String, 'sim/gegenstaende_setzen', LATCHED)
        self.verlieren = self.hoerer.create_client(Trigger, 'sim/greifer/verlieren')
        self.ausfuehrer = SingleThreadedExecutor()
        for knoten in (self.welt, self.hoerer):
            self.ausfuehrer.add_node(knoten)
        self.faden = threading.Thread(target=self.ausfuehrer.spin, daemon=True)
        self.faden.start()
        self.welt.starte_gleichtakt()

    def bis(self, bedingung, sekunden=5.0):
        ende = time.monotonic() + sekunden
        while time.monotonic() < ende:
            if bedingung(self.zuletzt):
                return True
            time.sleep(0.02)
        return False

    def close(self):
        self.welt.laeuft = False
        self.ausfuehrer.shutdown(timeout_sec=1.0)
        self.faden.join(timeout=2.0)
        self.hoerer.destroy_node()
        self.welt.destroy_node()


def test_gegenstaende_setzen_melden_und_kippen(geraet):
    b = Betrieb()
    try:
        tisch = b.welt.arm.szene.table_top_z
        b.setzen.publish(String(data=json.dumps([['dose', 'ziel', 0.45, 0.05, 0.0]])))
        assert b.bis(lambda z: len(z.get('sim/gegenstaende', [])) == 1), b.zuletzt
        art, name, x, y, dreh, unten = b.zuletzt['sim/gegenstaende'][0]
        assert (art, name) == ('dose', 'ziel') and [x, y, unten] == pytest.approx([0.45, 0.05, tisch], abs=1e-3)
        assert b.bis(lambda z: z['sim/greifer']['zustaende'] == {'ziel': 'steht'})
        assert b.zuletzt['sim/greifer']['gehalten'] is None and b.zuletzt['sim/greifer']['watchdog'] is False

        antwort = b.verlieren.call_async(Trigger.Request())
        assert b.bis(lambda z: antwort.done()) and antwort.result().success is False, 'nichts gehalten'

        b.setzen.publish(String(data=json.dumps([['vase', 'v', 0.45, 0.0, 0.0]])))
        time.sleep(0.3)
        assert [g[1] for g in b.zuletzt['sim/gegenstaende']] == ['ziel'], 'Unbekanntes wird abgelehnt, das Alte bleibt'

        arm = b.welt.arm
        with b.welt.lock:                                       # um die untere Kante gestoßen, kräftig
            _a, v = arm._adressen(arm.objects['ziel'].koerper)
            arm.data.qvel[v:v + 6] = [8 * 0.0575, 0.0, 8 * 0.0325, 0.0, 8.0, 0.0]
        assert b.bis(lambda z: z['sim/gegenstaende_lage'][0][-1] == 'gefallen'), b.zuletzt['sim/gegenstaende_lage']
        time.sleep(1.0)
        _art, _name, _x, _y, z, qx, qy, _qz, _qw, _zustand = b.zuletzt['sim/gegenstaende_lage'][0]
        neigung = math.degrees(math.acos(1 - 2 * (qx ** 2 + qy ** 2)))
        assert neigung == pytest.approx(90.0, abs=2.0) and z == pytest.approx(tisch + 0.0325, abs=2e-3), 'sie liegt'
        assert b.zuletzt['sim/greifer']['zustaende'] == {'ziel': 'gefallen'}
    finally:
        b.close()


def test_der_greifer_rechnet_im_takt_des_arms(geraet):
    """Steht die Simulation, steht auch die Spindel. Der Servo antwortet trotzdem sofort."""
    from roboterarm_greifer import anbindung
    from roboterarm_greifer import xl330 as x
    b = Betrieb()
    servo = None
    try:
        welt, g = b.welt, b.welt.arm.greifer
        s = welt.arm.greifer_cfg['servo']
        servo = anbindung.ArmServo(geraet, s['id'], s['baud'], s['watchdog_s'])
        with welt.lock:
            g.servo._write(x.OPERATING_MODE[0], x.to_bytes(x.MODE_CURRENT_POSITION, 1))
            g.servo._write(x.TORQUE_ENABLE[0], b'\x01')
            g.servo._write(x.GOAL_CURRENT[0], x.to_bytes(250, 2))
            g.servo._write(x.GOAL_POSITION[0], x.to_bytes(g.servo.present() - 4000 * g.dir, 4))
        time.sleep(0.4)
        with welt.lock:
            erster = g.s_jetzt
        time.sleep(0.4)
        welt.laeuft = False                                     # die Physik hält an
        time.sleep(0.1)
        zweiter, zeit = g.s_jetzt, welt.arm.time
        assert abs(zweiter - erster) > 0.5, 'die Spindel lief'
        beginn = time.monotonic()
        servo.read_state()
        assert time.monotonic() - beginn < 0.2, 'der Servo antwortet weiter'
        time.sleep(0.3)
        assert g.s_jetzt == zweiter and welt.arm.time == zeit
    finally:
        if servo is not None:
            servo.close()
        b.close()
