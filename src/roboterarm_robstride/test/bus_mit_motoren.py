"""Der Knoten des Wächters an einem Bus, an dem sechs Motoren nur antworten, für test_akku.py und test_stellung.py."""
import threading
import time
from types import SimpleNamespace

import pytest


def warte(bedingung, frist=12.0):
    ende = time.monotonic() + frist
    while not bedingung() and time.monotonic() < ende:
        time.sleep(0.02)
    return bedingung()


@pytest.fixture
def knoten(request):
    """Gibt (Knoten, Welt) zurück. request.param: Argumente für ROS.

    welt.alter: s, so alt war jede Meldung des Wächters laut ihrem Zeitstempel.
    welt.winkel: rad je Gelenk, wie die Motoren sie melden. welt.grenzen: ihre Momentgrenzen. welt.treiber: was der Treiber gerade als
    joint_states meldet, 100-mal in der Sekunde, None: nichts. welt.stellungen: (Zeit, von wem, rad je Gelenk), alles auf joint_states."""
    rclpy = pytest.importorskip('rclpy')
    from can_msgs.msg import Frame as CanFrame
    from rclpy.executors import SingleThreadedExecutor
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float32

    from roboterarm_robstride import joints
    from roboterarm_robstride import protocol as p
    from roboterarm_robstride import waechter_node as wn
    from roboterarm_robstride.can_topics import from_msg, to_msg
    from roboterarm_robstride.waechter import Waechter
    cfg = joints.load()
    rclpy.init(args=['--ros-args', '-p', 'heimnetz_erlaubt:=true', *getattr(request, 'param', [])])
    weg = wn.Weiterleitung(Waechter(cfg), threading.Lock())
    dienst = wn.WaechterNode(weg.w, weg.lock, weg, cfg)
    bus = rclpy.create_node('bus')
    welt = SimpleNamespace(volt=36.0, gefragt=[], andere=[], gemeldet=[], antwortet=True, verzug=0.0, fragen=[], stellungen=[], alter=[], treiber=None,
                           winkel={j.can_id: 0.0 for j in cfg.joints}, grenzen={j.can_id: j.profile.torque for j in cfg.joints})
    zurueck = bus.create_publisher(CanFrame, 'from_can_bus', 50)
    namen, unterwegs = [j.name for j in cfg.joints], []

    def rahmen(msg):
        f = from_msg(msg)
        if f.type != p.TYPE_READ_PARAM:
            welt.andere.append(f)
            return
        index, j = int.from_bytes(f.data[:2], 'little'), cfg.by_can_id(f.destination)
        welt.fragen.append((time.monotonic(), f.destination, index))
        if index == p.PARAM_VBUS:
            welt.gefragt.append((time.monotonic(), f.destination, f.area & 0xFF))
        if welt.antwortet:
            wert = {p.PARAM_VBUS: welt.volt, p.PARAM_MECH_POS: j.motor_position(welt.winkel[j.can_id]),
                    p.PARAM_LIMIT_TORQUE: welt.grenzen[j.can_id]}[index]
            antwort = to_msg(p.make_param_reply(f.destination, f.area & 0xFF, index, wert), msg.header.stamp)
            if welt.verzug:
                unterwegs.append(threading.Timer(welt.verzug, zurueck.publish, [antwort]))
                unterwegs[-1].start()
            else:
                zurueck.publish(antwort)

    def treiber():
        if welt.treiber is not None:
            melder.publish(JointState(name=namen, position=[float(q) for q in welt.treiber]))
    bus.create_subscription(CanFrame, 'to_can_bus', rahmen, 50)
    bus.create_subscription(Float32, 'arm/spannung', lambda m: welt.gemeldet.append(m.data), 10)
    hoerer = rclpy.create_node('hoerer')
    melder = hoerer.create_publisher(JointState, 'joint_states', 10)
    hoerer.create_timer(0.01, treiber)

    def stellung(msg):
        welt.stellungen.append((time.monotonic(), msg.header.frame_id or 'treiber', list(msg.position)))
        if msg.header.frame_id:
            welt.alter.append(time.time() - msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9)
    hoerer.create_subscription(JointState, 'joint_states', stellung, 50)
    faeden = []
    for n in (bus, hoerer, dienst, weg):
        ex = SingleThreadedExecutor()
        ex.add_node(n)
        faeden.append((ex, threading.Thread(target=ex.spin, daemon=True)))
        faeden[-1][1].start()
    try:
        yield dienst, welt
    finally:
        for ex, faden in faeden:
            ex.shutdown()
            faden.join(2.0)
        for antwort in unterwegs:
            antwort.cancel()
            antwort.join()
        for n in (dienst, weg, bus, hoerer):
            n.destroy_node()
        rclpy.shutdown()
