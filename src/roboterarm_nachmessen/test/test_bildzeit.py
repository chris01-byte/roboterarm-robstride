"""Beim Nachmessen und Kalibrieren zählen nur Bilder, die nach dem Halt aufgenommen wurden, nicht spät angekommene.

Braucht rclpy, aber keinen laufenden Knoten: Uhr und Zustellung der Bilder stellt der Test selbst.
"""
from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')

from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402

from roboterarm_kalibrierung import aufnahme  # noqa: E402
from roboterarm_nachmessen import ablauf  # noqa: E402

# (Ankunft, Aufnahme) in s. Der Arm steht seit 0 s, gemessen wird ab 1 s. Das zweite Bild ist noch aus der Fahrt.
BILDER = [(0.5, -0.9), (1.3, -0.2), (2.0, 1.5), (2.5, 2.0), (3.0, 2.5), (3.5, 3.0)]
GUT = [3, 4, 5]                                                    # die drei ersten nach dem Halt, ab 1 gezählt


class Knoten:
    def __init__(self, start=0.0):
        self.t, self.offen = start, list(enumerate(BILDER, 1))

    def create_subscription(self, typ, _name, callback, _qos):
        if typ is Image:
            self.callback = callback

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(self.t * 1e9)))

    def spin_once(self, _node, timeout_sec=None):
        self.t += 0.1
        while self.offen and self.offen[0][1][0] <= self.t:
            nummer, (_, taken) = self.offen.pop(0)
            image = Image(height=1, width=1, step=2, encoding='16UC1', data=int(nummer).to_bytes(2, 'little'))
            image.header.stamp = Time(nanoseconds=int((taken + 10.0) * 1e9)).to_msg()      # 10 s: nie negativ
            self.callback(image)


@pytest.fixture
def knoten(monkeypatch):
    node = Knoten(start=10.0)
    node.offen = [(n, (arrival + 10.0, taken)) for n, (arrival, taken) in node.offen]
    monkeypatch.setattr(rclpy, 'spin_once', node.spin_once)
    return node


def test_nachmessen_nimmt_nur_bilder_nach_dem_halt(knoten, monkeypatch):
    used, seen_from, pose = [], [], np.eye(4)
    pose[2, 3] = 0.5

    def measure(points, *_, view):
        used.append(round(1000 * points[0, 0]))
        seen_from.append(view)
        return ablauf.messen.Measurement(True, '', points[0], 0.1, 0.06, 0.06, table_z=points[0, 0])
    monkeypatch.setattr(ablauf.messen, 'measure', measure)
    world = SimpleNamespace(cfg={}, trim=lambda bild, lage: bild, gripper_filter=lambda link: None, scene=SimpleNamespace(table_top_z=0.0, obstacles=[]),
                            arm=SimpleNamespace(camera=lambda q: pose, link6=lambda q: None),
                            camera=SimpleNamespace(points=lambda depth: np.full((1, 3), depth[0, 0])))
    result = ablauf.Looker(knoten, SimpleNamespace(check_abbruch=lambda: None), world).measure((0.4, 0.0), 'dose')
    assert used == GUT
    assert result.ok and result.table_z == pytest.approx(0.004)
    assert all(camera is world.camera and np.array_equal(where, pose) for camera, where in seen_from)      # Seiten zählen nur, wenn er weiß, von wo er sah


def test_kalibrierung_nimmt_nur_bilder_nach_dem_halt(knoten, monkeypatch):
    used = []

    def detect(gray):
        used.append(int(gray))
        return np.arange(8), np.full((8, 2), float(gray))
    monkeypatch.setattr(aufnahme.bild, 'BoardImages', lambda board: SimpleNamespace(detect=detect))
    monkeypatch.setattr(aufnahme, 'gray_of', lambda msg: int.from_bytes(bytes(msg.data), 'little'))
    recorder = aufnahme.Recorder(knoten, None, SimpleNamespace(board=None))
    recorder.joint_state = (0.0, np.zeros(6))
    monkeypatch.setattr(recorder, 'spin', lambda seconds: [knoten.spin_once(None) for _ in range(round(seconds / 0.1))])
    view, text = recorder.capture(settle=1.0, count=3)
    assert used == GUT, text
    assert view is not None
