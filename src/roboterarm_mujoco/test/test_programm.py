"""Programm attrappe_mujoco und Haken in fake_bus_node.py.

Die erste Prüfung braucht weder MuJoCo noch ROS und läuft deshalb auch auf dem Jetson.
"""
import inspect
import sys

import pytest

from roboterarm_mujoco import attrappe_mujoco


def test_ohne_mujoco_kein_stiller_rueckfall(monkeypatch):
    """Fehlt MuJoCo, bricht das Programm mit Meldung ab und startet keinen Knoten, auch nicht die Attrappe."""
    monkeypatch.setitem(sys.modules, 'mujoco', None)                        # import mujoco schlägt fehl
    monkeypatch.setitem(sys.modules, 'roboterarm_mujoco.bus_node', None)    # käme es so weit, schlüge das fehl
    with pytest.raises(SystemExit) as ende:
        attrappe_mujoco.main()
    meldung = str(ende.value.code)
    assert 'physik:=mujoco' in meldung and 'nicht als Ersatz' in meldung


def test_haken_laesst_die_attrappe_wie_sie_ist():
    pytest.importorskip('rclpy')
    from roboterarm_sim import fake_bus_node
    from roboterarm_sim.arm import FakeArm
    assert fake_bus_node.FakeBusNode.ARM is FakeArm
    assert inspect.signature(fake_bus_node.main).parameters['node_class'].default is fake_bus_node.FakeBusNode


def test_mujoco_knoten_nimmt_den_mujoco_arm():
    pytest.importorskip('rclpy')
    pytest.importorskip('mujoco')
    from roboterarm_sim.fake_bus_node import FakeBusNode
    from roboterarm_mujoco.arm import MujocoArm
    from roboterarm_mujoco.bus_node import MujocoBusNode
    assert issubclass(MujocoBusNode, FakeBusNode) and MujocoBusNode.ARM is MujocoArm
