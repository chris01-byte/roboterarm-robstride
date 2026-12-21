"""T3: die Prüfungen der Attrappe aus roboterarm_sim/test/test_sim.py, mit beiden Physiken.

Die Prüfungen selbst bleiben unverändert. Die Fixture physik setzt für "mujoco" MujocoArm an die
Stelle von FakeArm. Prüfungen eines einzelnen Motors brauchen keinen Arm und laufen hier nicht.

Prüfungen, die auf den entkoppelten Gelenken der Attrappe beruhen, laufen nur mit der Attrappe.
Für MuJoCo prüft test_ruhe_und_fall.py stattdessen die Eigenschaft. Liste mit Grund: ENTKOPPELT,
auch im Bericht docs/mujoco_bericht.md.
"""
import importlib.util
from pathlib import Path

import pytest

pytest.importorskip('mujoco')

from roboterarm_mujoco.arm import MujocoArm  # noqa: E402

_PFAD = Path(__file__).resolve().parents[2] / 'roboterarm_sim' / 'test' / 'test_sim.py'
_SPEC = importlib.util.spec_from_file_location('roboterarm_sim_test_sim_beide_physiken', _PFAD)
ATTRAPPE = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(ATTRAPPE)

ENTKOPPELT = {
    'test_an_overload_makes_the_arm_give_way_instead_of_straining_the_motors':
        'liest J4 nach genau 3 s ab, mitten in einer Schwingung um die Lage, in der die Momentgrenze reicht. '
        'MuJoCo schwingt mit den gekoppelten Trägheiten mit anderer Dauer. Ersatz: '
        'test_ruhe_und_fall.py::test_t3_ueberlast_gibt_mit_momentgrenzen_nach',
}

# Alle Prüfungen der Attrappe, die einen Arm bauen, unter ihrem Namen in dieses Modul holen.
for _name, _pruefung in vars(ATTRAPPE).items():
    if _name.startswith('test_') and {'make_arm', 'FakeArm'} & set(_pruefung.__code__.co_names):
        globals()[_name] = _pruefung


def pytest_generate_tests(metafunc):
    if 'physik' in metafunc.fixturenames:
        name = metafunc.function.__name__
        metafunc.parametrize('physik', ['attrappe'] if name in ENTKOPPELT else ['attrappe', 'mujoco'], indirect=True)


@pytest.fixture(autouse=True)
def physik(request, monkeypatch):
    art = getattr(request, 'param', 'attrappe')
    if art == 'mujoco':
        monkeypatch.setattr(ATTRAPPE, 'FakeArm', MujocoArm)
    return art
