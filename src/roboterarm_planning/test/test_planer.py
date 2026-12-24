"""Zugang zu MoveIt, ohne laufendes MoveIt: Was steht in der Anfrage? Braucht die ROS-Nachrichten."""
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('moveit_msgs')

from moveit_msgs.msg import CollisionObject, MoveItErrorCodes  # noqa: E402

from roboterarm_planning import planer, szene  # noqa: E402

TISCH = szene.Box('tisch', (0.5, 0.0, -0.4), (0.5, 1.2, 0.04))


@pytest.fixture
def ohne_moveit(monkeypatch):
    """Planer, der jede Anfrage ablehnt. anfragen: was MoveIt bekommen hätte, szenen: Änderungen der Szene selbst."""
    p = object.__new__(planer.Planer)
    p.node, p.limits, p.anfragen, p.szenen = None, (np.full(6, -3.0), np.full(6, 3.0)), [], []
    p.action = SimpleNamespace(send_goal_async=lambda goal: p.anfragen.append(goal) or SimpleNamespace(
        accepted=True, get_result_async=lambda: SimpleNamespace(result=SimpleNamespace(
            error_code=SimpleNamespace(val=MoveItErrorCodes.FAILURE), planned_trajectory=None, planning_time=0.0))))
    monkeypatch.setattr(p, '_spin', lambda future, timeout: future)
    monkeypatch.setattr(p, 'apply_scene', p.szenen.append)
    return p


def test_zusaetzliche_koerper_gelten_nur_fuer_diese_planung(ohne_moveit):
    result, _ = ohne_moveit.joints([0.1] * 6, start=[0.0] * 6, extra=[szene.grown(TISCH, 0.01)])
    assert not result.ok
    assert [g.request.pipeline_id for g in ohne_moveit.anfragen] == [planer.PILZ] + [planer.OMPL] * planer.OMPL_ATTEMPTS
    for goal in ohne_moveit.anfragen:
        diff = goal.planning_options.planning_scene_diff
        assert diff.is_diff and diff.robot_state.is_diff and goal.planning_options.plan_only
        (luft,) = diff.world.collision_objects
        assert luft.id == 'luft_tisch' and luft.operation == CollisionObject.ADD
        assert list(luft.primitives[0].dimensions) == pytest.approx([0.52, 1.22, 0.06])
    assert ohne_moveit.szenen == [], 'die Szene selbst ändert sich nicht'


def test_ohne_zusaetzliche_koerper_bleibt_die_anfrage_wie_sie_war(ohne_moveit):
    ohne_moveit.joints([0.1] * 6, start=[0.0] * 6)
    assert all(not g.planning_options.planning_scene_diff.world.collision_objects for g in ohne_moveit.anfragen)


def test_ohne_pilz_sucht_gleich_ompl(ohne_moveit):
    result, erste = ohne_moveit.joints([0.1] * 6, start=[0.0] * 6, pilz=False)
    assert not result.ok and erste is None
    assert [g.request.pipeline_id for g in ohne_moveit.anfragen] == [planer.OMPL] * planer.OMPL_ATTEMPTS


def test_eine_abgelehnte_gerade_wird_mit_halbem_tempo_noch_einmal_geplant(ohne_moveit):
    """Pilz lehnt knapp 1 % der Geraden ab, weil ein Gelenk seine Grenze um etwa 1 % überschreitet."""
    ohne_moveit.pose((0.4, 0.0, -0.3), (0.0, 0.0, 0.0, 1.0), start=[0.0] * 6, linear=True)
    tempo = [g.request.max_velocity_scaling_factor for g in ohne_moveit.anfragen]
    assert tempo == pytest.approx([planer.LINEAR_SCALING, planer.LINEAR_SCALING / 2])
    assert {g.request.planner_id for g in ohne_moveit.anfragen} == {'LIN'}
    assert all(g.planning_options.plan_only for g in ohne_moveit.anfragen)


@pytest.mark.parametrize('wie', [dict(linear=False), dict(linear=True, execute=True)])
def test_bogen_und_sofort_gefahrene_geraden_bekommen_keinen_zweiten_versuch(ohne_moveit, wie):
    ohne_moveit.pose((0.4, 0.0, -0.3), (0.0, 0.0, 0.0, 1.0), start=[0.0] * 6, **wie)
    assert len(ohne_moveit.anfragen) == 1
