"""Zugang zu MoveIt, ohne laufendes MoveIt: Was steht in der Anfrage? Braucht die ROS-Nachrichten."""
import json
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('moveit_msgs')

from action_msgs.msg import GoalStatus  # noqa: E402
from moveit_msgs.msg import CollisionObject, MoveItErrorCodes, PlanningScene  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

from roboterarm_planning import griff, griffablauf, karte, planer, szene  # noqa: E402

TISCH = szene.Box('tisch', (0.5, 0.0, -0.4), (0.5, 1.2, 0.04))


@pytest.fixture
def ohne_moveit(monkeypatch):
    """Planer, der jede Anfrage ablehnt. anfragen: was MoveIt bekommen hätte, szenen: Änderungen der Szene selbst."""
    p = object.__new__(planer.Planer)
    p.node, p.limits, p.anfragen, p.szenen = None, (np.full(6, -3.0), np.full(6, 3.0)), [], []
    p._reported, p.free, p.gesagt = None, False, []             # gesagt: was der Wächter über den Weg hört
    p._way = SimpleNamespace(publish=lambda m: p.gesagt.append(json.loads(m.data)))
    p._now = lambda: 0.0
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


def test_bleibt_moveit_die_antwort_schuldig_fragt_er_noch_einmal(ohne_moveit):
    ja, nein, antworten, gefragt = SimpleNamespace(success=True), SimpleNamespace(success=False), [], []
    ohne_moveit.apply = SimpleNamespace(call_async=lambda request: gefragt.append(request) or antworten.pop(0))

    def anwenden(*was):
        antworten[:], gefragt[:] = was, []
        planer.Planer.apply_scene(ohne_moveit, PlanningScene())
    anwenden(None, ja)
    assert len(gefragt) == 2 and gefragt[0].scene.is_diff
    anwenden(ja)
    assert len(gefragt) == 1
    for was in ((None, None), (nein,)):
        with pytest.raises(RuntimeError, match='nicht übernommen'):
            anwenden(*was)
        assert len(gefragt) == len(was)


# ---- drive_back: den Weg zurück, den der Arm gerade fuhr ----------------------------------------------------------------

def bahn(*winkel, dauer=1.0):
    from builtin_interfaces.msg import Duration
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    punkte = [JointTrajectoryPoint(positions=[w] * 6, velocities=[0.1 * k] * 6, accelerations=[0.2 * k] * 6,
                                   time_from_start=Duration(sec=int(k * dauer), nanosec=int(k * dauer % 1 * 1e9)))
              for k, w in enumerate(winkel)]
    return planer.Result(MoveItErrorCodes.SUCCESS, SimpleNamespace(
        joint_trajectory=JointTrajectory(joint_names=planer.JOINTS, points=punkte)))


@pytest.fixture
def am_regler(ohne_moveit):
    """Der Bahnregler zeigt auf soll und nimmt jeden Auftrag an."""
    from action_msgs.msg import GoalStatus
    p = ohne_moveit
    p.soll, p.auftraege, p.ausgang, p._trimmed = [0.3] * 6, [], GoalStatus.STATUS_SUCCEEDED, None
    p.reference = lambda: p.soll
    p.controller = SimpleNamespace(wait_for_server=lambda timeout_sec: True, send_goal_async=lambda goal: p.auftraege.append(
        goal) or SimpleNamespace(accepted=True, get_result_async=lambda: SimpleNamespace(status=p.ausgang)))
    return p


def test_zurueck_ist_derselbe_weg_punkt_fuer_punkt(am_regler):
    assert am_regler.drive_back(bahn(0.0, 0.1, 0.3, dauer=0.75))
    (auftrag,) = am_regler.auftraege
    punkte = auftrag.trajectory.points
    assert [p.positions[0] for p in punkte] == [0.3, 0.1, 0.0]
    assert [round(p.velocities[0], 6) for p in punkte] == [0.0, -0.1, 0.0], 'an beiden Enden steht er still'
    assert [round(p.accelerations[0], 6) for p in punkte] == [0.4, 0.2, 0.0]
    assert [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in punkte] == pytest.approx([0.0, 0.75, 1.5])
    assert am_regler.anfragen == [], 'MoveIt wird nicht gefragt'


def test_auch_wenn_die_bahn_schon_in_bewegung_beginnt_endet_der_rueckweg_im_stand(am_regler):
    """MoveIt begann eine Bahn mit 0,0008 rad/s. Umgekehrt wies der Bahnregler sie ab, und die Schachtel blieb in der Luft."""
    hin = bahn(0.0, 0.3)
    hin.trajectory.joint_trajectory.points[0].velocities = [0.0008] * 6
    assert am_regler.drive_back(hin)
    assert not any(am_regler.auftraege[0].trajectory.points[-1].velocities)


@pytest.mark.parametrize('soll', [None, [0.3] * 5 + [0.32]], ids=['Regler schweigt', 'Regler steht woanders'])
def test_steht_der_regler_nicht_am_ende_der_bahn_bewegt_sich_nichts(am_regler, soll):
    am_regler.soll = soll
    assert not am_regler.drive_back(bahn(0.0, 0.3)) and am_regler.auftraege == []


def test_ein_abbruch_auf_dem_rueckweg_wird_gemeldet(am_regler):
    am_regler.ausgang = 6
    assert not am_regler.drive_back(bahn(0.0, 0.3))


# ---- trim: Der Arm hängt mit Last unter seinem Sollwert ------------------------------------------------------------------

@pytest.fixture
def haengt(am_regler):
    """Der Regler zeigt auf 0,3, der Arm hängt 0,02 rad darunter."""
    am_regler.executor = am_regler.controller
    am_regler.q, am_regler.ist = [0.3] * 6, [0.28] * 6
    return am_regler


def test_nachgestellt_steht_der_arm_selbst_dort_wo_er_soll(haengt):
    assert haengt.trim(haengt.q, haengt.ist) == ''
    (auftrag,) = haengt.auftraege
    von, bis = auftrag.trajectory.points
    assert list(auftrag.trajectory.joint_names) == planer.JOINTS
    assert list(von.positions) == pytest.approx([0.3] * 6) and list(bis.positions) == pytest.approx([0.32] * 6)
    assert not any(von.velocities) and not any(bis.velocities)
    assert bis.time_from_start.sec + bis.time_from_start.nanosec * 1e-9 >= planer.PEAK * 0.02 / planer.TRIM_SPEED - 1e-6
    assert haengt.anfragen == [], 'MoveIt hielte den Sollwert für den Arm'
    haengt.soll = [0.32] * 6
    assert haengt.start([0.299] * 6) == [0.3] * 6, 'die nächste Bahn beginnt, wo der Arm steht'
    haengt.soll = [0.5] * 6
    assert haengt.start([0.49] * 6) == [0.5] * 6, 'nach der nächsten Fahrt gilt wieder der Sollwert'


def test_ein_zweites_mal_rueckt_er_nur_den_rest_nach(haengt):
    assert haengt.trim(haengt.q, haengt.ist) == ''
    haengt.soll = [0.32] * 6
    assert haengt.trim(haengt.q, [0.295] * 6) == ''
    assert list(haengt.auftraege[1].trajectory.points[-1].positions) == pytest.approx([0.325] * 6)


def test_nachgestellt_wird_nie_ueber_eine_gelenkgrenze(haengt):
    haengt.soll = haengt.q = [2.99] * 6
    assert haengt.trim(haengt.q, [2.96] * 6) == ''
    assert list(haengt.auftraege[0].trajectory.points[-1].positions) == [3.0] * 6


@pytest.mark.parametrize('soll, ist', [(None, [0.28] * 6), ([0.3] * 6, [0.28] * 5 + [0.23]), ([0.3] * 6, [0.28] * 5 + [np.nan]),
                                       ([0.3] * 5 + [0.4], [0.28] * 6)],
                         ids=['Regler schweigt', 'hängt zu weit', 'ohne Strom', 'Regler steht woanders'])
def test_was_kein_durchhang_ist_wird_nicht_nachgestellt(haengt, soll, ist):
    haengt.soll = soll
    assert haengt.trim(haengt.q, ist) and haengt.auftraege == [] and haengt._trimmed is None


def test_lehnt_der_regler_ab_beginnt_die_naechste_bahn_weiter_am_sollwert(haengt):
    haengt.ausgang = 6
    assert haengt.trim(haengt.q, haengt.ist) and haengt._trimmed is None


def dicht(dauer, n=200):
    """Eine Bahn von 0,3 nach 0,8, ruckfrei, mit vielen Punkten."""
    from rclpy.duration import Duration
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    out = JointTrajectory(joint_names=planer.JOINTS)
    for x in np.linspace(0, 1, n):
        s = [x ** 3 * (10 - 15 * x + 6 * x ** 2), 30 * x ** 2 * (1 - x) ** 2, 60 * x * (1 - 3 * x + 2 * x ** 2)]
        out.points.append(JointTrajectoryPoint(positions=[0.3 + 0.5 * s[0]] * 6, velocities=[0.5 * s[1] / dauer] * 6,
                                               accelerations=[0.5 * s[2] / dauer ** 2] * 6,
                                               time_from_start=Duration(seconds=x * dauer).to_msg()))
    return out


@pytest.mark.parametrize('dauer, wird', [(2.0, 2.0), (0.2, planer.PEAK * 0.04 / planer.TRIM_SPEED)], ids=['lang', 'zu kurz'])
def test_die_bahn_beginnt_am_sollwert_und_endet_wie_geplant(dauer, wird):
    voraus = np.array([0.02, -0.01, 0.04, 0.0, 0.01, 0.02])
    vorher = dicht(dauer)
    neu = planer.lead_in(vorher, voraus, (np.full(6, -3.0), np.full(6, 3.0)))
    p, v, a = (np.array([list(getattr(x, n)) for x in neu.points]) for n in ('positions', 'velocities', 'accelerations'))
    t = np.array([planer._seconds(x) for x in neu.points])
    assert p[0] == pytest.approx(0.3 + voraus) and p[-1] == pytest.approx([0.8] * 6) and t[-1] == pytest.approx(wird)
    assert np.abs(v[[0, -1]]).max() < 1e-9
    assert np.gradient(p, t, axis=0)[1:-1] == pytest.approx(v[1:-1], abs=0.01 * np.abs(v).max())     # die Zahlen passen zusammen
    assert np.gradient(v, t, axis=0)[1:-1] == pytest.approx(a[1:-1], abs=0.03 * np.abs(a).max())
    assert list(vorher.points[0].positions) == [0.3] * 6, 'die geplante Bahn selbst bleibt, wie sie ist'
    knapp = planer.lead_in(vorher, voraus, (np.full(6, -3.0), np.full(6, 0.31)))
    assert max(max(x.positions) for x in knapp.points) <= 0.31


def test_auf_der_geraden_bleibt_der_vorhalt_bis_zum_ende(haengt, monkeypatch):
    """Sonst hinge der Arm am Gegenstand 5 mm tiefer, fasste ihn dort an, und beim Heben ragte er 5 mm zu hoch."""
    fertig = SimpleNamespace(result=SimpleNamespace(error_code=SimpleNamespace(val=MoveItErrorCodes.SUCCESS)))
    haengt.executor = SimpleNamespace(wait_for_server=lambda timeout_sec: True, send_goal_async=lambda goal: haengt.auftraege.append(
        goal) or SimpleNamespace(accepted=True, get_result_async=lambda: fertig))
    monkeypatch.setattr(planer.ExecuteTrajectory, 'Goal', lambda trajectory: trajectory)
    gerade = bahn(0.3, 0.35, 0.4)
    gerade.planner = planer.LINE
    haengt.trim([0.3] * 6, haengt.ist)
    haengt.soll = [0.32] * 6
    haengt.execute(gerade)
    punkte = haengt.auftraege[-1].joint_trajectory.points
    assert [p.positions[0] for p in punkte] == pytest.approx([0.32, 0.37, 0.42])
    assert [list(p.velocities) for p in punkte] == [list(p.velocities) for p in gerade.trajectory.joint_trajectory.points]
    haengt.soll = [0.42] * 6
    assert haengt.start([0.4] * 6) == pytest.approx([0.4] * 6), 'die nächste Bahn beginnt am geplanten Ende'
    assert haengt.drive_back(gerade)                                    # und genauso zurück
    assert [p.positions[0] for p in haengt.auftraege[-1].trajectory.points] == pytest.approx([0.42, 0.37, 0.32])


# ---- announce: Der Wächter hört vor jeder Fahrt, wo Luft ist (contracts/frei.md) ---------------------------------------

@pytest.fixture
def faehrt(haengt, monkeypatch):
    """haengt, der auch geplante Bahnen fährt."""
    fertig = SimpleNamespace(result=SimpleNamespace(error_code=SimpleNamespace(val=MoveItErrorCodes.SUCCESS)))
    haengt.executor = SimpleNamespace(wait_for_server=lambda timeout_sec: True, send_goal_async=lambda goal: haengt.auftraege.append(
        goal) or SimpleNamespace(accepted=True, get_result_async=lambda: fertig))
    monkeypatch.setattr(planer.ExecuteTrajectory, 'Goal', lambda trajectory: trajectory)
    return haengt


def test_vor_jeder_fahrt_hoert_der_waechter_wo_luft_ist(faehrt):
    leer = {'weg': [], 'frei_ab': 0}
    faehrt.execute(bahn(0.3, 0.5, 0.8))
    assert faehrt.gesagt == [leer] and not faehrt.free, 'ohne Angabe arbeitet der Arm'
    faehrt.execute(bahn(0.3, 0.5, 0.8), free_from=1)
    assert faehrt.gesagt[-1] == {'weg': [[0.3] * 6, [0.5] * 6, [0.8] * 6], 'frei_ab': 1} and faehrt.free
    faehrt.soll = [0.32] * 6
    faehrt.execute(bahn(0.3, 0.5, 0.8), free_from=0)
    assert faehrt.gesagt[-1]['weg'][0] == pytest.approx([0.32] * 6), 'angesagt werden die Sollwerte, nicht wo der Arm hängt'
    faehrt.soll = [0.8] * 6
    faehrt.drive_back(bahn(0.3, 0.8), free_from=0)
    assert [q[0] for q in faehrt.gesagt[-1]['weg']] == [0.8, 0.3] and faehrt.free
    faehrt.drive_back(bahn(0.3, 0.8))
    assert faehrt.gesagt[-1] == leer and not faehrt.free


def test_nachgestellt_bleibt_er_was_er_war(haengt):
    assert haengt.trim(haengt.q, haengt.ist) == '' and haengt.gesagt == [{'weg': [], 'frei_ab': 0}]
    haengt.free = True
    assert haengt.trim(haengt.q, haengt.ist) == ''
    assert [q[0] for q in haengt.gesagt[-1]['weg']] == pytest.approx([0.3, 0.32]) and haengt.free


@pytest.mark.parametrize('hoert', [True, False])
def test_solange_der_waechter_noch_frei_meldet_beginnt_keine_arbeit(faehrt, monkeypatch, hoert):
    """Fiele der Rechner genau dann aus, ließe die Platine einem drückenden Arm den Strom."""
    import rclpy
    zeit = [0.0]
    monkeypatch.setattr(planer, 'time', SimpleNamespace(time=lambda: zeit[0]))

    def spin_once(node, timeout_sec):
        zeit[0] += timeout_sec
        if hoert and zeit[0] > 0.1:
            faehrt._reported = False
    monkeypatch.setattr(rclpy, 'spin_once', spin_once)
    faehrt._reported = True
    assert faehrt.execute(bahn(0.3, 0.5), free_from=0) == MoveItErrorCodes.SUCCESS and zeit == [0.0], 'frei bleibt frei, da wartet er nicht'
    assert (faehrt.execute(bahn(0.3, 0.5)) == MoveItErrorCodes.SUCCESS) == hoert and len(faehrt.auftraege) == 1 + hoert
    assert faehrt.drive_back(bahn(0.0, 0.3)) == hoert and len(faehrt.auftraege) == 1 + 2 * hoert
    assert faehrt.pose((0.4, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), execute=True).ok is False and len(faehrt.anfragen) == hoert


@pytest.mark.parametrize('luft, hin, zurueck', [(None, None, None), ([True] * 4, 0, 0), ([True, True, True, False], None, 1),
                                                ([False, True, True, True], 1, None), ([True, False, True, True], 2, 3), ([True] * 3, None, None)])
def test_frei_ist_der_letzte_teil_des_wegs_in_beide_richtungen(luft, hin, zurueck):
    """luft: je Punkt, ob von ihm bis zum nächsten überall Luft ist."""
    weg = bahn(0.0, 0.1, 0.2, 0.3)
    weg.clear = luft
    assert (weg.free_from(), weg.free_from(back=True)) == (hin, zurueck)


def test_wer_schon_da_ist_rueckt_sanft_ein(haengt):
    neu = planer.lead_in(bahn(0.3).trajectory.joint_trajectory, [0.02] * 6, haengt.limits)
    assert [list(p.positions) for p in neu.points] == [pytest.approx([0.32] * 6), [0.3] * 6]
    assert planer._seconds(neu.points[-1]) >= 0.37


def test_gefahren_wird_vom_sollwert_aus_in_die_geplante_bahn(haengt, monkeypatch):
    fertig = SimpleNamespace(result=SimpleNamespace(error_code=SimpleNamespace(val=MoveItErrorCodes.SUCCESS)))
    haengt.executor = SimpleNamespace(wait_for_server=lambda timeout_sec: True, send_goal_async=lambda goal: haengt.auftraege.append(
        goal) or SimpleNamespace(accepted=True, get_result_async=lambda: fertig))
    monkeypatch.setattr(planer.ExecuteTrajectory, 'Goal', lambda trajectory: trajectory)
    geplant = bahn(0.3, 0.5, 0.8)
    assert haengt.execute(geplant) == MoveItErrorCodes.SUCCESS
    assert haengt.auftraege[-1] is geplant.trajectory, 'ohne Vorhalt genau die geplante Bahn'
    haengt.soll = [0.32] * 6
    haengt.execute(geplant)
    punkte = haengt.auftraege[-1].joint_trajectory.points
    assert list(punkte[0].positions) == pytest.approx([0.32] * 6) and list(punkte[-1].positions) == pytest.approx([0.8] * 6)
    for soll in (None, [0.5] * 6):                                      # nichts bekannt oder viel zu weit weg: nichts verbiegen
        haengt.soll = soll
        haengt.execute(geplant)
        assert haengt.auftraege[-1] is geplant.trajectory


def test_nachgestellt_geht_es_denselben_weg_zurueck(haengt):
    assert haengt.trim([0.3] * 6, haengt.ist) == ''
    haengt.soll = [0.32] * 6
    assert haengt.drive_back(bahn(0.0, 0.1, 0.3))
    punkte = haengt.auftraege[-1].trajectory.points
    assert [p.positions[0] for p in punkte] == pytest.approx([0.32, 0.11, 0.0])         # auf halbem Weg halb so weit voraus
    haengt.soll = [0.32] * 5 + [0.35]                                   # inzwischen steht er woanders
    assert not haengt.drive_back(bahn(0.0, 0.3)) and len(haengt.auftraege) == 2


def test_nach_langem_rechnen_zaehlt_der_neueste_sollwert(ohne_moveit, monkeypatch):
    """Sonst begänne die nächste Bahn an den gemessenen Winkeln, und der Arm sackte ein Stück ab."""
    import rclpy
    uhr = [100.0]
    p = ohne_moveit
    p._now, p._reference = lambda: uhr[0], None
    assert p.reference() is None, 'ohne Regler wird nicht gewartet'
    p._reference = (98.0, [0.1] * 6)
    monkeypatch.setattr(rclpy, 'spin_once', lambda node, timeout_sec: setattr(p, '_reference', (uhr[0], [0.2] * 6)))
    assert p.reference() == [0.2] * 6
    p._reference, zeit = (98.0, [0.1] * 6), [0.0]
    monkeypatch.setattr(rclpy, 'spin_once', lambda node, timeout_sec: None)
    monkeypatch.setattr(planer, 'time', SimpleNamespace(time=lambda: zeit.__setitem__(0, zeit[0] + 0.3) or zeit[0]))
    assert p.reference() is None, 'schweigt er, gilt sein alter Wert nicht mehr'


def test_ein_gedrehter_quader_kommt_gedreht_bei_moveit_an():
    """Die gemessene Fläche steht selten genau gerade vor dem Arm."""
    lage = planer.collision_object(szene.Box('tisch', (0.7, 0.1, -0.5), (0.8, 2.4, 0.9), 0.1)).primitive_poses[0]
    assert (lage.orientation.z, lage.orientation.w) == pytest.approx((np.sin(0.05), np.cos(0.05)))
    assert (lage.position.x, lage.position.y, lage.position.z) == (0.7, 0.1, -0.5)
    gerade = planer.collision_object(TISCH).primitive_poses[0].orientation
    assert (gerade.x, gerade.y, gerade.z, gerade.w) == (0.0, 0.0, 0.0, 1.0)


def test_die_karte_ist_fuer_moveit_ein_koerper_aus_vielen_quadern():
    k = karte.Karte(szene.load())
    k.zustand[:, :60] = karte.FREI
    k.zustand[10:14, 20:24, 0:15] = karte.BELEGT
    k._quader = None
    obj = planer.collision_object(k)
    assert obj.id == 'karte' and len(obj.primitives) == len(obj.primitive_poses) == len(k.quader()) > 5
    genommen = sum(np.prod(p.dimensions) for p in obj.primitives[:-4])
    assert genommen == pytest.approx(k.gesperrt().sum() * karte.ZELLE ** 3)


@pytest.mark.parametrize('oben_frei', [True, False])
def test_auch_das_hochhalten_nach_dem_wiegen_ist_vorher_geplant(oben_frei):
    """Sonst stünde der Arm nach dem Wiegen mit dem Gegenstand da und fände den Weg nach oben nicht."""
    g = griff.candidates((0.4, 0.0), -0.2, 0.03)[0]
    from dataclasses import replace
    g, geplant = replace(g, hold=(*g.position[:2], g.position[2] + 0.08)), []

    def pose(ort, drehung, start=None, linear=False):
        geplant.append(tuple(ort))
        return SimpleNamespace(ok=oben_frei or tuple(ort) != g.hold, end=[len(geplant)] * 6)
    p = SimpleNamespace(ik_solution=lambda *a, **k: [0.0] * 6, limits=(np.full(6, -3.0), np.full(6, 3.0)), pose=pose,
                        joints=lambda q, start=None: (SimpleNamespace(ok=True, end=list(q)), None),
                        allow=lambda *a: None, attach=lambda *a, **k: None, detach=lambda *a: None)
    out = griffablauf.plan_grasp(p, 'ziel', (0.4, 0.0), -0.2, [0.0] * 6, grasps=[(g, [0.0] * 6)])
    assert geplant == [g.position, g.lift, g.hold] and out.ok is oben_frei
    if oben_frei:
        assert [name for name, _ in out.steps] == ['Vorgriff', 'Anfahrt', 'Anheben', 'Halten'] and out.end == [3] * 6
    else:
        assert out.reason == 'Anheben nicht möglich'


def test_ein_griff_mit_bekannten_winkeln_wird_nur_von_dort_aus_versucht():
    """Zu jeder anderen Lösung desselben Griffs gehört ein anderer Weg, und den hat die Kamera nicht gesehen."""
    gefragt = []
    p = SimpleNamespace(ik_solution=lambda pos, quat, seed=None, avoid_collisions=True: gefragt.append((pos, tuple(seed))))
    a, b = griff.candidates((0.4, 0.0), -0.2)[:2]
    out = griffablauf.plan_grasp(p, 'ziel', (0.4, 0.0), -0.2, [0.0] * 6, grasps=[(a, np.arange(6.0)), b])
    assert not out.ok
    assert gefragt[0] == (a.position, tuple(np.arange(6.0)))
    assert [g[0] for g in gefragt[1:]] == [b.position] * len(griffablauf.SEEDS)


# ---- Abbrechen: Der Arm bremst auf seinem Weg, statt stehenzubleiben, wo er gerade hängt ---------------------------------------

@pytest.fixture
def unterwegs(ohne_moveit, monkeypatch):
    """Der Arm fährt eine lange Bahn. Die Uhr läuft mit jedem Drehen des Knotens 20 ms weiter, der Sollwert folgt der Bahn."""
    p, uhr = ohne_moveit, SimpleNamespace(jetzt=100.0, abbruch_bei=101.3)
    monkeypatch.undo()                                          # hier zählt das echte _spin
    monkeypatch.setattr(p, 'apply_scene', p.szenen.append)
    zeiten = np.linspace(0.0, 4.0, 41)
    weg = 0.35 * zeiten + 0.1 * np.sin(3 * zeiten)
    p.bahn = JointTrajectory(joint_names=planer.JOINTS, points=[JointTrajectoryPoint(
        positions=[w] * 5 + [-w], velocities=[v] * 5 + [-v], time_from_start=Duration(seconds=float(s)).to_msg())
        for s, w, v in zip(zeiten, weg, 0.35 + 0.3 * np.cos(3 * zeiten))])
    p.uhr, p._reference, p._trimmed, p.auftraege = uhr, None, None, []
    p._now = lambda: uhr.jetzt

    class Laeuft:
        """Ein Auftrag am Regler: fertig, wenn seine Bahn zu Ende ist."""
        def __init__(self, bahn):
            self.bis = uhr.jetzt + planer._seconds(bahn.points[-1])

        def done(self):
            return uhr.jetzt >= self.bis

        def result(self):
            return SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED)

    def annehmen(goal):
        p.auftraege.append(goal.trajectory)
        fertig = SimpleNamespace(accepted=True, get_result_async=lambda: Laeuft(goal.trajectory))
        return SimpleNamespace(done=lambda: True, result=lambda: fertig)
    p.controller = SimpleNamespace(wait_for_server=lambda timeout_sec: True, send_goal_async=annehmen)

    def drehen(node, timeout_sec):
        uhr.jetzt += 0.02
        if p.auftraege and len(p.auftraege) == 1:               # der Regler meldet, wohin er zeigt
            p._reference = uhr.jetzt, list(planer._along(p.bahn, uhr.jetzt - 100.0)[0][0])
    monkeypatch.setattr('rclpy.spin_once', drehen)
    p.abbruch = lambda: uhr.jetzt >= uhr.abbruch_bei
    return p


def test_wer_abbricht_haelt_den_arm_auf_seinem_weg_an(unterwegs):
    p = unterwegs
    with pytest.raises(planer.Abgebrochen):
        p._follow(p.bahn, 60.0)
    (_, bremsen), dauer = p.auftraege, planer._seconds(p.auftraege[1].points[-1])
    assert dauer == pytest.approx(planer.BRAKE)
    # Er beginnt dort, wo der Regler gerade ist, und so schnell, wie der Weg dort war. Am Ende steht er.
    wo = 1.3 + planer.LATENCY
    q, v = planer._along(p.bahn, [wo])
    np.testing.assert_allclose(bremsen.points[0].positions, q[0], atol=0.012)
    np.testing.assert_allclose(bremsen.points[0].velocities, v[0], atol=0.03)
    assert not any(bremsen.points[-1].velocities)
    ganzer = planer._along(p.bahn, np.linspace(0, 4, 4001))[0]
    for punkt in bremsen.points:                                # und bleibt genau auf dem geprüften Weg
        assert np.abs(ganzer - punkt.positions).max(axis=1).min() < 1e-3
    assert p.abbruch() and p._driving is None, 'der Abbruch gilt weiter, bis der Auftrag beendet ist'


@pytest.mark.parametrize('bei, wohin', ((100.0, 0.0), (103.97, 1.0)), ids=['bevor er losfährt', 'kurz vor dem Ziel'])
def test_auch_am_anfang_und_am_ende_bleibt_er_auf_dem_weg(unterwegs, bei, wohin):
    p = unterwegs
    p.uhr.abbruch_bei = bei
    if bei == 100.0:
        p._reference = 100.0, list(p.bahn.points[0].positions)
    with pytest.raises(planer.Abgebrochen):
        p._follow(p.bahn, 60.0)
    if bei == 100.0 and len(p.auftraege) == 1:                  # da war noch nichts unterwegs
        return
    ziel = p.bahn.points[-1].positions if wohin else p.auftraege[1].points[-1].positions
    np.testing.assert_allclose(p.auftraege[1].points[-1].positions, ziel, atol=0.02)
    assert not any(p.auftraege[1].points[-1].velocities)


def test_wer_beim_rechnen_abbricht_bewegt_nichts(unterwegs):
    p = unterwegs
    p.uhr.abbruch_bei = 100.1
    p.action = SimpleNamespace(send_goal_async=lambda goal: SimpleNamespace(done=lambda: False))
    with pytest.raises(planer.Abgebrochen):
        p.joints([0.1] * 6, start=[0.0] * 6)
    assert p.auftraege == [] and p.szenen == []


def test_ohne_abbruch_faehrt_er_zu_ende(unterwegs):
    p = unterwegs
    p.abbruch = lambda: False
    assert p._follow(p.bahn, 60.0) and len(p.auftraege) == 1
    p.abbruch = None
    assert p._follow(p.bahn, 60.0) and len(p.auftraege) == 2


def test_ein_eigener_weg_wird_zu_einer_bahn_mit_zeiten():
    q = np.linspace(0.0, 1.0, 60)[:, None] * [1.0, 0.5, -0.5, 0.0, 0.2, -1.0]
    r = planer.planned(q)
    assert r.ok and r.pipeline == planer.UPRIGHT and np.allclose(r.positions, q) and 2.5 < r.duration < 4.0
    punkte = r.trajectory.joint_trajectory.points
    assert not any(punkte[0].velocities) and not any(punkte[-1].velocities)
    assert max(abs(v) for p in punkte for v in p.velocities) <= 0.401


def test_moveit_sieht_jeden_punkt_eines_eigenen_wegs_nach(ohne_moveit):
    from moveit_msgs.msg import ContactInformation
    gefragt = []

    def antwort(request):
        gefragt.append(list(request.robot_state.joint_state.position))
        frei = gefragt[-1][0] < 0.15
        return SimpleNamespace(valid=frei, contacts=[] if frei else [ContactInformation(contact_body_1='tisch', contact_body_2='arm_link6')])
    ohne_moveit.validity = SimpleNamespace(call_async=antwort)
    assert ohne_moveit.in_the_way([[0.0] * 6, [0.1] * 6]) == '' and len(gefragt) == 2
    assert ohne_moveit.in_the_way([[0.0] * 6, [0.2] * 6, [0.3] * 6]) == 'arm_link6 an tisch' and len(gefragt) == 4
