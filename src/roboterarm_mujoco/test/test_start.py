"""Welche Programme die Startdateien starten, je nach physik. Gestartet wird dabei nichts.

Ohne physik muss alles wie vorher sein (T16). Braucht eine ROS-Umgebung mit den gebauten Paketen, kein MuJoCo.
"""
from pathlib import Path

import pytest

pytest.importorskip('launch_ros')
pytest.importorskip('ament_index_python')

from launch import LaunchContext, LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable  # noqa: E402
from launch.actions import SetLaunchConfiguration  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
from launch_ros.actions import Node  # noqa: E402

LAUNCH = Path(__file__).resolve().parents[2] / 'roboterarm_bringup' / 'launch'
MOTOR = ('roboterarm_sim', 'attrappe')
GREIFER = ('roboterarm_greifer', 'greifer_attrappe')
ARM_MUJOCO = ('roboterarm_mujoco', 'attrappe_mujoco')
WELT_MUJOCO = ('roboterarm_mujoco', 'welt_mujoco')
PHYSIK = {MOTOR, GREIFER, ARM_MUJOCO, WELT_MUJOCO}
NETZ = 'FASTDDS_BUILTIN_TRANSPORTS'


def programme(datei, netz=None, **argumente):
    """[(Paket, Programm)] aller Knoten, deren Bedingung erfüllt ist. Folgt den eingebundenen Startdateien.

    Ist netz ein dict, steht darin danach je Programm der Wert von NETZ. Das ändert os.environ."""
    context = LaunchContext()
    context.launch_configurations.update(argumente)
    gefunden = []

    def besuche(entitaet):
        bedingung = getattr(entitaet, 'condition', None)
        if bedingung is not None and not bedingung.evaluate(context):
            return
        if isinstance(entitaet, Node):
            paket, programm = (''.join(teil if isinstance(teil, str) else context.perform_substitution(s)
                                       for s in (teil if isinstance(teil, list) else [teil]))
                               for teil in (entitaet.node_package, entitaet.node_executable))
            gefunden.append((paket, programm))
            if netz is not None:
                netz[programm] = context.environment.get(NETZ)
        elif isinstance(entitaet, SetEnvironmentVariable):
            if netz is not None:
                entitaet.execute(context)
        elif isinstance(entitaet, (DeclareLaunchArgument, SetLaunchConfiguration)):
            entitaet.execute(context)
        elif isinstance(entitaet, IncludeLaunchDescription):
            for teil in entitaet.execute(context) or []:
                besuche(teil)
        elif isinstance(entitaet, LaunchDescription):
            for teil in entitaet.entities:
                besuche(teil)

    besuche(PythonLaunchDescriptionSource(str(LAUNCH / datei)).get_launch_description(context))
    return gefunden


@pytest.mark.parametrize('datei', ['sim', 'planung_sim', 'nachmessen_sim', 'kalibrierung_sim', 'greifen_sim'])
@pytest.mark.parametrize('argumente', [{}, {'physik': 'attrappe'}])
def test_t16_ohne_physik_starten_die_attrappen_und_kein_mujoco(datei, argumente):
    p = programme(datei + '.launch.py', **argumente)
    assert [x for x in p if x in PHYSIK] == [MOTOR] + ([GREIFER] if datei == 'greifen_sim' else [])


@pytest.mark.parametrize('datei', ['sim', 'kalibrierung_sim'])
def test_ohne_tisch_rechnet_mujoco_nur_den_arm(datei):
    assert [x for x in programme(datei + '.launch.py', physik='mujoco') if x in PHYSIK] == [ARM_MUJOCO]


@pytest.mark.parametrize('datei', ['planung_sim', 'nachmessen_sim', 'greifen_sim'])
def test_mit_tisch_ersetzt_ein_programm_beide_attrappen(datei):
    p = programme(datei + '.launch.py', physik='mujoco')
    assert [x for x in p if x in PHYSIK] == [WELT_MUJOCO]
    assert (('roboterarm_greifer', 'greifer') in p) == (datei == 'greifen_sim'), 'der Greifer-Treiber bleibt der echte'


def test_der_arm_allein_bekommt_die_welt_mit_greifer_geraet():
    """So läuft T12: ablauf_sim.py mit welt_node, ohne Tisch vor dem Arm."""
    p = programme('sim.launch.py', physik='mujoco', greifer_geraet='/tmp/servo', tisch='false')
    assert [x for x in p if x in PHYSIK] == [WELT_MUJOCO]


@pytest.mark.parametrize('datei', ['sim', 'planung_sim', 'nachmessen_sim', 'kalibrierung_sim', 'greifen_sim'])
def test_alles_andere_startet_mit_beiden_physiken_gleich(datei):
    ohne = [x for x in programme(datei + '.launch.py') if x not in PHYSIK]
    assert ohne == [x for x in programme(datei + '.launch.py', physik='mujoco') if x not in PHYSIK]
    assert ('roboterarm_robstride', 'waechter') in ohne


@pytest.mark.parametrize('vorher, erwartet', [(None, 'UDPv4?sockets_size=4MB'), ('DEFAULT', 'DEFAULT')])
@pytest.mark.parametrize('physik', ['attrappe', 'mujoco'])
@pytest.mark.parametrize('datei', ['lesen', 'sim', 'planung_sim', 'nachmessen_sim', 'kalibrierung_sim', 'greifen_sim'])
def test_jedes_programm_bekommt_die_netzwerkeinstellung(datei, physik, vorher, erwartet, monkeypatch):
    """Kein gemeinsamer Speicher, außer die Umgebung verlangt ihn (docs/netzwerk.md)."""
    monkeypatch.setenv(NETZ, 'vorher')                       # merkt sich den Zustand für danach
    monkeypatch.delenv(NETZ) if vorher is None else monkeypatch.setenv(NETZ, vorher)
    netz = {}
    p = programme(datei + '.launch.py', netz=netz, physik=physik)
    assert len(p) >= 3 and set(netz) == {programm for _, programm in p}
    assert set(netz.values()) == {erwartet}, netz
