"""Welche Programme die Startdateien starten, je nach physik, sim und board. Gestartet wird dabei nichts.

Ohne physik muss alles wie vorher sein (T16). Braucht eine ROS-Umgebung mit den gebauten Paketen, kein MuJoCo.
"""
from pathlib import Path

import pytest

pytest.importorskip('launch_ros')
pytest.importorskip('ament_index_python')

from launch import LaunchContext, LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable  # noqa: E402
from launch.actions import SetLaunchConfiguration, UnsetEnvironmentVariable  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
from launch_ros.actions import Node  # noqa: E402
from launch_ros.utilities import evaluate_parameters  # noqa: E402

LAUNCH = Path(__file__).resolve().parents[2] / 'roboterarm_bringup' / 'launch'
MOTOR = ('roboterarm_sim', 'attrappe')
GREIFER = ('roboterarm_greifer', 'greifer_attrappe')
ARM_MUJOCO = ('roboterarm_mujoco', 'attrappe_mujoco')
WELT_MUJOCO = ('roboterarm_mujoco', 'welt_mujoco')
BRUECKE = ('roboterarm_robstride', 'usb_bruecke')
PHYSIK = {MOTOR, GREIFER, ARM_MUJOCO, WELT_MUJOCO}
NETZ = ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'ROS_AUTOMATIC_DISCOVERY_RANGE',
        'ROS_LOCALHOST_ONLY', 'FASTDDS_BUILTIN_TRANSPORTS', 'ROBOTERARM_HEIMNETZ')


def programme(datei, netz=None, werte=None, **argumente):
    """[(Paket, Programm)] aller Knoten, deren Bedingung erfüllt ist. Folgt den eingebundenen Startdateien.

    Ist netz ein dict, stehen darin danach je Programm die Werte von NETZ. Das ändert os.environ.
    Ist werte ein dict, stehen darin danach die Parameter der Programme."""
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
            if werte is not None and (paket, programm) in PHYSIK | {BRUECKE}:
                werte[programm] = {}
                for teil in evaluate_parameters(context, entitaet._Node__parameters):
                    werte[programm].update(teil)
            if netz is not None:
                netz[programm] = {name: context.environment.get(name) for name in NETZ}
        elif isinstance(entitaet, (SetEnvironmentVariable, UnsetEnvironmentVariable)):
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


@pytest.mark.parametrize('argumente, erwartet', [
    ({}, [MOTOR]),
    ({'board': 'true'}, [MOTOR, BRUECKE]),
    ({'sim': 'false'}, [BRUECKE]),
    ({'sim': 'false', 'board': 'true', 'geraet': '/dev/ttyUSB3'}, [BRUECKE])])
def test_lesen_laesst_nie_mehr_als_leseanfragen_durch(argumente, erwartet):
    """AGENTS.md: Ein Werkzeug, das nur lesen soll, sendet nie Freigabe, Sollwert oder Schreibbefehl."""
    werte = {}
    p = programme('lesen.launch.py', werte=werte, **argumente)
    assert [x for x in p if x in PHYSIK | {BRUECKE}] == erwartet
    if BRUECKE in erwartet:
        assert werte['usb_bruecke']['nur_lesen'] is True
        assert werte['usb_bruecke']['geraet'] == (werte['attrappe']['usb_geraet'] if MOTOR in erwartet
                                                  else argumente.get('geraet', ''))


@pytest.mark.parametrize('datei', ['sim', 'planung_sim', 'greifen_sim'])
@pytest.mark.parametrize('physik', ['attrappe', 'mujoco'])
def test_die_simulation_erreicht_nur_das_nachgebildete_board(datei, physik):
    """Hier gehen Freigabe und Sollwerte durch die Brücke. Ein echtes Board darf sie deshalb nie öffnen."""
    werte = {}
    p = programme(datei + '.launch.py', werte=werte, physik=physik, board='true', geraet='/dev/ttyUSB0', sim='false')
    assert p.count(BRUECKE) == 1
    assert werte['usb_bruecke']['geraet'].startswith('/tmp/robstride_board_')
    motoren = next(w for name, w in werte.items() if 'usb_geraet' in w)
    assert motoren['usb_geraet'] == werte['usb_bruecke']['geraet']


@pytest.mark.parametrize('datei', ['sim', 'planung_sim', 'nachmessen_sim', 'kalibrierung_sim', 'greifen_sim'])
def test_ohne_board_bleibt_alles_wie_vorher(datei):
    werte = {}
    p = programme(datei + '.launch.py', werte=werte)
    assert BRUECKE not in p and werte['attrappe']['usb_geraet'] == ''


def test_waechter_und_bruecke_kommen_nach_einem_absturz_wieder():
    """Solange sie fehlen, halten die Motoren von selbst (docs/fallsicherheit.md)."""
    kontext = LaunchContext()
    kontext.launch_configurations['board'] = 'true'
    neu = {}
    for e in PythonLaunchDescriptionSource(str(LAUNCH / 'sim.launch.py')).get_launch_description(kontext).entities:
        if isinstance(e, Node):
            neu[''.join(kontext.perform_substitution(s) if not isinstance(s, str) else s for s in (
                e.node_executable if isinstance(e.node_executable, list) else [e.node_executable]))] = \
                e._ExecuteLocal__respawn
    assert neu['waechter'] is True and neu['usb_bruecke'] is True and not neu['ros2_control_node'], neu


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


STARTDATEIEN = ['lesen', 'sim', 'planung_sim', 'nachmessen_sim', 'kalibrierung_sim', 'greifen_sim']


def netzwerk(datei, physik, monkeypatch, **vorher):
    """{Programm: {Variable: Wert}} einer Startdatei. vorher: was die Umgebung schon mitbringt."""
    for name in NETZ:
        monkeypatch.setenv(name, 'vorher')                   # merkt sich den Zustand für danach
        monkeypatch.setenv(name, vorher[name]) if name in vorher else monkeypatch.delenv(name)
    netz = {}
    p = programme(datei + '.launch.py', netz=netz, physik=physik)
    assert len(p) >= 3 and set(netz) == {programm for _, programm in p}
    return netz


@pytest.mark.parametrize('vorher', [{}, {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST', 'ROS_LOCALHOST_ONLY': '1',
                                         'FASTRTPS_DEFAULT_PROFILES_FILE': '/anderes.xml'}])
@pytest.mark.parametrize('physik', ['attrappe', 'mujoco'])
@pytest.mark.parametrize('datei', STARTDATEIEN)
def test_jedes_programm_hoert_nur_auf_diesem_rechner(datei, physik, vorher, monkeypatch):
    """Auch gegen Einstellungen in der Umgebung, die das Profil aushebeln (docs/netzwerk.md)."""
    for programm, werte in netzwerk(datei, physik, monkeypatch, **vorher).items():
        profile = {werte[name] for name in NETZ[:2]}
        assert len(profile) == 1 and Path(profile.pop()).name == 'nur_dieser_rechner.xml', programm
        assert (werte['ROS_AUTOMATIC_DISCOVERY_RANGE'], werte['ROS_LOCALHOST_ONLY']) == ('SUBNET', None), programm


@pytest.mark.parametrize('vorher, erwartet', [({}, 'UDPv4?sockets_size=4MB'),
                                              ({'FASTDDS_BUILTIN_TRANSPORTS': 'DEFAULT'}, 'DEFAULT')])
@pytest.mark.parametrize('datei', [d for d in STARTDATEIEN if d != 'lesen'])
def test_der_rueckweg_oeffnet_jede_simulation(datei, vorher, erwartet, monkeypatch):
    offen = netzwerk(datei, 'attrappe', monkeypatch, ROBOTERARM_HEIMNETZ='offen', **{NETZ[0]: '/profil.xml', **vorher})
    for werte in offen.values():
        assert werte['FASTDDS_BUILTIN_TRANSPORTS'] == erwartet and {werte[name] for name in NETZ[:2]} == {None}


def test_der_rueckweg_oeffnet_nichts_das_am_echten_bus_haengen_kann(monkeypatch):
    """lesen.launch.py kann mit sim:=false an echten Motoren laufen. Der Schalter gilt dort nicht."""
    for werte in netzwerk('lesen', 'attrappe', monkeypatch, ROBOTERARM_HEIMNETZ='offen').values():
        assert Path(werte[NETZ[0]]).name == 'nur_dieser_rechner.xml' and werte['ROBOTERARM_HEIMNETZ'] == 'zu'


@pytest.mark.parametrize('schalter, erlaubt', [({}, False), ({'ROBOTERARM_HEIMNETZ': 'offen'}, True)])
def test_der_waechter_erlaubt_das_heimnetz_nur_auf_wunsch(schalter, erlaubt, monkeypatch):
    monkeypatch.delenv('ROBOTERARM_HEIMNETZ', raising=False)
    for name, wert in schalter.items():
        monkeypatch.setenv(name, wert)
    beschreibung = PythonLaunchDescriptionSource(str(LAUNCH / 'sim.launch.py')).get_launch_description(LaunchContext())
    waechter, = (e for e in beschreibung.entities if isinstance(e, Node) and e.node_executable == 'waechter')
    context = LaunchContext()
    context.launch_configurations['gleichtakt'] = 'true'
    werte = [p for p in waechter._Node__parameters if isinstance(p, dict)]
    gesetzt = {''.join(context.perform_substitution(s) for s in name) if not isinstance(name, str) else name: wert
               for p in werte for name, wert in p.items()}
    assert gesetzt.get('heimnetz_erlaubt') is erlaubt, gesetzt
