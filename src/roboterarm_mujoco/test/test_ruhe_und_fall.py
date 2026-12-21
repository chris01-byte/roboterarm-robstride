"""T4 Ruhe und Fall mit MuJoCo, dazu die Prüfung der Eigenschaft für die Prüfung der Attrappe,
die mit MuJoCo nicht gilt (T3, ENTKOPPELT in test_attrappe_mit_mujoco.py).

Braucht mujoco, xacro, numpy und pytest, kein ROS und keine Hardware. Ohne mujoco (Jetson) übersprungen.
"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip('mujoco')

import xacro  # noqa: E402
import yaml  # noqa: E402

from roboterarm_robstride import joints  # noqa: E402
from roboterarm_robstride import protocol as p  # noqa: E402
from roboterarm_robstride.waechter import momentgrenzen_rahmen  # noqa: E402
from roboterarm_sim.arm import FakeArm  # noqa: E402

from roboterarm_mujoco.arm import MujocoArm  # noqa: E402

SRC = Path(__file__).resolve().parents[2]
URDF = xacro.process_file(str(SRC / 'roboterarm_description' / 'urdf' / 'roboterarm.urdf.xacro')).toxml()
SIM = yaml.safe_load((SRC / 'roboterarm_sim' / 'config' / 'sim.yaml').read_text(encoding='utf-8'))
CFG = joints.load()
HOST = CFG.host_id
DT = 0.001
RAUCHTEST = [math.radians(v) for v in (-60, 60, 60, 60, 90, 0)]     # Stellung des Rauchtests, Konzept Anhang A


def haltung(name):
    srdf = ET.parse(SRC / 'roboterarm_moveit_config' / 'config' / 'roboterarm.srdf').getroot()
    state = next(s for s in srdf.findall('group_state') if s.get('name') == name)
    werte = {j.get('name'): float(j.get('value')) for j in state.findall('joint')}
    return [werte[j.name] for j in CFG.joints]


BEREIT = haltung('bereit')


def freigeben(arm, momentgrenzen=True):
    """Wie Wächter und Treiber: Momentgrenzen schreiben, Überwachung einstellen, freigeben."""
    if momentgrenzen:
        for frame in momentgrenzen_rahmen({j.can_id: j.limit_torque for j in CFG.joints}, HOST):
            arm.handle(frame)
    for joint in arm.joints:
        arm.handle(p.make_write_param(joint.can_id, HOST, p.PARAM_CAN_TIMEOUT, CFG.watchdog_ticks))
        arm.handle(p.make_enable(joint.can_id, HOST))


def sollwerte(arm, ziel):
    for joint, winkel in zip(arm.joints, ziel):
        arm.handle(p.make_motion(joint.can_id, joint.profile, joint.motor_position(winkel), 0.0, 0.0,
                                 joint.kp, joint.kd))


def halten(arm, ziel, sekunden):
    """Sollwerte alle 10 ms wie der Treiber. Gibt die Winkel und Drehzahlen je Schritt zurück."""
    q, qd = [], []
    for schritt in range(int(round(sekunden / DT))):
        if schritt % 10 == 0:
            sollwerte(arm, ziel)
        arm.step(DT)
        q.append(arm.q.copy())
        qd.append(arm.qd.copy())
    return np.array(q), np.array(qd)


# ---- T4: Ruhe ------------------------------------------------------------------------------------

def test_t4_haelt_bereit_wie_die_attrappe():
    """Mit Freigabe 10 s in Bereit: kein Schwingen, kein Wandern, und MuJoCo hält dort, wo die Attrappe hält.

    Abweichung vom Konzept, siehe Bericht: Die Grenze 0,5° gilt gegen die Lage der Attrappe, nicht gegen
    Bereit. Gegen Bereit hängt auch die Attrappe 0,6° durch (J4), weil der Regler die Schwerkraft nicht
    ausgleicht (CURRENT_STATE.md, A5).
    """
    lagen = {}
    for name, art in (('attrappe', FakeArm), ('mujoco', MujocoArm)):
        arm = art(CFG, URDF, SIM, BEREIT)
        freigeben(arm)
        q, qd = halten(arm, BEREIT, 10.0)
        lagen[name] = q[-1000:].mean(axis=0)                     # die letzte Sekunde
        if name == 'mujoco':
            assert math.sqrt(np.mean(qd ** 2)) < 0.01, 'kein Schwingen: Effektivwert der Drehzahl'
            gewandert = np.degrees(np.abs(q[1000:] - q[-1]).max(axis=0))
            assert gewandert.max() < 0.05, f'nach 1 s wandert nichts mehr: {gewandert}'
            assert arm.modes() == [p.MODE_RUN] * 6
    assert np.degrees(np.abs(lagen['mujoco'] - lagen['attrappe'])).max() < 0.5


# ---- T4: Fall ohne Strom ------------------------------------------------------------------------

def fall(start, sekunden=5.0):
    """Hält 1 s mit Freigabe, schaltet den Strom ab und lässt fallen. Gibt Arm und höchste Drehzahlen zurück."""
    arm = MujocoArm(CFG, URDF, SIM, start)
    freigeben(arm)
    halten(arm, start, 1.0)
    arm.set_power(False)
    hoechste = np.zeros(6)
    for _ in range(int(round(sekunden / DT))):
        assert arm.step(DT) == [], 'ohne Strom schweigt der Bus'
        hoechste = np.maximum(hoechste, np.abs(arm.qd))
    return arm, hoechste


@pytest.mark.parametrize('start', ['bereit', 'rauchtest'])
def test_t4_faellt_ohne_strom_und_liegt_nach_5_s_still_innerhalb_der_anschlaege(start):
    arm, hoechste = fall(BEREIT if start == 'bereit' else RAUCHTEST)
    assert np.abs(arm.qd).max() < 1e-3, 'in Ruhe'
    marge = math.radians(0.05)                       # Anschläge sind in MuJoCo weich, gemessen 0,0001°
    for (unten, oben), winkel in zip(arm.stops, arm.q):
        assert unten - marge <= winkel <= oben + marge
    assert hoechste.max() > 1.0, 'der Arm ist wirklich gefallen'


def test_fall_ist_gekoppelt():
    """Fällt der Arm aus der Stellung des Rauchtests, dreht J1 mit. In der Attrappe bleibt J1 stehen."""
    _arm, hoechste = fall(RAUCHTEST, 2.0)
    assert hoechste[0] > 1.0


# ---- T3: Eigenschaft statt Zahl -----------------------------------------------------------------

@pytest.mark.parametrize('momentgrenzen', [True, False])
def test_t3_ueberlast_gibt_mit_momentgrenzen_nach(momentgrenzen):
    """Ersatz für test_an_overload_makes_the_arm_give_way_instead_of_straining_the_motors aus test_sim.py.

    3 kg am Greifpunkt in Bereit. Mit den Momentgrenzen gibt J4 nach und schwingt dann um die Lage, in
    der 6 Nm reichen. Die Prüfung der Attrappe liest J4 nach genau 3 s ab, mitten in dieser Schwingung;
    MuJoCo schwingt mit anderer Dauer. Geprüft wird deshalb, dass J4 im Lauf über 45° nachgibt.
    Ab Werk hält der Arm die Last, J4 aber mit über 16 Nm.
    """
    arm = MujocoArm(CFG, URDF, SIM, BEREIT)
    freigeben(arm, momentgrenzen)
    halten(arm, BEREIT, 1.0)
    arm.payload = 3.0
    staerkstes, nachgegeben = np.zeros(6), np.zeros(6)
    for schritt in range(3000):
        if schritt % 10 == 0:
            sollwerte(arm, BEREIT)
        arm.step(DT)
        staerkstes = np.maximum(staerkstes, [abs(m.torque) for m in arm.motors])
        nachgegeben = np.maximum(nachgegeben, np.degrees(np.abs(arm.q - BEREIT)))
    if momentgrenzen:
        assert all(t <= j.limit_torque + 1e-6 for t, j in zip(staerkstes, arm.joints)), staerkstes
        assert nachgegeben[3] > 45.0, 'J4 gibt nach'
    else:
        assert np.degrees(np.abs(arm.q - BEREIT)).max() < 8.0 and staerkstes[3] > 16.0


# ---- Teilschritte --------------------------------------------------------------------------------

def test_lange_schritte_rechnen_wie_kurze():
    """Die Attrappe holt bis 20 ms auf einmal nach. step(5 ms) rechnet genau wie fünfmal step(1 ms)."""
    kurz, lang = MujocoArm(CFG, URDF, SIM, BEREIT), MujocoArm(CFG, URDF, SIM, BEREIT)
    for arm in (kurz, lang):
        freigeben(arm)
    for schritt in range(400):
        if schritt % 2 == 0:
            sollwerte(lang, BEREIT)
        lang.step(0.005)
        for teil in range(5):
            if schritt % 2 == 0 and teil == 0:
                sollwerte(kurz, BEREIT)
            kurz.step(0.001)
    assert np.array_equal(kurz.q, lang.q) and np.array_equal(kurz.qd, lang.qd)
    assert kurz.time == pytest.approx(lang.time)
