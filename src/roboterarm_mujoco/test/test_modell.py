"""T1 und T2: Das MuJoCo-Modell gleicht dem Armmodell der Attrappe. Dazu Massen, Netze und Kontakte.

Braucht mujoco, xacro, numpy und pytest, kein ROS und keine Hardware. Ohne mujoco (Jetson) übersprungen.
"""
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip('mujoco')

import xacro  # noqa: E402
import yaml  # noqa: E402

from roboterarm_nachmessen import tiefe, umgebung  # noqa: E402
from roboterarm_planning import szene  # noqa: E402
from roboterarm_robstride import joints  # noqa: E402
from roboterarm_sim.arm import FakeArm  # noqa: E402

from roboterarm_mujoco import modell  # noqa: E402
from roboterarm_mujoco.arm import MujocoArm  # noqa: E402

SRC = Path(__file__).resolve().parents[2]
URDF = xacro.process_file(str(SRC / 'roboterarm_description' / 'urdf' / 'roboterarm.urdf.xacro')).toxml()
SIM = yaml.safe_load((SRC / 'roboterarm_sim' / 'config' / 'sim.yaml').read_text(encoding='utf-8'))
CFG = joints.load()
LO = np.array([j.lower for j in CFG.joints])
HI = np.array([j.upper for j in CFG.joints])
STELLUNGEN = np.random.default_rng(0).uniform(LO, HI, size=(20, 6))      # innerhalb der Vertragsgrenzen


def setze(model, data, q):
    for joint, v in zip(CFG.joints, q):
        data.qpos[model.jnt_qposadr[model.joint(joint.name).id]] = v
    mujoco.mj_forward(model, data)


def eigenkontakte(model, data):
    name = lambda geom: model.body(model.geom_bodyid[geom]).name  # noqa: E731
    return sorted({tuple(sorted((name(c.geom1), name(c.geom2)))) for c in data.contact[:data.ncon]})


def haltungen():
    """Die festen Haltungen aus dem SRDF, in Radiant."""
    srdf = ET.parse(SRC / 'roboterarm_moveit_config' / 'config' / 'roboterarm.srdf').getroot()
    out = {}
    for state in srdf.findall('group_state'):
        werte = {j.get('name'): float(j.get('value')) for j in state.findall('joint')}
        out[state.get('name')] = [werte[j.name] for j in CFG.joints]
    return out


# ---- T1 und T2 -------------------------------------------------------------------------------

def test_t1_lagen_der_glieder_gleichen_der_attrappe():
    """Lage und Drehung jedes Glieds aus MuJoCo (xpos, xmat) gleich Chain.frames der Attrappe."""
    model = modell.baue_modell(URDF, CFG, SIM, netze=False)
    data = mujoco.MjData(model)
    chain = FakeArm(CFG, URDF, SIM).chain
    for q in STELLUNGEN:
        setze(model, data, q)
        for _axis, punkt, drehung, glied in chain.frames(q):
            koerper = data.body(glied)
            assert np.abs(koerper.xpos - punkt).max() < 1e-6, (glied, np.degrees(q))
            assert np.abs(koerper.xmat.reshape(3, 3) - drehung).max() < 1e-6, (glied, np.degrees(q))


@pytest.mark.parametrize('nutzlast', [0.0, 0.85])
def test_t2_haltemomente_gleichen_der_attrappe(nutzlast):
    """qfrc_bias bei qd = 0 ist minus gravity_and_inertia()[0] der Attrappe, auf 1e-3 Nm.

    Beide nehmen denselben Greifpunkt, den aus dem URDF. Ohne grasp_point in sim.yaml nimmt die
    Attrappe [0, 0, -0.187], 0,6 mm daneben; das macht bis 0,005 Nm aus (Bericht, M1).
    """
    sim = dict(SIM, grasp_point=modell.greifpunkt(URDF, SIM, CFG))
    arm = MujocoArm(CFG, URDF, sim, netze=False)
    arm.payload = nutzlast
    for q in STELLUNGEN:
        arm.q[:] = q
        attrappe = FakeArm(CFG, URDF, sim, start=q)
        attrappe.payload = nutzlast
        schwerkraft = np.array(attrappe.gravity_and_inertia()[0])
        assert np.abs(arm.haltemomente() + schwerkraft).max() < 1e-3, np.degrees(q)


def test_nutzlast_wirkt_auch_nach_dem_wechsel():
    """sim/nutzlast ändert die Masse zur Laufzeit, auch zurück auf null."""
    arm = MujocoArm(CFG, URDF, SIM, start=haltungen()['bereit'], netze=False)
    leer = arm.haltemomente()
    arm.payload = 0.85
    voll = arm.haltemomente()
    arm.payload = 0.0
    assert np.abs(arm.haltemomente() - leer).max() < 1e-9
    assert voll[3] - leer[3] > 2.0, 'J4 trägt die Nutzlast am waagrechten Unterarm'


# ---- Werte aus ihren Quellen -------------------------------------------------------------------

def test_massen_und_reibung_aus_sim_yaml():
    model = modell.baue_modell(URDF, CFG, SIM, netze=False)
    for name, link in SIM['links'].items():
        assert model.body(name).mass[0] == pytest.approx(link['mass'])
        assert model.body(name).ipos == pytest.approx(link['com'])
    j2 = next(j for j in CFG.joints if j.gear_ratio != 1.0)
    rs02 = SIM['motors'][j2.model]
    dof = model.jnt_dofadr[model.joint(j2.name).id]
    assert model.dof_armature[dof] == pytest.approx(rs02['rotor_inertia'] * 25), 'Übersetzung im Quadrat'
    assert model.dof_frictionloss[dof] == pytest.approx(rs02['coulomb'] * 5 + SIM['gearbox_coulomb'])
    marge = math.radians(SIM['hard_stop_margin_deg'])
    for joint in CFG.joints:
        bereich = model.jnt_range[model.joint(joint.name).id]
        assert bereich == pytest.approx([joint.lower - marge, joint.upper + marge])
    assert model.opt.timestep == pytest.approx(1.0 / SIM['physics_rate'])


def test_jeder_wert_in_mujoco_yaml_traegt_einen_vermerk():
    werte = modell.lade_werte()
    assert set(werte['traegheit_je_kg']) == set(SIM['links'])
    ohne = [f'{gruppe}.{name}' for gruppe, eintraege in werte.items() for name, eintrag in eintraege.items()
            if eintrag.get('vermerk') not in ('gemessen', 'CAD', 'Annahme')]
    assert ohne == []


# ---- Netze und Kontakte -------------------------------------------------------------------------

def test_netze_nur_zum_ansehen():
    model = modell.baue_modell(URDF, CFG, SIM, netze=True)
    netze = [g for g in range(model.ngeom) if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
    assert len(netze) == 7
    assert all(model.geom_contype[g] == 0 and model.geom_conaffinity[g] == 0 for g in netze)


def test_jeder_ausschluss_hat_seinen_grund():
    """Ohne Ausschluss berühren sich die Paare in jeder Stellung, so wie es der Grund im Code sagt."""
    model = modell.baue_spec(URDF, CFG, SIM, modell.lade_werte(), netze=False, ausschluesse=False).compile()
    data = mujoco.MjData(model)
    for q in STELLUNGEN:
        setze(model, data, q)
        kontakte = eigenkontakte(model, data)
        for name1, name2, _grund in modell.AUSSCHLUESSE:
            assert tuple(sorted((name1, name2))) in kontakte, np.degrees(q)


@pytest.mark.parametrize('haltung', ['ruhe', 'kamera_vorn', 'tragen', 'bereit', 'tragen_am_tisch'])
def test_feste_haltungen_ohne_eigenkontakt(haltung):
    """In den festen Haltungen berührt sich der Arm nicht selbst. Sonst wirkten dort Scheinkräfte."""
    model = modell.baue_modell(URDF, CFG, SIM, netze=False)
    data = mujoco.MjData(model)
    setze(model, data, haltungen()[haltung])
    assert eigenkontakte(model, data) == []


def test_kugel_der_nutzlast_ist_nur_zum_ansehen():
    """Die Kugel am Greifpunkt hat keinen Kontakt und keine Masse und erscheint erst mit einer Nutzlast."""
    arm = MujocoArm(CFG, URDF, SIM, start=haltungen()['bereit'], netze=False)
    kugel = arm.model.geom(modell.NUTZLAST_KUGEL)
    assert kugel.contype[0] == 0 and kugel.conaffinity[0] == 0
    assert arm.model.body(modell.NUTZLAST).mass[0] == 0.0 and kugel.rgba[3] == 0.0
    leer = arm.haltemomente()
    arm.payload = 0.85
    arm.aktualisieren()
    assert kugel.rgba[3] > 0.5
    arm.payload = 0.0
    assert np.abs(arm.haltemomente() - leer).max() < 1e-12 and kugel.rgba[3] == 0.0


def test_kein_modul_des_standardwegs_laedt_mujoco():
    """import mujoco steht nur in roboterarm_mujoco. Ohne MuJoCo läuft alles wie bisher."""
    muster = re.compile(r'^\s*(import|from)\s+mujoco\b', re.MULTILINE)
    funde = [str(datei.relative_to(SRC)) for datei in SRC.rglob('*.py')
             if 'roboterarm_mujoco' not in datei.parts and muster.search(datei.read_text(encoding='utf-8'))]
    assert funde == []


def test_fremde_dinge_stehen_in_der_physik_aber_nicht_in_der_szene_der_planung(monkeypatch):
    """Der Arm muss sie selbst sehen. Stößt er dagegen, meldet MuJoCo es wie einen Stoß an den Tisch."""
    dinge = [tiefe.Cylinder('vase_1', 0.5, -0.2, -0.3, 0.04, 0.25), tiefe.Box('paket_2', (0.6, 0.1, -0.2), (0.1, 0.2, 0.2), 0.4)]
    monkeypatch.setenv(umgebung.FREMDES_ENV, umgebung.als_text(dinge))
    planung = szene.load()
    assert not any('vase' in b.name or 'paket' in b.name for b in planung.obstacles)
    spec = mujoco.MjSpec()
    modell._szene_anbauen(spec, planung, modell.lade_werte())
    m = spec.compile()
    vase, paket = m.geom(modell.SZENE + 'fremd_vase_1'), m.geom(modell.SZENE + 'fremd_paket_2')
    assert vase.type == mujoco.mjtGeom.mjGEOM_CYLINDER and vase.size[:2] == pytest.approx([0.04, 0.125])
    assert vase.pos == pytest.approx([0.5, -0.2, -0.175])
    assert paket.type == mujoco.mjtGeom.mjGEOM_BOX and paket.size == pytest.approx([0.05, 0.1, 0.1])
    assert paket.quat == pytest.approx([math.cos(0.2), 0.0, 0.0, math.sin(0.2)]) and paket.contype > 0
    monkeypatch.delenv(umgebung.FREMDES_ENV)
    spec = mujoco.MjSpec()
    modell._szene_anbauen(spec, planung, modell.lade_werte())
    assert not any('fremd' in g.name for g in spec.geoms)


def test_ein_eigener_tisch_ersetzt_den_geraden(monkeypatch):
    """Runde Tische: Platte und Fuß stehen statt des geraden Tischs in der Physik, und ein Gegenstand kann darauf stehen."""
    planung = szene.load()
    rund = umgebung.runder_tisch(planung, (0.45, -0.05), 0.9)
    monkeypatch.setenv(umgebung.FREMDES_ENV, umgebung.als_text(rund))
    spec = mujoco.MjSpec()
    modell._szene_anbauen(spec, planung, modell.lade_werte())
    m = spec.compile()
    namen = {m.geom(i).name for i in range(m.ngeom)}
    assert {modell.SZENE + 'tisch_platte', modell.SZENE + 'tisch_fuss', modell.SZENE + 'boden'} <= namen
    assert modell.SZENE + 'tisch' not in namen and not any('fremd' in n for n in namen)
    platte = m.geom(modell.SZENE + 'tisch_platte')
    assert platte.type == mujoco.mjtGeom.mjGEOM_CYLINDER and platte.contype > 0
    assert platte.pos[2] + platte.size[1] == pytest.approx(planung.table_top_z)
