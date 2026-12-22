"""T6 bis T11: Greifen mit Kontakt. Dazu Finger, Szene und Gegenstände im Modell.

Braucht mujoco, xacro, numpy, scipy und pytest, kein ROS und keine Hardware. Ohne mujoco (Jetson) übersprungen.
"""
import math
import threading
import time
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip('mujoco')

import xacro  # noqa: E402
import yaml  # noqa: E402

from roboterarm_greifer import attrappe  # noqa: E402
from roboterarm_greifer import kinematik as kin  # noqa: E402
from roboterarm_planning import szene as planung  # noqa: E402
from roboterarm_robstride import joints  # noqa: E402
from roboterarm_sim.arm import FakeArm  # noqa: E402

from roboterarm_mujoco import modell  # noqa: E402
from roboterarm_mujoco.greifer import MujocoWelt, ServoAnschluss, lade_greifer_cfg  # noqa: E402
from roboterarm_mujoco.pruefstand import Pruefstand  # noqa: E402

SRC = Path(__file__).resolve().parents[2]
URDF = xacro.process_file(str(SRC / 'roboterarm_description' / 'urdf' / 'roboterarm.urdf.xacro')).toxml()
SIM = yaml.safe_load((SRC / 'roboterarm_sim' / 'config' / 'sim.yaml').read_text(encoding='utf-8'))
CFG = joints.load()
GREIFER = lade_greifer_cfg()
MASSEN, MU = GREIFER['attrappe']['massen_kg'], GREIFER['attrappe']['reibwert']
PLATZ = (0.44, -0.05)                       # greifbar laut Griffkarte der Planung
DREHUNG = {'dose': 0.0, 'becher': 0.0, 'schachtel': math.pi / 2}      # Schmalseite quer zur Anfahrt


def vor_dem_griff(art='dose', oeffnung=0.085, versatz=0.0, heben=0.03, **kwargs):
    """Der Gegenstand steht auf dem Tisch, die Hand hat ihn offen umfasst."""
    welt = MujocoWelt(CFG, URDF, SIM, netze=False, **kwargs)
    welt.place([[art, 'ziel', *PLATZ, DREHUNG[art]]])
    p = Pruefstand(welt)
    wege = p.griff_fuer('ziel', oeffnung=oeffnung, versatz=versatz, heben=heben)
    welt.q[:] = wege['vorgriff'][-1]
    welt.aktualisieren()
    p.freigeben()
    p.servo_ein()
    p.oeffne(oeffnung)
    p.fahre(wege['anfahrt'], 1.5)
    p.halte(0.2)
    return welt, p, wege


def im_griff(welt, name='ziel'):
    """Lage des Gegenstands im Rahmen des Greifpunkts."""
    return np.linalg.inv(welt.greiflage()) @ welt.lage(name)


def rutschen(vorher, nachher):
    """Weg in mm und Drehung in Grad zwischen zwei Lagen im Griff."""
    dreh = vorher[:3, :3].T @ nachher[:3, :3]
    winkel = math.degrees(math.acos(min(1.0, max(-1.0, (np.trace(dreh) - 1) / 2))))
    return 1000 * float(np.linalg.norm(nachher[:3, 3] - vorher[:3, 3])), winkel


# ---- Modell: Finger, Hand, Szene, Gegenstände ---------------------------------------------------------

def test_hand_mit_fingern_wiegt_und_haengt_wie_in_der_attrappe():
    """Die Finger sind Teil der Masse von arm_link6. Halb offen fordern alle Gelenke dieselben Momente."""
    welt = MujocoWelt(CFG, URDF, SIM, netze=False)
    lo, hi = welt.model.jnt_range[:6].T
    for q in np.random.default_rng(0).uniform(lo, hi, size=(20, 6)):
        welt.q[:] = q
        soll = -np.array(FakeArm(CFG, URDF, SIM, start=q).gravity_and_inertia()[0])
        assert np.abs(welt.haltemomente() - soll).max() < 1e-3


def test_finger_folgen_spindel_und_bogen():
    """Weg und Höhe der Pads gleichen kinematik.py: 2 s Öffnung, und die Spitzen heben sich beim Öffnen."""
    welt = MujocoWelt(CFG, URDF, SIM, netze=False)
    p = Pruefstand(welt)
    p.freigeben()
    p.servo_ein()
    for oeffnung in (0.080, 0.065, 0.020):
        p.oeffne(oeffnung)
        s = welt.greifer.s_jetzt
        griff = np.linalg.inv(welt.greiflage())
        for name, seite in zip(modell.FINGER, (1, -1)):
            ort = (griff @ np.append(welt.data.body(name).xpos, 1.0))[:3]
            assert 1000 * ort[1] == pytest.approx(seite * s, abs=0.05)
            assert 1000 * ort[2] == pytest.approx(-1000 * kin.pad_shift(s), abs=0.05)


def test_ein_gegenstand_drueckt_die_spindel_nicht_auf():
    """Die Spindel hemmt selbst: Zieht man den Finger mit 30 N auf, gibt nur die Feder von 30 N/mm nach."""
    welt = MujocoWelt(CFG, URDF, SIM, netze=False)
    p = Pruefstand(welt)
    p.freigeben()
    dof = [welt.model.jnt_dofadr[welt.model.joint(n + '_s').id] for n in modell.FINGER]
    s = welt.greifer.s_jetzt
    welt.data.qfrc_applied[dof] = 30.0
    p.halte(0.3)
    assert 1000 * welt.data.qpos[welt._finger_q] == pytest.approx([s + 1.0, s + 1.0], abs=0.03)
    assert welt.greifer.s_jetzt == s
    welt.data.qfrc_applied[dof] = 0.0
    p.halte(0.3)
    assert 1000 * welt.data.qpos[welt._finger_q] == pytest.approx([s, s], abs=0.03)


def test_ansicht_zeigt_die_finger_dort_wo_sie_stossen():
    """Die Finger aus dem Netz der Hand herausgelöst: Greiffläche und Spitze liegen auf dem Pad, das den Kontakt
    rechnet. Das Netz der Hand selbst hat keine Finger mehr."""
    welt = MujocoWelt(CFG, URDF, SIM, netze=True)
    m = welt.model

    def ecken(geom):
        k, drehung = m.geom_dataid[geom.id], np.zeros(9)
        mujoco.mju_quat2Mat(drehung, geom.quat)
        roh = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]]
        return roh @ drehung.reshape(3, 3).T + geom.pos

    for name in modell.FINGER:
        netz, pad = m.geom(name + '_netz'), m.geom(name + '_pad')
        assert netz.bodyid == pad.bodyid and netz.contype == 0 and pad.contype == 1
        e = ecken(netz)
        assert e[:, 1].min() == pytest.approx(pad.pos[1] - pad.size[1], abs=3e-4), 'Greiffläche'
        assert e[:, 2].max() == pytest.approx(pad.pos[2] + pad.size[2], abs=1.5e-3), 'Spitze'
    tiefste = ecken(m.geom('arm_hand_netz'))[:, 2].min()
    assert tiefste > m.body(modell.GREIFPUNKT).pos[2] + 0.02, 'keine starren Finger mehr am Greifpunkt'
    assert [len(l) for l in welt._lenker] == [2, 2]


def test_szene_gleicht_der_bahnplanung():
    welt, szene = MujocoWelt(CFG, URDF, SIM, netze=False), planung.load()
    for quader in szene.obstacles:
        geom = welt.model.geom(modell.SZENE + quader.name)
        assert geom.pos == pytest.approx(quader.center) and 2 * geom.size == pytest.approx(quader.size)


def test_gegenstaende_stehen_still_und_wiegen_richtig():
    welt = MujocoWelt(CFG, URDF, SIM, netze=False)
    welt.place([['dose', 'd', 0.45, 0.05, 0.0], ['becher', 'b', 0.45, -0.12, 0.0], ['schachtel', 's', 0.45, 0.22, 0.4]])
    for name, o in welt.objects.items():
        assert welt.model.body(o.koerper).mass[0] == pytest.approx(MASSEN[o.kind])
    vorher = {n: welt.lage(n) for n in welt.objects}
    for _ in range(5000):
        welt.step(0.001)
    for name, o in welt.objects.items():
        weg, winkel = rutschen(vorher[name], welt.lage(name))
        assert weg < 0.02 and winkel < 0.01 and o.state == 'steht', name
    assert [z[:2] for z in welt.listing()] == [['dose', 'd'], ['becher', 'b'], ['schachtel', 's']]
    assert welt.listing()[2][4] == pytest.approx(0.4, abs=1e-3)
    assert welt.listing()[0][5] == pytest.approx(welt.szene.table_top_z, abs=1e-4)


def test_neue_gegenstaende_ersetzen_alte_und_mehr_als_platz_ist_ein_fehler():
    welt = MujocoWelt(CFG, URDF, SIM, netze=False)
    welt.place([['dose', 'a', 0.45, 0.0, 0.0]])
    welt.place([['becher', 'b', 0.45, 0.0, 0.0]])
    assert [z[1] for z in welt.listing()] == ['b']
    with pytest.raises(ValueError, match='kein Platz'):
        welt.place([['dose', f'd{i}', 0.3 + 0.1 * i, 0.0, 0.0] for i in range(5)])
    with pytest.raises(ValueError, match='kein Platz'):
        welt.place([['vase', 'v', 0.45, 0.0, 0.0]])
    assert [z[1] for z in welt.listing()] == ['b'], 'nach einem Fehler steht noch, was vorher da war'


def test_gemeldet_wird_nur_was_sich_bewegt():
    welt = MujocoWelt(CFG, URDF, SIM, netze=False)
    welt.place([['dose', 'd', 0.45, 0.0, 0.3]])
    assert welt.changed
    welt.changed = False
    for _ in range(500):
        welt.step(0.001)
    assert not welt.changed, 'sie steht still'
    _a, v = welt._adressen(welt.objects['d'].koerper)
    welt.data.qvel[v] = 0.1
    for _ in range(20):
        welt.step(0.001)
    assert welt.changed, 'sie rutscht'
    (art, name, x, y, z, qx, qy, qz, qw, zustand), t = welt.lagen()[0], welt.lage('d')
    assert (art, name, zustand) == ('dose', 'd', 'steht') and [x, y, z] == pytest.approx(t[:3, 3], abs=1e-5)
    assert 2 * math.atan2(qz, qw) == pytest.approx(0.3, abs=1e-3) and [qx, qy] == pytest.approx([0, 0], abs=1e-3)


def test_tiefenkamera_und_physik_kennen_dieselben_masse():
    """Die Kamera-Attrappe zeichnet nach nachmessen.yaml, MuJoCo rechnet nach pruefszene.yaml."""
    from roboterarm_nachmessen import kuenstlich
    kamera, physik = kuenstlich.config()['gegenstaende'], planung.load().objects
    assert set(kamera) == set(physik) == set(MASSEN)
    for art, form in physik.items():
        assert {k: v for k, v in form.items() if k != 'form'}.items() <= kamera[art].items(), art


@pytest.mark.parametrize('faktor, zustand', [(0.9, 'steht'), (1.1, 'gefallen')])
def test_dose_kippt_ab_der_gerechneten_drehgeschwindigkeit(faktor, zustand):
    """Um die untere Kante gestoßen, fällt sie, sobald der Schwung den Schwerpunkt über die Kante hebt."""
    form = planung.load().objects['dose']
    r, h, m = form['durchmesser'] / 2, form['hoehe'], MASSEN['dose']
    um_die_kante = m * ((3 * r * r + h * h) / 12 + r * r + h * h / 4)
    grenze = math.sqrt(2 * m * 9.81 * (math.hypot(r, h / 2) - h / 2) / um_die_kante)
    welt = MujocoWelt(CFG, URDF, SIM, netze=False)
    welt.place([['dose', 'd', 0.45, 0.0, 0.0]])
    _a, v = welt._adressen(welt.objects['d'].koerper)
    w = faktor * grenze
    welt.data.qvel[v:v + 6] = [w * h / 2, 0.0, w * r, 0.0, w, 0.0]
    for _ in range(2000):
        welt.step(0.001)
    assert welt.objects['d'].state == zustand
    assert welt.neigung('d') == pytest.approx(math.radians(90) if zustand == 'gefallen' else 0.0, abs=0.01)


def test_vom_boden_gefallen_ist_weg():
    welt = MujocoWelt(CFG, URDF, SIM, netze=False)
    welt.place([['dose', 'da', 0.45, 0.0, 0.0], ['becher', 'fort', 0.0, 9.0, 0.0]])            # neben Tisch und Boden
    for _ in range(1500):
        welt.step(0.001)
    assert welt.objects['fort'].state == 'weg' and [z[1] for z in welt.listing()] == ['da']


# ---- T6 bis T8: Halten, Rutschen, Schieben --------------------------------------------------------------

@pytest.mark.parametrize('art', ['dose', 'becher', 'schachtel'])
def test_t6_haelt_angehoben_10_s_ohne_rutschen(art):
    """20 N je Finger, 30 mm heben, 10 s halten: unter 1 mm und unter 2°, vom Schließen an gerechnet."""
    welt, p, wege = vor_dem_griff(art, heben=0.04)              # der Arm gibt unter der Last einige mm nach
    kraft = p.greife(GREIFER['greifen']['kraft_n'])
    vorher = im_griff(welt)
    p.fahre(wege['heben'], 1.5)
    p.halte(10.0)
    weg, winkel = rutschen(vorher, im_griff(welt))
    assert weg < 1.0 and winkel < 2.0, (weg, winkel)
    assert welt.held == 'ziel' and welt.unterkante('ziel') > welt.szene.table_top_z + 0.03
    assert kraft == pytest.approx(20.0, rel=0.05)


@pytest.mark.parametrize('faktor, haelt', [(1.5, True), (1.2, True), (0.8, False), (0.5, False)])
def test_t7_rutschgrenze_liegt_bei_der_regel(faktor, haelt):
    """Regel: Je Finger braucht es m·g / (2·µ). Hält 1,2-fach und rutscht 0,8-fach, liegt die Grenze auf 20 %."""
    welt, p, wege = vor_dem_griff('dose')
    p.spanne(faktor * MASSEN['dose'] * 9.81 / (2 * MU))
    vorher = im_griff(welt)
    p.fahre(wege['heben'], 1.5)
    p.halte(1.0)
    weg, _winkel = rutschen(vorher, im_griff(welt))
    assert weg < 1.0 if haelt else weg > 10.0, f'{weg:.2f} mm'


@pytest.mark.parametrize('art, versatz, oeffnung', [('dose', 0.012, 0.091), ('dose', -0.012, 0.091),
                                                    ('schachtel', 0.015, 0.085)])
def test_t8_ein_finger_schiebt_zur_mitte_ohne_zu_kippen(art, versatz, oeffnung):
    """Abweichung vom Konzept, siehe Bericht: 15 mm neben der Mitte passt nur die schmale Schachtel zwischen
    die Finger. Die Dose von 65 mm hat bei voller Öffnung von 91 mm höchstens 13 mm Luft, geprüft mit 12."""
    welt, p, _wege = vor_dem_griff(art, oeffnung, versatz)
    assert abs(im_griff(welt)[1, 3]) == pytest.approx(abs(versatz), abs=1e-3)
    neigung = [0.0]
    p.bei_schritt = lambda: neigung.__setitem__(0, max(neigung[0], welt.neigung('ziel')))
    p.greife(20.0)
    assert abs(im_griff(welt)[1, 3]) < 1e-3, 'in der Mitte zwischen den Backen'
    assert math.degrees(neigung[0]) < 1.0 and welt.held == 'ziel'


@pytest.mark.parametrize('art', ['dose', 'becher', 'schachtel'])
def test_verlieren_zieht_den_gegenstand_wirklich_aus_den_backen(art):
    """Aus 30 mm Höhe wie in ablauf_greifen: Danach steht er vor den Fingern, und sie schließen weiter."""
    welt, p, wege = vor_dem_griff(art)
    assert not welt.lose(), 'verlieren kann man nur, was man hält'
    p.greife(20.0)
    p.fahre(wege['heben'], 1.0)
    assert welt.held == 'ziel' and welt.held_mass() == pytest.approx(MASSEN[art])
    weite = welt.greifer.opening()
    assert welt.lose()
    p.halte(1.5)
    assert welt.held is None and welt.held_mass() == 0.0 and welt.objects['ziel'].state == 'steht'
    assert welt.unterkante('ziel') == pytest.approx(welt.szene.table_top_z, abs=1e-3)
    assert 1000 * (weite - welt.greifer.opening()) > 3.0, 'daran erkennt der Treiber den Verlust'
    assert welt.model.geom_friction[welt._pads, 0] == pytest.approx([MU, MU]), 'die Pads greifen wieder'
    assert not welt.data.qfrc_applied[6:].any(), 'der Zug ist vorbei'


# ---- T9 und T11: der echte Treiber am Pseudo-Terminal -----------------------------------------------------

class Kette:
    """Die Welt rechnet in einem Faden, davor homemy_gripper am Pseudo-Terminal. Viermal so schnell wie echt."""

    def __init__(self, welt, stand, tempo=4.0):
        self.welt, self.stand, self.tempo = welt, stand, tempo
        self.lock, self.laeuft = threading.Lock(), True
        self.anschluss = ServoAnschluss(welt.greifer, self.lock)
        self.faden = threading.Thread(target=self._rechne, daemon=True)
        self.faden.start()

    def _rechne(self):
        letzte = time.monotonic()
        while self.laeuft:
            jetzt = time.monotonic()
            schritte = min(int(1000 * self.tempo * (jetzt - letzte)), 80)
            letzte = jetzt
            with self.lock:
                for _ in range(schritte):
                    self.stand.schritt()
            time.sleep(0.002)

    def close(self):
        self.laeuft = False
        self.faden.join(timeout=2.0)
        self.anschluss.close()


def test_t9_und_t11_mit_dem_treiber_leer_greifen_dann_die_dose_und_sie_verlieren():
    """homemy_gripper fährt zur Referenz, meldet ohne Gegenstand „leer“, greift die Dose und merkt den Verlust."""
    pytest.importorskip('dynamixel_sdk')
    from homemy_gripper.gripper import Gripper, GripState
    from roboterarm_greifer import anbindung
    welt = MujocoWelt(CFG, URDF, SIM, netze=False)
    welt.place([['dose', 'ziel', *PLATZ, 0.0]])
    stand = Pruefstand(welt)
    wege = stand.griff_fuer('ziel')
    welt.q[:] = wege['vorgriff'][-1]
    welt.aktualisieren()
    stand.freigeben()
    kette = Kette(welt, stand)
    s = GREIFER['servo']
    servo = anbindung.ArmServo(kette.anschluss.device, s['id'], s['baud'], s['watchdog_s'])
    try:
        greifer = Gripper(servo, anbindung.gripper_config(GREIFER))
        greifer.start()
        assert greifer.reference().state == GripState.IDLE

        leer = greifer.grasp(force_n=20.0)                      # T9: vor der Dose, nichts dazwischen
        assert leer.state == GripState.EMPTY and leer.opening_mm <= 1.5, leer
        with kette.lock:
            assert 1000 * welt.data.qpos[welt._finger_q] == pytest.approx([0.0, 0.0], abs=0.1), 'Pad an Pad'
        assert greifer.open(85.0).state == GripState.IDLE

        with kette.lock:
            stand.fahre(wege['anfahrt'], 1.5)
        griff = greifer.grasp(force_n=20.0)
        assert griff.state == GripState.GRASPED, griff.detail
        assert griff.opening_mm == pytest.approx(65.0, abs=2.0) and griff.force_n == pytest.approx(20.0, rel=0.05)
        with kette.lock:
            # Der Treiber schätzt 20 N mit seinem noch nicht kalibrierten Kraftmodell. Mit seinem Strom drückt
            # auch die Regel-Attrappe fester zu (22,6 N). MuJoCo muss dieselbe Kraft liefern.
            g = welt.greifer
            regel = kin.force_per_finger(g.motor_current(griff.grasp_current_ma / 1000.0), g.s_jetzt)
            assert welt.held == 'ziel' and g.finger_force() == pytest.approx(regel, rel=0.10)
            stand.fahre(wege['heben'], 1.0)
        assert greifer.monitor().state == GripState.GRASPED
        with kette.lock:
            assert welt.lose()
        ende = time.monotonic() + 3.0
        while time.monotonic() < ende and greifer.monitor().state != GripState.LOST:
            time.sleep(0.05)
        assert greifer.state == GripState.LOST
    finally:
        try:
            servo.set_torque(False)
        finally:
            servo.close()
            kette.close()


def test_t11_strom_bei_20_n_wie_in_der_regel_attrappe():
    """Der Servo braucht für 20 N denselben Strom wie in der Attrappe mit ihrer Regel, auf 10 %."""
    regel = attrappe.Greifer(GREIFER, close_dir=GREIFER['servo']['richtung'])
    regel.contact_width = 65.0
    s_regel = (65.0 - 2 * 20.0 / regel.k) / 2                       # so weit drückt die Attrappe für 20 N
    assert regel.finger_force(s_regel) == pytest.approx(20.0)
    soll = regel.input_current(regel.need(s_regel))
    welt, p, _wege = vor_dem_griff('dose')
    kraft = p.greife(20.0)
    assert p.strom_beim_griff == pytest.approx(soll, rel=0.10), 'gemeldeter Strom beim Zugreifen'
    assert kraft == pytest.approx(20.0, rel=0.05), 'und dabei liegen wirklich 20 N an'
    assert p.spanne(20.0) == pytest.approx(20.0, rel=0.01)
    g = welt.greifer
    assert g.input_current(g.need(g.s_jetzt)) == pytest.approx(soll, rel=0.10), 'Strom für genau 20 N'
    assert g.s_jetzt == pytest.approx(s_regel, abs=0.15), 'bei fast gleicher Stellung'


# ---- T15: Rechenzeit --------------------------------------------------------------------------------------

def test_t15_mindestens_dreimal_so_schnell_wie_die_echtzeit():
    """Arm, Greifer, Tisch und drei Gegenstände beim Greifen und Heben, also unter 3,3 ms je Reglertakt.
    Gezählt wird die Rechenzeit dieses Prozesses. Last daneben macht die Prüfung deshalb nicht falsch."""
    welt = MujocoWelt(CFG, URDF, SIM, netze=True)
    welt.place([['dose', 'ziel', *PLATZ, 0.0], ['becher', 'b', 0.44, 0.20, 0.0], ['schachtel', 's', 0.44, -0.25, 1.57]])
    p = Pruefstand(welt)
    wege = p.griff_fuer('ziel')
    welt.q[:] = wege['vorgriff'][-1]
    welt.aktualisieren()
    p.freigeben()
    p.servo_ein()
    p.oeffne()
    zeit, rechenzeit = welt.time, time.process_time()
    p.fahre(wege['anfahrt'], 1.5)
    p.greife(20.0)
    p.fahre(wege['heben'], 1.0)
    p.halte(1.0)
    faktor = (welt.time - zeit) / (time.process_time() - rechenzeit)
    assert welt.held == 'ziel' and faktor > 3.0, f'{faktor:.1f}-fache Echtzeit'


# ---- T10: gleiche Läufe ------------------------------------------------------------------------------------

def test_t10_zwei_gleiche_laeufe_enden_gleich():
    def lauf():
        welt, p, wege = vor_dem_griff('dose', versatz=0.004)
        p.greife(20.0)
        p.fahre(wege['heben'], 1.0)
        p.halte(1.0)
        return np.concatenate([welt.data.qpos, welt.data.qvel])
    assert np.abs(lauf() - lauf()).max() < 1e-9
