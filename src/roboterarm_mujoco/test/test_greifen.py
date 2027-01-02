"""T6 bis T11: Greifen mit Kontakt. Dazu Finger, Szene und Gegenstände im Modell.

Braucht mujoco, xacro, numpy, scipy und pytest, kein ROS und keine Hardware. Ohne mujoco (Jetson) übersprungen.
"""
import itertools
import math
import multiprocessing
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
    """Die Spindel hemmt selbst: Zieht man den Finger mit 30 N auf, gibt nur die Feder nach (steifigkeit_n_mm)."""
    welt = MujocoWelt(CFG, URDF, SIM, netze=False)
    p = Pruefstand(welt)
    p.freigeben()
    dof = [welt.model.jnt_dofadr[welt.model.joint(n + '_s').id] for n in modell.FINGER]
    s = welt.greifer.s_jetzt
    welt.data.qfrc_applied[dof] = 30.0
    p.halte(0.3)
    nach = 30.0 / GREIFER['attrappe']['steifigkeit_n_mm']
    assert 1000 * welt.data.qpos[welt._finger_q] == pytest.approx([s + nach, s + nach], abs=0.03)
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


def test_stoss_gegen_den_tisch_wird_gemeldet_greifen_nicht():
    """Schließen, Heben und Pad an Pad sind kein Stoß. Drückt die Hand auf die Platte, steht es mit Kraft in stoesse."""
    welt, p, wege = vor_dem_griff('dose')
    p.greife(20.0)
    p.fahre(wege['heben'], 1.0)
    p.halte(0.2)
    assert welt.held == 'ziel' and welt.stoesse == {}

    leer = MujocoWelt(CFG, URDF, SIM, netze=False)
    p = Pruefstand(leer)
    p.freigeben()
    p.servo_ein()
    p._ziel(-1.0, 0.3, 60.0)
    p._bis_stillstand()
    assert leer.greifer.anliegend == 2 and leer.stoesse == {}, 'Pad an Pad'

    ueber_dem_tisch = np.radians([0, 35, 0, 90, 90, -20])                       # Bereit
    welt = MujocoWelt(CFG, URDF, SIM, start=ueber_dem_tisch, netze=False)
    p = Pruefstand(welt)
    p.freigeben()
    p.halte(0.2)
    assert welt.stoesse == {}
    welt.set_power(False)                                                       # der Arm fällt auf die Platte
    for _ in range(1500):
        welt.step(0.001)
    getroffen = {teil: (n, kraft, zeit) for (teil, worauf), (n, kraft, zeit) in welt.stoesse.items() if worauf == 'tisch'}
    assert {'arm_link4'} <= set(getroffen) and any(t.startswith('arm_finger') for t in getroffen), welt.stoesse
    assert all(n >= 1 and kraft > 2.0 and 0.2 < zeit < 0.6 for n, kraft, zeit in getroffen.values()), getroffen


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


@pytest.mark.parametrize('art, faktor, haelt', [('dose', 1.5, True), ('dose', 1.2, True), ('dose', 0.8, False),
                                                ('dose', 0.5, False), ('schachtel', 1.2, True), ('schachtel', 0.8, False)])
def test_t7_rutschgrenze_liegt_bei_der_regel(art, faktor, haelt):
    """Regel: Je Finger braucht es m·g / (2·µ). Hält 1,2-fach und rutscht 0,8-fach, liegt die Grenze auf 20 %.

    Auf Pappe greifen die Silikonbacken besser als auf der glatten Dose, µ steht je Art in greifer.yaml."""
    welt, p, wege = vor_dem_griff(art)
    p.spanne(faktor * MASSEN[art] * 9.81 / (2 * attrappe.reibwert(GREIFER, art)))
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


@pytest.mark.parametrize('schraeg, danach', [(20, 0), (45, 45)])
def test_schachtel_haelt_auch_schraeg_und_ueber_eck(schraeg, danach):
    """Wenig schräg dreht sie sich beim Schließen gerade. Über Eck bleibt sie, wie sie steht, und hält trotzdem."""
    welt = MujocoWelt(CFG, URDF, SIM, netze=False)
    welt.place([['dose', 'ziel', *PLATZ, 0.0]])                 # an etwas Rundem gesucht: eine Handstellung am Platz
    p = Pruefstand(welt)
    wege = p.griff_fuer('ziel')
    hand = wege['griff'].rotation
    quer = math.atan2(hand[1, 2], hand[0, 2]) + math.pi / 2     # so gedreht läge die schmale Seite flach an
    welt.place([['schachtel', 'ziel', *PLATZ, quer + math.radians(schraeg)]])
    welt.q[:] = wege['vorgriff'][-1]
    welt.aktualisieren()
    p.freigeben()
    p.servo_ein()
    p.oeffne()
    p.fahre(wege['anfahrt'], 1.5)
    p.greife(20.0)

    def steht_schraeg():
        return math.degrees(math.acos(min(1.0, abs(float(welt.greiflage()[:3, 1] @ welt.lage('ziel')[:3, 0])))))
    assert steht_schraeg() == pytest.approx(danach, abs=2.0)
    vorher = im_griff(welt)
    p.fahre(wege['heben'], 1.0)
    p.halte(0.5)
    weg, winkel = rutschen(vorher, im_griff(welt))
    assert welt.held == 'ziel' and weg < 0.5 and winkel < 1.5, (weg, winkel)


@pytest.mark.parametrize('schraeg', [25, 30, -30])
def test_eine_schraege_schachtel_rueckt_beim_schliessen_hoechstens_so_weit_wie_geplant(schraeg):
    """Die Backen schieben sie vom Greifer weg, bis sie flach anliegt. Dahinter kann schon das Nächste stehen."""
    from roboterarm_nachmessen import umsehen
    welt, p, _ = vor_dem_griff('schachtel')
    welt.place([['schachtel', 'ziel', *PLATZ, DREHUNG['schachtel'] + math.radians(schraeg)]])
    p.halte(0.2)
    vorher, laengs = welt.lage('ziel')[:3, 3].copy(), welt.greiflage()[:3, 2]
    p.greife(20.0)
    weg = welt.lage('ziel')[:3, 3] - vorher
    assert welt.greifer.opening() == pytest.approx(0.040, abs=0.002)            # sie liegt flach an
    assert 0.003 < weg @ laengs < umsehen.RUECKT and np.linalg.norm(weg - (weg @ laengs) * laengs) < 0.002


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

def _welt_im_eigenen_prozess(leitung, tempo):
    """Welt und Servo am Pseudo-Terminal. Die Hand steht vor der Dose. Rechnet tempo-mal so schnell wie echt und nimmt
    über leitung Befehle an: (Name, Werte ...)."""
    welt, sperre = MujocoWelt(CFG, URDF, SIM, netze=False), threading.Lock()
    welt.place([['dose', 'ziel', *PLATZ, 0.0]])
    stand, g = Pruefstand(welt), welt.greifer
    wege, schritt = stand.griff_fuer('ziel'), stand.schritt
    welt.q[:] = wege['vorgriff'][-1]
    welt.aktualisieren()
    stand.freigeben()

    anzahl = itertools.count()

    def gesperrt():                                     # nur je Schritt, und alle zehn Schritte Luft: Da antwortet der Servo
        with sperre:
            schritt()
        if next(anzahl) % 10 == 0:
            time.sleep(0.0002)
    stand.schritt = gesperrt

    def zustand(strom_a=0.0):
        """Was wirklich ist, und die Kraft, mit der die Regel-Attrappe bei diesem Servostrom drückte."""
        return dict(gehalten=welt.held, finger_mm=[1000 * float(v) for v in welt.data.qpos[welt._finger_q]],
                    kraft_n=g.finger_force(), regel_n=kin.force_per_finger(g.motor_current(strom_a), g.s_jetzt))
    befehle = {'fahre': lambda weg, sekunden: stand.fahre(wege[weg], sekunden), 'verlieren': welt.lose, 'zustand': zustand}
    anschluss = ServoAnschluss(g, sperre)
    leitung.send(anschluss.device)
    letzte = time.monotonic()
    while True:
        if leitung.poll():
            name, *werte = leitung.recv()
            if name == 'ende':
                break
            leitung.send(befehle[name](*werte))
        jetzt = time.monotonic()
        for _ in range(min(int(1000 * tempo * (jetzt - letzte)), 80)):
            stand.schritt()
        letzte = jetzt
        time.sleep(0.002)
    anschluss.close()


class Kette:
    """Der Treiber hier, Welt und Servo in einem eigenen Prozess, wie in der echten Kette.

    Im selben Prozess blieb dem Treiber ab und zu die Antwort aus: Er wartet nur etwa 35 ms, und Python lässt immer nur
    einen Faden rechnen.
    """

    def __init__(self, tempo=4.0):
        ctx = multiprocessing.get_context('spawn')
        self.leitung, ende = ctx.Pipe()
        self.prozess = ctx.Process(target=_welt_im_eigenen_prozess, args=(ende, tempo), daemon=True)
        self.prozess.start()
        self.geraet = self._antwort(60.0)

    def _antwort(self, sekunden=20.0):
        assert self.leitung.poll(sekunden), 'die Welt antwortet nicht'
        return self.leitung.recv()

    def __call__(self, *befehl, waehrend=None):
        """waehrend: was der Treiber tut, bis die Welt fertig ist. Schweigt er 0,5 s, löst der Watchdog des Servos aus."""
        self.leitung.send(befehl)
        ende = time.monotonic() + 20.0
        while waehrend and not self.leitung.poll(0.1) and time.monotonic() < ende:
            waehrend()
        return self._antwort()

    def close(self):
        self.leitung.send(('ende',))
        self.prozess.join(timeout=5.0)
        if self.prozess.is_alive():
            self.prozess.kill()


def test_t9_und_t11_mit_dem_treiber_leer_greifen_dann_die_dose_und_sie_verlieren():
    """homemy_gripper fährt zur Referenz, meldet ohne Gegenstand „leer“, greift die Dose und merkt den Verlust."""
    pytest.importorskip('dynamixel_sdk')
    from homemy_gripper.gripper import Gripper, GripState
    from roboterarm_greifer import anbindung
    kette, servo, s = Kette(), None, GREIFER['servo']
    try:
        servo = anbindung.ArmServo(kette.geraet, s['id'], s['baud'], s['watchdog_s'])
        greifer = Gripper(servo, anbindung.gripper_config(GREIFER))
        greifer.start()
        assert greifer.reference().state == GripState.IDLE

        leer = greifer.grasp(force_n=20.0)                      # T9: vor der Dose, nichts dazwischen
        assert leer.state == GripState.EMPTY and leer.opening_mm <= 1.5, leer
        assert kette('zustand')['finger_mm'] == pytest.approx([0.0, 0.0], abs=0.1), 'Pad an Pad'
        assert greifer.open(85.0).state == GripState.IDLE

        kette('fahre', 'anfahrt', 1.5, waehrend=servo.read_state)       # wie der Knoten, der dauernd fragt
        griff = greifer.grasp(force_n=20.0)
        assert griff.state == GripState.GRASPED, griff.detail
        assert griff.opening_mm == pytest.approx(65.0, abs=2.0) and griff.force_n == pytest.approx(20.0, rel=0.05)
        # Der Treiber schätzt 20 N mit seinem noch nicht kalibrierten Kraftmodell. Mit seinem Strom drückt auch die
        # Regel-Attrappe fester zu (22,6 N). MuJoCo muss dieselbe Kraft liefern.
        z = kette('zustand', griff.grasp_current_ma / 1000.0)
        assert z['gehalten'] == 'ziel' and z['kraft_n'] == pytest.approx(z['regel_n'], rel=0.10)
        kette('fahre', 'heben', 1.0, waehrend=greifer.monitor)
        assert greifer.monitor().state == GripState.GRASPED
        assert kette('verlieren')
        ende = time.monotonic() + 15.0                          # auf einem langsamen Rechner rechnet die Welt langsamer
        while time.monotonic() < ende and greifer.monitor().state != GripState.LOST:
            time.sleep(0.05)
        assert greifer.state == GripState.LOST
    finally:
        try:
            if servo is not None:
                servo.set_torque(False)
        finally:
            if servo is not None:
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


def test_ein_gegenstand_wiegt_was_man_ihm_gibt():
    """Schwer auf dem Tisch und im Griff, und beim nächsten Hinstellen wieder wie seine Art."""
    welt, p, wege = vor_dem_griff()
    for zeile, kg in (([None, 1.6], 1.6), ([], MASSEN['dose'])):
        welt.place([['dose', 'ziel', *PLATZ, 0.0, *zeile]])
        p.halte(0.5)
        k = welt.model.body(welt.objects['ziel'].koerper).id
        assert welt.model.body_mass[k] == pytest.approx(kg) and welt.unterkante('ziel') == pytest.approx(
            welt.szene.table_top_z, abs=5e-4)
        kraft, druck = np.zeros(6), 0.0
        for i in range(welt.data.ncon):
            if k in (welt.model.geom_bodyid[welt.data.contact.geom1[i]], welt.model.geom_bodyid[welt.data.contact.geom2[i]]):
                mujoco.mj_contactForce(welt.model, welt.data, i, kraft)
                druck += kraft[0]
        assert druck == pytest.approx(kg * 9.81, rel=0.05), 'so drückt er auf den Tisch'
