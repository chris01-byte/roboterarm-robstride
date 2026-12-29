"""Das MuJoCo-Modell des Arms, zur Laufzeit gebaut. Im Repo liegt keine erzeugte Datei.

Je Wert genau eine Quelle:
  URDF (robot_description)   Glieder, Achsen, Kollisionskörper, Netze, Greifpunkt
  sim.yaml der Attrappe       Massen, Schwerpunkte, Reibung, Rotorträgheit, Anschlagsabstand, Takt, Schwerkraft
  motoren.yaml                Grenzen und Übersetzungen, über roboterarm_robstride.joints
  config/mujoco.yaml          nur Neues: Trägheitstensoren, Härte von Anschlägen und Haftreibung,
                              Form der Finger, Kontakt

Mit Greifer, Tisch und Gegenständen (M2, baue_welt) kommen dazu:
  greifer.yaml                Steifigkeit je Finger, Reibwert der Pads, Massen der Gegenstände
  kinematik.py des Greifers   Weg der Finger, Bogen der Fingerspitzen, Länge der Pads
  szene.py der Planung        Boden, Tisch und Körper des Roboters als Quader, Maße der Gegenstände

Die Welt von MuJoCo ist der Rahmen arm_base_link, wie in roboterarm_planning.szene. Der Fuß von J1
liegt im Ursprung. Ein Regelgesetz steht hier nicht: MuJoCo bekommt nur das fertige Gelenkmoment
aus FakeMotor.drive_torque(), siehe arm.py.
"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import yaml
from roboterarm_nachmessen import umgebung

from . import traegheit

NUTZLAST = 'arm_nutzlast'           # Körper am Greifpunkt mit änderbarer Masse, für sim/nutzlast
NUTZLAST_KUGEL = 'arm_nutzlast_kugel'   # nur zum Ansehen: zeigt die Nutzlast in der Ansicht
GREIFPUNKT = 'arm_grasp_point'      # Rahmen des Greifpunkts im URDF
FINGER = ('arm_finger_1', 'arm_finger_2')       # Seite +y und -y von arm_grasp_point
LENKER = 'arm_lenker_'               # Vorsatz der Lenker des Greifers, nur zum Ansehen
SZENE = 'szene_'                    # Vorsatz der festen Quader: Boden, Tisch, Körper des Roboters
UMGEBUNG = 'umgebung'           # Körper, an dem Tisch und Fremdes hängen, siehe _szene_anbauen

# Kontaktpaare, die MuJoCo nicht rechnet, jedes mit Grund. Kontakte zwischen einem Glied und seinem
# Elternglied filtert MuJoCo selbst, außer das Elternglied hängt fest an der Welt.
AUSSCHLUESSE = (
    ('arm_base_link', 'arm_link1',
     'Fuß und erstes Glied berühren sich am Lager von J1 in jeder Stellung (Rauchtest). Der Fuß hängt '
     'fest an der Welt, deshalb filtert MuJoCo das Paar nicht als Eltern und Kind.'),
)


def _paket_verzeichnis(name):
    """Share-Verzeichnis eines ROS-Pakets, ohne ROS-Umgebung das Paket im Quellbaum."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory(name))
    except (ImportError, LookupError, OSError, ValueError):
        local = Path(__file__).resolve().parents[2] / name
        if local.is_dir():
            return local
        raise FileNotFoundError(f'Paket {name} nicht gefunden, weder installiert noch im Quellbaum')


def werte_pfad():
    """config/mujoco.yaml neben den Quellen oder im installierten Share-Verzeichnis."""
    local = Path(__file__).resolve().parents[1] / 'config' / 'mujoco.yaml'
    if local.exists():
        return local
    return _paket_verzeichnis('roboterarm_mujoco') / 'config' / 'mujoco.yaml'


def lade_werte(path=None):
    return yaml.safe_load(Path(path or werte_pfad()).read_text(encoding='utf-8'))


def _netz_pfad(filename):
    """package://paket/pfad zu einem absoluten Pfad. MuJoCo kennt package:// nicht."""
    if filename.startswith('package://'):
        paket, _, rest = filename[len('package://'):].partition('/')
        return str(_paket_verzeichnis(paket) / rest)
    if filename.startswith('file://'):
        return filename[len('file://'):]
    return filename


def greifpunkt(urdf_xml, sim, config):
    """Lage der Nutzlast im Rahmen des letzten Glieds.

    Wie die Attrappe aus sim.yaml (grasp_point), wenn dort gesetzt, sonst der Rahmen arm_grasp_point
    aus dem URDF. Die Attrappe nimmt ohne den Schlüssel [0, 0, -0.187], das URDF liegt 0,6 mm daneben.
    """
    if 'grasp_point' in sim:
        return [float(v) for v in sim['grasp_point']]
    gelenke = {j.get('name'): j for j in ET.fromstring(urdf_xml).findall('joint')}
    letztes_glied = gelenke[config.joints[-1].name].find('child').get('link')
    for joint in gelenke.values():
        if joint.find('child').get('link') == GREIFPUNKT:
            if joint.find('parent').get('link') != letztes_glied or joint.get('type') != 'fixed':
                raise ValueError(f'{GREIFPUNKT} hängt nicht fest an {letztes_glied}')
            origin = joint.find('origin')
            return [float(v) for v in origin.get('xyz', '0 0 0').split()]
    raise ValueError(f'{GREIFPUNKT} fehlt im URDF')


def _licht(spec):
    """Nur zum Ansehen: ein Licht von schräg oben und ein heller Hintergrund."""
    getattr(spec.visual, 'global').offwidth, getattr(spec.visual, 'global').offheight = 1280, 720
    spec.visual.map.force = 0.003                              # Kontaktkräfte als Pfeile: 20 N sind 6 cm
    spec.visual.scale.forcewidth = 0.04
    spec.visual.quality.shadowsize = 8192
    spec.visual.rgba.contactforce = [0.10, 0.75, 0.25, 1.0]
    spec.visual.headlight.ambient = [0.35, 0.35, 0.35]
    spec.visual.headlight.diffuse = [0.45, 0.45, 0.45]
    licht = spec.worldbody.add_light(name='licht', pos=[1.0, -1.0, 2.0], dir=[-0.4, 0.4, -0.8],
                                     type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    licht.diffuse, licht.castshadow = [0.55, 0.55, 0.52], True
    himmel = spec.add_texture(name='himmel', type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                              builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT, width=256, height=1536)
    himmel.rgb1, himmel.rgb2 = [0.86, 0.90, 0.95], [0.55, 0.62, 0.70]


def baue_spec(urdf_xml, config, sim, werte, netze=True, ausschluesse=True):
    """MjSpec des Arms: URDF mit Massen, Reibung, Anschlägen und dem Körper für die Nutzlast.

    ausschluesse=False nur für die Prüfung, dass jeder Ausschluss seinen Grund hat.
    """
    root = ET.fromstring(urdf_xml)
    if netze:
        for mesh in root.iter('mesh'):
            mesh.set('filename', _netz_pfad(mesh.get('filename')))
    else:
        for link in root.findall('link'):
            for visual in link.findall('visual'):
                link.remove(visual)
    erweiterung = ET.SubElement(root, 'mujoco')
    # fusestatic aus: Greifpunkt, Fingerspitze und Kamera bleiben als Körper erhalten.
    ET.SubElement(erweiterung, 'compiler', discardvisual='false', fusestatic='false', strippath='false')
    spec = mujoco.MjSpec.from_string(ET.tostring(root, encoding='unicode'))
    spec.compiler.inertiafromgeom = mujoco.mjtInertiaFromGeom.mjINERTIAFROMGEOM_FALSE   # Massen nur aus sim.yaml

    spec.option.timestep = 1.0 / float(sim['physics_rate'])
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.gravity = [0.0, 0.0, -float(sim['gravity'])]

    # Masse und Schwerpunkt aus sim.yaml, der Trägheitstensor je kg aus mujoco.yaml
    for name, link in sim['links'].items():
        body = spec.body(name)
        masse = float(link['mass'])
        body.explicitinertial = True
        body.mass = masse
        body.ipos = [float(v) for v in link['com']]
        body.fullinertia = [masse * float(v) for v in werte['traegheit_je_kg'][name]['wert']]

    # Gelenke: Rotorträgheit und Reibung wie in der Attrappe, i ist die Übersetzung aus motoren.yaml
    margin = math.radians(float(sim['hard_stop_margin_deg']))
    anschlag, haft = werte['gelenke']['anschlag'], werte['gelenke']['haftreibung']
    for joint in config.joints:
        motor, i = sim['motors'][joint.model], joint.gear_ratio
        j = spec.joint(joint.name)
        j.armature = float(motor['rotor_inertia']) * i * i
        j.damping = [float(motor['viscous']) * i * i, 0.0, 0.0]   # MuJoCo 4: Polynom a·v + b·v² + c·v³
        j.frictionloss = float(motor['coulomb']) * i + (float(sim['gearbox_coulomb']) if i != 1.0 else 0.0)
        j.limited = mujoco.mjtLimited.mjLIMITED_TRUE
        j.range = [joint.lower - margin, joint.upper + margin]
        j.solref_limit = [float(v) for v in anschlag['solref']]
        j.solimp_limit = [float(v) for v in anschlag['solimp']]
        j.solref_friction = [float(v) for v in haft['solref']]
        j.solimp_friction = [float(v) for v in haft['solimp']]

    # Netze nur zum Ansehen: Kontakt rechnen allein die Quader und Zylinder des URDF.
    for geom in spec.geoms:
        if geom.type == mujoco.mjtGeom.mjGEOM_MESH:
            geom.contype, geom.conaffinity, geom.group = 0, 0, 1

    for name1, name2, _grund in (AUSSCHLUESSE if ausschluesse else ()):
        ausschluss = spec.add_exclude()
        ausschluss.bodyname1, ausschluss.bodyname2 = name1, name2

    if netze:
        _licht(spec)

    # Nutzlast: ein Punkt mit änderbarer Masse am Greifpunkt, anfangs ohne Masse
    letztes = spec.joint(config.joints[-1].name).parent
    nutzlast = letztes.add_body(name=NUTZLAST)
    nutzlast.pos = greifpunkt(urdf_xml, sim, config)
    nutzlast.explicitinertial = True
    nutzlast.ipos = [0.0, 0.0, 0.0]         # die Masse sitzt im Ursprung des Körpers, sonst doppelter Abstand
    nutzlast.mass = 0.0
    nutzlast.inertia = [0.0, 0.0, 0.0]
    # Nur zum Ansehen: ohne Masse (Massen kommen nicht aus Geometrien) und ohne Kontakt, anfangs unsichtbar.
    kugel = nutzlast.add_geom(name=NUTZLAST_KUGEL, type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.03, 0.0, 0.0])
    kugel.contype, kugel.conaffinity, kugel.group = 0, 0, 2
    kugel.rgba = [0.95, 0.55, 0.1, 0.0]
    return spec


def baue_modell(urdf_xml, config, sim, werte=None, netze=True):
    """Fertiges MjModel des Arms."""
    return baue_spec(urdf_xml, config, sim, werte if werte is not None else lade_werte(), netze).compile()


# ---- M2: Finger, Szene und Gegenstände ---------------------------------------------------------------

def _wert(werte, gruppe, name):
    return werte[gruppe][name]['wert']


def bogen_polynom(kin):
    """Koeffizienten a0..a4: Höhe der Padmitte über ihrer Lage bei halb offenem Greifer als Polynom des
    Fingerwegs, beides in m. MuJoCo koppelt damit das zweite Schiebegelenk an das erste."""
    s = np.linspace(kin.S_MIN_MECH, kin.S_STOP, 200)
    return np.polynomial.polynomial.polyfit(s / 1000.0, [kin.pad_shift(v) for v in s], 4)


def _enthaelt(geom, punkt):
    """Liegt der Punkt (im Rahmen des Körpers) im Quader?"""
    if geom.type != mujoco.mjtGeom.mjGEOM_BOX:
        return False
    drehung = np.zeros(9)
    mujoco.mju_quat2Mat(drehung, np.array(geom.quat, float))
    lokal = drehung.reshape(3, 3).T @ (np.array(punkt, float) - np.array(geom.pos, float))
    return bool(np.all(np.abs(lokal) <= np.array(geom.size, float)))


def _reibung(werte, gleit):
    return [float(gleit), float(_wert(werte, 'kontakt', 'drehreibung_m')), 0.0001]


def _kontakt(geom, werte, art, gleit, prioritaet):
    """Reibung und Härte gelten vom Körper mit der höheren Priorität. Bei gleicher nähme MuJoCo den
    größeren Reibwert, und die Vorgabe ist 1,0."""
    geom.friction = _reibung(werte, gleit)
    geom.solref = [float(v) for v in werte['kontakt'][art]['solref']]
    geom.solimp = [float(v) for v in werte['kontakt'][art]['solimp']]
    geom.priority = prioritaet
    geom.condim = 4                       # auch gegen Drehen um die Kontaktnormale


def _finger_anbauen(spec, config, greifer_cfg, werte, kin):
    """Zwei Finger am Greifpunkt. Jeder gleitet quer (Weg s) und hebt sich dabei auf dem Bogen des Gestänges.

    Die Spindel hemmt selbst, deshalb treibt ein Positionssteller jeden Finger: Sein Ziel ist die Fingerlage
    aus dem Spindelweg, seine Steifigkeit die von Pad, Gestänge und Gegenstand aus greifer.yaml. Ein
    Gegenstand drückt nur die Feder zusammen, nie die Spindel auf.
    """
    hand = spec.joint(config.joints[-1].name).parent
    greif = spec.body(GREIFPUNKT)

    # Der Kollisionsquader der Backen im URDF füllt den Raum zwischen den Fingern. Ihn ersetzen die Finger.
    for geom in hand.geoms:
        if geom.contype and _enthaelt(geom, greif.pos):
            geom.contype, geom.conaffinity, geom.group = 0, 0, 3

    breite, dicke = _wert(werte, 'finger', 'pad_breite_m'), _wert(werte, 'finger', 'pad_dicke_m')
    abstand, masse = _wert(werte, 'finger', 'pad_abstand_m'), _wert(werte, 'finger', 'masse_kg')
    pad_mitte, pad_halb = (kin.PAD_Z0 + kin.PAD_Z1) / 2000.0, (kin.PAD_Z1 - kin.PAD_Z0) / 2000.0
    # Umriss im Rahmen des Fingers: Ursprung in der Mitte der Greiffläche, y nach außen, z in Greifrichtung
    umriss = np.array([[aussen + abstand, pad_mitte - oben] for aussen, oben in _wert(werte, 'finger', 'umriss_m')])
    netz = spec.add_mesh(name='arm_finger_form')
    netz.uservert = np.array([[x, y, z] for x in (-breite / 2, breite / 2) for y, z in umriss]).flatten()
    lo, hi = umriss.min(axis=0), umriss.max(axis=0)
    schwerpunkt = np.array([0.0, (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2])
    kanten = np.array([breite, hi[0] - lo[0], hi[1] - lo[1]])

    steif = float(greifer_cfg['attrappe']['steifigkeit_n_mm']) * 1000.0
    ersatz = _wert(werte, 'finger', 'ersatzmasse_kg')
    daempfung = 2.0 * _wert(werte, 'finger', 'daempfungsgrad') * math.sqrt(steif * (ersatz + masse))
    polynom = bogen_polynom(kin)
    hart = werte['gelenke']['anschlag']
    for name, seite in zip(FINGER, (1, -1)):
        finger = greif.add_body(name=name)
        finger.pos = [0.0, 0.0, 0.0]
        finger.quat = [1.0, 0.0, 0.0, 0.0] if seite > 0 else [0.0, 0.0, 0.0, 1.0]     # halbe Drehung um z
        finger.explicitinertial = True
        finger.mass, finger.ipos = masse, schwerpunkt
        finger.inertia = masse / 12.0 * (np.sum(kanten ** 2) - kanten ** 2)
        for gelenk, achse, bereich in ((name + '_s', [0, 1, 0], [kin.S_MIN_MECH / 1000.0, kin.S_STOP / 1000.0]),
                                       (name + '_z', [0, 0, -1], None)):
            j = finger.add_joint(name=gelenk, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=achse)
            j.armature = ersatz
            if bereich:
                j.limited, j.range = mujoco.mjtLimited.mjLIMITED_TRUE, bereich
                j.solref_limit = [float(v) for v in hart['solref']]
                j.solimp_limit = [float(v) for v in hart['solimp']]
        pad = finger.add_geom(name=name + '_pad', type=mujoco.mjtGeom.mjGEOM_BOX,
                              size=[breite / 2, dicke / 2, pad_halb], pos=[0.0, dicke / 2, 0.0])
        _kontakt(pad, werte, 'pad', greifer_cfg['attrappe']['reibwert'], 2)
        pad.group, pad.rgba = 2, [0.12, 0.35, 0.75, 1.0]
        ruecken = finger.add_geom(name=name + '_ruecken', type=mujoco.mjtGeom.mjGEOM_MESH, meshname=netz.name)
        _kontakt(ruecken, werte, 'tisch', _wert(werte, 'kontakt', 'tisch_reibwert'), 1)
        ruecken.group, ruecken.rgba = 2, [0.25, 0.27, 0.30, 1.0]

        kopplung = spec.add_equality(name=name + '_bogen', type=mujoco.mjtEq.mjEQ_JOINT, objtype=mujoco.mjtObj.mjOBJ_JOINT)
        kopplung.name1, kopplung.name2 = name + '_z', name + '_s'
        daten = np.zeros(len(kopplung.data))
        daten[:5] = polynom
        kopplung.data = daten
        kopplung.solref = [float(v) for v in hart['solref']]
        kopplung.solimp = [float(v) for v in hart['solimp']]

        steller = spec.add_actuator(name=name + '_spindel', target=name + '_s',
                                    trntype=mujoco.mjtTrn.mjTRN_JOINT)
        steller.set_to_position(kp=steif, kv=daempfung)

    # Die Finger sind Teil der 0,33 kg aus sim.yaml: Masse und Schwerpunkt der Hand bleiben zusammen gleich.
    gesamt, com = hand.mass, np.array(hand.ipos, float)
    drehung = np.zeros(9)
    mujoco.mju_quat2Mat(drehung, np.array(greif.quat, float))
    anteil = 2 * masse * (np.array(greif.pos, float) + drehung.reshape(3, 3) @ [0.0, 0.0, schwerpunkt[2]])
    hand.mass = gesamt - 2 * masse
    hand.ipos = (gesamt * com - anteil) / hand.mass
    _hand_beweglich(spec, hand, greif, werte, kin)


def _netz_teile(pfad):
    """Ein STL in seine getrennten Teile zerlegt: Liste aus (Ecken in m, Dreiecke)."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    roh = Path(pfad).read_bytes()
    n = int.from_bytes(roh[80:84], 'little')
    form = np.dtype([('normale', '<3f4'), ('ecken', '<9f4'), ('attribut', '<u2')])
    if len(roh) != 84 + form.itemsize * n:
        raise ValueError(f'{pfad}: kein binäres STL')
    dreiecke = np.frombuffer(roh, dtype=form, offset=84)['ecken'].reshape(-1, 3).astype(float)
    ecken, stelle = np.unique(np.round(dreiecke, 6), axis=0, return_inverse=True)
    f = stelle.reshape(-1, 3)
    kanten = np.vstack([f[:, [0, 1]], f[:, [1, 2]]])
    _n, teil = connected_components(coo_matrix((np.ones(len(kanten)), kanten.T), shape=(len(ecken),) * 2), directed=False)
    out = []
    for k in range(teil.max() + 1):
        drin = teil[f[:, 0]] == k
        benutzt, neu = np.unique(f[drin], return_inverse=True)
        out.append((ecken[benutzt], neu.reshape(-1, 3)))
    return out


def _hand_beweglich(spec, hand, greif, werte, kin):
    """Nur zum Ansehen: Das Netz der Hand zeigt den Greifer starr und halb offen. Hier werden daraus die
    Hand, zwei Finger, die mit ihren Körpern fahren, und vier Lenker, die Ansicht dreht (lenker_winkel)."""
    netz = next((g for g in hand.geoms if g.type == mujoco.mjtGeom.mjGEOM_MESH), None)
    if netz is None:
        return
    teile = _netz_teile(spec.mesh(netz.meshname).file)
    farbe = list(netz.rgba)
    drehung = np.zeros(9)
    mujoco.mju_quat2Mat(drehung, np.array(greif.quat, float))
    drehung = drehung.reshape(3, 3)
    breite = _wert(werte, 'finger', 'pad_breite_m') / 2 + 2e-4
    lenker_dicke = 0.0042
    # Höhe des inneren Gestell-Drehpunkts im Rahmen der Hand
    gestell = float(greif.pos[2]) - (kin.joint_z(kin.S_HALF) + (kin.PAD_Z0 + kin.PAD_Z1) / 2) / 1000.0
    innen = np.array(kin.AI) / 1000.0
    aussen = np.array(_wert(werte, 'finger', 'aussenlenker_m'))
    gruppen = {'hand': []}
    for ecken, flaechen in teile:
        lo, hi = ecken.min(axis=0), ecken.max(axis=0)
        mitte = (lo + hi) / 2
        seite = 0 if mitte[0] > 0 else 1                       # +x der Hand ist +y des Greifpunkts
        tief = lo[2] < gestell - 0.045
        if tief and max(-lo[1], hi[1]) > lenker_dicke and max(-lo[1], hi[1]) < breite:
            gruppen.setdefault(('finger', seite), []).append((ecken, flaechen))
        elif tief and max(-lo[1], hi[1]) <= lenker_dicke:
            art = 'innen' if abs(mitte[0]) < 0.030 else 'aussen'
            gruppen.setdefault((art, seite), []).append((ecken, flaechen))
        else:
            gruppen['hand'].append((ecken, flaechen))

    def geom(koerper, name, stuecke, ursprung=np.zeros(3), achsen=np.eye(3), rgba=None):
        ecken, flaechen, n = [], [], 0
        for e, f in stuecke:
            ecken.append((e - ursprung) @ achsen)
            flaechen.append(f + n)
            n += len(e)
        m = spec.add_mesh(name=name)
        m.uservert, m.userface = np.vstack(ecken).flatten(), np.vstack(flaechen).flatten()
        g = koerper.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name)
        g.contype, g.conaffinity, g.group, g.rgba = 0, 0, 1, rgba or farbe

    spec.delete(netz)
    geom(hand, 'arm_hand_netz', gruppen['hand'])
    for k, (name, seite) in enumerate(zip(FINGER, (1, -1))):
        if ('finger', k) in gruppen:
            finger = spec.body(name)
            halbe_drehung = np.diag([1.0, 1.0, 1.0] if seite > 0 else [-1.0, -1.0, 1.0])
            ort = np.array(greif.pos, float) + drehung @ [0.0, seite * kin.S_HALF / 1000.0, 0.0]
            geom(finger, name + '_netz', gruppen[('finger', k)], ort, drehung @ halbe_drehung, [0.20, 0.45, 0.80, 1.0])
            for g in finger.geoms:                             # die Kontaktkörper der Finger nur ohne Netz zeigen
                if g.contype:
                    g.group = 0
        for art, punkt in (('innen', innen), ('aussen', aussen)):
            if (art, k) in gruppen:
                ort = np.array([seite * punkt[0], 0.0, gestell + punkt[1]])
                koerper = hand.add_body(name=f'{LENKER}{art}_{k + 1}')
                koerper.pos, koerper.ipos, koerper.explicitinertial = ort, [0.0, 0.0, 0.0], True
                koerper.mass, koerper.inertia = 0.0, [0.0, 0.0, 0.0]
                geom(koerper, koerper.name + '_netz', gruppen[(art, k)], ort)


def lenker_winkel(kin, s):
    """So weit sind die Lenker beim Fingerweg s (mm) gegen den halb offenen Greifer gedreht, rad."""
    return kin.theta(s) - kin.theta(kin.S_HALF)


def _szene_anbauen(spec, szene, werte):
    """Boden, Tisch und Körper des Roboters als feste Quader, dieselben wie in der Bahnplanung.

    Tisch und Fremdes hängen an UMGEBUNG, einem Körper, den nur das Programm bewegt: So fährt der Roboter weg.
    """
    farben = {'tisch': [0.62, 0.46, 0.30, 1.0], 'boden': [0.42, 0.44, 0.47, 1.0]}
    fremd = umgebung.vorhanden()                            # davon weiß die Planung nichts, der Arm muss es selbst sehen
    beweglich = spec.worldbody.add_body(name=UMGEBUNG)
    beweglich.mocap = True
    for quader in umgebung.ohne_eigenen_tisch(szene, fremd):
        geom = (beweglich if quader.name == 'tisch' else spec.worldbody).add_geom(name=SZENE + quader.name, type=mujoco.mjtGeom.mjGEOM_BOX,
                                       size=[v / 2.0 for v in quader.size], pos=list(quader.center),
                                       quat=[math.cos(quader.yaw / 2), 0.0, 0.0, math.sin(quader.yaw / 2)])
        _kontakt(geom, werte, 'tisch', _wert(werte, 'kontakt', 'tisch_reibwert'), 1)
        geom.group, geom.rgba = 2, farben.get(quader.name, [0.80, 0.82, 0.85, 0.35])
    for ding in fremd:
        eigen = ding.name.startswith(umgebung.EIGENER_TISCH)
        geom = beweglich.add_geom(name=SZENE + ding.name if eigen else f'{SZENE}fremd_{ding.name}')
        if hasattr(ding, 'radius'):
            geom.type, geom.size = mujoco.mjtGeom.mjGEOM_CYLINDER, [ding.radius, ding.height / 2, 0.0]
            geom.pos = [ding.x, ding.y, ding.base + ding.height / 2]
        else:
            geom.type, geom.size, geom.pos = mujoco.mjtGeom.mjGEOM_BOX, [v / 2.0 for v in ding.size], list(ding.center)
            geom.quat = [math.cos(ding.yaw / 2), 0.0, 0.0, math.sin(ding.yaw / 2)]
        _kontakt(geom, werte, 'tisch', _wert(werte, 'kontakt', 'tisch_reibwert'), 1)
        blau = [0.45, 0.60, 0.75, 1.0 if hasattr(ding, 'radius') or max(ding.size) < 1.0 else 0.25]
        geom.group, geom.rgba = 2, farben['tisch'] if eigen else blau


def _gegenstaende_anbauen(spec, formen, greifer_cfg, werte):
    """Je Art einige Gegenstände mit freiem Gelenk. Anfangs geparkt: weit weg, ohne Schwerkraft, unsichtbar.

    formen: Maße aus pruefszene.yaml ({art: {form, durchmesser | breite, tiefe, hoehe}}). Die Massen stehen
    in greifer.yaml. Gerechnet wird ein voller Körper mit gleichmäßiger Dichte.
    """
    farben = {'dose': [0.80, 0.15, 0.12, 1.0], 'becher': [0.95, 0.95, 0.92, 1.0], 'schachtel': [0.75, 0.60, 0.35, 1.0]}
    gewicht = greifer_cfg['attrappe']['massen_kg']
    namen, k = {}, 0
    for art, form in formen.items():
        namen[art] = []
        for platz in range(int(_wert(werte, 'gegenstaende', 'plaetze_je_art'))):
            name = f'gegenstand_{art}_{platz + 1}'
            koerper = spec.worldbody.add_body(name=name)
            koerper.pos = parkplatz(k)
            koerper.gravcomp = 1.0
            koerper.add_freejoint(name=name)
            if form['form'] == 'zylinder':
                groesse = [form['durchmesser'] / 2, form['hoehe'] / 2, 0.0]
                art_geom, je_kg = mujoco.mjtGeom.mjGEOM_CYLINDER, traegheit.zylinder(form['durchmesser'] / 2, form['hoehe'])
            else:
                groesse = [form['tiefe'] / 2, form['breite'] / 2, form['hoehe'] / 2]
                art_geom, je_kg = mujoco.mjtGeom.mjGEOM_BOX, traegheit.quader(form['tiefe'], form['breite'], form['hoehe'])
            koerper.explicitinertial = True
            koerper.ipos = [0.0, 0.0, 0.0]
            koerper.mass = float(gewicht[art])
            koerper.inertia = float(gewicht[art]) * np.array(je_kg)
            geom = koerper.add_geom(name=name, type=art_geom, size=groesse)
            _kontakt(geom, werte, 'tisch', _wert(werte, 'kontakt', 'tisch_reibwert'), 0)
            geom.group, geom.rgba = 2, farben.get(art, [0.3, 0.6, 0.4, 1.0])
            namen[art].append(name)
            k += 1
    return namen


def parkplatz(k):
    """Ort für den k-ten Gegenstand, der nicht gebraucht wird: tief unter dem Boden, einzeln."""
    return [0.5 * k, 0.0, -20.0]


def baue_welt(urdf_xml, config, sim, greifer_cfg, szene, kin, werte=None, netze=True):
    """MjSpec mit Arm, Fingern, Szene und Gegenständen. Gibt auch die Namen der Gegenstände je Art zurück."""
    werte = werte if werte is not None else lade_werte()
    spec = baue_spec(urdf_xml, config, sim, werte, netze)
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = float(_wert(werte, 'kontakt', 'impratio'))
    spec.option.noslip_iterations = int(_wert(werte, 'kontakt', 'noslip'))
    spec.option.enableflags |= int(mujoco.mjtEnableBit.mjENBL_PRIMALNOSLIP)
    # Die geparkten Gegenstände sollen die Ansicht nicht vergrößern (Schnittebenen der Kamera).
    spec.stat.extent, spec.stat.center = 1.2, [0.3, 0.0, -0.3]
    for geom in spec.geoms:                                   # Arm gegen Tisch und Gegenstände
        if geom.contype:
            geom.friction = _reibung(werte, _wert(werte, 'kontakt', 'tisch_reibwert'))
    _finger_anbauen(spec, config, greifer_cfg, werte, kin)
    _szene_anbauen(spec, szene, werte)
    return spec, _gegenstaende_anbauen(spec, szene.objects, greifer_cfg, werte)
