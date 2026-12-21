"""Das MuJoCo-Modell des Arms, zur Laufzeit gebaut. Im Repo liegt keine erzeugte Datei.

Je Wert genau eine Quelle:
  URDF (robot_description)   Glieder, Achsen, Kollisionskörper, Netze, Greifpunkt
  sim.yaml der Attrappe       Massen, Schwerpunkte, Reibung, Rotorträgheit, Anschlagsabstand, Takt, Schwerkraft
  motoren.yaml                Grenzen und Übersetzungen, über roboterarm_robstride.joints
  config/mujoco.yaml          nur Neues: Trägheitstensoren, Härte von Anschlägen und Haftreibung

Die Welt von MuJoCo ist der Rahmen arm_base_link, wie in roboterarm_planning.szene. Der Fuß von J1
liegt im Ursprung. Ein Regelgesetz steht hier nicht: MuJoCo bekommt nur das fertige Gelenkmoment
aus FakeMotor.drive_torque(), siehe arm.py.
"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import yaml

NUTZLAST = 'arm_nutzlast'           # Körper am Greifpunkt mit änderbarer Masse, für sim/nutzlast
NUTZLAST_KUGEL = 'arm_nutzlast_kugel'   # nur zum Ansehen: zeigt die Nutzlast in der Ansicht
GREIFPUNKT = 'arm_grasp_point'      # Rahmen des Greifpunkts im URDF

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
