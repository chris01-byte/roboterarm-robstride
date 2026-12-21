"""Trägheitstensoren der Glieder als Annahme, gerechnet aus den Kollisionskörpern des URDF.

Das URDF hat keine Massen und keine Trägheit. Gemessen ist keine Trägheit. Diese Rechnung
liefert eine Annahme für config/mujoco.yaml:

  - Jedes Glied besteht aus seinen Quadern und Zylindern im URDF, mit gleichmäßiger Dichte.
    Überlappungen zählen doppelt.
  - Der Tensor gilt um den Schwerpunkt dieser Körper, in den Achsen des Glieds, je kg Masse.
  - MuJoCo setzt ihn um den Schwerpunkt aus sim.yaml und nimmt ihn mal der Masse aus sim.yaml.

Aufruf, gibt die Zeilen für mujoco.yaml aus:

    python3 -m roboterarm_mujoco.traegheit roboterarm.urdf
"""
import math
import sys
import xml.etree.ElementTree as ET

import numpy as np


def _rot(axis, angle):
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], float)
    return np.eye(3) + s * k + (1 - c) * (k @ k)


def _rpy(r, p, y):
    return _rot((0, 0, 1), y) @ _rot((0, 1, 0), p) @ _rot((1, 0, 0), r)


def quader(a, b, c):
    """Hauptträgheiten eines vollen Quaders je kg, m²."""
    return [(b * b + c * c) / 12.0, (a * a + c * c) / 12.0, (a * a + b * b) / 12.0]


def zylinder(r, h):
    """Hauptträgheiten eines vollen Zylinders um z je kg, m²."""
    quer = (3 * r * r + h * h) / 12.0
    return [quer, quer, r * r / 2.0]


def _koerper(geometry):
    """Volumen und Trägheit je kg um den eigenen Schwerpunkt, in eigenen Achsen. None: keine Form."""
    box = geometry.find('box')
    if box is not None:
        a, b, c = (float(v) for v in box.get('size').split())
        return a * b * c, np.diag(quader(a, b, c))
    cyl = geometry.find('cylinder')
    if cyl is not None:
        r, h = float(cyl.get('radius')), float(cyl.get('length'))
        return math.pi * r * r * h, np.diag(zylinder(r, h))
    sphere = geometry.find('sphere')
    if sphere is not None:
        r = float(sphere.get('radius'))
        return 4.0 / 3.0 * math.pi * r ** 3, np.eye(3) * 0.4 * r * r
    return None


def je_kg(urdf_xml, link_name):
    """Trägheitstensor je kg um den Schwerpunkt der Kollisionskörper: [ixx, iyy, izz, ixy, ixz, iyz] in m²."""
    root = ET.fromstring(urdf_xml)
    link = next(link for link in root.findall('link') if link.get('name') == link_name)
    teile = []
    for col in link.findall('collision'):
        form = _koerper(col.find('geometry'))
        if form is None:
            continue
        origin = col.find('origin')
        xyz = np.array([float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()])
        rpy = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()]
        volumen, eigen = form
        rot = _rpy(*rpy)
        teile.append((volumen, xyz, rot @ eigen @ rot.T))
    if not teile:
        raise ValueError(f'{link_name}: keine Kollisionskörper')
    gesamt = sum(v for v, _, _ in teile)
    mitte = sum(v * p for v, p, _ in teile) / gesamt
    tensor = np.zeros((3, 3))
    for volumen, p, eigen in teile:
        anteil = volumen / gesamt                      # Masse dieses Körpers je kg Glied
        d = p - mitte
        tensor += anteil * (eigen + (d @ d) * np.eye(3) - np.outer(d, d))
    return [float(tensor[0, 0]), float(tensor[1, 1]), float(tensor[2, 2]),
            float(tensor[0, 1]), float(tensor[0, 2]), float(tensor[1, 2])]


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    urdf = open(argv[0], encoding='utf-8').read()
    names = [link.get('name') for link in ET.fromstring(urdf).findall('link') if link.find('collision') is not None]
    for name in names:
        werte = ', '.join(f'{v:.4e}' for v in je_kg(urdf, name))
        print(f'  {name}: {{wert: [{werte}], vermerk: Annahme}}')


if __name__ == '__main__':
    main()
