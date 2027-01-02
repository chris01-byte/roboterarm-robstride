#!/usr/bin/env python3
"""Prüft die Gelenkgrenzen am CAD: wie weit dreht jedes Gelenk, bis sein Glied das Nachbarglied berührt?

MoveIt prüft benachbarte Glieder nicht gegeneinander (SRDF: Adjacent), die eigene Bahnprüfung nur gegen
die Szene. Ob etwa der Unterarm in den Oberarm klappt, verhindern allein die Gelenkgrenzen. Dieses Werkzeug
misst deshalb in voller Auflösung der STEP-Datei, ab welchem Winkel sich die beiden Glieder eines Gelenks
berühren, und vergleicht das mit den Grenzen in build_model.py (= contracts/gelenke.md).

Je Gelenk:
  1. Punkte im Abstand von etwa SPACING auf alle Teile von Eltern- und Kindglied legen, im Gliedrahmen.
  2. Was bei den meisten von 15 Winkeln im Vertragsbereich enger als NAH beieinanderliegt, ist die
     Lagerung des Gelenks selbst (drehsymmetrisch, bei jedem Winkel gleich) und zählt nicht. Ein echter
     Anschlag ist im Vertragsbereich weit weg und nähert sich erst an der Grenze. Die Mehrheit statt
     "jedes Mal", weil der nächste Nachbar in einer Punktwolke zufällig etwas weiter weg liegen kann.
  3. Das Gelenk in STEP-Schritten über den Vertragsbereich hinaus drehen und den kleinsten Abstand der
     übrigen Punkte messen, dazu die Teile, die sich am nächsten kommen.

Danach dasselbe gegen das übernächste Glied, etwa Oberarm gegen Basis bei J2. Dieses Paar prüft zwar die
Bahnplanung, aber nur bis zur Grenze. Der Treiber lässt noch ein paar Grad dahinter zu, und auch dort darf
nichts berühren. Das Gelenk dazwischen läuft dabei in SCHRITTE Stellungen über seinen ganzen Bereich. Hier gibt
es keine gemeinsame Lagerung, deshalb zählt jeder Punkt.

Der gemessene Abstand zweier Punktwolken liegt bis etwa SPACING / 2 über dem wahren Abstand der Flächen.
Unter BERUEHRT gilt deshalb als Berührung. Über NAH misst das Verfahren nichts Genaueres: Was im
Vertragsbereich näher war, zählt als Lagerung, also liegt der kleinste gemeldete Abstand dort bei etwa NAH.

Neben <out.json> mit allen Verläufen schreibt es grenzen_cad.json, nur die Berührwinkel. Die liegt im Paket
roboterarm_description, und test_model.py hält die Grenzen davor.

usage: python -I grenzen_pruefen.py <measure_dir> [<out.json>] [j4,j6]   (measure_dir von measure_step.py)
"""
import json
import math
import sys
from datetime import date
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_model as bm  # noqa: E402

SPACING = 1.5       # mm zwischen den Punkten auf den Flächen
NAH = 3.0           # mm: so nah in den meisten Referenzstellungen = Lagerung des Gelenks
MEISTENS = 0.6      # Anteil der Referenzstellungen
REFERENZEN = 15     # Referenzstellungen im Vertragsbereich
BERUEHRT = 1.0      # mm: darunter berühren sich die Glieder
STEP = 0.5          # Grad
WEITER = 60.0       # Grad: so weit über den Vertragsbereich hinaus wird gedreht
SCHRITTE = 9        # Stellungen des Gelenks dazwischen bei der Prüfung gegen das übernächste Glied
DAHINTER = 12.0     # Grad: so weit über den Vertragsbereich hinaus wird gegen das übernächste Glied gedreht


def sample(triangles, spacing, rng):
    """Ecken und zufällige Punkte auf den Dreiecken, etwa einer je spacing²."""
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    total = area.sum()
    if total <= 0:
        return np.zeros((0, 3))
    n = int(total / spacing ** 2) + 1
    k = rng.choice(len(triangles), n, p=area / total)
    u, v = rng.random(n), rng.random(n)
    f = u + v > 1
    u[f], v[f] = 1 - u[f], 1 - v[f]
    inside = a[k] + u[:, None] * (b[k] - a[k]) + v[:, None] * (c[k] - a[k])
    corners = np.unique(np.round(triangles.reshape(-1, 3), 3), axis=0)
    return np.vstack([corners, inside])


def link_cloud(src, index, link, to_link, rng):
    """Punkte aller Teile eines Glieds im Gliedrahmen, mm, und die Teilenummer jedes Punkts."""
    d = np.load(f'{src}/link_{index}.npz')
    names = [str(n) for n in d['names']]
    counts = d['counts']
    vo = np.concatenate([[0], np.cumsum(counts[:, 0])])
    to = np.concatenate([[0], np.cumsum(counts[:, 1])])
    verts = to_link(link, d['V'].astype(float))
    pts, part = [], []
    for k in range(len(names)):
        tri = verts[vo[k]:vo[k + 1]][d['T'][to[k]:to[k + 1]]]     # T zählt je Teil, wie in build_model.py
        p = sample(tri, SPACING, rng)
        pts.append(p)
        part.append(np.full(len(p), k))
    return np.vstack(pts), np.concatenate(part), names


def short(name):
    """Letzter sprechender Teil eines STEP-Pfads."""
    parts = [p for p in name.split(' / ') if p]
    return parts[-1] if parts else name


def check_joint(j, parent, child, xyz, axis, src, to_link, rng, index):
    P, p_part, p_names = link_cloud(src, index, parent, to_link, rng)
    C, c_part, c_names = link_cloud(src, index + 1, child, to_link, rng)
    lo, hi = float(j['lower']), float(j['upper'])
    refs = np.linspace(lo, hi, REFERENZEN + 2)[1:-1]

    tree_p = cKDTree(P)
    near_c = np.zeros(len(C), int)
    near_p = np.zeros(len(P), int)
    for q in refs:
        cq = placed(C, xyz, axis, q)
        d_c, _ = tree_p.query(cq, distance_upper_bound=NAH)
        near_c += np.isfinite(d_c)
        d_p, _ = cKDTree(cq).query(P, distance_upper_bound=NAH)
        near_p += np.isfinite(d_p)
    keep_c = near_c < MEISTENS * len(refs)         # meist weiter weg: keine Lagerung
    keep_p = near_p < MEISTENS * len(refs)
    Pf, Cf = P[keep_p], C[keep_c]
    pf_part, cf_part = p_part[keep_p], c_part[keep_c]
    tree = cKDTree(Pf)

    angles = np.arange(lo - WEITER, hi + WEITER + 1e-9, STEP)
    dist, pair = [], []
    for q in angles:
        d, i = tree.query(placed(Cf, xyz, axis, q))
        k = int(np.argmin(d))
        dist.append(float(d[k]))
        pair.append((short(c_names[cf_part[k]]), short(p_names[pf_part[i[k]]])))
    dist = np.array(dist)

    def reach(start, direction, limit_mm):
        """Letzter Winkel ab start in direction, bis zu dem der Abstand stets >= limit_mm bleibt."""
        idx = int(round((start - angles[0]) / STEP))
        last = None
        while 0 <= idx < len(angles):
            if dist[idx] < limit_mm:
                return last, angles[idx], pair[idx]
            last = angles[idx]
            idx += direction
        return last, None, None

    mid = 0.5 * (lo + hi)
    inside = (angles >= lo - 1e-9) & (angles <= hi + 1e-9)
    worst = int(np.argmin(np.where(inside, dist, np.inf)))
    free_lo, touch_lo, pair_lo = reach(mid, -1, BERUEHRT)
    free_hi, touch_hi, pair_hi = reach(mid, +1, BERUEHRT)
    at = {q: float(dist[int(round((q - angles[0]) / STEP))]) for q in (lo, hi)}
    return dict(
        joint=j['name'], parent=parent, child=child, vertrag=[lo, hi],
        punkte=dict(eltern=int(len(P)), kind=int(len(C)), lagerung_eltern=int((~keep_p).sum()),
                    lagerung_kind=int((~keep_c).sum())),
        engster_im_vertrag=dict(winkel=float(angles[worst]), abstand_mm=round(float(dist[worst]), 2),
                                teile=list(pair[worst])),
        abstand_an_grenze_mm={'unten': round(at[lo], 2), 'oben': round(at[hi], 2)},
        beruehrt_unten=None if touch_lo is None else dict(winkel=float(touch_lo), teile=list(pair_lo)),
        beruehrt_oben=None if touch_hi is None else dict(winkel=float(touch_hi), teile=list(pair_hi)),
        frei_bis=[free_lo, free_hi],
        gedreht=[float(angles[0]), float(angles[-1])],
        verlauf_unten=[[float(a), round(float(d), 2)] for a, d in zip(angles, dist) if lo - 8 <= a <= lo + 4],
        verlauf_oben=[[float(a), round(float(d), 2)] for a, d in zip(angles, dist) if hi - 4 <= a <= hi + 8],
    )


def check_far(j, between, far, child, joints, src, to_link, rng, index):
    """Ab welchem Winkel berührt das Kindglied von j das übernächste Glied far, mit dem Gelenk between dazwischen?"""
    F, f_part, f_names = link_cloud(src, index - 1, far, to_link, rng)
    C, c_part, c_names = link_cloud(src, index + 1, child, to_link, rng)
    tree = cKDTree(F)
    lo, hi = float(j['lower']), float(j['upper'])
    out = {}
    for seite, grenze, richtung in (('unten', lo, -1), ('oben', hi, +1)):
        winkel = grenze + richtung * np.arange(-4.0, DAHINTER + 1e-9, STEP)
        verlauf, erste = [], None
        for q in winkel:
            bester = (np.inf, None, None)
            for zwischen in np.linspace(between['lower'], between['upper'], SCHRITTE):
                punkte = placed(placed(C, *joints[j['name']], q), *joints[between['name']], zwischen)
                d, i = tree.query(punkte, distance_upper_bound=60.0)
                k = int(np.argmin(d))
                if d[k] < bester[0]:
                    bester = (float(d[k]), [short(c_names[c_part[k]]), short(f_names[f_part[i[k]]])], float(zwischen))
            verlauf.append([float(q), None if bester[1] is None else round(bester[0], 2)])
            if erste is None and bester[0] < BERUEHRT:
                erste = dict(winkel=float(q), teile=bester[1], **{between['name']: round(bester[2], 1)})
        out['beruehrt_' + seite], out['verlauf_' + seite] = erste, verlauf
    return dict(glied=far, dazwischen=between['name'], gedreht=[lo - DAHINTER, hi + DAHINTER], **out)


def placed(points, xyz, axis, q):
    """Punkte des Kindglieds im Rahmen des Elternglieds, Gelenk auf q Grad."""
    return xyz + points @ bm.rot(axis, math.radians(q)).T


def kurz(results, quelle):
    """Nur die Berührwinkel, für config/grenzen_cad.json."""
    def seite(r, name, schluessel):
        b = r['beruehrt_' + name]
        return None if b is None else b[schluessel]

    def angaben(r):
        return {'beruehrt_unten': seite(r, 'unten', 'winkel'), 'beruehrt_oben': seite(r, 'oben', 'winkel'),
                'teile_unten': seite(r, 'unten', 'teile'), 'teile_oben': seite(r, 'oben', 'teile'), 'gedreht': r['gedreht']}
    gelenke = []
    for r in results:
        g = {'gelenk': r['joint'], **angaben(r)}
        if 'uebernaechstes' in r:
            f = r['uebernaechstes']
            g['uebernaechstes'] = {'glied': f['glied'], 'dazwischen': f['dazwischen'], **angaben(f)}
        gelenke.append(g)
    return {'quelle': f'tools/cad/grenzen_pruefen.py an hardware/cad/{quelle}, {date.today():%d.%m.%Y}',
            'bedeutung': 'Winkel in Grad, bei dem das Glied eines Gelenks sein Nachbarglied erstmals berührt, unter uebernaechstes '
                         'das Glied davor, mit dem Gelenk dazwischen in jeder Stellung; null: bis zum Ende von gedreht keine Berührung',
            'gelenke': gelenke}


def main():
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else None
    only = set(sys.argv[3].split(',')) if len(sys.argv) > 3 else None
    ref = json.load(open(src + '/cad_reference.json', encoding='utf-8'))
    axis_cad, origin_cad, r_cad = bm.cad_frames(ref)

    def to_link(link, pts_file):
        return (np.atleast_2d(pts_file) @ bm.FILE_TO_ARM.T - origin_cad[link]) @ r_cad[link]

    rng = np.random.default_rng(0)
    results = []
    joints = {j['name']: (r_cad[parent].T @ (origin_cad[child] - origin_cad[parent]), r_cad[parent].T @ axis_cad[j['name']])
              for j, parent, child in zip(bm.JOINTS, bm.LINKS[:-1], bm.LINKS[1:])}
    for k, (j, parent, child) in enumerate(zip(bm.JOINTS, bm.LINKS[:-1], bm.LINKS[1:])):
        if only and j['name'] not in only:
            continue
        r = check_joint(j, parent, child, *joints[j['name']], src, to_link, rng, k)
        results.append(r)
        bu, bo = r['beruehrt_unten'], r['beruehrt_oben']
        print(f"{r['joint']}: Vertrag {r['vertrag'][0]:+.0f} bis {r['vertrag'][1]:+.0f} Grad | "
              f"Abstand an der Grenze unten {r['abstand_an_grenze_mm']['unten']:.1f} mm, "
              f"oben {r['abstand_an_grenze_mm']['oben']:.1f} mm | engster im Vertrag "
              f"{r['engster_im_vertrag']['abstand_mm']:.1f} mm bei {r['engster_im_vertrag']['winkel']:+.1f} Grad", flush=True)
        print(f"    berührt unten: {'nicht bis ' + format(r['gedreht'][0], '+.0f') if bu is None else format(bu['winkel'], '+.1f') + ' Grad ' + ' gegen '.join(bu['teile'])}")
        print(f"    berührt oben:  {'nicht bis ' + format(r['gedreht'][1], '+.0f') if bo is None else format(bo['winkel'], '+.1f') + ' Grad ' + ' gegen '.join(bo['teile'])}")
        if k:
            f = r['uebernaechstes'] = check_far(j, bm.JOINTS[k - 1], bm.LINKS[k - 1], child, joints, src, to_link, rng, k)
            for seite, ende in (('unten', f['gedreht'][0]), ('oben', f['gedreht'][1])):
                b = f['beruehrt_' + seite]
                print(f"    gegen {f['glied']} {seite}: " + (f'nicht bis {ende:+.0f}' if b is None else
                      f"{b['winkel']:+.1f} Grad {' gegen '.join(b['teile'])}, {f['dazwischen']} auf {b[f['dazwischen']]:+.0f}"), flush=True)
    if out:
        Path(out).write_text(json.dumps(results, indent=1, ensure_ascii=False), encoding='utf-8')
        if not only:
            Path(out).with_name('grenzen_cad.json').write_text(
                json.dumps(kurz(results, ref['source']), indent=1, ensure_ascii=False) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
