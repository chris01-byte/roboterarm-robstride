"""Was sagt ein Tiefenbild über Tisch und Gegenstand? Ohne Kamera und ohne ROS.

Auf dem Stativ kennt niemand die Lage der Kamera. Sie folgt aus dem Tisch: Er ist die größte Ebene im Bild. In seinem Rahmen
zeigt z nach oben, die Platte liegt bei 0, und der Ursprung ist dort, wo die Bildmitte auf den Tisch trifft. x zeigt von der
Kamera weg, y nach links. Gemessen wird dann mit dem Programm des Arms (roboterarm_nachmessen.messen), nicht mit einem eigenen.
"""
import math
from dataclasses import dataclass

import numpy as np

from roboterarm_nachmessen import messen, tiefe

EBENE = 0.004                   # m, so nah liegen Punkte an der Ebene
AUF_DEM_TISCH = 0.010           # m, so nah an der Platte ist ein Bildpunkt des leeren Tisches richtig gemessen
WEIT = 1.0                      # m, weiter misst die Kamera laut Hersteller nicht zuverlässig
UEBER_TISCH = 0.006             # m, darunter gilt ein Punkt als Tisch (nachmessen.yaml)
GEHOERT_DAZU = 0.012            # m um den Gegenstand: Was dort ist, zählt der Arm zu ihm (umsehen.GEHOERT_DAZU)
ZELLE = 0.005                   # m, so groß sind die Zellen der Karte
RINGE = 0.0, 0.005, 0.010, 0.015, 0.025, 0.040          # m neben dem Gegenstand
BILDER = 4                      # aus so vielen Bildern macht der Arm eines (ablauf.Looker.pictures)
BREIT = 1000                    # Bildpunkte: Feinere Bilder verkleinert halbieren() vor dem Messen
RAND = 4                        # Bildpunkte: Reicht der Gegenstand so nah an den Bildrand, ist er wohl abgeschnitten


@dataclass(frozen=True)
class Linse:
    """Werkswerte der Tiefenkamera in einer Auflösung."""
    breite: int
    hoehe: int
    fx: float
    fy: float
    cx: float
    cy: float

    def punkte(self, tiefe):
        """Alle Punkte mit Messwert (n, 3) im Rahmen der Kamera: x rechts, y unten, z nach vorn, m."""
        v, u = np.nonzero((tiefe > 0) & (tiefe < WEIT))
        z = tiefe[v, u]
        return np.column_stack([(u - self.cx) / self.fx * z, (v - self.cy) / self.fy * z, z])

    def bildpunkt(self, p):
        """(u, v) für Punkte vor der Kamera."""
        return self.fx * p[:, 0] / p[:, 2] + self.cx, self.fy * p[:, 1] / p[:, 2] + self.cy


@dataclass(frozen=True)
class Tisch:
    """Wie die Kamera zum Tisch steht. lage: 4 x 4, vom Rahmen der Kamera in den des Tisches."""
    lage: np.ndarray
    abstand: float              # m in Blickrichtung bis zur Platte
    neigung: float              # Grad, so weit blickt sie nach unten
    anteil: float               # so viele der Punkte liegen auf der Platte

    def punkte(self, p):
        return p @ self.lage[:3, :3].T + self.lage[:3, 3]


def tisch_finden(p, rng=None):
    """Die größte Ebene, oder None."""
    rng = rng or np.random.default_rng(0)
    if len(p) < 1000:
        return None
    wenig = p[rng.choice(len(p), min(len(p), 20000), replace=False)]
    beste = 0, None
    for _ in range(300):
        a, b, c = wenig[rng.choice(len(wenig), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        nah = np.abs((wenig - a) @ n) < EBENE
        beste = max(beste, (int(nah.sum()), tuple(np.append(n, a @ n))), key=lambda x: x[0])
    n, d = np.array(beste[1][:3]), beste[1][3]
    for _ in range(3):                                          # genauer mit allen, die nahe liegen
        nah = wenig[np.abs(wenig @ n - d) < EBENE]
        mitte = nah.mean(axis=0)
        n = np.linalg.svd(nah - mitte, full_matrices=False)[2][2]
        d = mitte @ n
    if d > 0:                                                   # die Senkrechte zeigt vom Tisch zur Kamera
        n, d = -n, -d
    if -n[2] < math.sin(math.radians(5.0)):
        return None                                             # sie sieht fast an der Ebene entlang
    abstand = d / n[2]
    vorn = np.array([0.0, 0.0, 1.0]) - n[2] * n                 # die Blickrichtung, flach auf den Tisch gelegt
    if np.linalg.norm(vorn) < 0.05:
        vorn = np.array([0.0, -1.0, 0.0]) + n[1] * n            # sie blickt senkrecht hinunter: oben im Bild ist vorn
    vorn /= np.linalg.norm(vorn)
    lage = np.eye(4)
    lage[:3, :3] = np.vstack([vorn, np.cross(n, vorn), n])
    lage[:3, 3] = -lage[:3, :3] @ [0.0, 0.0, abstand]
    return Tisch(lage, float(abstand), math.degrees(math.asin(-n[2])), beste[0] / len(wenig))


def leerer_tisch(bilder, linse):
    """Was misst sie auf einem leeren Tisch? bilder: (n, h, w) m. (Tisch oder None, Werte aus der Mitte des Bildes)

    gesehen: Anteil der Bildpunkte mit Messwert. richtig: Anteil, der auch auf der Platte liegt. rauschen: wie sehr ein Bildpunkt
    von Bild zu Bild schwankt. uneben: wie weit das gemittelte Bild von einer Ebene abweicht, ein_bild: dasselbe für ein einzelnes.
    """
    h, w = bilder.shape[1:]
    fenster = np.zeros((h, w), bool)
    fenster[h // 4:3 * h // 4, w // 4:3 * w // 4] = True
    mittel = mitteln(bilder)
    werte = {'gesehen': float((bilder[:, fenster] > 0).mean())}
    tisch = tisch_finden(linse.punkte(mittel))
    if tisch is None:
        return None, werte

    def daneben(bild):
        z = np.abs(tisch.punkte(linse.punkte(np.where(fenster, bild, 0.0)))[:, 2])
        return z[z < AUF_DEM_TISCH]
    z = daneben(mittel)
    werte.update(abstand_mm=1000 * tisch.abstand, neigung_grad=tisch.neigung, richtig=float(len(z) / fenster.sum()))
    immer = fenster & (bilder > 0).all(axis=0)
    if len(bilder) > 1 and len(z) and immer.sum() > 1000:
        werte.update(rauschen_mm=1000 * float(np.median(bilder[:, immer].std(axis=0, ddof=1))),
                     uneben_mm=1000 * float(np.percentile(z, 68)), ein_bild_mm=1000 * float(np.percentile(daneben(bilder[0]), 68)))
    return tisch, werte


def mitteln(bilder):
    """Ein Bild aus mehreren, wie am Arm (ablauf.Looker.pictures): Ein Bildpunkt zählt, wenn ihn die meisten Bilder haben."""
    da = (bilder > 0).sum(axis=0) * 2 > len(bilder)
    werte = np.where(da, np.where(bilder > 0, bilder, np.nan), 0.0)
    return np.nanmedian(werte, axis=0)


def halbieren(bild, linse):
    """Fasst je 2 x 2 Bildpunkte zusammen: (Bild, Linse). So groß wie die Bilder, mit denen der Arm bisher rechnet.

    Bei 1 mm Rauschen aus 20 cm maß er eine Schachtel aus 30 cm in 1280 x 800 um 4,9 mm zu breit, zusammengefasst um 1,4 mm. An einer
    Kante, wo die vier verschieden weit weg sind, bleibt eine Lücke. Verwischte Ränder (negativ, tiefe.trim) zählen nicht mit.
    """
    h, w = bild.shape[0] // 2, bild.shape[1] // 2
    vier = bild[:2 * h, :2 * w].reshape(h, 2, w, 2).transpose(0, 2, 1, 3).reshape(h, w, 4)
    da = (vier > 0).sum(axis=2)
    mitte = np.maximum(vier, 0.0).sum(axis=2) / np.maximum(da, 1)
    sprung = np.where(vier > 0, np.abs(vier - mitte[..., None]), 0.0).max(axis=2) > 0.004 + 0.03 * mitte
    return np.where((da >= 3) & ~sprung, mitte, 0.0), Linse(w, h, linse.fx / 2, linse.fy / 2, (linse.cx - 0.5) / 2, (linse.cy - 0.5) / 2)


def fuer_den_arm(bilder, linse, saum):
    """(Bild, Linse): ein Bild aus mehreren, ohne die verschmierten Ränder (tiefe.trim) und so fein, wie der Arm sie braucht."""
    kamera = tiefe.DepthCamera(linse.breite, linse.hoehe, linse.fx, linse.fy, linse.cx, linse.cy, 0.0, WEIT, 0.0, 0.0, 0.0)
    bild = tiefe.trim(kamera, mitteln(bilder[:BILDER]), saum)
    return halbieren(bild, linse) if linse.breite > BREIT else (bild, linse)


def gegenstand(bilder, linse, tisch, art, cfg):
    """Misst mit dem Programm des Arms, was in der Bildmitte steht: messen.Measurement, je eines aus BILDER Bildern, davon die Mitte."""
    if abgeschnitten(bilder[0], linse, tisch):
        return messen.Measurement(False, ABGESCHNITTEN)
    teile = [bilder[i:i + BILDER] for i in range(0, max(1, len(bilder) - BILDER + 1), BILDER)]
    alle = []
    for teil in teile:
        bild, l = fuer_den_arm(teil, linse, cfg['messen']['saum'])
        alle.append(messen.measure(tisch.punkte(l.punkte(bild)), (0.0, 0.0), art, cfg, z_guess=0.0))
    gut = [m for m in alle if m.ok]
    return messen.median_of(gut) if len(gut) > len(alle) / 2 else next(m for m in alle if not m.ok)


ABGESCHNITTEN = 'ragt aus dem Bild'


def abgeschnitten(bild, linse, tisch):
    """Reicht etwas, das auf dem Tisch steht, bis an den Bildrand? Von einer hohen Flasche fehlte dann oben ein Stück."""
    aussen = np.ones(bild.shape, bool)
    aussen[RAND:-RAND, RAND:-RAND] = False
    p = tisch.punkte(linse.punkte(np.where(aussen, bild, 0.0)))
    return int(((p[:, 2] > 0.02) & (np.hypot(p[:, 0], p[:, 1]) < 0.15)).sum()) > 5 * RAND


def neben(xy, m, art):
    """So weit liegen Punkte (n, 2) außerhalb des gemessenen Gegenstands, m."""
    ab = xy - m.center[:2]
    if art != 'schachtel':
        return np.hypot(*ab.T) - m.width / 2
    lang = np.array([math.cos(m.yaw), math.sin(m.yaw)])
    quer = np.array([-lang[1], lang[0]])
    d = np.column_stack([np.abs(ab @ lang) - m.length / 2, np.abs(ab @ quer) - m.width / 2])
    return np.hypot(*np.maximum(d, 0.0).T) + np.minimum(d.max(axis=1), 0.0)


def geister(bild, linse, tisch, m, art, rauschen=0.0):
    """Punkte in der Luft neben dem Gegenstand, wo nichts steht. Der Arm hielte sie für Hindernisse.

    (Zellen der Karte mit solchen Punkten, Punkte je 1000 Punkte auf dem Gegenstand). rauschen: m, so sehr schwankt der leere Tisch
    in diesem Bild, das zählt nicht.
    """
    p = tisch.punkte(linse.punkte(bild))
    p = p[(p[:, 2] > max(UEBER_TISCH, 4 * rauschen)) & (p[:, 2] < m.height + 0.05)]
    weit = neben(p[:, :2], m, art)
    luft = p[(weit > GEHOERT_DAZU) & (weit < 0.15)]
    if not len(luft):
        return 0, 0.0
    zellen, oft = np.unique(np.floor(luft / ZELLE).astype(int), axis=0, return_counts=True)
    return int((oft >= 2).sum()), 1000.0 * len(luft) / max(1, int((weit <= GEHOERT_DAZU).sum()))


def raender(bild, linse, tisch, m, art):
    """Welcher Anteil der freien Platte ist dicht neben dem Gegenstand zu sehen? Je Ring aus RINGE, links und rechts im Bild.

    Kameras mit zwei Augen haben dort Lücken: Was nur ein Auge sieht, messen sie nicht.
    """
    halb = max(m.width, m.length) / 2 + RINGE[-1]
    g = np.arange(-halb, halb + 1e-9, 0.002)
    xy = np.stack(np.meshgrid(g, g, indexing='ij'), axis=-1).reshape(-1, 2) + m.center[:2]
    weit = neben(xy, m, art)
    xy, weit = xy[(weit > 0) & (weit < RINGE[-1])], weit[(weit > 0) & (weit < RINGE[-1])]
    auge, frei = tisch.lage[:3, 3], np.ones(len(xy), bool)
    for teil in np.linspace(0.02, 0.98, 60):                    # verdeckt ihn der Gegenstand selbst?
        q = np.column_stack([xy, np.zeros(len(xy))]) * (1 - teil) + auge * teil
        frei &= ~((q[:, 2] < m.height) & (neben(q[:, :2], m, art) < 0.0))
    p = (np.column_stack([xy, np.zeros(len(xy))]) - tisch.lage[:3, 3]) @ tisch.lage[:3, :3]
    u, v = linse.bildpunkt(p)
    im_bild = frei & (u >= 0) & (u < linse.breite - 1) & (v >= 0) & (v < linse.hoehe - 1)
    ist = np.zeros(len(xy))
    ist[im_bild] = bild[np.rint(v[im_bild]).astype(int), np.rint(u[im_bild]).astype(int)]
    gesehen = (ist > 0) & (np.abs(ist - p[:, 2]) < 0.015)
    mitte = linse.bildpunkt((np.array([[*m.center[:2], 0.0]]) - tisch.lage[:3, 3]) @ tisch.lage[:3, :3])[0][0]
    aus = {}
    for seite, dort in (('links', u < mitte), ('rechts', u >= mitte)):
        ringe = [im_bild & dort & (weit > a) & (weit <= b) for a, b in zip(RINGE, RINGE[1:])]
        aus[seite] = [round(float(gesehen[r].mean()), 2) if r.sum() >= 10 else None for r in ringe]
    return aus


def wo_steht_etwas(bild, linse, tisch, umkreis=0.4):
    """(vor, links) in m von der Bildmitte aus: Dort steht das meiste, was höher als 2 cm ist. None: nichts."""
    p = tisch.punkte(linse.punkte(bild))
    p = p[(p[:, 2] > 0.02) & (p[:, 2] < 0.35) & (np.hypot(p[:, 0], p[:, 1]) < umkreis)]
    return tuple(float(v) for v in np.median(p[:, :2], axis=0)) if len(p) > 300 else None


def gesehen(bild, linse, tisch, m, art):
    """Welchen Anteil der Seite, die zu ihr zeigt, misst die Kamera? Nur unten, dort greifen die Finger.

    Sie hat zwei Augen und kein eigenes Licht: Was glatt und einfarbig ist, sieht in beiden gleich aus und bleibt leer.
    """
    s = np.linspace(-1.0, 1.0, 180, endpoint=False)
    if art == 'schachtel':
        lang = np.array([math.cos(m.yaw), math.sin(m.yaw)])
        quer = np.array([-lang[1], lang[0]])
        seiten = [(n, n * weit / 2 + np.outer(0.45 * s, d * breit)) for n, weit, d, breit in (
            (lang, m.length, quer, m.width), (-lang, m.length, quer, m.width), (quer, m.width, lang, m.length), (-quer, m.width, lang, m.length))]
        n = np.vstack([np.tile(n, (len(s), 1)) for n, _ in seiten])
        fuss = np.vstack([f for _, f in seiten])
    else:
        n = np.column_stack([np.cos(math.pi * s), np.sin(math.pi * s)])
        fuss = n * m.width / 2
    richtig = alle = 0
    for hoch in np.linspace(0.1, 0.5, 20) * m.height:
        p = np.column_stack([fuss + m.center[:2], np.full(len(fuss), hoch)])
        hin = tisch.lage[:3, 3] - p
        vorn = np.einsum('ij,ij->i', n, hin[:, :2]) > 0.35 * np.linalg.norm(hin, axis=1)
        q = (p[vorn] - tisch.lage[:3, 3]) @ tisch.lage[:3, :3]
        u, v = (np.rint(x).astype(int) for x in linse.bildpunkt(q))
        da = (u >= 0) & (u < linse.breite) & (v >= 0) & (v < linse.hoehe)
        ist = bild[v[da], u[da]]
        richtig += int(((ist > 0) & (np.abs(ist - q[da, 2]) < 0.010)).sum())
        alle += int(da.sum())
    return richtig / max(1, alle)


def nur_der_tisch(bild, linse, tisch, umkreis):
    """Das Bild ohne alles, was weiter weg ist: Von der Wohnung kommt so nichts in die Datei."""
    v, u = np.nonzero((bild > 0) & (bild < WEIT))
    p = tisch.punkte(linse.punkte(bild))
    da = (np.hypot(p[:, 0], p[:, 1]) < umkreis) & (p[:, 2] > -0.03) & (p[:, 2] < 0.35)
    aus = np.zeros_like(bild)
    aus[v[da], u[da]] = bild[v[da], u[da]]
    return aus
