"""Wohin sieht die Handkamera als Nächstes? Ohne ROS.

Der Arm darf hinter der Kante nur dorthin, wo die Kamera freien Raum gesehen hat (roboterarm_planning.karte). Also sieht er
sich um, bis er den Raum kennt, den der Griff braucht. Jeder Blick wird so gewählt, dass er möglichst viel vom noch
Unbekannten zeigt. Beim ersten ist hinter der Kante alles gesperrt, der Arm bleibt also davor. Die nächsten dürfen schon in
den freien Teil hinein. So geht es an jeder Fläche gleich, ob Couchtisch oder Küchenzeile, voll oder leer.

Die Haltungen dafür kommen aus einem festen Vorrat (config/blicke.txt, geschrieben von tools/nachmessen/blicke.py). Sie zu
jeder Fläche neu zu berechnen, dauerte 12 bis 20 s und fand oft keine, bei der der Arm vor der Kante bleibt.
"""
import math
from collections import Counter
from dataclasses import dataclass, field, replace

import numpy as np
from scipy import ndimage

from roboterarm_planning import erreichbar, flaeche, griff, griffablauf, griffmeldung, szene
from roboterarm_planning import karte as karten
from roboterarm_planning.koerper_pruefen import umriss
from roboterarm_planning.pruefung import check_path, clearances, duenner, fill_in, held_surface

from . import blick, kuenstlich, messen
from .tiefe import box_hits

# So viel Raum hinter der Kante braucht der Arm für einen Griff, m, um die Stelle herum: 103 Griffe an Flächen von 0,55 bis
# 0,94 m belegten bis 4 cm dahinter, 18 cm nach außen, 10 cm nach innen und 22 cm in die Höhe (26.12.2026).
HINTER, AUSSEN, INNEN, HOCH = 0.06, 0.18, 0.12, 0.24
WENIG = 0.15                    # ein Blick, der weniger vom Fehlenden zeigt, lohnt die Fahrt nicht
JE_RAD = 0.1                    # so viel mehr muss ein Blick zeigen, wenn sich ein Gelenk dafür 1 rad weiter dreht, 2,5 s Fahrt
LUFT = 0.0125                   # m um den Arm in der Haltung, etwas mehr als seine Bahnen lassen (ablauf.ABSTAND)
# m: So weit neben dem Griffweg muss alles gesehen sein. Zu Belegtem bleiben 10 mm, hier reichen die direkten Nachbarn der
# Zellen, durch die er fährt, ohne die acht über Eck. Mit 10 mm fehlten am Ende oft ein, zwei Zellen, denen er gar nicht nahe
# kommt, und mit den acht am tiefsten Platz der Griffserie (27.12.2026).
LUFT_UNGESEHEN = 0.005
WANDERT = 0.010                 # m: So weit seitlich kommt der Roboter beim Zurückfahren höchstens ab, HomeMy rechnet mit 5 mm
UNGEFAEHR = 0.045, 0.12         # m, Halbmesser und Höhe, die ein Gegenstand haben könnte, solange er nicht vermessen ist
BLICKE = 10                     # öfter sieht der Arm für einen Griff nicht hin, meist reichen zwei oder drei
# Fehlen dann auf dem Weg nur noch so viele Zellen, lohnen sich noch so viele Blicke: Jeder zeigte zuletzt mindestens die Hälfte davon. Mit 60
# gab er in der Griffserie zweimal kurz vor dem Ziel auf, es fehlten 70 und 99 von 10000 (02.01.2027).
FAST, DAZU = 120, 4
# m: Aus der Ferne gemessen kann er um den geschätzten Fehler danebenliegen, mindestens und höchstens um so viel. Gäbe es dort einen Griff,
# sieht er genauer hin, bevor er etwas unerreichbar nennt. Eine 60 mm lange Schachtel maß er als 71 mm und gab sie auf (02.01.2027).
DANEBEN = 0.005, 0.020
GEDULD = 3                      # so oft versucht er einen abgelehnten Blick noch einmal, wenn es keinen anderen mehr gibt
GRIFFE = 8                      # so viele mögliche Griffe werden verglichen: Welcher braucht am wenigsten Unbekanntes?
UMSONST = 100                   # Zellen: So viel wiegt es, dass ein Blick umsonst auf seinen Weg fiel, der zweite doppelt
MIT_NEIGUNG = 4                 # so viele Blicke lang wartet er auf einen Griff mit der gewünschten Neigung (griffe)
BLIND = 'neben der Schulter hat der Roboter nicht weit genug nach hinten gesehen'
# Wäre ohne das schon ein Griff bekannt, und fehlen dem besten anderen noch so viele Zellen, hört er auf: Von weiter weg heranfahren geht
# schneller. Hat der Roboter das gerade erst getan (geduldig), sieht er vorher noch so oft hin. Was dann gelingt, ist oft nur ein
# waagrechter Griff, und mit dem ist das Abstellen mühsam: 12 Blicke statt 4 (01.01.2027).
NOCH, ZU_VIEL = 4, 100
# m, so hoch hebt der Arm, bevor der Roboter zurückfährt. Über einem freistehenden hohen Tisch ist weiter oben nichts mehr zu
# sehen, weil dahinter nichts kommt, was die Kamera messen könnte. Dann reicht auch weniger.
HEBEN = griffablauf.HOCH_HALTEN, 0.04
# m: Steht eine Schachtel schräg zwischen den Backen, schieben die sie beim Schließen vom Greifer weg, bis sie flach anliegt,
# mit Kontaktphysik bis 13 mm bei 30° (roboterarm_mujoco, test_greifen.py). Schräg heißt: Sie braucht so viel mehr Platz
# zwischen den Backen, als ihre Seite breit ist, etwa ab 17°.
RUECKT, SCHRAEG = 0.015, 0.015
VERSUCHE = 40                   # so viele Haltungen werden höchstens genau geprüft
VIELE = 2000                    # Zellen
# Hat der Vorrat keinen freien Blick, verändert der Arm die besten versperrten: so viele, je so oft, so stark, so viele Runden.
# GENUG freie sind genug, die besten davon nimmt er.
VORBILDER, WUERFE, STREUT, RUNDEN, GENUG = 40, 150, np.radians(12.0), 8, 20
NAH = 0.15                      # m: Näher geht die Kamera nicht an ihn heran, sonst passt er nicht ins Bild
# m, so weit darf seine Messung höchstens danebenliegen, und wie der Fehler wächst: mit dem Quadrat der Entfernung, und je
# flacher der Blick, desto schmaler ist die Oberseite im Bild. Aus 42 cm und 17° abwärts gemessen lag eine Dose 8 mm daneben,
# aus derselben Entfernung und 40° abwärts 2 mm (27.12.2026, künstliche Bilder).
GENAU, JE_M2 = 0.003, 0.009
# Von einer Schachtel verwischt die hintere Kante der Oberseite um einige Bildpunkte, und ein Bildpunkt ist dort um so mehr mm, je flacher der
# Blick. Aus 23 cm und 15° abwärts war sie 10 mm zu kurz und lag 5 mm daneben (02.01.2027). Dose und Becher verrät ihre runde Wand.
JE_M = {'schachtel': 0.004}
UNGENAU = 0.006                 # m: Aus so einem Blick greift er nicht, er weiß danach aber, wo er besser hinsieht
GENAUER = 0.9                   # Noch einmal messen lohnt nur mit höchstens so viel des bisherigen Fehlers. Sonst sieht er sich erst weiter um.
RAND = 0.012, 0.004             # m um die Oberseite herum muss er ganz im Bild sein: beim Planen eines Blicks, beim Messen
HOCH_GENUG = np.array([0.6, 1.6])       # mal halbe Höhe: So hoch muss ein Gegenstand zu sehen sein, den es wirklich gibt
ANDERER = 0.010                 # m: Liegt seine Mitte so viel weiter weg, als die gemeldete Stelle ungenau ist, ist es ein Nachbar
BLOCK = 10                      # Bildpunkte: So grob reicht es, um zu schätzen, was ein Blick zeigt.
GEHOERT_DAZU = 0.012            # m um den Gegenstand: Was dort belegt oder ungesehen ist, ist er selbst
UNSICHER = 0.5                  # so viel mehr muss ein Blick zeigen, wenn auf dem Weg dorthin noch nichts als frei bekannt ist
JE_GLIED = 40                   # Punkte auf jedem Glied für die schnelle Vorauswahl
# Neue Haltungen bleiben so weit vor den Gelenkgrenzen wie der Vorrat und sehen nie nach oben, dort sind nur Lampen.
RAND_WINKEL, ABWAERTS = np.radians(4.0), 0.0


_GROB = {}


def punkte(arm, q, glieder=(1, 2, 3, 4, 5, 6), je=JE_GLIED):
    """Wenige Punkte auf der Hülle des Arms für viele Haltungen, (n, Punkte, 3). je: höchstens so viele auf jedem Glied."""
    if je not in _GROB:
        geometrie, rng = kuenstlich.World().geometry, np.random.default_rng(1)
        _GROB[je] = {int(link[-1]): alle[rng.choice(len(alle), min(je, len(alle)), replace=False)]
                     for link, alle in umriss(geometrie).items() if link != 'arm_base_link'}
    lagen = arm.links(q)
    return np.concatenate([np.einsum('nij,pj->npi', lagen[i - 1][:, :3, :3], _GROB[je][i]) + lagen[i - 1][:, None, :3, 3]
                           for i in glieder], axis=1)


def sieht_sich_selbst(world, q):
    """Je Haltung, ob ein Glied des Arms vor dem Greifer im Bild der Kamera liegt. Das hielte sie für ein Hindernis."""
    kamera, lagen = world.camera, world.arm.links(q)[-1] @ world.arm.camera_nominal
    p = np.einsum('nji,npj->npi', lagen[:, :3, :3], punkte(world.arm, q, (1, 2, 3, 4, 5)) - lagen[:, None, :3, 3])
    z = np.maximum(p[..., 2], 1e-6)
    u, v = np.abs(p[..., 0] / z) * kamera.fx, np.abs(p[..., 1] / z) * kamera.fy
    return ((p[..., 2] > 0.02) & (u < kamera.width * 0.55) & (v < kamera.height * 0.55)).any(axis=1)


def griffraum(karte, ort):
    """Zellen um eine gemeldete Stelle, die ein Griff dort brauchen kann: Maske wie karte.zustand."""
    x, y, _ = karte.lokal([[ort[0], ort[1], karte.ursprung[2]]])[0]
    i, j, k = karte.achsen()
    return (i <= x + HINTER) & (j >= y - AUSSEN) & (j <= y + INNEN) & (k >= 0) & (k <= HOCH)


def leer_gesehen(karte, ort, radius, hoehen=(0.02, 0.06)):
    """Steht an dieser Stelle nichts? Dann ist dort, 2 bis 6 cm über der Fläche, fast alles frei gesehen."""
    mitte = karte.lokal([[ort[0], ort[1], karte.ursprung[2]]])[0]
    i, j, k = karte.achsen()
    saeule = np.broadcast_to((np.hypot(i - mitte[0], j - mitte[1]) < radius) & (k > hoehen[0]) & (k < hoehen[1]), karte.form)
    return bool(saeule.any()) and float((karte.zustand[saeule] == karten.FREI).mean()) > 0.97


class Bedarf:
    """Der Raum, den der Arm braucht (Maske), und was davon noch unbekannt ist."""

    def __init__(self, karte, maske, koerper=()):
        """koerper: was vom Roboter selbst im Bild stehen kann, siehe mit_ecken."""
        self.karte, self.ohne_grund, self.koerper = karte, karte.ohne_grund(), koerper
        self.maske = offen = maske & (karte.zustand == karten.UNBEKANNT)
        self.offen = int(offen.sum())
        nummer = np.argwhere(offen)
        if len(nummer) > VIELE:                         # zum Schätzen reicht dann jede achte Zelle
            nummer = nummer[np.all(nummer % 2 == 0, axis=1)]
        self.nummer, self.zellen = nummer, karte.ort(nummer)
        # Vor der Kante genügt es, wenn sie gleich dahinter frei ist (karte.vor_der_oeffnung).
        davor = np.flatnonzero((nummer[:, 0] < karten.KANTE) & (nummer[:, 2] >= karten.OBEN))
        kante = np.column_stack([np.full(len(davor), karten.KANTE + 1), nummer[davor, 1:]])
        self.auch, self.stelle = np.vstack([self.zellen, karte.ort(kante)]), np.append(np.arange(len(nummer)), davor)
        nummer = np.vstack([nummer, kante])
        self.niedrig = (nummer[:, 0] >= karten.KANTE) & ((nummer[:, 2] - karten.OBEN + 0.5) * karten.ZELLE < karten.NIEDRIG)
        belegt = np.argwhere(karte.zustand == karten.BELEGT)
        self.belegt = karte.ort(belegt[belegt.sum(axis=1) % 4 == 0])    # jede vierte füllt die groben Blöcke auch

    def zeigt(self, kamera, lage, greifer=None, platte_bis=np.inf):
        """Geschätzter Anteil des Unbekannten, den ein Blick aus dieser Lage zeigt, siehe sichtbar."""
        return float(self.sichtbar(kamera, lage, greifer, platte_bis).mean()) if len(self.zellen) else 0.0

    def sichtbar(self, kamera, lage, greifer=None, platte_bis=np.inf):
        """Welche der Zellen dieser Blick vermutlich zeigt, (n,). greifer: sein festes Tiefenbild.

        platte_bis: Dicht über der Platte sagt ein Bild nur bis zu dieser Entfernung etwas aus (karte.Karte.platte_bis).
        """
        zeigt = np.zeros(len(self.zellen), bool)
        p = (self.auch - lage[:3, 3]) @ lage[:3, :3]
        z, (u, v) = p[:, 2], _bildpunkt(kamera, p)
        im_bild = (z > kamera.min_range) & (u >= 0) & (u < kamera.width) & (v >= 0) & (v < kamera.height)
        if not im_bild.any():
            return zeigt
        dahinter = self._hintergrund(kamera, lage, greifer)[v[im_bild] // BLOCK, u[im_bild] // BLOCK]
        frei = (dahinter > 0) & (z[im_bild] + np.where(self.niedrig[im_bild], -0.02, 0.01) < dahinter)
        frei &= ~self.niedrig[im_bild] | (z[im_bild] < platte_bis)
        zeigt[self.stelle[im_bild][frei]] = True
        return zeigt

    def umsonst(self, sichtbar):
        """Maske: Was ein Blick zeigen sollte (sichtbar) und jetzt noch unbekannt ist, samt den Zellen ringsum. Leer, wenn er etwas zeigte.

        Was gar nicht im Bild war, zählt nicht. Sonst galt eine einzige letzte Zelle als hoffnungslos, obwohl noch kein Blick ihr galt, und
        der Arm nahm lieber einen Weg, auf dem 81 fehlten (02.01.2027).
        """
        rest, erwartet = np.zeros(self.karte.form, bool), self.nummer[sichtbar]
        offen = self.karte.zustand[tuple(erwartet.T)] == karten.UNBEKANNT
        if offen.sum() > 0.9 * len(erwartet):           # auch die Zellen ringsum wird er so nicht zu sehen bekommen
            rest[tuple(erwartet[offen].T)] = True
            rest = ndimage.binary_dilation(rest, iterations=3)
        return rest

    def _hintergrund(self, kamera, lage, greifer):
        """Was die Kamera von dort sähe, soweit bekannt, in groben Blöcken: Platte, schon Gesehenes, der Roboter und der Greifer (0)."""
        strahl = _strahlen(kamera, lage)
        with np.errstate(divide='ignore', invalid='ignore'):
            platte, boden = ((z - lage[2, 3]) / strahl[..., 2] for z in (self.karte.ursprung[2], self.karte.boden))
        platte, boden = (np.where(weit > 0, weit, np.inf) for weit in (platte, boden))
        auf = lage[:3, 3] + np.where(np.isfinite(platte), platte, 0.0)[..., None] * strahl
        daneben = self.karte.lokal(auf.reshape(-1, 3))[:, 0] <= 0       # vor der Kante geht der Blick an der Platte vorbei
        feld, drin = self.karte.grundfeld(auf.reshape(-1, 3))
        daneben[drin] |= self.ohne_grund[tuple(feld[drin].T)]           # ein früherer Blick fand dort keine
        tiefe = np.minimum(np.where(daneben.reshape(platte.shape), boden, platte), _davor(kamera, lage, self.belegt))
        tiefe = np.minimum(tiefe, _roboter(kamera, lage, self.koerper))
        # Die Karte zählt eine Zelle nur, wenn auch ringsum nichts davor liegt und nirgends ein Wert fehlt, etwa neben der
        # Kante, wo nur noch der ferne Boden zu sehen wäre. Fehlende Werte und der Greifer sind deshalb wie etwas ganz Nahes.
        tiefe = np.where(tiefe <= kamera.max_range, tiefe, 0.0)
        if greifer is not None:
            tiefe = np.where(greifer[BLOCK // 2::BLOCK, BLOCK // 2::BLOCK] < 1.0, 0.0, tiefe)
        return ndimage.minimum_filter(tiefe, 3)


def mit_ecken(koerper):
    """Jeder Quader des Roboters mit seinen acht Ecken (8, 3)."""
    aus = []
    for b in koerper:
        c, s = math.cos(b.yaw), math.sin(b.yaw)
        ecke = np.stack(np.meshgrid(*[(-v / 2, v / 2) for v in b.size]), axis=-1).reshape(-1, 3)
        aus.append((b, ecke @ np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]) + b.center))
    return aus


def _strahlen(kamera, lage):
    """Strahl durch die Mitte jedes groben Blocks, im Rahmen des Arms, so lang, dass er 1 m in Blickrichtung zurücklegt."""
    u, v = np.meshgrid((np.arange(kamera.width // BLOCK) + 0.5) * BLOCK, (np.arange(kamera.height // BLOCK) + 0.5) * BLOCK)
    return np.stack([(u - kamera.cx) / kamera.fx, (v - kamera.cy) / kamera.fy, np.ones_like(u)], axis=-1) @ lage[:3, :3].T


def _roboter(kamera, lage, koerper):
    """Tiefenbild in groben Blöcken, in dem nur der Roboter selbst steht, sonst unendlich.

    Blickt die Kamera an seinem Turm vorbei vor die Kante, steht er oft davor. Ohne ihn hielt der Arm solche Blicke für die besten und sah
    achtmal umsonst auf dieselben drei Zellen, bis ihm die Blicke ausgingen: an einem Platz der Griffserie dreimal von neun (02.01.2027).
    """
    weit, strahlen = np.full((kamera.height // BLOCK, kamera.width // BLOCK), np.inf), None
    for b, ecken in koerper:
        p = (ecken - lage[:3, 3]) @ lage[:3, :3]
        if p[:, 2].max() <= kamera.min_range or p[:, 2].min() > kamera.max_range:
            continue
        if p[:, 2].min() > 0.0:
            u, v = _bildpunkt(kamera, p)
            if u.max() < 0 or u.min() >= kamera.width or v.max() < 0 or v.min() >= kamera.height:
                continue
        strahlen = _strahlen(kamera, lage) if strahlen is None else strahlen
        weit = np.minimum(weit, box_hits(lage[:3, 3], strahlen, b))
    return weit


def _davor(kamera, lage, belegt):
    """Tiefenbild in groben Blöcken, in dem nur diese belegten Zellen stehen, sonst unendlich."""
    tiefe = np.full((kamera.height // BLOCK, kamera.width // BLOCK), np.inf)
    p = (belegt - lage[:3, 3]) @ lage[:3, :3]
    p = p[p[:, 2] > kamera.min_range]
    u, v = _bildpunkt(kamera, p)
    im_bild = (u >= 0) & (u < kamera.width) & (v >= 0) & (v < kamera.height)
    np.minimum.at(tiefe, (v[im_bild] // BLOCK, u[im_bild] // BLOCK), p[im_bild, 2])
    return tiefe


def _bildpunkt(kamera, p):
    with np.errstate(divide='ignore', invalid='ignore'):
        u, v = kamera.fx * p[:, 0] / p[:, 2] + kamera.cx, kamera.fy * p[:, 1] / p[:, 2] + kamera.cy
    return tuple(np.where(np.isfinite(w), np.clip(w, -1e6, 1e6), -1).astype(int) for w in (u, v))


def ganz_zu_sehen(kamera, lage, davor, ziel, rand):
    """Liegt die Oberseite eines Gegenstands mit etwas Rand ganz im Bild, und nichts davor?

    davor: Tiefenbild, in dem nichts näher sein darf als sie, das der Finger, ein aufgenommenes oder ein grobes (_davor).
    Sieht die Kamera nur einen Teil von ihm, misst sie ihn zu schmal und an der falschen Stelle. Auch der verwischte Rand von etwas
    zählt, das davor steht (negativ, tiefe.trim): Sonst hielt er den schmalen Streifen einer halb verdeckten Dose für die ganze. Sein
    eigener verwischter Rand darf dabei näher sein als er selbst, je flacher der Blick, desto mehr.
    """
    w = np.linspace(0.0, 2 * np.pi, 24, endpoint=False)
    x, y, z = ziel.center
    kreis = np.stack([x + (ziel.radius + rand) * np.cos(w), y + (ziel.radius + rand) * np.sin(w), np.full(24, z + ziel.height / 2)], axis=1)
    p = (kreis - lage[:3, 3]) @ lage[:3, :3]
    if p[:, 2].min() < kamera.min_range:
        return False
    u, v = _bildpunkt(kamera, p)
    if u.min() < 3 or v.min() < 3 or u.max() > kamera.width - 4 or v.max() > kamera.height - 4:
        return False
    je = kamera.width // davor.shape[1]
    hier = np.abs(davor[v // je, u // je])
    flach = min(4.0, np.hypot(*(lage[:2, 3] - (x, y))) / max(lage[2, 3] - z - ziel.height / 2, 1e-3))
    saum = kamera.smear * kamera.width / 640 / kamera.fx * p[:, 2] * flach
    return not np.any((hier > 0) & (hier < p[:, 2] - 0.010 - saum))


def messfehler(ziel, orte, je_m=0.0):
    """So weit liegt die Mitte von ziel höchstens daneben, m, wenn die Kamera ihn von diesen Orten (n, 3) aus misst. je_m: aus JE_M."""
    strahl = np.reshape(orte, (-1, 3)) - ziel.center - [0.0, 0.0, ziel.height / 2]
    weit = np.linalg.norm(strahl, axis=1)
    return np.maximum(JE_M2 * weit, je_m) * weit ** 2 / np.maximum(strahl[:, 2], 1e-6)     # Entfernung² oder Entfernung, durch sin(Winkel)


def verdeckt(karte, orte, punkte_, egal):
    """Geht die Sichtlinie von der Kamera durch Belegtes oder durch Raum, den noch niemand sah? (Orte, Punkte)

    Von einer Flasche kennt der Arm nur die Seite, die er gesehen hat. Hielte er den Rest für Luft, suchte er sich immer wieder
    Blicke aus, bei denen sie doch im Bild steht (27.12.2026, im Schrankfach bis zu acht).
    egal: Maske der Zellen, die nicht zählen, weil sie zum Gesuchten selbst gehören.
    """
    orte, sperrt = np.reshape(orte, (-1, 3)), karte.gesperrt() & ~egal
    aus = np.zeros((len(orte), len(punkte_)), bool)
    for teil in np.linspace(0.0, 1.0, 40):
        p = karte.lokal((orte[:, None] + teil * (punkte_ - orte[:, None])).reshape(-1, 3))
        zelle = karte.nummern(p)
        drin = np.all((zelle >= 0) & (zelle < karte.form), axis=1)
        zu = ~drin & (p[:, 0] > -karten.VORN)                   # rund um die Karte ist nichts bekannt
        zu[drin] = sperrt[tuple(zelle[drin].T)]
        aus |= zu.reshape(aus.shape)
    return aus


class Umsicht:
    """Wählt zu einer Karte die Haltung für den nächsten Blick. world: kuenstlich.World, ihre Szene enthält die Karte."""

    def __init__(self, world):
        self.world, arm, self.pruefer = world, world.arm, erreichbar.Pruefer(world, raster=0.004)
        # Der Arm für Fragen an die Karte: seine genaue Oberfläche, sie bekommt noch 1 cm Luft, da reicht ein Punkt je 7 mm.
        # Und die einfachen Körper, mit denen MoveIt plant, mit allen Ecken und auch innen, denn dort kann eine Zelle liegen.
        self.fein = {int(link[-1]): duenner(p, 0.007) for link, p in world.geometry.points.items() if link != 'arm_base_link'}
        self.grob = {int(link[-1]): duenner(p, 0.003) for link, p in umriss(world.geometry, innen=0.005).items()
                     if link != 'arm_base_link'}
        self._am_koerper = {}                           # Nummer der Haltung -> hält sie Abstand zum Roboter selbst?
        self._eng_in = None, 0, None                    # Karte, Bilder darin, und siehe _eng für jede Haltung
        self.q = np.radians(np.loadtxt(kuenstlich.share('roboterarm_nachmessen') / 'config' / 'blicke.txt'))
        self.q = self.q[~sieht_sich_selbst(world, self.q)]          # wie weit das Bild reicht, ist bei jeder Kamera etwas anders
        self.punkte = punkte(arm, self.q)
        # Der Körper des Roboters steht fest, was an ihn stößt, fällt gleich weg.
        self.koerper = self._koerper(world.scene)
        self.im_weg = mit_ecken(self.koerper)
        flach, frei = self.punkte.reshape(-1, 3), np.ones(len(self.q), bool)
        for b in self.koerper:
            frei &= ~b.contains(flach).reshape(self.punkte.shape[:2]).any(axis=1)
        self.q, self.punkte = self.q[frei], self.punkte[frei]
        self.lagen = arm.links(self.q)[-1] @ arm.camera_nominal
        self.vorrat = len(self.q)                       # was danach kommt, hat er für einen einzelnen Gegenstand gesucht
        self.je_m = 0.0                                 # siehe JE_M

    def vergessen(self, art=''):
        """Nur noch der feste Vorrat. art: So etwas wird als Nächstes vermessen."""
        self.je_m = JE_M.get(art, 0.0)
        self.q, self.punkte, self.lagen = (v[:self.vorrat] for v in (self.q, self.punkte, self.lagen))
        self._am_koerper = {n: ok for n, ok in self._am_koerper.items() if n < self.vorrat}
        self._eng_in = None, 0, None

    def _eng(self, karte, punkte_):
        """Je Haltung, wie viele ihrer Punkte der Fläche, der Karte oder dem, was neben dem Roboter steht, zu nahe kommen."""
        alle = punkte_.reshape(-1, 3)
        p = karte.lokal(alle)
        zu_nah = (p[:, 0] > 0) & (p[:, 2] < 0) | (karte.distance(alle) < LUFT)
        for b in self.world.scene.obstacles:
            if b.name in (flaeche.FRONT, *flaeche.WAENDE):
                zu_nah |= b.contains(alle, LUFT)
        return zu_nah.reshape(punkte_.shape[:2]).sum(axis=1)

    @staticmethod
    def _koerper(scene):
        return tuple(b for b in scene.obstacles if b.name not in (*flaeche.GEMESSEN, 'boden', karten.Karte.name))

    @staticmethod
    def _umgebung(scene):
        """Was der Roboter gemessen und der Arm gesehen hat: die Fläche, was neben dem Roboter steht, und die Karte."""
        return [b for b in scene.obstacles if b.name in (*flaeche.GEMESSEN, karten.Karte.name)]

    def passt(self, scene):
        """Gilt der Vorrat für diese Szene? Fährt der Hub, verschiebt sich der Körper des Roboters gegen den Arm.

        Eine neue Messung ändert daran nichts. Der Vorrat braucht zum Laden Sekunden, und der Arm hält vielleicht gerade etwas.
        """
        return self.koerper == self._koerper(scene)

    def naechster(self, karte, maske, nah=None, ohne=(), von=None, anzahl=3, genau=UNGENAU, fein=False):
        """Die besten Haltungen, um das Unbekannte in der Maske zu sehen: [(gesehener Anteil davon, Nummer)], beste zuerst.

        Zeigen zwei ähnlich viel, geht die vor, die von den Winkeln von aus näher liegt (JE_RAD). Die Winkel zur Nummer
        stehen in self.q. ohne: Nummern, die schon dran waren. nah: Hülle des Gegenstands, wenn die Kamera ihn dabei aus der
        Nähe ganz im Bild haben soll, um ihn auf genau (m) zu messen. fein: nicht aus dem Vorrat, sondern neue suchen.
        """
        bedarf = Bedarf(karte, maske, self.im_weg)
        if not bedarf.offen and nah is None:
            return []
        if self._eng_in[0] is not karte or self._eng_in[1] != karte.bilder:
            self._eng_in = karte, karte.bilder, self._eng(karte, self.punkte)
        eng = self._eng_in[2]
        nummern = np.setdiff1d(np.flatnonzero(eng > 0 if fein else eng == 0), list(ohne))
        nummern = nummern[self._im_bild(bedarf, self.lagen[nummern], nah, genau)]
        if fein:
            nummern = self._gesucht(karte, bedarf, nummern, nah, genau)
        return self._beste(karte, bedarf, nummern, nah, von, anzahl)

    def _im_bild(self, bedarf, lagen, nah, genau):
        """Welche Kameralagen kommen in Frage, wenn dort nichts im Weg ist?"""
        kamera, greifer, passt = self.world.camera, self.world.gripper_depth(), np.ones(len(lagen), bool)
        if len(bedarf.zellen) and nah is None:          # was gesucht wird, soll wenigstens in der Mitte im Bild sein
            mitte = np.einsum('nji,nj->ni', lagen[:, :3, :3], bedarf.zellen.mean(axis=0) - lagen[:, :3, 3])
            u, v = _bildpunkt(kamera, mitte)
            passt = (mitte[:, 2] > 0.0) & (u >= 0) & (u < kamera.width) & (v >= 0) & (v < kamera.height)
        if nah is not None:
            passt = ((np.linalg.norm(lagen[:, :3, 3] - nah.center, axis=1) >= NAH)
                     & (messfehler(nah, lagen[:, :3, 3], self.je_m) <= genau))
            passt[passt] = [ganz_zu_sehen(kamera, lage, greifer, nah, RAND[0]) for lage in lagen[passt]]
            # Auch nichts, was schon bekannt ist, darf davor stehen. Er selbst zählt nicht.
            andere = bedarf.belegt[~nah.contains(bedarf.belegt, 0.010)]
            passt[passt] = [ganz_zu_sehen(kamera, lage, np.minimum(_davor(kamera, lage, andere), _roboter(kamera, lage, self.im_weg)), nah, 0.0)
                            for lage in lagen[passt]]
        return passt

    def _beste(self, karte, bedarf, nummern, nah, von, anzahl):
        """Die besten dieser Haltungen, die auch der genauen Prüfung standhalten: [(gesehener Anteil, Nummer)]."""
        if not len(nummern):
            return []
        kamera, greifer, orte = self.world.camera, self.world.gripper_depth(), self.lagen[nummern][:, :3, 3]
        zeigt = np.array([bedarf.zeigt(kamera, self.lagen[n], greifer) for n in nummern])
        weg = np.zeros(len(nummern)) if von is None else JE_RAD * np.abs(self.q[nummern] - von).max(axis=1)
        if nah is not None:                             # 1 mm genauer wiegt so viel wie 0,3 mehr zu sehen
            weg = weg + 300.0 * messfehler(nah, orte, self.je_m)
        if karte.bilder:
            weg = weg + self._unsicher(karte, orte, bedarf, nah)
        gut = []
        for i in [i for i in np.argsort(weg - zeigt, kind='stable') if zeigt[i] >= WENIG or nah is not None][:VERSUCHE]:
            if len(gut) == anzahl:
                break
            if self.frei(nummern[i]):
                gut.append((float(zeigt[i]), nummern[i]))
        return gut

    def _gesucht(self, karte, bedarf, nummern, nah, genau):
        """Neue freie Haltungen, aus den besten versperrten leicht verändert. Gibt ihre Nummern zurück, sie kommen zum Vorrat dazu.

        Der Vorrat ist grob: In einem schmalen Fach neben einer Tür oder dicht vor dem Ungesehenen passt manchmal keine
        Haltung daraus, obwohl es eine gäbe.
        """
        # Lehnt MoveIt sie ab, kommen beim nächsten Mal andere heraus: Der Vorrat ist dann schon größer.
        eng, arm, rng = self._eng_in[2], self.world.arm, np.random.default_rng([karte.bilder, len(self.q)])
        kamera, greifer, neu = self.world.camera, self.world.gripper_depth(), []
        q = self.q[nummern[np.argsort(eng[nummern], kind='stable')[:5 * VORBILDER]]]
        for _ in range(RUNDEN):
            if nah is None and len(q):                  # am wenigsten versperrt und trotzdem etwas zu sehen
                zeigt = np.array([bedarf.zeigt(kamera, lage, greifer) for lage in arm.links(q)[-1] @ arm.camera_nominal])
                q = q[zeigt >= WENIG]
            if not len(q) or sum(map(len, neu)) >= GENUG:
                break
            q = np.repeat(q[:VORBILDER], WUERFE, axis=0)
            q = np.clip(q + rng.normal(0.0, STREUT, q.shape), arm.lower + RAND_WINKEL, arm.upper - RAND_WINKEL)
            lagen = arm.links(q)[-1] @ arm.camera_nominal
            q = q[self._im_bild(bedarf, lagen, nah, genau) & (lagen[:, 2, 2] < -math.sin(ABWAERTS))]
            # Erst mit wenigen Punkten, dann mit vielen: Die wenigen übersehen, was nur eine Ecke streift.
            for je, wieviele in ((JE_GLIED, 15 * VORBILDER), (10 * JE_GLIED, 5 * VORBILDER)):
                huelle = punkte(arm, q, je=je)
                stoert = self._eng(karte, huelle)
                beste = np.argsort(stoert, kind='stable')[:wieviele]
                q, huelle, stoert = q[beste], huelle[beste], stoert[beste]
                for b in self.koerper:
                    stoert = stoert + b.contains(huelle.reshape(-1, 3)).reshape(huelle.shape[:2]).sum(axis=1)
                q, stoert = q[np.argsort(stoert, kind='stable')], np.sort(stoert, kind='stable')
            frei = q[stoert == 0]
            if len(frei):
                neu.append(frei[~sieht_sich_selbst(self.world, frei)])
        neu = np.vstack([np.zeros((0, 6)), *neu])
        nummern = np.arange(len(self.q), len(self.q) + len(neu))
        self.q, self.punkte = np.vstack([self.q, neu]), np.vstack([self.punkte, punkte(arm, neu)])
        self.lagen = arm.links(self.q)[-1] @ arm.camera_nominal
        self._eng_in = *self._eng_in[:2], np.append(eng, np.zeros(len(neu), int))
        return nummern

    @staticmethod
    def _unsicher(karte, orte, bedarf, nah):
        """Je Kameraort, wie fraglich es ist, ob der Blick zeigt, was er soll: 0, wenn der Weg dorthin schon als frei bekannt ist.

        Ist es der Gegenstand (nah), zählt es doppelt so viel wie bei dem, was auf dem Weg zum Griff noch fehlt.
        """
        if nah is None:
            punkte_ = bedarf.zellen[np.linspace(0, len(bedarf.zellen) - 1, min(len(bedarf.zellen), 30)).astype(int)]
            return UNSICHER * verdeckt(karte, orte, punkte_, ndimage.binary_dilation(bedarf.maske, iterations=2)).mean(axis=1)
        w = np.linspace(0, 2 * math.pi, 12, endpoint=False)
        ring = nah.radius * np.column_stack([np.cos(w), np.sin(w), np.zeros(12)])
        punkte_ = np.vstack([ring + [0, 0, nah.height / 2], ring - [0, 0, nah.height / 4]]) + nah.center    # oben, und weiter unten
        zu = verdeckt(karte, orte, punkte_, nah.contains(karte.mitten(), GEHOERT_DAZU).reshape(karte.form))
        vorn = (orte - nah.center) @ ring.T >= 0                # unten zählt nur die Seite, die der Kamera zugewandt ist
        zaehlt = np.hstack([np.ones_like(vorn), vorn])
        return 2 * UNSICHER * (zu & zaehlt).sum(axis=1) / zaehlt.sum(axis=1)

    def _oberflaeche(self, q, ding=None, huelle=False):
        """Punkte auf dem Arm in q. ding: Oberfläche eines gehaltenen Gegenstands im Rahmen arm_grasp_point. huelle: für die
        Körper, mit denen MoveIt plant."""
        glieder = self.world.arm.links(q)
        teile = [_bewegt(glieder[i - 1], p) for i, p in (self.grob if huelle else self.fein).items()]
        if ding is not None:
            teile.append(_bewegt(glieder[-1] @ self.world.arm.grasp, ding))
        return np.vstack(teile)

    def ueber_der_kante(self, karte, q, ding=None):
        """So weit ragt der Arm in q in die Karte, sie beginnt etwas vor der Kante (karte.VORN), m. Negativ: So weit bleibt er davor."""
        return float(karte.lokal(self._oberflaeche(q, ding))[:, 0].max()) + karten.VORN

    def rueckweg(self, karte, q, ding=None, huelle=False):
        """Punkte, durch die der Arm kommt, wenn er in q stillhält und der Roboter gerade zurückfährt, bis er frei ist."""
        alle = self._oberflaeche(q, ding, huelle)
        tief = max(float(karte.lokal(alle)[:, 0].max()) + karten.VORN, 0.0)
        return np.vstack([alle - [d, 0.0, 0.0] for d in np.arange(0.0, tief + karten.ZELLE, karten.ZELLE)])

    def kommt_zurueck(self, karte, q, ding=None, luft=erreichbar.LUFT):
        """Kann der Roboter mit stillem Arm in q gerade zurückfahren, ohne dass etwas im Weg oder ungesehen ist?"""
        zellen, drin = karte.zellen(self.rueckweg(karte, q, ding))
        return drin and not (karte.raum(zellen, luft) & karte.gesperrt()).any()

    def raum(self, karte, bahnen, dazu=()):
        """Der Raum, den der Arm auf diesen Bahnen braucht: drei Masken wie in Wege._raum, None, wenn eine aus der Karte hinausführt.

        bahnen: (Winkel nacheinander, Punkte auf dem, was er dabei trägt, im Rahmen arm_grasp_point, oder None). dazu: weitere
        Punkte, durch die etwas kommt.
        """
        arm, fein, huelle = self.world.arm, list(dazu), []
        for bahn, ding in bahnen:
            q = np.array(fill_in(bahn, 3.0))
            glieder = arm.links(q)
            gehalten = [] if ding is None else [_bewegt(glieder[-1] @ arm.grasp, ding)]
            fein += [_bewegt(glieder[i - 1], p) for i, p in self.fein.items()] + gehalten
            huelle += [_bewegt(glieder[i - 1], p) for i, p in self.grob.items()] + gehalten
        zellen, drin = zip(*(karte.zellen(np.vstack(p)) for p in (fein, huelle)))
        if not all(drin):
            return None
        huelle, nah = karte.raum(zellen[1], 0.0), karte.raum(zellen[0], LUFT_UNGESEHEN, ueber_eck=False)
        return karte.raum(zellen[0], erreichbar.LUFT) | huelle, nah, karte.raum(zellen[1], karten.ZELLE) & ~nah

    def fuer_moveit(self, karte, bahnen, dazu=None):
        """Die Karte, wie MoveIt sie für diese Bahnen bekommt: Wo nur seine Hülle in Ungesehenes ragt, ist sie frei.

        Ob der wirkliche Arm dort wegbleibt, prüft jede Fahrt weiter mit der Karte selbst. bahnen: wie bei raum. dazu: weitere
        Zellen, für die das gilt.
        """
        masken = self.raum(karte, bahnen)
        nur_huelle = np.zeros(karte.form, bool) if masken is None else masken[2]
        if dazu is not None:
            nur_huelle = nur_huelle | dazu
        return karte.kopie(karte.gesperrt() & ~(nur_huelle & (karte.zustand == karten.UNBEKANNT)))

    def blind_zurueck(self, scene, q):
        """Käme der Arm neben der Schulter durch Raum, in den niemand sah, wenn er in q stillhält und der Roboter zurückfährt?"""
        raum = flaeche.nie_gesehen(scene)
        return raum is not None and bool(raum.contains(self._oberflaeche(q), LUFT + WANDERT).any())

    def nach_fahrt(self, karte, weg, q, ding=None):
        """Die Karte, wenn der Roboter mit stillem Arm in q um weg gerade zurückgefahren ist: (für die eigene Prüfung, für MoveIt).

        Ganz gerade fährt er nicht, also wird alles Gesperrte um WANDERT größer. Frei bleibt der Rest der Gasse, durch die der
        Arm dabei kam: Die hat er vor dem Griff frei gesehen (kommt_zurueck). Dort darf MoveIts Hülle auch in Ungesehenes ragen.
        """
        neu = karte.verschoben(weg)
        gasse, huelle = (neu.raum(neu.zellen(self.rueckweg(neu, q, ding, grob))[0], luft)
                         for grob, luft in ((False, LUFT_UNGESEHEN), (True, karten.ZELLE)))
        gesperrt = neu.dicker(WANDERT).gesperrt() & (neu.gesperrt() | ~gasse)
        return neu.kopie(gesperrt), neu.kopie(gesperrt & ~(huelle & (neu.zustand != karten.BELEGT)))

    def frei(self, nummer):
        """Hält der Arm in dieser Haltung Abstand zu Körper, Fläche, Wänden und allem, was niemand gesehen hat?

        Um Fläche und Karte lässt MoveIt auf freien Fahrten ABSTAND (ablauf.py), auch um seine Hülle. Die muss hier also Platz
        haben. An den Wänden neben dem Roboter genügt es, wenn die Hülle nicht anstößt und der echte Arm Abstand hält: Mit
        Abstand auch für die Hülle gingen neben einer Tür 2 von 35 Griffen verloren, und MoveIt plant dorthin beim letzten
        Versuch ohne. Der Körper des Roboters ändert sich nicht, gegen ihn wird jede Haltung nur einmal geprüft.
        """
        q, scene = self.q[nummer], self.world.scene
        umgebung = self._umgebung(scene)
        glieder = self.world.arm.links(q)
        for teile, wand in ((self.fein, LUFT), (self.grob, 0.0)):
            alle = np.vstack([_bewegt(glieder[i - 1], p) for i, p in teile.items()])
            if any(b.contains(alle, wand if b.name in flaeche.WAENDE else LUFT).any() for b in umgebung):
                return False
        if nummer not in self._am_koerper:
            koerper = replace(scene, obstacles=tuple(b for b in scene.obstacles if b not in umgebung))
            fuss = {('arm_base_link', b.name) for b in koerper.obstacles}
            self._am_koerper[nummer] = (not clearances(self.world.geometry, koerper, blick.JOINTS, q, LUFT, skip=fuss)
                                        and check_path(self.pruefer.huelle, koerper, blick.JOINTS, [q], skip=fuss) is None)
        return self._am_koerper[nummer]


class Wege:
    """Alle Griffe an einem vermessenen Gegenstand, jeder mit dem Raum, den der Arm dafür braucht.

    Dazu gehört auch, wie er wieder herauskommt: heran, anheben und dann mit stillem Arm gerade zurück, während der Roboter
    wegfährt. Dieser Raum hängt nicht davon ab, was in der Karte steht, er wird je Griff nur einmal gerechnet.
    ohne: Nummern von Griffen, die nicht mehr in Frage kommen, weil MoveIt sie ablehnte.
    """

    def __init__(self, umsicht, scene, karte, ziel, griffe_):
        self.umsicht, self.scene, self.karte, self.ziel = umsicht, scene, karte, ziel
        self.strecken, self.ohne = umsicht.pruefer.strecken(griffe_), set()
        self._geht, self._raeume = {}, {}               # je Griff, erst gerechnet, wenn jemand fragt

    def geht(self, nummer):
        """Käme der Arm hin, wenn außer Fläche und Roboter nichts da wäre?"""
        if nummer not in self._geht:
            _, haltungen, grund = self.strecken[nummer]
            self._geht[nummer] = (grund or self.umsicht.pruefer.stoesst(self.scene, haltungen, self.ziel)
                                  or self.umsicht.blind_zurueck(self.scene, haltungen[-1]) and BLIND)
        return not self._geht[nummer]

    @property
    def erreichbar(self):
        return any(self.geht(n) for n in range(len(self.strecken)))

    @property
    def blick_fehlt(self):
        """Scheiden Griffe aus, weil der Roboter nicht weit genug nach hinten sah? Nach erreichbar fragen, dann ist jeder gerechnet."""
        return BLIND in self._geht.values()

    @property
    def gruende(self):
        """Warum Griffe schon ohne die Karte ausscheiden, mit Anzahl."""
        return dict(Counter(grund for grund in self._geht.values() if grund).most_common(3))

    def _versperrt(self, belegt, haltungen):
        """Steht im Vorgriff, im Griff oder angehoben etwas im Weg? Das ist schnell gefragt und sortiert die meisten aus."""
        for q in (haltungen[0], haltungen[erreichbar.HERAN], haltungen[-1]):
            glieder = self.umsicht.world.arm.links(q)
            if belegt.contains(np.vstack([_bewegt(glieder[i - 1], p) for i, p in self.umsicht.fein.items()]), erreichbar.LUFT).any():
                return True
        return False

    def _raum(self, g, haltungen):
        """Drei Masken, None, wenn der Griff aus der Karte hinausführt: Hier darf nichts stehen, hier muss alles gesehen sein,
        und das füllt nur die grobe Hülle, mit der MoveIt plant, samt einer Zelle Rand: Zwischen ihren Punkten kann eine Ecke
        liegen. Ihre Finger sind bis 12 mm größer als die wirklichen, und der Gegenstand sitzt nicht auf den mm im Greifer.
        """
        arm, vor = self.umsicht.world.arm, erreichbar.HERAN + 1
        ding = held_surface(self.ziel, g.position[2] - self.scene.table_top_z, 0.008, np.radians(g.pitch_deg))
        dazu = (self.umsicht.rueckweg(self.karte, haltungen[-1], ding),
                _bewegt(arm.links(haltungen[vor - 1])[-1] @ arm.grasp, ding + [0.0, 0.0, rueckt(g)]))
        return self.umsicht.raum(self.karte, ((haltungen[:vor], None), (haltungen[vor - 1:], ding)), dazu)

    def moegliche(self, karte, anzahl, vergeblich=None):
        """Griffe, denen nichts Belegtes im Weg ist: [(Zahl der ungesehenen Zellen, Nummer, Griff, Winkel, ihre Maske)].

        karte: ohne den Gegenstand selbst. Wem am wenigsten fehlt, der steht vorn, bei Gleichstand der bessere Griff. Griffe durch
        Raum, in den der Arm schon umsonst hineinsehen wollte, stehen weiter hinten (vergeblich: wie oft, je Zelle). Aber nicht
        ganz hinten: Fehlte dort nur eine Zelle, nahm er sonst lieber einen Weg, auf dem 960 fehlten (02.01.2027).
        """
        out, offen, belegt = [], 0, karte.nur_belegtes()
        for n, (g, haltungen, grund) in enumerate(self.strecken):
            if grund or n in self.ohne or self._versperrt(belegt, haltungen) or not self.geht(n):
                continue
            if n not in self._raeume:
                self._raeume[n] = self._raum(g, haltungen)
            if self._raeume[n] is None:
                continue
            frei, gesehen, _ = self._raeume[n]
            if not (frei & (karte.zustand == karten.BELEGT)).any():
                fehlt = gesehen & (karte.zustand == karten.UNBEKANNT)
                umsonst = int(vergeblich[fehlt].max(initial=0)) if vergeblich is not None else 0
                out.append((int(fehlt.sum()) + UMSONST * umsonst, (int(fehlt.sum()), n, g, haltungen, fehlt)))
                offen += not umsonst
                if offen == anzahl:
                    break
        return [w for _, w in sorted(out, key=lambda w: (w[0], w[1][1]))][:anzahl]

    def nur_blind(self, karte):
        """Wäre jetzt ein Griff ganz bekannt, wenn der Roboter beim Heranfahren weiter nach hinten gesehen hätte?"""
        belegt = karte.nur_belegtes()
        for n, (g, haltungen, grund) in enumerate(self.strecken):
            if grund or n in self.ohne or self.geht(n) or self._geht[n] != BLIND or self._versperrt(belegt, haltungen):
                continue
            if n not in self._raeume:
                self._raeume[n] = self._raum(g, haltungen)
            if self._raeume[n] is not None:
                frei, gesehen, _ = self._raeume[n]
                if not (frei & (karte.zustand == karten.BELEGT) | gesehen & (karte.zustand == karten.UNBEKANNT)).any():
                    return True
        return False

    def fuer_moveit(self, karte, nummern):
        """Dieselbe Karte, nur frei, wo für diese Griffe allein MoveIts Hülle in Ungesehenes ragt, nicht der wirkliche Arm.

        Ob der wirkliche Arm dort wegbleibt, prüft jede Fahrt weiter mit der Karte selbst.
        """
        nur_huelle = np.any([self._raeume[n][2] for n in nummern], axis=0)
        return karte.kopie(karte.gesperrt() & ~(nur_huelle & (karte.zustand == karten.UNBEKANNT)))


def _bewegt(lagen, punkte_):
    """Punkte eines Glieds in einer Lage oder in vielen, (n, 3)."""
    lagen = np.reshape(lagen, (-1, 4, 4))
    return (punkte_ @ lagen[:, :3, :3].transpose(0, 2, 1) + lagen[:, None, :3, 3]).reshape(-1, 3)


@dataclass
class Fund:
    """Was beim Umsehen herauskam. Ohne wahl sagt grund, woran es lag."""
    grund: str = ''
    messung: messen.Measurement = None
    wahl: list = field(default_factory=list)            # [(Griff, Winkel vom Vorgriff bis angehoben)], deren Weg ganz bekannt ist
    plan: object = None                                 # was planen() dazu lieferte, etwa griffablauf.Outcome
    halten: tuple = None                                # Greifpunkt, wenn der Arm danach stillhält, bis der Roboter weg ist
    karte: karten.Karte = None                          # ohne den Gegenstand, wenn es einen Griff gibt
    fuer_moveit: karten.Karte = None                    # für diese Griffe, siehe Wege.fuer_moveit. None: karte selbst
    ziel: object = None                                 # Hülle des Gegenstands für die Planung
    etwas_da: bool = False                              # An der Stelle steht etwas, wenn auch vielleicht nicht ganz zu sehen
    erreichbar: bool = False                            # Gäbe es einen Griff, wenn sonst nichts da wäre?
    blind: bool = False                                 # Ohne wahl: Es gäbe einen, wenn der Roboter weiter nach hinten gesehen hätte
    blicke: int = 0
    unbekannt: list = field(default_factory=list)       # je Blick: so viele Zellen fehlten danach noch auf dem Weg

    @property
    def meldung(self):
        """Ergebnis für arm/griff, wenn es keinen Griff gibt (contracts/griff.md)."""
        if self.messung is None:                        # ohne einen einzigen Blick weiß er nicht, ob dort etwas steht
            return griffmeldung.ZUGESTELLT if self.etwas_da or not self.blicke else griffmeldung.NICHT_GEFUNDEN
        if self.blind:
            return griffmeldung.ZU_KURZ
        return griffmeldung.ZUGESTELLT if self.erreichbar else griffmeldung.NICHT_ERREICHBAR

    def ort(self, scene):
        """Wo der Arm den Gegenstand gemessen hat, im Rahmen des Roboters, für arm/griff. None: nicht gemessen."""
        return None if self.messung is None else flaeche.zum_roboter(scene, self.messung.center)


def erkunden(umsicht, scene, ort, art, fahren, aufnehmen, planen=lambda fund: True, daneben=None, neigung=None, geduldig=True):
    """Sieht sich um, bis der Weg zu einem Griff bekannt ist, und misst dabei den Gegenstand bei ort (x, y).

    scene: mit der gemessenen Fläche, ohne Karte. fahren(q, scene): fährt den Arm dorthin, durch die Szene mit der Karte,
    True, wenn er da ist. aufnehmen(): (Lage der Kamera, Tiefenbild, Zahl der Bilder darin, Filter für die eigenen Finger).
    planen(fund): lässt MoveIt die Griffe in fund.wahl planen. Kommt nichts heraus, sucht der Arm nach anderen.
    daneben: so weit kann ort höchstens danebenliegen, m, None: wie bei der OAK (messen.measure). neigung: siehe griffe.

    1. Überblick von vor der Kante auf den Raum um die gemeldete Stelle.
    2. Den Gegenstand messen, aus einem Blick, in dem er ganz zu sehen ist, möglichst aus der Nähe.
    3. Einen Griff suchen, als wäre alles Ungesehene frei, und dort nachsehen, wo der Arm für ihn hindurch müsste.
    Fertig ist er, wenn auf diesem Weg nichts mehr unbekannt ist und MoveIt ihn plant.
    """
    umsicht.vergessen(art)
    world, karte, oben, von = umsicht.world, karten.Karte(scene), scene.table_top_z, None
    out, masken, schon, wege, fehler = Fund(karte=karte), [], set(), None, np.inf
    genau, abgelehnt, stelle = False, Counter(), np.asarray(ort, float)[:2]     # wie oft MoveIt welchen Griff ablehnte
    bestaetigt = False                                  # Hat die Handkamera die Fläche schon in der gemessenen Höhe gesehen?
    vergeblich = np.zeros(karte.form, np.int16)         # So oft wollte der Arm hier hineinsehen, aber etwas stand davor
    verweigert, geduld = set(), False                   # Blicke, zu denen MoveIt keinen Weg fand
    blind = None                                        # nach so vielen Blicken lag es nur noch daran, siehe Wege.nur_blind

    def suchen(ganz):
        """Die besten Blicke, die noch nicht dran waren, und welche Zellen sie zeigen sollen, None beim Messen aus der Nähe.

        Messen geht vor, wenn es gleich genau genug wird. Sonst sieht er sich erst weiter um: Kennt er mehr freien Raum, kommt er
        näher heran. Neue Haltungen sucht er nur, wenn der Vorrat nichts hergibt, das dauert länger.
        """
        besser = GENAUER * fehler
        if not out.blicke or genau:
            plan = [(None, False), (None, True)]
        elif out.messung is None:
            plan = [(UNGENAU, False), (None, False), (UNGENAU, True), (None, True)]
        elif masken:
            plan = [(GENAU, False), (None, False), (GENAU, True), (None, True), (besser, False), (besser, True)]
        else:                                           # der Weg ist bekannt, nur der Gegenstand nicht genau genug gemessen
            plan = [(GENAU, False), (GENAU, True), (besser, False), (besser, True), (None, False)]
        rundum = [griffraum(karte, stelle if out.messung is None else out.messung.center)]
        for genug, fein in plan:
            for maske in (masken or rundum) if genug is None else rundum:
                blicke = umsicht.naechster(karte, maske, None if genug is None else ganz, schon, von,
                                           genau=min(genug or UNGENAU, UNGENAU), fein=fein)
                if blicke:
                    return blicke, maske & (karte.zustand == karten.UNBEKANNT) if genug is None else None
        return [], None

    for nummer_des_blicks in range(BLICKE + DAZU):
        if nummer_des_blicks >= BLICKE and not (genau and out.unbekannt and 0 < out.unbekannt[-1] <= FAST):
            break
        world.scene = replace(scene, obstacles=scene.obstacles + (karte,))
        ganz = out.ziel or szene.Cylinder('ungefaehr', (*stelle, oben + UNGEFAEHR[1] / 2), *UNGEFAEHR)
        blicke, gesucht = suchen(ganz)
        if not blicke and verweigert:                   # neben einer Tür findet MoveIt oft erst beim zweiten oder dritten Mal hin
            schon -= verweigert
            verweigert, geduld = set(), True
            blicke, gesucht = suchen(ganz)
        for _, nummer in blicke:
            schon.add(nummer)
            if any(fahren(umsicht.q[nummer], world.scene) for _ in range(GEDULD if geduld else 1)):
                von = umsicht.q[nummer]
                break
            verweigert.add(nummer)
        else:
            out.grund = out.grund or 'kein Blick dorthin'
            if blicke and not geduld:
                continue                                # alle drei lehnte MoveIt ab, es gibt noch andere
            break
        lage, tiefe, bilder, eigenes = aufnehmen()
        bedarf = None if gesucht is None or out.messung is None else Bedarf(karte, gesucht, umsicht.im_weg)
        erwartet = bedarf and bedarf.sichtbar(world.camera, lage, world.gripper_depth())
        karte.sehen(world.camera, lage, tiefe, bilder, eigenes)
        out.blicke += 1
        if bedarf:
            vergeblich += bedarf.umsonst(erwartet)
        gesehen = world.camera.points(tiefe) @ lage[:3, :3].T + lage[:3, 3]
        wo, wie = (stelle, daneben) if out.messung is None else (out.messung.center[:2], 0.005)
        messung = messen.measure(gesehen, wo, art, world.cfg, eigenes, oben, wie, bestaetigt, (world.camera, lage, tiefe))
        if messung.table_z:
            flaeche.kamera_stimmt(scene, messung.table_z)
            bestaetigt = True                           # spätere Blicke zeigen oft nur den Rand der Platte oder was daneben steht
        ziel = blick.body_of(messung, art) if messung.ok else None
        ganz_da = messung.ok and ganz_zu_sehen(world.camera, lage, tiefe, ziel, RAND[1])
        if messung.ok and daneben is not None:
            weg = math.dist(messung.center[:2] if ganz_da else messung.details['gesehen'], ort[:2]) - daneben
            if weg > (ANDERER if ganz_da else world.cfg['messen']['halb']):
                messung = replace(messung, ok=False, reason='dort steht etwas anderes')
        etwas = messung.ok or 'Zweifel' in messung.reason
        out.etwas_da |= etwas
        if messung.ok and messung.width > griff.GREIFBAR:       # von Weitem verschmilzt er manchmal mit dem, was dicht daneben steht
            messung = replace(messung, ok=False, reason='breiter, als der Greifer sich öffnet, oder etwas steht direkt daneben')
        if messung.ok:
            if ganz_da:
                hier = float(messfehler(ziel, lage[:3, 3], umsicht.je_m)[0])
                if hier < fehler:                                   # der genaueste Blick auf ihn zählt
                    out.messung, out.ziel, fehler, genau = messung, ziel, hier, hier <= GENAU
                    wege, abgelehnt = Wege(umsicht, scene, karte, ziel, griffe(messung, art, oben, neigung)), Counter()
            elif out.messung is None and math.dist(messung.details['gesehen'], stelle) > UNGEFAEHR[0]:
                weg = messung.details['gesehen'] - np.asarray(ort, float)[:2]       # halb gesehen sagt immerhin, wo er ungefähr steht
                weiter = 1.0 if daneben is None else min(1.0, daneben / max(np.linalg.norm(weg), 1e-9))    # aber nicht weiter weg, als es sein kann
                stelle = ort[:2] + weiter * weg
        elif out.messung is not None and leer_gesehen(karte, out.messung.center, out.ziel.radius, 0.5 * out.messung.height * HOCH_GENUG):
            # Aus der Nähe ist dort nichts: Es war eine Spiegelung, oder jemand hat ihn weggenommen.
            out.messung, out.ziel, fehler, genau, wege, masken, stelle = None, None, np.inf, False, None, [], np.asarray(ort, float)[:2]
        if out.messung is None:
            out.grund = 'der Gegenstand ist nicht ganz zu sehen' if messung.ok else messung.reason
            if not etwas and leer_gesehen(karte, stelle, world.cfg['messen']['suchradius']):
                out.etwas_da = False                                # was er aus der Ferne für etwas hielt, war nichts
                break
            continue
        # Nach einem neuen Blick kennt der Arm mehr freien Raum. Was MoveIt einmal ablehnte, geht jetzt vielleicht.
        frei, wege.ohne = karte.ohne(out.ziel), {n for n, oft in abgelehnt.items() if oft > 1}
        while True:
            wahl = _wie_gewuenscht(wege.moegliche(frei, GRIFFE, vergeblich), None if out.blicke > MIT_NEIGUNG else neigung)
            bekannt = [w for w in wahl if not w[0]] if genau else []
            if not bekannt:
                break
            out.wahl, out.karte = [(g, haltungen) for _, _, g, haltungen, _ in bekannt], frei
            out.fuer_moveit = wege.fuer_moveit(frei, [n for _, n, *_ in bekannt])
            out.plan = planen(out)
            if out.plan:
                out.unbekannt.append(0)
                out.grund, out.blind = '', False
                return out
            abgelehnt.update(n for _, n, *_ in bekannt)
            wege.ohne.update(abgelehnt)
            out.wahl, out.karte, out.fuer_moveit = [], karte, None
        masken = [w[-1] for w in wahl] if wahl and wahl[0][0] else []       # leer: Der Weg zum besten Griff ist schon bekannt
        out.erreichbar = bool(wahl) or wege.erreichbar
        if genau and blind is None and wege.nur_blind(frei):
            blind = out.blicke
        out.blind = blind is not None
        if out.blind and (not out.erreichbar or out.blicke - blind >= NOCH * geduldig and (not wahl or wahl[0][0] > ZU_VIEL)):
            out.grund = BLIND
            break
        if wahl:
            out.unbekannt.append(wahl[0][0])
            out.grund = (f'auf dem Weg zum Griff sind {wahl[0][0]} Zellen nicht zu sehen' if wahl[0][0] else
                         'der Gegenstand ist von hier nur ungenau zu messen')
        elif not out.erreichbar:
            out.grund = f'von hier aus kein Griff: {wege.gruende}'
            if genau or not (wege.blick_fehlt or knapp_erreichbar(wege, out.messung, art, oben, neigung, fehler)):
                break                                   # fehlt nur der Blick nach hinten, sagt er das erst, wenn er genau gemessen hat
        else:
            out.grund = 'kein Weg zum Griff' if abgelehnt else 'für jeden Griff steht etwas im Weg'
    return out


def knapp_erreichbar(wege, messung, art, oben, neigung, fehler):
    """Gäbe es einen Griff, wenn der Gegenstand um so viel woanders stünde oder kleiner wäre, wie die Messung danebenliegen kann?"""
    s = float(np.clip(fehler, *DANEBEN))
    for dx, dy in ((0.0, 0.0), (-s, 0.0), (s, 0.0), (0.0, -s), (0.0, s)):
        anders = replace(messung, center=messung.center + [dx, dy, 0.0], width=messung.width - s / 2, length=messung.length - s)
        if Wege(wege.umsicht, wege.scene, wege.karte, blick.body_of(anders, art), griffe(anders, art, oben, neigung)).erreichbar:
            return True
    return False


def _wie_gewuenscht(wahl, neigung):
    """Von diesen möglichen Griffen nur die mit der gewünschten Neigung, falls es welche gibt."""
    return [w for w in wahl if w[2].pitch_deg == neigung] or wahl


def rueckt(g):
    """So weit schiebt dieser Griff den Gegenstand beim Schließen höchstens von sich weg, m."""
    return RUECKT if g.width is not None and g.width - g.side > SCHRAEG else 0.0


def griffe(messung, art, oben, neigung=None):
    """Griffe für den gemessenen Gegenstand, der beste zuerst, jeder erst hoch, dann niedrig angehoben (HEBEN).

    neigung: So weit soll der Greifer am liebsten nach unten zeigen, Grad. None: am liebsten waagrecht.
    """
    hoch, ort = oben + griff.grip_height(messung.height), messung.center[:2]
    je_hoehe = [griff.box_candidates(ort, hoch, messung.yaw, messung.width, messung.length, heben) if art == 'schachtel'
                else griff.candidates(ort, hoch, heben) for heben in HEBEN]
    return sorted((g for paar in zip(*je_hoehe) for g in paar), key=lambda g: neigung is not None and g.pitch_deg != neigung)
