"""Wohin sieht die Handkamera als Nächstes? Ohne ROS.

Der Arm darf hinter der Kante nur dorthin, wo die Kamera freien Raum gesehen hat (roboterarm_planning.karte). Also sieht er
sich um, bis er den Raum kennt, den der Griff braucht. Jeder Blick wird so gewählt, dass er möglichst viel vom noch
Unbekannten zeigt. Beim ersten ist hinter der Kante alles gesperrt, der Arm bleibt also davor. Die nächsten dürfen schon in
den freien Teil hinein. So geht es an jeder Fläche gleich, ob Couchtisch oder Küchenzeile, voll oder leer.

Die Haltungen dafür kommen aus einem festen Vorrat (config/blicke.yaml, geschrieben von tools/nachmessen/blicke.py). Sie zu
jeder Fläche neu zu berechnen, dauerte 12 bis 20 s und fand oft keine, bei der der Arm vor der Kante bleibt.
"""
import copy
import itertools
from dataclasses import dataclass, field, replace

import numpy as np
import yaml
from scipy import ndimage

from roboterarm_planning import erreichbar, flaeche, griff
from roboterarm_planning import karte as karten
from roboterarm_planning.koerper_pruefen import umriss
from roboterarm_planning.pruefung import check_path, clearances

from . import blick, kuenstlich, messen

# So viel Raum hinter der Kante braucht der Arm für einen Griff, m, um die Stelle herum: 103 Griffe an Flächen von 0,55 bis
# 0,94 m belegten bis 4 cm dahinter, 18 cm nach außen, 10 cm nach innen und 22 cm in die Höhe (26.12.2026).
HINTER, AUSSEN, INNEN, HOCH = 0.06, 0.18, 0.12, 0.24
WENIG = 0.15                    # ein Blick, der weniger vom Fehlenden zeigt, lohnt die Fahrt nicht
LUFT = 0.012                    # m um den Arm in der Haltung, etwas mehr als seine Bahnen lassen (ablauf.ABSTAND)
BLICKE = 6                      # öfter sieht der Arm für einen Griff nicht hin
GRIFFE = 3                      # so viele mögliche Griffe werden verglichen: Welcher braucht am wenigsten Unbekanntes?
VERSUCHE = 40                   # so viele Haltungen werden höchstens genau geprüft
VIELE = 2000                    # Zellen
NAH = 0.15, 0.28                # m vom Gegenstand: Aus dieser Nähe misst die Kamera ihn genau
MITTIG = 0.94                   # Kosinus: höchstens 20 Grad neben der Bildmitte
BLOCK = 10                      # Bildpunkte: So grob reicht es, um zu schätzen, was ein Blick zeigt.
JE_GLIED = 40                   # Punkte auf jedem Glied für die schnelle Vorauswahl


_GROB = {}


def punkte(arm, q):
    """Wenige Punkte auf der Hülle des Arms für viele Haltungen, (n, Punkte, 3)."""
    if not _GROB:
        geometrie, rng = kuenstlich.World().geometry, np.random.default_rng(1)
        for i, (link, alle) in enumerate(sorted(umriss(geometrie).items())):
            if link != 'arm_base_link':
                _GROB[int(link[-1])] = alle[rng.choice(len(alle), min(JE_GLIED, len(alle)), replace=False)]
    lagen = arm.links(q)
    return np.concatenate([np.einsum('nij,pj->npi', lagen[i - 1][:, :3, :3], p) + lagen[i - 1][:, None, :3, 3]
                           for i, p in sorted(_GROB.items())], axis=1)


def griffraum(karte, ort):
    """Zellen um eine gemeldete Stelle, die ein Griff dort brauchen kann: Maske wie karte.zustand."""
    x, y, _ = karte.lokal([[ort[0], ort[1], karte.ursprung[2]]])[0]
    i, j, k = np.ogrid[tuple(slice(0, n) for n in karte.form)]
    i, j, k = ((v + 0.5) * karten.ZELLE for v in (i, j, k))
    return (i <= x + HINTER) & (j >= y - AUSSEN) & (j <= y + INNEN) & (k <= HOCH)


class Bedarf:
    """Der Raum, den der Arm braucht (Maske), und was davon noch unbekannt ist."""

    def __init__(self, karte, maske):
        self.karte = karte
        offen = maske & (karte.zustand == karten.UNBEKANNT)
        self.offen = int(offen.sum())
        nummer = np.argwhere(offen)
        if len(nummer) > VIELE:                         # zum Schätzen reicht dann jede achte Zelle
            nummer = nummer[np.all(nummer % 2 == 0, axis=1)]
        self.zellen = karte.ort(nummer)
        self.niedrig = (nummer[:, 2] + 0.5) * karten.ZELLE < karten.NIEDRIG
        self.belegt = karte.ort(np.argwhere(karte.zustand == karten.BELEGT))

    def zeigt(self, kamera, lage, greifer=None):
        """Geschätzter Anteil des Unbekannten, den ein Blick aus dieser Lage zeigt. greifer: sein festes Tiefenbild."""
        if not len(self.zellen):
            return 0.0
        p = (self.zellen - lage[:3, 3]) @ lage[:3, :3]
        z, (u, v) = p[:, 2], _bildpunkt(kamera, p)
        im_bild = (z > kamera.min_range) & (u >= 0) & (u < kamera.width) & (v >= 0) & (v < kamera.height)
        if not im_bild.any():
            return 0.0
        dahinter = self._hintergrund(kamera, lage, greifer)[v[im_bild] // BLOCK, u[im_bild] // BLOCK]
        # Wo hinter einer Zelle nichts zu sehen ist, sagt das Bild auch nichts über sie.
        frei = (dahinter <= kamera.max_range) & (z[im_bild] + np.where(self.niedrig[im_bild], -0.01, 0.02) < dahinter)
        return float(frei.sum()) / len(self.zellen)

    def _hintergrund(self, kamera, lage, greifer):
        """Was die Kamera von dort sähe, soweit bekannt, in groben Blöcken: Platte, schon Gesehenes und der Greifer (0)."""
        u, v = np.meshgrid((np.arange(kamera.width // BLOCK) + 0.5) * BLOCK, (np.arange(kamera.height // BLOCK) + 0.5) * BLOCK)
        strahl = np.stack([(u - kamera.cx) / kamera.fx, (v - kamera.cy) / kamera.fy, np.ones_like(u)], axis=-1) @ lage[:3, :3].T
        with np.errstate(divide='ignore', invalid='ignore'):
            platte = (self.karte.ursprung[2] - lage[2, 3]) / strahl[..., 2]
        platte = np.where(platte > 0, platte, np.inf)
        auf = lage[:3, 3] + np.where(np.isfinite(platte), platte, 0.0)[..., None] * strahl
        hinter_der_kante = self.karte.lokal(auf.reshape(-1, 3))[:, 0].reshape(platte.shape) > 0
        tiefe = np.where(hinter_der_kante, platte, np.inf)
        if len(self.belegt):
            p = (self.belegt - lage[:3, 3]) @ lage[:3, :3]
            p = p[p[:, 2] > kamera.min_range]
            u, v = _bildpunkt(kamera, p)
            im_bild = (u >= 0) & (u < kamera.width) & (v >= 0) & (v < kamera.height)
            davor = np.full(tiefe.shape, np.inf)
            np.minimum.at(davor, (v[im_bild] // BLOCK, u[im_bild] // BLOCK), p[im_bild, 2])
            tiefe = np.minimum(tiefe, ndimage.minimum_filter(davor, 3))
        if greifer is not None:
            tiefe = np.where(greifer[BLOCK // 2::BLOCK, BLOCK // 2::BLOCK] < 1.0, 0.0, tiefe)
        return tiefe


def _bildpunkt(kamera, p):
    with np.errstate(divide='ignore', invalid='ignore'):
        u, v = kamera.fx * p[:, 0] / p[:, 2] + kamera.cx, kamera.fy * p[:, 1] / p[:, 2] + kamera.cy
    return tuple(np.where(np.isfinite(w), np.clip(w, -1e6, 1e6), -1).astype(int) for w in (u, v))


class Umsicht:
    """Wählt zu einer Karte die Haltung für den nächsten Blick. world: kuenstlich.World, ihre Szene enthält die Karte."""

    def __init__(self, world):
        self.world, arm = world, world.arm
        self.huelle = copy.copy(world.geometry)         # die einfachen Körper, mit denen MoveIt plant
        self.huelle.points = umriss(world.geometry)
        vorrat = yaml.safe_load((kuenstlich.share('roboterarm_nachmessen') / 'config' / 'blicke.yaml').read_text(encoding='utf-8'))
        self.q = np.radians(np.array(vorrat['blicke'], float))
        self.punkte = punkte(arm, self.q)
        # Der Körper des Roboters steht fest, was an ihn stößt, fällt gleich weg.
        flach, frei = self.punkte.reshape(-1, 3), np.ones(len(self.q), bool)
        for b in world.scene.obstacles:
            if b.name not in ('tisch', 'boden', karten.Karte.name):
                frei &= ~b.contains(flach).reshape(self.punkte.shape[:2]).any(axis=1)
        self.q, self.punkte = self.q[frei], self.punkte[frei]
        self.lagen = arm.links(self.q)[-1] @ arm.camera_nominal

    def naechster(self, karte, maske, nah=None, ohne=(), anzahl=3):
        """Die besten Haltungen, um das Unbekannte in der Maske zu sehen: [(gesehener Anteil davon, Nummer)], beste zuerst.

        Die Winkel zur Nummer stehen in self.q. ohne: Nummern, die schon dran waren. nah: Punkt, den die Kamera dabei aus der
        Nähe mitten im Bild haben soll, um den Gegenstand dort zu messen.
        """
        world, bedarf = self.world, Bedarf(karte, maske)
        if not bedarf.offen and nah is None:
            return []
        p = karte.lokal(self.punkte.reshape(-1, 3))
        in_der_platte = (p[:, 0] > 0) & (p[:, 2] < 0)
        zu_nah = in_der_platte | (karte.distance(self.punkte.reshape(-1, 3)) < LUFT)
        frei = ~zu_nah.reshape(self.punkte.shape[:2]).any(axis=1)
        frei[list(ohne)] = False
        if nah is not None:
            hin = np.asarray(nah) - self.lagen[:, :3, 3]
            weit = np.linalg.norm(hin, axis=1)
            frei &= (weit >= NAH[0]) & (weit <= NAH[1]) & (np.einsum('ni,ni->n', hin, self.lagen[:, :3, 2]) > MITTIG * weit)
        greifer = world.gripper_depth()
        blicke = sorted(((bedarf.zeigt(world.camera, self.lagen[i], greifer), i) for i in np.flatnonzero(frei)), reverse=True)
        gut = []
        for zeigt, i in blicke[:VERSUCHE]:
            if (zeigt < WENIG and nah is None) or len(gut) == anzahl:
                break
            if self.frei(self.q[i]):
                gut.append((zeigt, i))
        return gut

    def frei(self, q):
        """Hält der Arm in dieser Haltung Abstand zu Körper, Fläche und allem, was niemand gesehen hat?"""
        world = self.world
        fuss = {('arm_base_link', b.name) for b in world.scene.obstacles}
        return (not clearances(world.geometry, world.scene, blick.JOINTS, q, LUFT, skip=fuss)
                and check_path(self.huelle, world.scene, blick.JOINTS, [q], skip=fuss) is None)


@dataclass
class Fund:
    """Was beim Umsehen herauskam. griff ist None, wenn grund sagt, woran es lag."""
    grund: str = ''
    messung: messen.Measurement = None
    griff: object = None            # griff.Grasp
    haltungen: list = None          # Winkel vom Vorgriff bis angehoben
    karte: karten.Karte = None
    ziel: object = None             # Hülle des Gegenstands für die Planung
    blicke: int = 0
    unbekannt: list = field(default_factory=list)       # je Blick: so viele Zellen fehlten danach noch auf dem Weg zum Griff


def erkunden(umsicht, pruefer, scene, ort, art, fahren, aufnehmen, melden=lambda text: None):
    """Sieht sich um, bis der Weg zu einem Griff bekannt ist, und misst dabei den Gegenstand bei ort (x, y).

    scene: mit der gemessenen Fläche, ohne Karte. fahren(q, scene): fährt den Arm dorthin, durch die Szene mit der Karte,
    True, wenn er da ist. aufnehmen(): (Lage der Kamera, Tiefenbild, Zahl der Bilder darin, Filter für die eigenen Finger).

    1. Überblick von vor der Kante auf den Raum um die gemeldete Stelle.
    2. Den Gegenstand messen, einmal aus der Nähe.
    3. Einen Griff suchen, als wäre alles Ungesehene frei, und dort nachsehen, wo der Arm für ihn hindurch müsste.
    Fertig ist er, wenn auf diesem Weg nichts mehr unbekannt ist.
    """
    world, karte, oben = umsicht.world, karten.Karte(scene), scene.table_top_z
    out, masken, genau, schon, strecken = Fund(karte=karte), [griffraum(karte, ort)], False, set(), []
    for _ in range(BLICKE):
        world.scene = replace(scene, obstacles=scene.obstacles + (karte,))
        nah = None if out.messung is None or genau else (*out.messung.center[:2], oben + out.messung.height / 2)
        blicke = umsicht.naechster(karte, masken[0], nah, schon) if nah is not None else []
        genau = genau or nah is not None
        for maske in masken:
            blicke = blicke or umsicht.naechster(karte, maske, None, schon)
        for _, nummer in blicke:
            schon.add(nummer)
            if fahren(umsicht.q[nummer], world.scene):
                break
        else:
            out.grund = out.grund or 'kein Blick dorthin'
            break
        lage, tiefe, bilder, eigenes = aufnehmen()
        karte.sehen(world.camera, lage, tiefe, bilder, eigenes)
        out.blicke += 1
        punkte_ = world.camera.points(tiefe) @ lage[:3, :3].T + lage[:3, 3]
        messung = messen.measure(punkte_, ort if out.messung is None else out.messung.center[:2], art, world.cfg, eigenes, oben)
        if messung.table_z:
            flaeche.kamera_stimmt(scene, messung.table_z)
        if messung.ok and (nah is not None or out.messung is None):
            out.messung, strecken = messung, pruefer.strecken(griffe(messung, art, oben))
        if out.messung is None:
            out.grund, masken = messung.reason, [griffraum(karte, ort)]
            continue
        out.ziel, wahl = blick.body_of(out.messung, art), []
        frei = karte.ohne(out.ziel)
        vielleicht = replace(scene, obstacles=scene.obstacles + (frei.nur_belegtes(),))
        for g, haltungen in itertools.islice(pruefer.freie(vielleicht, strecken, out.ziel), GRIFFE):
            raum = frei.raum(world.geometry, blick.JOINTS, haltungen, erreichbar.LUFT) \
                | frei.raum(pruefer.huelle, blick.JOINTS, haltungen, 0.0)
            fehlt = raum & (frei.zustand == karten.UNBEKANNT)
            wahl.append((int(fehlt.sum()), len(wahl), g, haltungen, fehlt))
        if not wahl:
            out.grund, masken = 'kein Griff frei', [griffraum(karte, out.messung.center)]
            continue
        wahl.sort(key=lambda w: w[:2])
        fehlt, _, g, haltungen, _ = wahl[0]
        masken = [w[-1] for w in wahl]
        out.unbekannt.append(fehlt)
        out.grund = f'auf dem Weg zum Griff sind {fehlt} Zellen nicht zu sehen'
        if not fehlt and genau:
            out.grund, out.griff, out.haltungen, out.karte = '', g, haltungen, frei
            break
    return out


def griffe(messung, art, oben):
    """Griffe für den gemessenen Gegenstand, der beste zuerst."""
    hoch = oben + griff.grip_height(messung.height)
    if art == 'schachtel':
        return griff.box_candidates(messung.center[:2], hoch, messung.yaw, messung.width, messung.length)
    return griff.candidates(messung.center[:2], hoch)
