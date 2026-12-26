"""Karte der Umgebung über einer Fläche: Was die Handkamera frei gesehen hat, ist frei. Alles andere gilt als belegt.

Ohne ROS. Der Raum hinter der Vorderkante ist in Zellen von 1 cm geteilt. Am Anfang sind alle gesperrt. Jedes Tiefenbild
macht die Zellen frei, durch die die Kamera hindurchgesehen hat, und merkt sich, wo sie etwas getroffen hat. So braucht der
Arm nicht zu wissen, was da steht: Vase, Hängeschrank und die Wände eines Fachs sind dasselbe, nämlich nicht frei. Auch der
Schatten hinter einem Gegenstand bleibt gesperrt, bis ein anderer Blick ihn zeigt.

Vor der Kante gilt der Raum als frei: Von dort kam der Roboter.
"""
import math

import numpy as np
from scipy import ndimage

from . import pruefung
from .szene import Box

ZELLE = 0.01                    # m
TIEF, HOCH = 0.50, 0.75         # m hinter der Kante und über der Fläche: So groß ist der Raum, in dem der Arm arbeitet.
SEITE = -0.65, 0.55             # m neben der Schulter, außen und zur Robotermitte
NIEDRIG = 0.03                  # m: Wo die Platte selbst zu sehen ist, steht darauf nichts. So weit darüber gilt das.
PLATTE = 0.006                  # m, darunter gehört ein Punkt zur Fläche. Weiter weg mehr, siehe rauschen
TREFFER = 3                     # so viele Bildpunkte in einer Zelle, dann ist dort etwas
SCHARF = 0.7                    # ein Blick aus weniger als dem 0,7-fachen Abstand zählt mehr als der alte
HALB = 0.87                     # halbe Raumdiagonale einer Zelle, in Zellen
FENSTER = (3, 5, 9, 15, 21, 31, 45, 65, 95)     # Bildpunkte, so groß erscheint eine Zelle, je näher, desto größer
LUECKE = 5                      # Bildpunkte: Schmalere Lücken an Kanten werden gefüllt. Wie breit sie wirklich sind, zeigt A8.
MITTELN = 4                     # Mehr Bilder machen das Rauschen nicht kleiner, der Rest ist in jedem Bild derselbe.
GEHOERT_DAZU, SCHATTEN = 0.010, 0.025       # m um einen vermessenen Gegenstand, siehe ohne
INSEL = 100                     # Zellen: Bis zu dieser Größe gilt „nichts schwebt“, siehe _inseln
AUSSEN = 1.5                    # m, so weit reicht die Sperre um die Karte herum
UNBEKANNT, FREI, BELEGT = 0, 1, 2


class Karte:
    """Verhält sich in der Szene wie ein einziger Körper aus vielen Zellen.

    scene: mit der gemessenen Fläche (flaeche.Flaeche.in_szene). Die Karte steht so gedreht wie sie.
    """
    name = 'karte'

    def __init__(self, scene):
        tisch = next(b for b in scene.obstacles if b.name == 'tisch')
        c, s = math.cos(tisch.yaw), math.sin(tisch.yaw)
        self.yaw, self.dreh = tisch.yaw, np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        # Ab der gemessenen Kante, nicht ab der geplanten: Dazwischen liegt nur Luft, hinter der die Kamera nichts sieht.
        vorn = scene.table_front_x * c                                              # Lot von der Schulter auf die Kante
        self.ursprung = self.dreh @ np.array([vorn, SEITE[0], 0.0]) + [0.0, 0.0, scene.table_top_z]
        self.form = tuple(round(v / ZELLE) for v in (TIEF, SEITE[1] - SEITE[0], HOCH))
        self.zustand = np.zeros(self.form, np.uint8)
        self.abstand = np.full(self.form, np.inf, np.float32)       # aus welcher Entfernung zuletzt gesehen
        self.bilder = 0
        self._weg = None

    # ---- Bilder eintragen --------------------------------------------------------------------------------------------

    def mitten(self):
        """Mitte jeder Zelle im Rahmen des Arms, (n, 3)."""
        return self.ort(np.stack(np.unravel_index(np.arange(self.zustand.size), self.form), axis=1))

    def ort(self, nummer):
        """Mitte der Zellen mit diesen Nummern (n, 3) im Rahmen des Arms."""
        return (np.reshape(nummer, (-1, 3)) + 0.5) * ZELLE @ self.dreh.T + self.ursprung

    def lokal(self, punkte):
        return (np.atleast_2d(punkte) - self.ursprung) @ self.dreh

    def sehen(self, kamera, lage, tiefe, bilder=1, eigenes=None):
        """Ein Tiefenbild eintragen. lage: optischer Rahmen im Rahmen des Arms (4x4), z in Blickrichtung.

        bilder: aus so vielen Bildern gemittelt, das macht das Rauschen kleiner. eigenes(punkte) sagt, welche Punkte auf dem
        eigenen Greifer liegen.
        """
        bilder = min(bilder, MITTELN)
        strahlen = kamera.rays()
        punkte = (strahlen * tiefe[..., None]).reshape(-1, 3) @ lage[:3, :3].T + lage[:3, 3]
        gueltig = (tiefe > 0).ravel()
        if eigenes is not None:
            gueltig[gueltig] = ~eigenes(punkte[gueltig])
        bild = np.where(gueltig.reshape(tiefe.shape), tiefe, 0.0)
        streuung = kamera.noise_02 / math.sqrt(bilder) * (bild.ravel()[gueltig] / 0.2) ** 2     # m, wächst mit dem Quadrat
        treffer, platte, weit = self._treffer(punkte[gueltig], bild.ravel()[gueltig], streuung)
        frei, entfernung = self._durchgesehen(kamera, lage, _luecken_fuellen(bild), bilder)
        # Wo die Platte zu sehen ist, kann nichts auf ihr stehen, sonst hätte es sie verdeckt. Gleich neben einem Gegenstand
        # gilt das nicht: In derselben Zelle ist dort vorn noch Platte und hinten schon er.
        unten = round(NIEDRIG / ZELLE)
        daneben = ndimage.binary_dilation((treffer >= TREFFER).any(axis=2), np.ones((3, 3)))
        frei[:, :, :unten] |= ((platte >= TREFFER) & ~daneben)[:, :, None]
        entfernung[:, :, :unten] = np.minimum(entfernung[:, :, :unten], weit[:, :, None])
        neu = np.where(treffer >= TREFFER, BELEGT, np.where(frei, FREI, UNBEKANNT)).astype(np.uint8)
        gesehen = neu != UNBEKANNT
        besser = gesehen & ((self.zustand == UNBEKANNT) | (entfernung < SCHARF * self.abstand))
        dazu = gesehen & ~besser & (neu == BELEGT)                  # im Zweifel belegt
        self.zustand[besser | dazu] = neu[besser | dazu]
        self.abstand[besser] = entfernung[besser]
        self.bilder += 1
        self._inseln()

    def _inseln(self):
        """Ungesehenes, das ringsum an freien Raum grenzt, ist frei: Was dort wäre, müsste schweben.

        Es bleibt gesperrt, wenn es an die Fläche, an etwas Belegtes oder an den Rand der Karte stößt, außer nach vorn, wo
        der Roboter steht.
        """
        teile, anzahl = ndimage.label(self.zustand != FREI, np.ones((3, 3, 3)))
        groesse = np.bincount(teile.ravel(), minlength=anzahl + 1)
        fest = groesse > INSEL
        fest[np.unique(teile[self.zustand == BELEGT])] = True
        for rand in (teile[-1], teile[:, 0], teile[:, -1], teile[:, :, 0], teile[:, :, -1]):
            fest[np.unique(rand)] = True
        self.zustand[~fest[teile]] = FREI
        self._weg = None

    def _treffer(self, punkte, entfernung, streuung):
        """Bildpunkte je Zelle, Bildpunkte auf der Platte je Säule, und aus welcher Entfernung diese zu sehen war."""
        p = self.lokal(punkte)
        grenze = np.maximum(PLATTE, 3.0 * streuung)
        zelle = np.floor(p / ZELLE).astype(int)
        nx, ny, nz = self.form
        neben = (zelle[:, 0] >= 0) & (zelle[:, 0] < nx) & (zelle[:, 1] >= 0) & (zelle[:, 1] < ny)
        drin = neben & (p[:, 2] > grenze) & (zelle[:, 2] < nz)
        treffer = np.bincount(np.ravel_multi_index(zelle[drin].T, self.form), minlength=nx * ny * nz).reshape(self.form)
        # Aus der Ferne ist ein Brett nicht von der Platte zu unterscheiden. Dann sagt das Bild über das Flache nichts.
        auf = neben & (np.abs(p[:, 2]) <= PLATTE) & (grenze <= PLATTE)
        saeule = zelle[auf, 0] * ny + zelle[auf, 1]
        platte = np.bincount(saeule, minlength=nx * ny)
        weit = np.bincount(saeule, weights=entfernung[auf], minlength=nx * ny) / np.maximum(platte, 1)
        return treffer, platte.reshape(nx, ny), np.where(platte > 0, weit, np.inf).reshape(nx, ny)

    def _durchgesehen(self, kamera, lage, bild, bilder):
        """Zellen, die ganz vor allem liegen, was die Kamera in ihrer Richtung sieht, und ihre Entfernung."""
        inv = np.linalg.inv(lage)
        p = self.mitten() @ inv[:3, :3].T + inv[:3, 3]
        z = p[:, 2]
        frei, weit = np.zeros(len(p), bool), np.full(len(p), np.inf, np.float32)
        vorn = np.flatnonzero(z > kamera.min_range)
        u = np.round(kamera.fx * p[vorn, 0] / z[vorn] + kamera.cx).astype(int)
        v = np.round(kamera.fy * p[vorn, 1] / z[vorn] + kamera.cy).astype(int)
        im_bild = (u >= 0) & (u < kamera.width) & (v >= 0) & (v < kamera.height)
        vorn, u, v = vorn[im_bild], u[im_bild], v[im_bild]
        breite = 2 * kamera.fx * HALB * ZELLE / z[vorn] + 1             # Bildpunkte, über die sich die Zelle erstreckt
        luft = HALB * ZELLE + 3.0 * kamera.noise_02 / math.sqrt(bilder) * (z[vorn] / 0.2) ** 2
        stufe = np.searchsorted(FENSTER, breite)
        for k in range(len(FENSTER)):
            hier = stufe == k
            if not hier.any():
                continue
            naechstes = ndimage.minimum_filter(bild, FENSTER[k], mode='constant', cval=0.0)
            frei[vorn[hier]] = z[vorn[hier]] + luft[hier] < naechstes[v[hier], u[hier]]
        weit[vorn] = z[vorn]
        return frei.reshape(self.form), weit.reshape(self.form)

    # ---- in der Szene ------------------------------------------------------------------------------------------------

    def gesperrt(self):
        return self.zustand != FREI

    def kopie(self, gesperrt):
        """Dieselbe Karte mit anderen gesperrten Zellen."""
        neu = object.__new__(Karte)
        neu.__dict__.update(self.__dict__)
        neu.zustand = np.where(gesperrt, np.where(self.zustand == FREI, BELEGT, self.zustand), FREI).astype(np.uint8)
        neu.abstand, neu._weg = self.abstand.copy(), None
        return neu

    def nur_belegtes(self):
        """Als wäre alles frei, was niemand gesehen hat. Nur um zu suchen, wohin sich ein Blick lohnt, nie zum Fahren."""
        return self.kopie(self.zustand == BELEGT)

    def raum(self, geometrie, gelenke, haltungen, luft, schritt=2.0):
        """Zellen, durch die der Arm auf dieser Bahn kommt, mit so viel Luft rundherum: Maske wie zustand."""
        maske = np.zeros(self.form, bool)
        for q in pruefung.fill_in(haltungen, schritt):
            punkte = geometrie.world_points(dict(zip(gelenke, q)))
            zelle = np.floor(self.lokal(np.vstack([p for link, p in punkte.items() if link != 'arm_base_link'])) / ZELLE).astype(int)
            maske[tuple(zelle[np.all((zelle >= 0) & (zelle < self.form), axis=1)].T)] = True
        if luft > 0 and maske.any():
            maske = ndimage.distance_transform_edt(~maske) * ZELLE - ZELLE / 2 <= luft
        return maske

    def ohne(self, koerper):
        """Ohne einen Gegenstand, den der Arm vermessen hat und einzeln berücksichtigt, etwa den, den er greift.

        Belegtes gehört bis GEHOERT_DAZU neben seiner Hülle zu ihm, alles weitere ist ein Nachbar. Ungesehenes bis SCHATTEN
        zählt nicht: Dort verdeckt er selbst den Blick. Die Finger kommen von vorn und gehen neben ihm vorbei, was ganz in
        seinem Schatten steht, erreichen sie nicht.
        """
        mitten = self.mitten()
        dazu = (koerper.contains(mitten, GEHOERT_DAZU)
                | koerper.contains(mitten, SCHATTEN) & (self.zustand.ravel() == UNBEKANNT)).reshape(self.form)
        neu = self.kopie(self.gesperrt() & ~dazu)
        neu._inseln()
        return neu

    def dicker(self, um):
        """Alles Gesperrte nach jeder Seite um so viel größer, für Fahrten mit Abstand."""
        return self.kopie(self.gesperrt() | (self._entfernung() <= um))

    def _entfernung(self):
        """Je Zelle der Abstand zur nächsten gesperrten, m, 0 in einer gesperrten."""
        if self._weg is None:
            sperre = self.gesperrt()
            weg = ndimage.distance_transform_edt(~sperre) * ZELLE if sperre.any() else np.full(self.form, AUSSEN)
            self._weg = np.where(sperre, 0.0, np.maximum(weg - ZELLE / 2, 1e-6)).astype(np.float32)
        return self._weg

    def distance(self, punkte):
        """Abstand von Punkten zum nächsten Gesperrten, m, 0 darin. Rund um die Karte ist hinter der Kante alles gesperrt."""
        p = self.lokal(punkte)
        zelle = np.floor(p / ZELLE).astype(int)
        drin = np.all((zelle >= 0) & (zelle < self.form), axis=1)
        weg = np.maximum(-p[:, 0], 0.0)                             # vor der Kante: so weit bis zu ihr
        weg[p[:, 2] < 0] = AUSSEN                                   # unter der Fläche ist die Fläche selbst zuständig
        weg[drin] = self._entfernung()[tuple(zelle[drin].T)]
        nah = ~drin & (p[:, 0] < 0) & (p[:, 0] > -0.10) & (p[:, 2] >= 0)
        if nah.any():                                               # knapp davor zählt, was gleich dahinter gesperrt ist
            q = np.clip(zelle[nah], 0, np.array(self.form) - 1)
            weg[nah] = np.hypot(p[nah, 0], self._entfernung()[tuple(q.T)])
        return weg

    def contains(self, punkte, margin=0.0):
        return self.distance(punkte) <= margin

    def bounds(self):
        """Achsparalleler Hüllquader mit der Sperre rundherum."""
        lo, hi = np.array([0.0, SEITE[0] - AUSSEN, 0.0]), np.array([TIEF + AUSSEN, SEITE[1] + AUSSEN, HOCH + AUSSEN])
        ecken = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        ecken = (ecken - [0.0, SEITE[0], 0.0]) @ self.dreh.T + self.ursprung
        return ecken.min(0), ecken.max(0)

    def quader(self, stufe=2):
        """Das Gesperrte als möglichst wenige Quader für MoveIt, in Zellen von stufe cm, und die Sperre rundherum."""
        n = [-(-v // stufe) for v in self.form]
        voll = np.ones([v * stufe for v in n], bool)
        voll[tuple(slice(0, v) for v in self.form)] = self.gesperrt()
        grob = voll.reshape(n[0], stufe, n[1], stufe, n[2], stufe).any(axis=(1, 3, 5))
        h = stufe * ZELLE
        teile = [(np.array(lo) * h, np.array(hi) * h) for lo, hi in zusammenfassen(grob)]
        x, y, z = (v * ZELLE for v in self.form)
        a = AUSSEN
        teile += [(np.array(lo), np.array(hi)) for lo, hi in (((x, -a, 0), (x + a, y + a, z + a)), ((0, -a, 0), (x, 0, z + a)),
                                                              ((0, y, 0), (x, y + a, z + a)), ((0, 0, z), (x, y, z + a)))]
        return [Box(f'karte_{i}', tuple(self.dreh @ ((lo + hi) / 2) + self.ursprung), tuple(hi - lo), self.yaw)
                for i, (lo, hi) in enumerate(teile)]


def _luecken_fuellen(bild):
    """Schmale Lücken bekommen den kleinsten Wert ringsum, größere Löcher bleiben unbekannt (0).

    An jeder Kante eines Gegenstands fehlen einer Stereokamera ein paar Bildpunkte. Dort liegt entweder der Gegenstand oder
    das dahinter, also nichts Näheres als der nächste Nachbar.
    """
    da = bild > 0
    schmal = ndimage.binary_closing(np.pad(da, LUECKE), np.ones((LUECKE, LUECKE)))[LUECKE:-LUECKE, LUECKE:-LUECKE] & ~da
    return np.where(schmal, ndimage.minimum_filter(np.where(da, bild, np.inf), LUECKE, mode='nearest'), bild)


def zusammenfassen(voll):
    """Deckt alle gesetzten Zellen mit Quadern ab, keine Zelle doppelt: [(von, bis)], bis ausgeschlossen."""
    offen, teile = voll.copy(), []
    nx, ny, nz = voll.shape
    for x, y, z in np.argwhere(voll):
        if not offen[x, y, z]:
            continue
        z1 = z + 1
        while z1 < nz and offen[x, y, z1]:
            z1 += 1
        y1 = y + 1
        while y1 < ny and offen[x, y1, z:z1].all():
            y1 += 1
        x1 = x + 1
        while x1 < nx and offen[x1, y:y1, z:z1].all():
            x1 += 1
        offen[x:x1, y:y1, z:z1] = False
        teile.append(((x, y, z), (x1, y1, z1)))
    return teile
