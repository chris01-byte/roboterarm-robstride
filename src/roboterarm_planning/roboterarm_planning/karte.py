"""Karte der Umgebung über einer Fläche: Was die Handkamera frei gesehen hat, ist frei. Alles andere gilt als belegt.

Ohne ROS. Der Raum über der Fläche ist in Zellen von 5 mm geteilt. Am Anfang sind alle gesperrt. Jedes Tiefenbild
macht die Zellen frei, durch die die Kamera hindurchgesehen hat, und merkt sich, wo sie etwas getroffen hat. So braucht der
Arm nicht zu wissen, was da steht: Vase, Hängeschrank und die Wände eines Fachs sind dasselbe, nämlich nicht frei. Auch der
Schatten hinter einem Gegenstand bleibt gesperrt, bis ein anderer Blick ihn zeigt.

Die Karte beginnt 9 cm vor der Kante und dort 5 cm unter der Fläche: Geschlossene Türen und Schubladen stehen mit ihren
Griffen vor, manchmal auch ein Pfannenstiel. Darunter gilt der Streifen immer als belegt (flaeche.FRONT). Weiter vorn ist der
Raum frei: Von dort kam der Roboter.
"""
import math

import numpy as np
from scipy import ndimage

from .szene import Box

# m. Mit 1 cm hielt der Arm überall gut 3 cm Abstand und fand zwischen eng stehenden Dingen 5 von 12 möglichen Griffen nicht.
ZELLE = 0.005
TIEF, HOCH = 0.42, 0.50         # m hinter der Kante und über der Fläche: So groß ist der Raum, in dem der Arm arbeitet.
SEITE = -0.60, 0.40             # m neben der Schulter, außen und zur Robotermitte
# m vor der Kante und dort unter der Fläche: So weit reicht die Karte dem Arm entgegen. Ein Türblatt ist 2 cm dick, sein Griff steht
# 3 bis 6 cm davor. Was höchstens 9 cm vorsteht, meldet der L2 des HomeMy nicht (contracts/flaeche.md, Regel 4).
VORN, UNTEN = 0.09, 0.05
NIEDRIG = 0.03                  # m: Wo die Platte selbst zu sehen ist, steht darauf nichts. So weit darüber gilt das.
PLATTE = 0.006                  # m, darunter gehört ein Punkt zur Fläche. Weiter weg mehr, siehe rauschen
# Bildpunkte in einer Zelle, und so viel ihrer Fläche müssen sie bedecken: Dann ist dort etwas. Mit einem Zehntel legte das Rauschen vor jede
# Wand noch eine Schicht Zellen, und zwischen zwei Dingen fehlte ein Zentimeter.
TREFFER, BEDECKT = 3, 0.30
SCHARF = 0.7                    # ein Blick aus weniger als dem 0,7-fachen Abstand zählt mehr als der alte
HALB = 0.87                     # halbe Raumdiagonale einer Zelle, in Zellen
DANEBEN = 3                     # Zellen: So weit kann der verwischte Rand von etwas Bekanntem den Blick auf seine Nachbarn stören, siehe sehen
FENSTER = (3, 5, 7, 9, 13, 17, 23, 31, 45, 65)  # Bildpunkte, so groß erscheint eine Zelle, je näher, desto größer
# An Kanten fehlen einer Stereokamera immer Werte. Lücken bis 4 Bildpunkte werden gefüllt, breitere bis 12 nur, wenn das dort,
# wo sie sind, höchstens LUECKE m sind. Wie breit sie bei der echten Kamera sind, zeigt A8.
LUECKEN, LUECKE = (5, 7, 9, 11, 13), 0.006
# Das Rauschen der wirklichen Kamera (31.12.2026): Dieser Anteil der Varianz ist in jedem Bild derselbe, Mitteln hilft nur beim Rest. Und
# Nachbarn weichen gemeinsam ab. Mit dem Dreifachen der Streuung lagen auf einer leeren Platte Dutzende Dinge, die es nicht gab.
BLEIBT, SICHER = 0.2, 4.0
FLACH = 0.010                   # m: Flacheres darf er übersehen, so viel Abstand hält jede Bahn zur Platte (ablauf.ABSTAND)
GEHOERT_DAZU, SCHATTEN = 0.010, 0.025       # m um einen vermessenen Gegenstand, siehe ohne
INSEL = 1e-4                    # m³, 100 Zellen von 1 cm: Bis zu dieser Größe gilt „nichts schwebt“, siehe _inseln
# Zellen: So viel Getroffenes ist noch ein Krümel aus Rauschen. In den wirklichen Bildern lagen neben jedem zweiten Ding welche aus 1 bis 9
# Zellen in der Luft, 10 bis 20 mm neben ihm. Ein einziger davon versperrte jeden Griff (31.12.2026). Siehe _inseln und _kruemel.
KRUEMEL = 12
GRUND, GRUND_SEITE = 0.05, -0.60    # m, so grob merkt sich die Karte, wo die Platte zu Ende ist, und ab wo, neben der Karte
GRUND_FORM = 30, 44             # Felder: 1,5 m hinter der Kante, 2,2 m breit
VOR = 0.01                      # m: So genau stimmt die gemessene Kante meistens,
VOR_HOECHSTENS = 0.02           # und so genau immer. Was so nah davor auf der Höhe der Fläche liegt, ist noch die Platte
UMFELD = 0.02                   # m, siehe vor_der_oeffnung
EIGEN = 0.010                   # m: So nah am Körper des Roboters ist ein Treffer er selbst, aus der Ferne mehr, siehe _am_roboter
AUSSEN = 1.5                    # m, so weit reicht die Sperre um die Karte herum
UNBEKANNT, FREI, BELEGT = 0, 1, 2
KANTE, OBEN = round(VORN / ZELLE), round(UNTEN / ZELLE)     # Nummern der ersten Zelle hinter der Kante und der untersten über der Fläche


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
        self.ecke = np.array([-VORN, 0.0, -UNTEN])                                  # Dort beginnt Zelle 0, 0, 0, siehe lokal
        self.form = tuple(round(v / ZELLE) for v in (VORN + TIEF, SEITE[1] - SEITE[0], UNTEN + HOCH))
        self.zustand = np.zeros(self.form, np.uint8)
        self.zustand[KANTE:, :, :OBEN] = FREI                       # in der Platte: Darum kümmert sich der Tisch in der Szene
        self.abstand = np.full(self.form, np.inf, np.float32)       # aus welcher Entfernung zuletzt gesehen
        self.mitte = np.full(self.form, np.inf, np.float32)         # aus welcher Entfernung ein Blick durch ihre Mitte ins Freie ging
        self.kruemel = np.zeros(self.form, bool)                    # getroffen, aber zu wenig, um es zu glauben, siehe _kruemel
        self.bilder = 0
        self.platte = np.zeros(self.form[:2], bool)                 # Säulen, in denen die Platte zu sehen war und nichts darauf steht
        self.grund = np.zeros(GRUND_FORM, np.int8)                  # 1: dort war die Platte zu sehen, -1: dort müsste sie es sein
        self.boden = scene.floor_z                                  # m, Höhe des Bodens, auf dem der Roboter steht
        self.roboter = [b for b in scene.obstacles if b.name.startswith('koerper_')]       # so heißen seine Teile, contracts/koerpermodell.md
        self._weg = self._quader = self._mitten = None              # gemerkt, bis sich die Karte ändert
        self._raster = {}                                           # siehe distance
        self.vor = 0.0                                              # m, so weit ragt Gesperrtes nach vorn aus ihr heraus, siehe dicker

    # ---- Bilder eintragen --------------------------------------------------------------------------------------------

    def mitten(self):
        """Mitte jeder Zelle im Rahmen des Arms, (n, 3). Sie ändert sich nie, also nur einmal gerechnet."""
        if self._mitten is None:
            self._mitten = self.ort(np.stack(np.unravel_index(np.arange(self.zustand.size), self.form), axis=1))
        return self._mitten

    def ort(self, nummer):
        """Mitte der Zellen mit diesen Nummern (n, 3) im Rahmen des Arms."""
        return ((np.reshape(nummer, (-1, 3)) + 0.5) * ZELLE + self.ecke) @ self.dreh.T + self.ursprung

    def lokal(self, punkte):
        """x hinter der Kante, y ab der äußeren Seite der Karte, z über der Fläche, m."""
        return (np.atleast_2d(punkte) - self.ursprung) @ self.dreh

    def nummern(self, p):
        """In welcher Zelle liegen diese Punkte aus lokal? Auch außerhalb der Karte."""
        return np.floor((p - self.ecke) / ZELLE).astype(int)

    def achsen(self):
        """Mitte der Zellen je Richtung wie in lokal, zum Rechnen mit ganzen Masken."""
        return [(np.ogrid[tuple(slice(0, n) for n in self.form)][k] + 0.5) * ZELLE + self.ecke[k] for k in range(3)]

    def sehen(self, kamera, lage, tiefe, bilder=1, eigenes=None, ebene=None):
        """Ein Tiefenbild eintragen. lage: optischer Rahmen im Rahmen des Arms (4x4), z in Blickrichtung. 0: kein Wert, negativ: Hier
        verwischt die Kamera eine Kante. Bis dorthin ist nichts im Weg, was dort ist, weiß niemand (tiefe.trim).

        bilder: aus so vielen Bildern gemittelt, das macht das Rauschen kleiner. eigenes(punkte) sagt, welche Punkte auf dem
        eigenen Greifer liegen. ebene: die Platte, wie dieses Bild sie zeigt, (Normale, Abstand) wie von messen.table_plane. Sonst
        gilt die Höhe, die der Roboter gemessen hat. Ist die 4 mm falsch, sieht das Rauschen darauf aus wie viele kleine Dinge.
        """
        strahlen = kamera.rays()
        punkte = (strahlen * tiefe[..., None]).reshape(-1, 3) @ lage[:3, :3].T + lage[:3, 3]
        gueltig = (tiefe > 0).ravel()
        if eigenes is not None:
            gueltig[gueltig] = ~eigenes(punkte[gueltig])
        bild = np.where(gueltig.reshape(tiefe.shape), tiefe, 0.0)
        weit = bild.ravel()[gueltig]
        voll = _luecken_fuellen(np.where(tiefe < 0, -tiefe, bild), kamera.fx)
        self._grund(kamera, lage, tiefe, voll)
        streuung = self._streuung(kamera, weit, bilder)
        fremd = ~self._am_roboter(punkte[gueltig], streuung)
        treffer, platte, platte_weit = self._treffer(punkte[gueltig][fremd], weit[fremd], streuung[fremd],
                                                     (weit[fremd] / (kamera.fx * ZELLE)) ** 2, ebene)
        frei, mitte, zu_sehen, entfernung = self._durchgesehen(kamera, lage, voll, bilder)
        # Wo die Platte zu sehen ist, kann nichts auf ihr stehen, sonst hätte es sie verdeckt. Gleich neben einem Gegenstand
        # gilt das nicht: In derselben Zelle ist dort vorn noch Platte und hinten schon er.
        unten = slice(OBEN, OBEN + round(NIEDRIG / ZELLE))
        daneben = ndimage.binary_dilation(treffer.any(axis=2), np.ones((3, 3)))
        frei[:, :, unten] |= (platte & ~daneben)[:, :, None]
        self.platte = (self.platte | platte) & ~treffer[:, :, OBEN:].any(axis=2)
        entfernung[:, :, unten] = np.minimum(entfernung[:, :, unten], platte_weit[:, :, None])
        naeher = entfernung < SCHARF * self.abstand
        self.zustand[self.kruemel & (self.zustand == UNBEKANNT)] = BELEGT       # vielleicht wird mit diesem Bild mehr daraus
        # Das Rauschen aus der Ferne legt Treffer bis 1 cm vor eine Fläche. Aus der Nähe zählt nur, was dort zu sehen ist.
        self.zustand[(self.zustand == BELEGT) & zu_sehen & ~treffer & naeher] = UNBEKANNT
        neu = np.where(treffer, BELEGT, np.where(frei, FREI, UNBEKANNT)).astype(np.uint8)
        gesehen = neu != UNBEKANNT
        besser = gesehen & ((self.zustand == UNBEKANNT) | naeher)
        dazu = gesehen & ~besser & (neu == BELEGT)                  # im Zweifel belegt
        # Nur nicht, wo ein viel näherer Blick hindurchging und gleich daneben etwas Bekanntes steht: Dessen Oberfläche legt das Rauschen
        # aus der Ferne bis DANEBEN davor. Sonst versperrt eine Tasse, die er aus der Nähe sah, nach dem nächsten Blick den Griff nach ihr.
        schaerfer = self.abstand < SCHARF * entfernung
        dazu &= ~(schaerfer & (self.zustand == FREI)
                  & ndimage.binary_dilation(schaerfer & (self.zustand == BELEGT), np.ones((3, 3, 3)), iterations=DANEBEN))
        self.zustand[besser | dazu] = neu[besser | dazu]
        self.abstand[besser] = entfernung[besser]
        # Ging der Blick schon einmal durch die Mitte der Zelle ins Freie, und steht gleich daneben etwas Bekanntes, dann ließ nur
        # dessen verwischter Rand sie offen. Kein Blick könnte das ändern: Neben jedem Ding blieben ein paar Zellen für immer gesperrt.
        self.mitte = np.where(mitte & ~treffer, np.minimum(self.mitte, entfernung), self.mitte)
        neben = ndimage.binary_dilation(self.zustand == BELEGT, np.ones((3, 3, 3)), iterations=DANEBEN)
        durch = (self.zustand == UNBEKANNT) & np.isfinite(self.mitte) & neben
        self.zustand[durch], self.abstand[durch] = FREI, self.mitte[durch]
        self.zustand[KANTE:, :, :OBEN] = FREI
        self.bilder += 1
        self._inseln()
        self._kruemel()

    @staticmethod
    def platte_bis(kamera, bilder):
        """Bis zu dieser Entfernung, m, ist die Platte von allem zu unterscheiden, was höher ist als FLACH, siehe _treffer."""
        return 0.2 * math.sqrt(FLACH / (SICHER * max(Karte._streuung(kamera, 0.2, bilder), 1e-9)))

    @staticmethod
    def _streuung(kamera, weit, bilder):
        """Rauschen eines Bildpunkts in dieser Entfernung, m, es wächst mit ihrem Quadrat."""
        return kamera.noise_02 * math.sqrt(BLEIBT + (1.0 - BLEIBT) / bilder) * (weit / 0.2) ** 2

    def _inseln(self):
        """Ungesehenes, das ringsum an freien Raum grenzt, ist frei: Was dort wäre, müsste schweben. Getroffenes auch, wenn es ein Krümel ist.

        Es bleibt gesperrt, wenn es an die Fläche, an ihre Vorderseite, an etwas Belegtes oder an den Rand der Karte stößt,
        außer nach vorn, wo der Roboter steht.

        Die Schicht auf der gemessenen Kante ist ein Sonderfall, denn die Kante stimmt nur auf 1 cm. Dort sieht die Kamera manchmal
        schon am Tisch vorbei auf den fernen Boden. Frei ist sie, wo es die Schicht dahinter ist: Durch sie hindurch sah die Kamera.
        """
        for i in range(KANTE + round(VOR / ZELLE) - 1, KANTE - 1, -1):
            self.zustand[i, :, OBEN:][(self.zustand[i, :, OBEN:] == UNBEKANNT) & (self.zustand[i + 1, :, OBEN:] == FREI)] = FREI
        teile, anzahl = ndimage.label(self.zustand != FREI, np.ones((3, 3, 3)))
        groesse = np.bincount(teile.ravel(), minlength=anzahl + 1)
        fest = (groesse * ZELLE ** 3 > INSEL) | (np.bincount(teile[self.zustand == BELEGT], minlength=anzahl + 1) > KRUEMEL)
        for rand in (teile[-1], teile[:, 0], teile[:, -1], teile[KANTE:, :, OBEN], teile[KANTE - 1, :, :OBEN], teile[:KANTE, :, 0],
                     teile[:, :, -1]):
            fest[np.unique(rand)] = True
        self.zustand[~fest[teile]] = FREI
        self.vor_der_oeffnung()
        self._weg = self._quader = None

    def _kruemel(self):
        """Ein Krümel, der nicht frei schwebt, gilt als ungesehen: Er beweist nicht, dass dort etwas steht, und auch nicht das Gegenteil.

        Gesperrt bleibt er. Hinein darf der Arm erst, wenn er dort hingesehen hat. Als belegt versperrte er jeden Griff für immer: Aus 65 cm
        legte das Rauschen vier Zellen hinter den Rand eines Bechers, und dort hatte sie jeder weitere Blick in dessen Schatten (02.01.2027).
        """
        self.kruemel = self._kleine(self.zustand == BELEGT)
        self.zustand[self.kruemel] = UNBEKANNT

    @staticmethod
    def _kleine(belegt):
        """Maske: alle Stücke daraus, die nicht größer sind als ein Krümel."""
        teile, anzahl = ndimage.label(belegt, np.ones((3, 3, 3)))
        klein = np.bincount(teile.ravel(), minlength=anzahl + 1) <= KRUEMEL
        klein[0] = False
        return klein[teile]

    def vor_der_oeffnung(self):
        """Wo an der Kante freier Raum zu sehen war, ist auch der Streifen davor frei, auch wenn ihn die Kamera nicht im Bild hatte.

        Sie ist dort so nah, dass sie von ihm nur einen schmalen Ausschnitt sieht, und dicht über der Fläche geht ihr Blick unter
        der Platte hindurch ins Leere. Türen, Schubladen und ihre Griffe stehen aber nur vor dem, was sie verschließen, nie vor
        einer Öffnung. Und was auf der Fläche liegt und übersteht, war auch an der Kante zu sehen. Gesperrt bleibt der Streifen,
        wo im Umkreis von UMFELD etwas über der Fläche steht: Davon kennt der Arm vielleicht nur einen Teil.
        """
        davor, um = self.zustand[:KANTE, :, OBEN:], round(UMFELD / ZELLE)
        offen = (self.zustand[KANTE:KANTE + 2, :, OBEN:] == FREI).all(axis=0) & (davor == UNBEKANNT)
        etwas = self.zustand[:KANTE + um, :, OBEN:] == BELEGT
        etwas[:, :, 0] = False                                      # so niedrig ist es noch die Kante der Platte selbst
        if etwas.any():
            offen &= ~ndimage.binary_dilation(etwas, np.ones((3, 3, 3)), iterations=um)[:KANTE]
        davor[offen] = FREI

    def _grund(self, kamera, lage, tiefe, voll):
        """Merkt sich, wo der Blick auf die Platte treffen müsste, aber kein Wert kam: Dort ist sie zu Ende.

        Dahinter ist nur der ferne Boden, und vor ihm lässt sich nichts als frei erkennen. Ein Blick, der das braucht, lohnt nicht.
        """
        strahl = kamera.rays()[5::10, 5::10] @ lage[:3, :3].T
        with np.errstate(divide='ignore', invalid='ignore'):
            weit = (self.ursprung[2] - lage[2, 3]) / strahl[..., 2]
        da = (weit > 0) & (weit < 0.95 * kamera.max_range)
        feld, drin = self.grundfeld(lage[:3, 3] + weit[da][:, None] * strahl[da])
        leer = (voll[5::10, 5::10][da] <= 0) & (tiefe[5::10, 5::10][da] <= 0)          # die eigenen Finger zählen nicht
        self.grund[tuple(feld[drin & leer].T)] = -1
        self.grund[tuple(feld[drin & ~leer].T)] = 1

    def ohne_grund(self):
        """Felder, auf denen keine Platte mehr liegt: Hinter einem, auf dem sie fehlte, kommt sie nicht wieder."""
        zuletzt = np.maximum.accumulate(np.where(self.grund != 0, np.arange(GRUND_FORM[0])[:, None], 0), axis=0)
        return np.take_along_axis(self.grund, zuletzt, axis=0) < 0

    def grundfeld(self, punkte):
        """Felder von grund unter diesen Punkten, (n, 2), und ob sie darin liegen."""
        feld = np.floor((self.lokal(punkte)[:, :2] - [0.0, GRUND_SEITE]) / GRUND).astype(int)
        return feld, np.all((feld >= 0) & (feld < GRUND_FORM), axis=1)

    def _am_roboter(self, punkte, streuung):
        """Welche Punkte zeigen den Roboter selbst? Er ragt vor der Kante in die Karte hinein, und die Kamera sieht ihn oft.

        Er ist genau bekannt, und jede Bahn hält eigens Abstand zu ihm. Als fremdes Ding vor der Kante sperrte er 2 cm um sich herum alles,
        was nicht einzeln zu sehen war, und an zwei von zehn Plätzen der Griffserie musste der Arm genau dort durch (02.01.2027). Frei wird
        dadurch nichts: Was niemand gesehen hat, bleibt gesperrt, auch ein Ding, das am Roboter lehnt.
        """
        aus, nah = np.zeros(len(punkte), bool), np.flatnonzero(self.lokal(punkte)[:, 0] < 0.0)
        rand = np.maximum(EIGEN, SICHER * streuung[nah])[:, None]
        for b in self.roboter:
            aus[nah] |= (np.abs(b.local(punkte[nah])) <= np.array(b.size) / 2 + rand).all(axis=1)
        return aus

    def _treffer(self, punkte, entfernung, streuung, anteil, ebene=None):
        """Wo etwas getroffen ist, in welchen Säulen die Platte zu sehen war, und aus welcher Entfernung.

        anteil: so viel von der Seite einer Zelle deckt jeder Bildpunkt ab.
        """
        p = self.lokal(punkte)
        if ebene is not None:
            flach = np.flatnonzero((p[:, 0] >= 0.0) & (np.abs(p[:, 2]) < NIEDRIG))
            p[flach, 2] = punkte[flach] @ ebene[0] - ebene[1]
        grenze = np.maximum(PLATTE, SICHER * streuung)
        davor = (p[:, 0] < 0.0) & ((p[:, 0] < -VOR_HOECHSTENS) | (p[:, 2] < -grenze))
        zelle = self.nummern(p)
        nx, ny, nz = self.form
        neben = (zelle[:, 0] >= 0) & (zelle[:, 0] < nx) & (zelle[:, 1] >= 0) & (zelle[:, 1] < ny)
        drin = neben & (davor | (p[:, 2] > grenze)) & (zelle[:, 2] >= 0) & (zelle[:, 2] < nz)
        nummer = np.ravel_multi_index(zelle[drin].T, self.form)
        zahl, bedeckt = (np.bincount(nummer, weights=w, minlength=nx * ny * nz) for w in (None, anteil[drin]))
        # Aus der Ferne ist ein Brett nicht von der Platte zu unterscheiden. Dann sagt das Bild über das Flache nichts.
        auf = neben & (p[:, 0] >= 0) & (np.abs(p[:, 2]) <= grenze) & (grenze <= FLACH)
        saeule = zelle[auf, 0] * ny + zelle[auf, 1]
        platte = np.bincount(saeule, minlength=nx * ny)
        weit = np.bincount(saeule, weights=entfernung[auf], minlength=nx * ny) / np.maximum(platte, 1)
        return (((zahl >= TREFFER) & (bedeckt >= BEDECKT)).reshape(self.form), (platte >= TREFFER).reshape(nx, ny),
                np.where(platte > 0, weit, np.inf).reshape(nx, ny))

    def _durchgesehen(self, kamera, lage, bild, bilder):
        """Zellen, die ganz vor allem liegen, was die Kamera in ihrer Richtung sieht, die es mit ihrer Mitte tun, die nichts verdeckt, Entfernung."""
        inv = np.linalg.inv(lage)
        p = self.mitten() @ inv[:3, :3].T + inv[:3, 3]
        z = p[:, 2]
        frei, mitte, zu_sehen, weit = *(np.zeros(len(p), bool) for _ in range(3)), np.full(len(p), np.inf, np.float32)
        vorn = np.flatnonzero(z > kamera.min_range)
        u = np.round(kamera.fx * p[vorn, 0] / z[vorn] + kamera.cx).astype(int)
        v = np.round(kamera.fy * p[vorn, 1] / z[vorn] + kamera.cy).astype(int)
        im_bild = (u >= 0) & (u < kamera.width) & (v >= 0) & (v < kamera.height)
        vorn, u, v = vorn[im_bild], u[im_bild], v[im_bild]
        breite = 2 * kamera.fx * HALB * ZELLE / z[vorn] + 1             # Bildpunkte, über die sich die Zelle erstreckt
        luft = HALB * ZELLE + SICHER * self._streuung(kamera, z[vorn], bilder)
        zu_sehen[vorn] = bild[v, u] > z[vorn] - luft
        mitte[vorn] = ndimage.minimum_filter(bild, FENSTER[0], mode='constant', cval=0.0)[v, u] > z[vorn] + luft
        stufe = np.searchsorted(FENSTER, breite)
        for k in range(len(FENSTER)):
            hier = stufe == k
            if not hier.any():
                continue
            naechstes = ndimage.minimum_filter(bild, FENSTER[k], mode='constant', cval=0.0)
            frei[vorn[hier]] = z[vorn[hier]] + luft[hier] < naechstes[v[hier], u[hier]]
        weit[vorn] = z[vorn]
        return tuple(w.reshape(self.form) for w in (frei, mitte, zu_sehen, weit))

    # ---- in der Szene ------------------------------------------------------------------------------------------------

    def gesperrt(self):
        return self.zustand != FREI

    def kopie(self, gesperrt):
        """Dieselbe Karte mit anderen gesperrten Zellen."""
        neu = object.__new__(Karte)
        neu.__dict__.update(self.__dict__)
        neu.zustand = np.where(gesperrt, np.where(self.zustand == FREI, BELEGT, self.zustand), FREI).astype(np.uint8)
        neu.zustand[KANTE:, :, :OBEN] = FREI
        neu.abstand, neu._weg, neu._quader = self.abstand.copy(), None, None
        return neu

    def verschoben(self, weg):
        """Dieselbe Karte, nachdem der Roboter um weg (m) gerade zurückgefahren ist: Sie bleibt an der Fläche stehen."""
        neu = self.kopie(self.gesperrt())
        neu.ursprung, neu._mitten, neu._raster = self.ursprung + [weg, 0.0, 0.0], None, {}
        return neu

    def zellen(self, punkte):
        """Nummern der Zellen, in denen diese Punkte liegen, (n, 3), und ob keiner außerhalb der Karte im Gesperrten liegt.

        Wofür die Karte nicht zuständig ist, zählt nicht: weiter vorn, in der Platte und tief unter der Kante.
        """
        p = self.lokal(punkte)
        nummer = self.nummern(p[self._zustaendig(p)])
        drin = np.all((nummer >= 0) & (nummer < self.form), axis=1)
        return nummer[drin], bool(drin.all())

    @staticmethod
    def _zustaendig(p):
        """Für welche Punkte aus lokal gilt die Karte? Auch neben und über ihr, dort ist alles gesperrt."""
        return (p[:, 0] > -VORN) & (p[:, 2] >= np.where(p[:, 0] >= 0.0, 0.0, -UNTEN))

    def raum(self, nummern, luft, ueber_eck=True):
        """Maske wie zustand: diese Zellen und alle, die ihnen näher als luft kommen.

        Es zählt die Lücke zwischen zwei Zellen, nicht der Abstand ihrer Mitten, denn ein Punkt kann überall in seiner Zelle
        liegen. Die 26 Nachbarn stoßen also alle an. ueber_eck=False: ohne die acht, die nur mit einer Ecke anstoßen.
        """
        maske = np.zeros(self.form, bool)
        maske[tuple(nummern.T)] = True
        if luft > 0 and len(nummern):
            rand = math.ceil(luft / ZELLE) + 2                                          # nur dort rechnen, wo etwas ist
            lo, hi = np.maximum(nummern.min(0) - rand, 0), nummern.max(0) + rand + 1
            teil = tuple(slice(a, b) for a, b in zip(lo, hi))
            nachbarn = ndimage.binary_dilation(maske[teil], ndimage.generate_binary_structure(3, 3 if ueber_eck else 2))
            maske[teil] = ndimage.distance_transform_edt(~nachbarn) * ZELLE < luft - 1e-9
        return maske

    def nur_belegtes(self):
        """Als wäre alles frei, was niemand gesehen hat. Nur zum Aussortieren von Griffen, nie zum Fahren."""
        return self.kopie(self.zustand == BELEGT)

    def ohne(self, koerper):
        """Ohne einen Gegenstand, den der Arm vermessen hat und einzeln berücksichtigt, etwa den, den er greift.

        Belegtes gehört bis GEHOERT_DAZU neben seiner Hülle zu ihm, alles weitere ist ein Nachbar. Ungesehenes bis SCHATTEN
        zählt nicht: Dort verdeckt er selbst den Blick. Die Finger kommen von vorn und gehen neben ihm vorbei, was ganz in
        seinem Schatten steht, erreichen sie nicht. Ebenso ein Krümel, der dort übrig bleibt: Das ist sein eigener verrauschter Rand.
        """
        er, schatten = (koerper.contains(self.mitten(), um).reshape(self.form) for um in (GEHOERT_DAZU, SCHATTEN))
        rest = (self.zustand == BELEGT) & ~er
        neu = self.kopie(self.gesperrt() & ~er & ~(schatten & ((self.zustand == UNBEKANNT) | self._kleine(rest))))
        neu._inseln()
        return neu

    def dicker(self, um):
        """Alles Gesperrte nach jeder Seite um so viel größer, für Fahrten mit Abstand.

        Nach vorn auch über ihren Rand hinaus, sonst plante MoveIt bis dicht an die Karte heran. Das steht nur in quader.
        """
        neu = self.kopie(self.gesperrt() | (self._entfernung() <= um))
        neu.vor = self.vor + um
        return neu

    def _entfernung(self):
        """Je Zelle der Abstand zur nächsten gesperrten, m, 0 in einer gesperrten."""
        if self._weg is None:
            sperre = self.gesperrt()
            weg = ndimage.distance_transform_edt(~sperre) * ZELLE if sperre.any() else np.full(self.form, AUSSEN)
            self._weg = np.where(sperre, 0.0, np.maximum(weg - ZELLE / 2, 1e-6)).astype(np.float32)
        return self._weg

    def distance(self, punkte, name=None):
        """Abstand von Punkten zum nächsten Gesperrten, m, 0 darin. Neben und über der Karte ist alles gesperrt.

        name: Unter diesem Namen kommen dieselben Punkte wieder, nach jedem Bild. Dann merkt sie sich, wo sie liegen.
        """
        wo = self._raster.get(name)
        if wo is None:
            p = self.lokal(punkte)
            zelle, hier, davor = self.nummern(p), self._zustaendig(p), -VORN - p[:, 0]
            drin = np.flatnonzero(hier & np.all((zelle >= 0) & (zelle < self.form), axis=1))
            fest = np.where(hier, 0.0, np.where(davor >= 0.0, davor, AUSSEN))       # vor ihr so weit bis zu ihr, unter ihr gilt die Fläche
            fest[p[:, 2] < -UNTEN] = AUSSEN
            nah = np.flatnonzero((davor >= 0.0) & (davor < 0.10) & (p[:, 2] >= -UNTEN))
            wo = (fest, drin, np.ravel_multi_index(zelle[drin].T, self.form), nah,
                  np.ravel_multi_index(np.clip(zelle[nah], 0, np.array(self.form) - 1).T, self.form), davor[nah])
            if name is not None:
                self._raster[name] = wo
        fest, drin, zelle, nah, dahinter, davor = wo
        weg, entfernung = fest.copy(), self._entfernung().ravel()
        weg[drin] = entfernung[zelle]
        weg[nah] = np.hypot(davor, entfernung[dahinter])            # knapp davor zählt, was gleich dahinter gesperrt ist
        return weg

    def kennt(self, name):
        """Hat sie sich unter diesem Namen schon Punkte gemerkt? Dann braucht distance sie nicht noch einmal."""
        return name in self._raster

    def sperre(self, ueber_eck=False):
        """Funktion, die schnell sagt, welche Punkte (..., 3) in gesperrten Zellen liegen oder in einer, die mit einer Seite daran stößt.

        Das ist genau die Grenze, die auch die Prüfung jeder Bahn zieht (ablauf.Looker.air). ueber_eck: auch in denen, die nur
        mit einer Kante oder Ecke anstoßen.
        """
        zu = self.gesperrt_ringsum(ueber_eck)
        return lambda punkte: zu[self.stellen(punkte)]

    def gesperrt_ringsum(self, ueber_eck=False):
        """Dasselbe als Liste, in der man mit stellen() nachschlägt."""
        return self._mit_rand(self.gesperrt(), ndimage.generate_binary_structure(3, 3 if ueber_eck else 1), 1)

    def belegt_ringsum(self, luft):
        """Ebenso, welche Stellen etwas Gesehenem näher als luft kommen, m."""
        return self._mit_rand(self.zustand == BELEGT, ndimage.generate_binary_structure(3, 1), math.ceil(luft / ZELLE), False)

    def _mit_rand(self, zu, nachbarn, runden, ringsum=True):
        zu = np.pad(zu, 1, constant_values=ringsum)                 # neben, über und hinter ihr hat niemand hingesehen,
        zu[0], zu[:, :, 0], zu[KANTE + 1:, :, :OBEN + 1] = False, False, False      # vor ihr kam der Roboter her, unter ihr gilt die Fläche
        zu = ndimage.binary_dilation(np.pad(zu, ((1, 0), (0, 0), (0, 0))), nachbarn, iterations=runden)
        zu[0], zu[:, :, 0], zu[KANTE + 2:, :, :OBEN + 1] = False, False, False
        return zu.ravel()

    def stellen(self, punkte):
        """Wo in diesen Listen die Punkte (..., 3) stehen. Die Karte ändert sich mit jedem Bild, das hier nie."""
        l, n, m = self._mit_rand_form
        zelle = np.floor(((punkte - self.ursprung) @ self.dreh - self.ecke) / ZELLE).astype(np.int64) + [2, 1, 1]
        np.clip(zelle, 0, [l - 1, n - 1, m - 1], out=zelle)
        return (zelle[..., 0] * n + zelle[..., 1]) * m + zelle[..., 2]

    @property
    def _mit_rand_form(self):
        return self.form[0] + 3, self.form[1] + 2, self.form[2] + 2

    def ungesehen_um(self, stellen):
        """Maske: Welche Zellen an diesen Stellen und direkt darum herum hat noch niemand gesehen?"""
        maske = np.zeros(self._mit_rand_form, bool)
        maske.ravel()[stellen] = True
        return ndimage.binary_dilation(maske, np.ones((3, 3, 3)))[2:-1, 1:-1, 1:-1] & (self.zustand == UNBEKANNT)

    def contains(self, punkte, margin=0.0):
        return self.distance(punkte) <= margin

    def bounds(self):
        """Achsparalleler Hüllquader mit der Sperre rundherum."""
        lo, hi = np.array([-VORN, SEITE[0] - AUSSEN, -UNTEN]), np.array([TIEF + AUSSEN, SEITE[1] + AUSSEN, HOCH + AUSSEN])
        ecken = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        ecken = (ecken - [0.0, SEITE[0], 0.0]) @ self.dreh.T + self.ursprung
        return ecken.min(0), ecken.max(0)

    def quader(self):
        """Das Gesperrte als möglichst wenige Quader für MoveIt und die Sperre rundherum. Einige tausend plant es in 1 s."""
        if self._quader is not None:
            return self._quader
        teile = [(lo * ZELLE + self.ecke - [self.vor * (lo[0] == 0), 0.0, 0.0], hi * ZELLE + self.ecke)
                 for lo, hi in zip(*zusammenfassen(self.gesperrt()))]
        y, a, v, u = SEITE[1] - SEITE[0], AUSSEN, -VORN - self.vor, -UNTEN
        teile += [(np.array(lo), np.array(hi)) for lo, hi in (
            ((TIEF, -a, 0), (TIEF + a, y + a, HOCH + a)), ((v, -a, u), (TIEF, 0, HOCH + a)), ((v, y, u), (TIEF, y + a, HOCH + a)),
            ((v, 0, HOCH), (TIEF, y, HOCH + a)))]
        self._quader = [Box(f'karte_{i}', tuple(self.dreh @ ((lo + hi) / 2) + self.ursprung), tuple(hi - lo), self.yaw)
                        for i, (lo, hi) in enumerate(teile)]
        return self._quader


def _luecken_fuellen(bild, fx):
    """Schmale Lücken bekommen den kleinsten Wert ringsum, größere Löcher bleiben unbekannt (0). fx: Brennweite, Bildpunkte.

    An jeder Kante eines Gegenstands fehlen einer Stereokamera ein paar Bildpunkte. Dort liegt entweder der Gegenstand oder
    das dahinter. Gerechnet wird mit dem Näheren, deshalb reicht der Blick zu den Nachbarn über die ganze Lücke.
    """
    da, out = bild > 0, bild.copy()
    fern = np.where(da, bild, np.inf)
    for breit in LUECKEN:
        schmal = ndimage.binary_closing(np.pad(da, breit), np.ones((breit, breit)))[breit:-breit, breit:-breit] & (out <= 0)
        if schmal.any():
            ringsum = ndimage.minimum_filter(fern, 2 * breit - 1, mode='nearest')
            hier = schmal & ((breit == LUECKEN[0]) | (ringsum * (breit - 1) / fx <= LUECKE))
            out[hier] = ringsum[hier]
    return out


def zusammenfassen(voll):
    """Deckt alle gesetzten Zellen mit Quadern ab, keine Zelle doppelt: (von, bis), je (n, 3), bis ausgeschlossen.

    Erst Säulen übereinanderliegender Zellen, dann gleiche Säulen nebeneinander, dann gleiche Scheiben hintereinander.
    """
    rand = np.diff(np.pad(voll, ((0, 0), (0, 0), (1, 1))).astype(np.int8), axis=2)
    (x, y, z0), z1 = np.nonzero(rand == 1), np.nonzero(rand == -1)[2]
    x, z0, z1, y0, y1 = _verbinden((x, z0, z1), y, y + 1)
    y0, y1, z0, z1, x0, x1 = _verbinden((y0, y1, z0, z1), x, x + 1)
    return np.stack([x0, y0, z0], axis=1), np.stack([x1, y1, z1], axis=1)


def _verbinden(gleich, von, bis):
    """Verbindet Abschnitte, die aneinanderstoßen und in allen Spalten von gleich übereinstimmen."""
    reihe = np.lexsort((von, *gleich))
    gleich, von, bis = [g[reihe] for g in gleich], von[reihe], bis[reihe]
    neu = np.ones(len(von), bool)
    neu[1:] = (von[1:] != bis[:-1]) | np.any([g[1:] != g[:-1] for g in gleich], axis=0)
    erste = np.flatnonzero(neu)
    letzte = np.append(erste[1:], len(von)) - 1
    return (*(g[erste] for g in gleich), von[erste], bis[letzte])
