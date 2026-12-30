"""Wege, auf denen der Gegenstand im Greifer senkrecht bleibt. Ohne ROS.

MoveIt dreht auf einer freien Fahrt alle sechs Gelenke gleichmäßig. Eine Tasse kippte dabei auf dem Weg vom Tisch in „Tragen“
um bis zu 63 Grad (29.12.2026). J5 und J6 können das ausgleichen: Zu fast jeder Stellung der ersten vier Gelenke gibt es eine
der letzten beiden, in der er senkrecht steht. Der Weg wird deshalb nur in J1 bis J4 gesucht, und die Hand folgt.

Ein Ergebnis ist noch kein geprüfter Weg. Es geht danach wie jede Bahn von MoveIt durch die unabhängige Prüfung
(ablauf.Looker.near und run), und MoveIt sieht jeden Punkt mit seinen eigenen Körpern nach (planer.Planer.free).
"""
import math
import time
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import map_coordinates
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components, dijkstra
from scipy.spatial import cKDTree

from . import karte, pruefung
from .koerper_pruefen import umriss

# HomeMY fährt mit hängendem Arm, nur die Hand ist nach vorn gebogen (Fahr-Sitzung, 29.12.2026, contracts/gelenke.md). Zeigte
# der Greifer beim Greifen um n nach unten, ist J4 um n / 4 größer: So bleibt die Hand 3 cm vor dem Körper.
FAHREN, JE_NEIGUNG = np.radians([0.0, 0.0, 5.0, 25.0, 90.0, 65.0]), np.array([0.0, 0.0, 0.0, 0.25, 0.0, -1.25])
LUFT = 0.012                    # m um Arm und Gegenstand, etwas mehr, als die Prüfung danach verlangt (ablauf.ABSTAND)
# m um die gröberen Körper, mit denen MoveIt plant. Beim Suchen stehen dafür Punkte alle 12 mm, dazwischen kann eine Ecke stecken. Mit
# 2 mm lehnte MoveIt deshalb 32 von 45 ersten Wegen ab. Den fertigen Weg prüfen Punkte alle 5 mm.
LUFT_HUELLE, LUFT_DICHT = 0.005, 0.001
LUFT_SELBST = 0.010             # m zwischen Gegenstand oder Hand und dem eigenen Arm
BERUEHRT = 0.0005               # m: näher gilt als angestoßen
STEIL = math.sin(math.radians(6.0))     # So weit neben der Senkrechten muss der Unterarm sein, sonst ist J5 unbestimmt
SPRUNG = math.radians(15.0)     # Weiter dreht sich die Hand auf einem Schritt nur, wenn sie umklappt
SCHRITT = math.radians(3.0)     # so dicht wird ein Weg beim Suchen geprüft
WEITE = math.radians(25.0)      # so weit reicht ein Ast beim Suchen
# Wegenetz: So viele Haltungen würfelt es, so viele Nachbarn bekommt jede, eine später dazugekommene mehr. Ein Weg wird grob an
# STUFEN Haltungen nachgesehen. Dabei zählt ein Punkt im Ungesehenen wie GROB genaue.
KNOTEN, NACHBARN, ANSCHLUESSE, STUFEN, GROB = 1500, 10, 30, 8, 10
ANBAUTEN, LUECKEN = 12, 20      # so oft je Bild und an so vielen Lücken baut es an, wenn kein Weg zum Ziel führt (Wegenetz._anbauen)
AM_ENDE, VOR_ENDE = 0.10, math.radians(0.5)     # dabei steht so oft ein Gelenk fast an seiner Grenze (Anteil), so weit davor
PRUEFUNGEN, VIEL = 200, 1000    # so viele Wege werden für ein Ziel höchstens genau geprüft, meist reichen 20, siehe Wegenetz.weg
UMWEG, HALT = 0.1, 0.01         # so viele Punkte im Ungesehenen wiegt 1 rad Umweg auf, und ein Halt mehr
DICHTER, STREUUNG = 80, math.radians(6.0)       # siehe Wegenetz.verdichten
KUERZEN_S = 1.0                 # so lange werden Abkürzungen auf einem gefundenen Weg gesucht
RUNDUNG = math.radians(10.0)    # so weit vor einer Ecke beginnt der Bogen
JE_PUNKT = math.radians(2.0)    # so dicht liegen die Punkte des fertigen Wegs, J5 und J6 doppelt so weit. Dazwischen kippt nichts um 0,1 Grad
GENAUER = 0.002                 # m: So viel mehr Luft lässt die grobe Suche, dann hält auch der dicht geprüfte Bogen seine LUFT
# Über einer Küchenzeile führt der gerade Weg nach unten durch die Platte. J1 bis J4 aus „Tragen“ als Zwischenhalt, erst zurück und
# dann hinunter, ging in allen 18 gerechneten Fällen von 0,80 bis 0,92 m (29.12.2026).
UEBER = (np.radians([0.0, 0.0, 0.0, 90.0]),)
RASTER, WEIT = 0.010, 0.05      # m: Zellen des Abstandsfelds, und bis zu diesem Abstand rechnet es
VON, BIS = (-0.60, -0.85, -1.20), (0.95, 0.85, 0.65)    # m um die Schulter, weiter reicht der Arm nicht
TEMPO, BESCHLEUNIGUNG = 0.4, 0.8        # rad/s und rad/s², wie JOINT_SCALING mit joint_limits.yaml


def fahrhaltung(neigung=0.0):
    """Winkel, in denen der Roboter mit einem Gegenstand fährt. neigung: So weit zeigte der Greifer beim Greifen nach unten, rad."""
    return FAHREN + neigung * JE_NEIGUNG


def achse(arm, q, neigung):
    """Wohin zeigt, was beim Greifen oben war? (n, 3). Senkrecht ist (0, 0, 1)."""
    g = arm.links(q)[-1] @ arm.grasp
    return g[:, :3, 0] * math.cos(neigung) - g[:, :3, 2] * math.sin(neigung)


def kippt(arm, q, neigung):
    """So weit steht der Gegenstand in diesen Haltungen schief, rad, (n,)."""
    return np.arccos(np.clip(achse(arm, q, neigung)[:, 2], -1.0, 1.0))


def haende(arm, q4, neigung):
    """Zu J1 bis J4 (n, 4) die beiden Stellungen von J5 und J6, in denen der Gegenstand senkrecht steht: (n, 2, 2).

    NaN, wo J5 oder J6 dafür zu weit müsste oder der Unterarm fast senkrecht steht.
    """
    q4 = np.atleast_2d(q4)
    ruhe = arm.links(np.hstack([q4, np.zeros((len(q4), 2))]))[-1] @ arm.grasp
    backen, unterarm = ruhe[:, :3, 1], ruhe[:, :3, 2]           # Bei J5 = J6 = 0 zeigt die Hand den Unterarm entlang
    quer = np.cross([0.0, 0.0, 1.0], unterarm)                  # Die Backenachse muss waagrecht liegen
    laenge = np.linalg.norm(quer, axis=1)
    quer = quer / np.maximum(laenge, 1e-9)[:, None]
    out = np.full((len(q4), 2, 2), np.nan)
    for k, y in enumerate((quer, -quer)):
        j5 = np.arctan2(np.einsum('ij,ij->i', np.cross(backen, y), unterarm), np.einsum('ij,ij->i', backen, y))
        kamera = np.cross(y, unterarm)
        j6 = -np.arctan2(unterarm[:, 2], kamera[:, 2]) - neigung
        j5, j6 = (lo + (w - lo) % (2 * math.pi) for w, lo in zip((j5, j6), arm.lower[4:] - 1e-9))
        geht = (laenge > STEIL) & (j5 <= arm.upper[4] + 1e-9) & (j6 <= arm.upper[5] + 1e-9)
        out[geht, k] = np.stack([j5, j6], axis=1)[geht]
    return out


def mit_hand(arm, q4, neigung, j5):
    """Die sechs Winkel zu J1 bis J4, mit der Hand, deren J5 am nächsten bei j5 liegt. NaN, wo es keine gibt."""
    beide = haende(arm, q4, neigung)
    weg = np.where(np.isfinite(beide[..., 0]), np.abs(beide[..., 0] - np.reshape(j5, (-1, 1))), np.inf)
    return np.hstack([np.atleast_2d(q4), beide[np.arange(len(beide)), weg.argmin(axis=1)]])


@dataclass(frozen=True)
class Ding:
    """Was der Greifer hält, als stehender Zylinder um den Gegenstand herum."""
    radius: float
    hoehe: float
    unten: float                # m vom Boden des Gegenstands bis zum Greifpunkt
    neigung: float = 0.0        # rad: so weit zeigte der Greifer beim Greifen nach unten

    @classmethod
    def aus(cls, koerper, unten, neigung=0.0):
        """koerper: szene.Cylinder oder szene.Box."""
        radius = koerper.radius if hasattr(koerper, 'radius') else math.hypot(*koerper.size[:2]) / 2
        return cls(radius, koerper.height if hasattr(koerper, 'height') else koerper.size[2], unten, neigung)

    def innen(self, p, luft):
        """Welche Punkte im Rahmen arm_grasp_point liegen im Gegenstand oder näher als luft daran?"""
        c, s = math.cos(self.neigung), math.sin(self.neigung)
        hoch, vor = p[..., 0] * c - p[..., 2] * s, p[..., 0] * s + p[..., 2] * c
        return (np.hypot(vor, p[..., 1]) < self.radius + luft) & (hoch > -self.unten - luft) & (hoch < self.hoehe - self.unten + luft)


class Abstandsfeld:
    """Abstand zum nächsten dieser Körper in einem Raster um die Schulter, bis WEIT. Zehntausende Punkte auf einmal.

    basis: ein Feld mit Körpern, die sich nicht ändern. Dann werden nur die neuen gerechnet.
    """

    def __init__(self, koerper, basis=None):
        self.von = np.array(VON)
        form = np.ceil((np.array(BIS) - self.von) / RASTER).astype(int) + 1
        self.feld = np.full(form, WEIT, np.float32) if basis is None else basis.feld.copy()
        for k in koerper:
            hier, abstand = self._abstand(k)
            if hier is not None:
                self.feld[hier] = np.minimum(self.feld[hier], abstand)

    def _abstand(self, koerper):
        """(Ausschnitt des Felds, Abstand zu diesem Körper darin), (None, None), wenn er zu weit weg ist."""
        form = self.feld.shape
        lo, hi = pruefung._bounds(koerper)
        a = np.clip(np.floor((lo - WEIT - self.von) / RASTER).astype(int), 0, form)
        b = np.clip(np.ceil((hi + WEIT - self.von) / RASTER).astype(int) + 1, 0, form)
        if np.any(b <= a):
            return None, None
        hier = tuple(slice(a[k], b[k]) for k in range(3))
        if koerper.name == karte.Karte.name:                    # sie wird nach jedem Bild wieder gefragt
            name = 'feld', *a, *b
            ort = None if koerper.kennt(name) else self._orte(a, b)
            return hier, koerper.distance(ort, name).reshape(b - a)
        return hier, pruefung._distance(self._orte(a, b), koerper).reshape(b - a)

    def _orte(self, a, b):
        """Die Rasterpunkte von a bis b, (n, 3)."""
        return np.stack(np.meshgrid(*(self.von[k] + RASTER * np.arange(a[k], b[k]) for k in range(3)), indexing='ij'), axis=-1).reshape(-1, 3)

    def __call__(self, p):
        """(..., 3) -> (...)"""
        flach = ((p.reshape(-1, 3) - self.von) / RASTER).T
        return map_coordinates(self.feld, flach, order=1, mode='nearest', prefilter=False).reshape(p.shape[:-1])


class Huelle:
    """Punkte auf dem Arm für viele Fragen. Einmal je Programm gerechnet."""

    def __init__(self, geometry):
        def glieder(punkte, raster):
            return {int(link[-1]): pruefung.duenner(p, raster) for link, p in punkte.items() if link != 'arm_base_link'}
        self.fein, self.grob, self.dicht = glieder(geometry.points, 0.007), *(glieder(umriss(geometry), r) for r in (0.012, 0.005))
        self.wenig = {k: p[::max(1, len(p) // 40)] for k, p in self.fein.items()}
        self.koerper = {k: geometry.bodies.get(f'arm_link{k}', []) for k in (1, 2, 3)}
        self.ecken = {k: _ecken(geometry.bodies.get(f'arm_link{k}', [])) for k in self.fein}      # an einer Wand stoßen sie zuerst an


def _ecken(koerper):
    """Die Ecken der Quader und die Ränder der Zylinder, mit denen MoveIt plant, im Rahmen des Glieds."""
    out = []
    for r, t, (art, mass) in koerper:
        if art == 'box':
            ecken = np.array(np.meshgrid(*([-m / 2, m / 2] for m in mass))).reshape(3, -1).T
        else:
            w = np.linspace(0.0, 2 * math.pi, 8, endpoint=False)
            ecken = np.array([[mass[0] * math.cos(a), mass[0] * math.sin(a), z] for a in w for z in (-mass[1] / 2, mass[1] / 2)])
        out.append(ecken @ r.T + t)
    return np.vstack(out) if out else np.zeros((0, 3))


class Raum:
    """Welche Haltungen sind frei, wenn der Arm ding trägt? world: kuenstlich.World, scene: samt Karte."""

    def __init__(self, world, scene, ding, oberflaeche, huelle=None, luft=LUFT, fest=None):
        """oberflaeche: Punkte auf dem Gegenstand im Rahmen arm_grasp_point (pruefung.held_surface).

        luft: mehr als LUFT, wenn der Arm mit Last weiter durchhängt. fest: Abstandsfeld der Szene ohne Karte, schon gerechnet.
        """
        self.arm, self.ding, self.genug = world.arm, ding, luft
        gesehen = next((b for b in scene.obstacles if b.name == karte.Karte.name), None)
        self.abstand = fest or Abstandsfeld([b for b in scene.obstacles if b is not gesehen])
        self.sperre = None
        if gesehen is not None:
            # Zu allem, was jemand gesehen oder gemessen hat, zählt der Abstand. Aus Ungesehenem muss der Arm nur wegbleiben, wie
            # auf dem Weg zu einem Griff (ablauf.Looker.air). Beim Suchen bleibt er noch etwas weiter weg. MoveIts gröbere Hülle
            # darf hineinragen (umsehen.Umsicht.fuer_moveit).
            self.abstand = Abstandsfeld([gesehen.nur_belegtes()], self.abstand)
            self.sperre = gesehen.sperre(), gesehen.sperre(ueber_eck=True)
        self.huelle = huelle or Huelle(world.geometry)
        self.punkte = pruefung.duenner(np.asarray(oberflaeche, float), 0.007)
        self.wenig = self.punkte[::max(1, len(self.punkte) // 60)]
        self.anpassen()

    def anpassen(self, *enden, ungesehenes=True):
        """An Anfang oder Ziel ist es manchmal enger. Dann reicht das auch unterwegs. False: Dort stößt schon etwas an.

        Ohne enden gilt wieder die übliche Luft. ungesehenes: Zählt auch, was niemand gesehen hat?
        """
        self.luft, self.weit_weg = (self.genug, LUFT_HUELLE, LUFT_SELBST), True
        if not enden:
            return True
        fein, grob, selbst = np.min([self._engste(q[None], ungesehenes) for q in enden], axis=0)
        if min(fein, grob, selbst) <= BERUEHRT:
            return False
        self.luft = min(self.genug, max(fein - GENAUER, fein / 2)), min(LUFT_HUELLE, max(grob - GENAUER, grob / 2)), selbst
        # Steht er am Anfang oder Ziel selbst schon neben einer ungesehenen Zelle, geht es nur so dicht daran entlang.
        self.weit_weg = not (self.sperre and ungesehenes and any(self.sperre[1](p).any() for p in self.oberflaeche(np.array(enden))))
        return True

    def _engste(self, q, ungesehenes=True):
        """Kleinster Abstand in einer Haltung: Arm und Gegenstand, MoveIts Hülle, zum eigenen Arm (in Stufen bis LUFT_SELBST)."""
        glieder, hand = self._lagen(q)
        fein = min(float(self.abstand(_bewegt(glieder[k - 1], p)).min()) for k, p in self.huelle.fein.items())
        fein = min(fein, float(self.abstand(_bewegt(hand, self.punkte)).min()))
        if self.sperre and ungesehenes and any(self.sperre[0](p).any() for p in self.oberflaeche(q)):
            fein = 0.0
        grob = min(float(self.abstand(_bewegt(glieder[k - 1], p)).min()) for k, p in self.huelle.dicht.items())
        selbst = next((l for l in (LUFT_SELBST, 0.005, 0.001) if not self._selbst(glieder, hand, self.huelle.fein, self.punkte, l)[0]), 0.0)
        return fein, grob, selbst

    def _lagen(self, q):
        glieder = self.arm.links(q)
        return glieder, glieder[-1] @ self.arm.grasp

    def _selbst(self, glieder, hand, teile, ding, luft):
        """Kommt der Gegenstand dem Arm oder die Hand dem Oberarm zu nahe? (n,)"""
        stoert = np.zeros(len(hand), bool)
        for k in (1, 2, 3, 4, 5):
            stoert |= self.ding.innen(_bewegt(_umgekehrt(hand) @ glieder[k - 1], teile[k]), luft).any(axis=1)
        for k, koerper in self.huelle.koerper.items():
            p = _bewegt(_umgekehrt(glieder[k - 1]) @ glieder[-1], teile[6])
            for r, t, (art, mass) in koerper:
                x = (p - t) @ r
                if art == 'box':
                    stoert |= np.all(np.abs(x) <= mass / 2 + luft, axis=2).any(axis=1)
                else:
                    stoert |= ((np.hypot(x[..., 0], x[..., 1]) <= mass[0] + luft) & (np.abs(x[..., 2]) <= mass[1] / 2 + luft)).any(axis=1)
        return stoert

    def frei(self, q, mehr=0.0, nur_grob=False, ungesehenes=True, fertig=False):
        """(n, 6) -> (n,). Erst mit wenigen Punkten, dann genau. mehr: so viel mehr Luft, m, außer wo es an den Enden schon eng ist.

        nur_grob: nur mit den wenigen Punkten, zum Aussortieren. ungesehenes: Zählt auch, was niemand gesehen hat? fertig: So wird es
        gefahren, MoveIts Körper zählen dicht belegt.
        """
        q = np.atleast_2d(q)
        ok, (luft, luft_huelle, luft_selbst) = np.isfinite(q).all(axis=1), self.luft
        luft += mehr if luft == self.genug else 0.0
        zu = self.sperre[1 if mehr and self.weit_weg else 0] if self.sperre and ungesehenes else None
        stufen = (self.huelle.wenig, self.wenig, {}), (self.huelle.fein, self.punkte, self.huelle.dicht if fertig else self.huelle.grob)
        luft_huelle = min(luft_huelle, LUFT_DICHT) if fertig else luft_huelle
        for teile, ding, grob in stufen[:1] if nur_grob else stufen:
            for hier in np.array_split(np.flatnonzero(ok), max(1, int(ok.sum()) // 200)):
                if not len(hier):
                    continue
                glieder, hand = self._lagen(q[hier])
                gut = np.ones(len(hier), bool)
                for p in (_bewegt(hand, ding), *(_bewegt(glieder[k - 1], p) for k, p in teile.items())):
                    gut &= (self.abstand(p) >= luft).all(axis=1)
                    if zu is not None:
                        gut &= ~zu(p).any(axis=1)
                for k, p in grob.items():
                    gut &= (self.abstand(_bewegt(glieder[k - 1], p)) >= luft_huelle).all(axis=1)
                if not (grob and mehr):                         # beim Suchen reichen dafür die wenigen Punkte
                    gut &= ~self._selbst(glieder, hand, teile, ding, luft_selbst)
                ok[hier] = gut
        return ok

    def alle_frei(self, q, **wie):
        """Sind alle diese Haltungen eines Wegs frei? Hört bei der ersten auf, die es nicht ist. An den Enden ist es meist am engsten."""
        enden = np.minimum(np.arange(len(q)), len(q) - 1 - np.arange(len(q)))
        folge = np.argsort(enden, kind='stable')
        return all(self.frei(q[teil], **wie).all() for teil in np.array_split(folge, max(1, len(q) // 50)))

    def ungesehen(self, q, daneben=True):
        """So viele Punkte auf Arm und Gegenstand liegen in diesen Haltungen zusammen in Gesperrtem oder direkt daneben."""
        return sum(int(self.sperre[1 if daneben and self.weit_weg else 0](p).sum()) for p in self.oberflaeche(q)) if self.sperre else 0

    def oberflaeche(self, q):
        """Punkte auf dem Gegenstand und auf jedem Glied in diesen Haltungen, je (n, m, 3)."""
        glieder, hand = self._lagen(q)
        return [_bewegt(hand, self.punkte), *(_bewegt(glieder[k - 1], p) for k, p in self.huelle.fein.items())]


def _bewegt(lagen, punkte):
    """(n, 4, 4) und (m, 3) -> (n, m, 3)"""
    return punkte @ lagen[:, :3, :3].transpose(0, 2, 1) + lagen[:, None, :3, 3]


def _umgekehrt(lagen):
    out = np.zeros_like(lagen)
    out[:, :3, :3] = lagen[:, :3, :3].transpose(0, 2, 1)
    out[:, :3, 3], out[:, 3, 3] = -np.einsum('nji,nj->ni', lagen[:, :3, :3], lagen[:, :3, 3]), 1.0
    return out


class Wegsuche:
    """Sucht Wege durch einen Raum. zufall: numpy.random.Generator."""

    def __init__(self, raum, zufall=None):
        self.raum, self.arm, self.neigung = raum, raum.arm, raum.ding.neigung
        self.zufall = zufall or np.random.default_rng()

    def strecke(self, a, b, schritt=SCHRITT):
        """Haltungen von a nach b, gerade in J1 bis J4, die Hand folgt. None, wenn sie unterwegs umklappen müsste."""
        n = max(1, int(math.ceil(np.abs(b[:4] - a[:4]).max() / schritt)))
        q4 = a[:4] + np.linspace(0.0, 1.0, n + 1)[:, None] * (b[:4] - a[:4])
        q = mit_hand(self.arm, q4, self.neigung, a[4])
        if np.isfinite(q).all() and np.abs(np.diff(q[:, 4])).max() > SPRUNG:       # zwei Hände sind möglich: die nähere zählt
            for i in range(1, n + 1):
                q[i] = mit_hand(self.arm, q4[i], self.neigung, q[i - 1, 4])[0]
        if not np.isfinite(q).all() or np.abs(np.diff(np.vstack([a, q, b])[:, 4:], axis=0)).max() > SPRUNG:
            return None
        q[0], q[-1] = a, b
        return q

    def geht(self, a, b):
        """strecke(a, b), wenn sie frei ist, sonst None. Zuerst kommt die Mitte dran, dort stößt er am ehesten an."""
        q = self.strecke(a, b)
        if q is None:
            return None
        mitte = np.argsort(np.abs(np.arange(1, len(q)) - len(q) / 2), kind='stable') + 1
        for teil in np.array_split(mitte, max(1, len(mitte) // 8)):
            if not self.raum.frei(q[teil], GENAUER).all():
                return None
        return q

    def suchen(self, start, ziel, sekunden=8.0, ueber=UEBER):
        """Haltungen von start nach ziel, (n, 6), J1 bis J4 je höchstens JE_PUNKT auseinander, oder None.

        Gerade, wenn das geht, sonst über einen Zwischenhalt aus ueber (J1 bis J4), sonst wachsen zwei Bäume aufeinander zu
        (RRT-Connect).
        """
        start, ziel = (np.asarray(q, float) for q in (start, ziel))
        ende = time.monotonic() + sekunden
        if not self.raum.anpassen(start, ziel):
            return None
        for weg in ([start, ziel], *([start, mit_hand(self.arm, q4, self.neigung, start[4])[0], ziel] for q4 in ueber)):
            fertig = self.fertig(weg)
            if fertig is not None:
                return fertig
        while time.monotonic() < ende:
            weg = self._verbinden(start, ziel, ende)
            fertig = None if weg is None else self._rund(self._kuerzen(weg, ende))
            if fertig is not None:
                return fertig
        return None

    def _verbinden(self, start, ziel, ende):
        """Knoten eines Wegs, oder None, wenn die Zeit um ist."""
        baeume, unten, oben = [([start], [-1]), ([ziel], [-1])], self.arm.lower[:4], self.arm.upper[:4]
        while time.monotonic() < ende:
            hier, dort = baeume
            neu = self._waechst(hier, unten + self.zufall.random(4) * (oben - unten))
            if neu is not None:
                knoten = hier[0][neu]
                while True:
                    k = self._naechster(dort, knoten)
                    if np.abs(dort[0][k] - knoten).max() < 1e-9:
                        weg = _zurueck(hier, neu)[::-1] + _zurueck(dort, k)[1:]
                        return weg if weg[0] is start else weg[::-1]
                    if self._waechst(dort, knoten[:4], k, knoten) is None:
                        break
            baeume.reverse()
        return None

    @staticmethod
    def _naechster(baum, q):
        return int(np.abs(np.array(baum[0])[:, :4] - q[:4]).max(axis=1).argmin())

    def _waechst(self, baum, q4, k=None, genau=None):
        """Ein Ast vom nächsten Knoten auf q4 zu. Gibt die Nummer des neuen Knotens zurück. genau: Reicht er bis dorthin, endet er dort."""
        k = self._naechster(baum, q4) if k is None else k
        von = baum[0][k]
        weit = np.abs(q4 - von[:4]).max()
        if weit < 1e-9:
            return None
        nach = genau if genau is not None and weit <= WEITE else mit_hand(
            self.arm, von[:4] + (q4 - von[:4]) * min(1.0, WEITE / weit), self.neigung, von[4])[0]
        if not np.isfinite(nach).all() or not self.raum.frei(nach, GENAUER)[0] or self.geht(von, nach) is None:
            return None
        baum[0].append(nach)
        baum[1].append(k)
        return len(baum[0]) - 1

    def _kuerzen(self, weg, ende, versuche=80):
        """Abkürzungen zwischen zufälligen Stellen des Wegs."""
        for _ in range(versuche):
            if len(weg) < 3 or time.monotonic() > ende:
                break
            dicht = [(k, q) for k in range(len(weg) - 1) for q in self.strecke(weg[k], weg[k + 1])[:-1]] + [(len(weg) - 1, weg[-1])]
            (i, a), (j, b) = (dicht[n] for n in sorted(self.zufall.choice(len(dicht), 2, replace=False)))
            kurz = self.geht(a, b) if j > i else None
            if kurz is not None and self.raum.alle_frei(_dichter(kurz), fertig=True):
                neu = weg[:i + 1] + [a, b] + weg[j + 1:]
                weg = [q for k, q in enumerate(neu) if k == 0 or np.abs(q - neu[k - 1]).max() > 1e-9]
        return weg

    def fertig(self, weg):
        """Haltungen entlang dieser Knoten, gerade in J1 bis J4, dicht belegt, wenn alles frei ist, sonst None."""
        return self._rund(weg) if all(self.geht(a, b) is not None for a, b in zip(weg, weg[1:])) else None

    def _rund(self, weg):
        """Der fertige Weg: Ecken abgerundet, soweit Platz ist, dicht belegt."""
        bogen = RUNDUNG
        while True:
            q = self._bogen(weg, bogen)
            if q is not None and self.raum.alle_frei(_dichter(q)[1:-1], fertig=True):
                return q
            if bogen < math.radians(1.0):
                return None
            bogen /= 4

    def _bogen(self, weg, bogen):
        """J1 bis J4 gerade, um jede Ecke ein Bogen, der höchstens bogen davor beginnt. None, wenn die Hand unterwegs umklappt."""
        ecken, teile = [np.asarray(q[:4]) for q in weg], []
        vorher = ecken[0]
        for a, ecke, b in zip(ecken, ecken[1:], ecken[2:]):
            v, n = a - ecke, b - ecke
            v, n = (r * min(0.5, bogen / max(np.abs(r).max(), 1e-9)) for r in (v, n))
            teile.append(np.array([vorher, ecke + v]))
            t = np.linspace(0.0, 1.0, max(2, int(math.ceil(np.degrees(np.abs(v).max() + np.abs(n).max())))) + 1)[:, None]
            teile.append(ecke + v * (1 - t) ** 2 + n * t ** 2)
            vorher = ecke + n
        teile.append(np.array([vorher, ecken[-1]]))
        dicht = [ecken[0][None]]
        for teil in teile:
            for a, b in zip(teil[:-1], teil[1:]):
                n = max(1, int(math.ceil(np.abs(b - a).max() / JE_PUNKT - 1e-9)))
                dicht.append(a + np.linspace(0.0, 1.0, n + 1)[1:, None] * (b - a))
        q4 = np.vstack(dicht)
        q4 = q4[np.append(True, np.abs(np.diff(q4, axis=0)).max(axis=1) > 1e-4)]        # zwei gleiche Punkte sind für den Regler ein Fehler
        for _ in range(5):
            q = np.empty((len(q4), 6))
            q[0] = weg[0]
            alle = haende(self.arm, q4, self.neigung)
            for i in range(1, len(q4)):
                weit = np.where(np.isfinite(alle[i, :, 0]), np.abs(alle[i, :, 0] - q[i - 1, 4]), np.inf)
                q[i] = *q4[i], *alle[i, weit.argmin()]
                if not weit.min() <= SPRUNG:
                    return None
            q[-1] = weg[-1]
            schnell = np.flatnonzero(np.abs(np.diff(q[:, 4:], axis=0)).max(axis=1) > 2 * JE_PUNKT)
            if not len(schnell):
                return q
            q4 = np.insert(q4, schnell + 1, (q4[schnell] + q4[schnell + 1]) / 2, axis=0)        # die Hand dreht sich dort schneller
        return None


class Wegenetz:
    """Viele Haltungen mit senkrechtem Gegenstand und die geraden Wege zwischen Nachbarn, für eine Fläche einmal gerechnet.

    Ob dort der Roboter oder die Fläche im Weg ist, steht danach fest. Was die Karte dazu sagt, ist nach jedem Bild nur noch
    Nachschlagen: Welcher Weg ist versperrt, und durch wie viel Ungesehenes führt er? Das ist grob. Genau geprüft wird nur, was auf
    dem besten Weg liegt. Einen Weg durch das wenige, was schon frei gesehen ist, fand die zufällige Suche oft minutenlang nicht.
    """

    def __init__(self, leer, karte_, start, zufall=None, atem=lambda: None):
        """leer: Raum ohne Karte, nur mit Roboter und Fläche. start: Winkel, in denen der Arm steht, die Nummer steht in start.

        atem: wird beim Rechnen alle ein bis zwei Sekunden gerufen (platz.Suche)."""
        self.leer, self.karte, self.raum, self.atem = leer, karte_, None, atem
        self.zufall = zufall or np.random.default_rng()
        self.q, self.kanten, self.lang, self.nummer = np.zeros((0, 6)), np.zeros((0, 2), int), np.zeros(0), {}
        punkte_ = len(leer.wenig) + sum(len(p) for p in leer.huelle.wenig.values())
        self.stellen = np.zeros((0, STUFEN * punkte_), np.int32)        # je Weg, wo er durch die Karte kommt (karte.Karte.stellen)
        # Je Weg die Punkte in Ungesehenem, ob das genau stimmt, und ob er auch dicht belegt frei ist (fertig)
        self.fehlt, self.genau, self.dicht = np.zeros(0), np.zeros(0, bool), np.zeros(0, bool)
        self.enden = np.zeros(0, bool)                                  # je Haltung: Kam sie von außen? Dort darf es enger sein
        self.anbauten = 0
        self._dazu(self._wuerfeln(KNOTEN), NACHBARN)
        self.start = int(self.dazu(start)[0])
        self.verdichten([self.start] * 2, 2 * STREUUNG)         # zwischen Körper und Fläche ist es eng

    def _wuerfeln(self, anzahl, am_ende=0.0):
        """Haltungen vor und über der Fläche, in denen er nirgends anstößt. am_ende: so oft steht jedes Gelenk fast an einer Grenze."""
        arm, q = self.leer.arm, np.zeros((0, 6))
        for _ in range(20):
            anteil = self.zufall.random((8 * anzahl, 4)) * (1 + 2 * am_ende) - am_ende
            neu = mit_hand(arm, self._in_grenzen(arm.lower[:4] + anteil * (arm.upper[:4] - arm.lower[:4])), self.leer.ding.neigung, FAHREN[4])
            neu = neu[np.isfinite(neu).all(axis=1)]
            hand = arm.links(neu)[-1] @ arm.grasp
            neu = neu[(hand[:, 0, 3] > 0.0) & (np.abs(hand[:, 1, 3]) < 0.5)]
            q = np.vstack([q, neu[self.leer.frei(neu, nur_grob=True)]])
            if len(q) >= anzahl:
                break
        return q[:anzahl]

    def _in_grenzen(self, q4):
        return np.clip(q4, self.leer.arm.lower[:4] + VOR_ENDE, self.leer.arm.upper[:4] - VOR_ENDE)

    def dazu(self, *q):
        """Haltungen aufnehmen, in denen ein Weg beginnen oder enden soll. Gibt ihre Nummern zurück."""
        return self._dazu(np.array(q), ANSCHLUESSE)

    def _dazu(self, q, nachbarn):
        """Haltungen (n, 6) mit Wegen zu ihren nächsten Nachbarn."""
        ab, self.q = len(self.q), np.vstack([self.q, q])
        self.enden = np.append(self.enden, np.full(len(q), nachbarn == ANSCHLUESSE))
        k = min(nachbarn + 1, len(self.q))
        _, nah = cKDTree(self.q[:, :4]).query(q[:, :4], k=k, p=np.inf)
        paare = np.stack([np.repeat(np.arange(ab, len(self.q)), k), np.reshape(nah, -1)], axis=1)
        paare = np.unique(np.sort(paare[paare[:, 0] != paare[:, 1]], axis=1), axis=0)
        gut, stellen = zip(*(self._wege(teil) for teil in np.array_split(paare, max(1, len(paare) // 60))))
        neu, vorher = paare[np.concatenate(gut)], len(self.kanten)
        self.kanten, self.stellen = np.vstack([self.kanten, neu]), np.concatenate([self.stellen, *stellen])
        self.lang = np.append(self.lang, np.abs(self.q[neu[:, 0], :4] - self.q[neu[:, 1], :4]).max(axis=1))
        self.nummer.update({(int(a), int(b)): vorher + i for i, (a, b) in enumerate(neu)})
        self.genau, self.dicht = (np.append(v, np.zeros(len(neu), bool)) for v in (self.genau, self.dicht))
        self.fehlt = np.append(self.fehlt, self._nachschlagen(self.stellen[vorher:]))
        return np.arange(ab, len(self.q))

    def _wege(self, paare):
        """(welche davon gehen, wo sie durch die Karte kommen)"""
        a, b, r = self.q[paare[:, 0]], self.q[paare[:, 1]], self.leer
        q4 = a[:, None, :4] + np.linspace(0.0, 1.0, STUFEN)[:, None] * (b[:, None, :4] - a[:, None, :4])
        q = mit_hand(r.arm, q4.reshape(-1, 4), r.ding.neigung, np.repeat(a[:, 4], STUFEN)).reshape(len(a), STUFEN, 6)
        geht = np.isfinite(q).all(axis=(1, 2))
        q[~geht] = 0.0
        geht &= (np.abs(q[:, -1, 4:] - b[:, 4:]).max(axis=1) < SPRUNG) & (np.abs(np.diff(q[..., 4:], axis=1)).max(axis=(1, 2)) < 2 * SPRUNG)
        glieder, hand = r._lagen(q.reshape(-1, 6))
        punkte = np.concatenate([_bewegt(hand, r.wenig), *(_bewegt(glieder[k - 1], p) for k, p in r.huelle.wenig.items())], axis=1)
        ecken = np.concatenate([_bewegt(glieder[k - 1], p) for k, p in r.huelle.ecken.items()], axis=1)
        for dort, genug in ((punkte, r.genug), (ecken, LUFT_HUELLE)):
            luft = np.where(self.enden[paare].any(axis=1), BERUEHRT, genug)
            geht &= r.abstand(dort).reshape(len(a), -1).min(axis=1) >= luft
        return geht, self.karte.stellen(punkte.reshape(len(a), -1, 3)[geht]).astype(np.int32)

    def neues_bild(self, raum):
        """Die Karte weiß mehr. raum: derselbe wie leer, mit der Karte."""
        self.raum, self._belegt, self._zu = raum, self.karte.belegt_ringsum(karte.ZELLE), self.karte.gesperrt_ringsum(ueber_eck=True)
        self.fehlt, self.anbauten = self._nachschlagen(self.stellen), 0
        self.genau, self.dicht = (np.zeros(len(self.kanten), bool) for _ in range(2))

    def _nachschlagen(self, stellen):
        if self.raum is None:
            return np.zeros(len(stellen))
        return np.where(self._belegt[stellen].any(axis=1), np.inf, GROB * self._zu[stellen].sum(axis=1))

    def _pruefen(self, k):
        """Einen Weg so genau prüfen wie beim Fahren."""
        (a, b), suche, self.genau[k] = self.q[self.kanten[k]], Wegsuche(self.raum), True
        q = suche.strecke(a, b)                                 # in beide Richtungen, gefahren wird vielleicht zurück
        enden = [self.q[n] for n in self.kanten[k] if self.enden[n]]
        geht = (q is not None and suche.strecke(b, a) is not None and self.raum.anpassen(*enden, ungesehenes=False)
                and self.raum.frei(q, GENAUER, ungesehenes=False).all())
        self.fehlt[k] = self.raum.ungesehen(q) if geht else np.inf

    def weg(self, von, ziele, kosten=0.0, gesehen=False):
        """Der Weg zum besten dieser Ziele (Nummern): (das wievielte, Nummern unterwegs, Punkte in Ungesehenem). None: Es gibt keinen.

        Es zählt, durch wie viel Ungesehenes er führt, und was das Ziel selbst noch kostet. Er ist genau geprüft. Führt er durch
        weniger als VIEL Ungesehenes, ist er auch der beste. Sonst muss die Kamera ohnehin erst hinsehen. gesehen: Er soll nirgends
        durch Ungesehenes führen.
        """
        geprueft = 0
        while True:
            offen = np.flatnonzero(self.fehlt <= np.where(self.genau, 0, 3 * GROB) if gesehen else np.isfinite(self.fehlt))
            i, j = self.kanten[offen].T
            netz = csr_matrix((self.fehlt[offen] + UMWEG * self.lang[offen] + HALT, (i, j)), shape=(len(self.q),) * 2)
            weit, vorher = dijkstra(netz, directed=False, indices=von, return_predecessors=True)
            gesamt = weit[ziele] + kosten
            bestes = int(np.argmin(gesamt))
            if not np.isfinite(gesamt[bestes]):
                if self.anbauten == ANBAUTEN:
                    return None
                self.atem()
                self._anbauen(netz, von, ziele, ueberall=not gesehen)
                continue
            kette = [int(ziele[bestes])]
            while kette[-1] != von:
                kette.append(int(vorher[kette[-1]]))
            kette.reverse()
            strecken = [self.nummer[min(a, b), max(a, b)] for a, b in zip(kette, kette[1:])]
            offen = [k for k in strecken if not self.genau[k]]
            geprueft += len(offen)
            if geprueft > PRUEFUNGEN:                           # dorthin kommt er wohl nicht, und ein anderes Ziel ist schneller
                return None
            for k in offen:
                self._pruefen(k)
            summe = self.fehlt[strecken].sum()
            if not offen or (VIEL < summe < np.inf and not gesehen):
                return bestes, kette, int(summe)

    def trifft(self, q, mit_ding=True):
        """Kommt er in einer dieser Haltungen etwas Gesehenem näher als eine Zelle? Nur grob, mit wenigen Punkten."""
        glieder, hand = self.raum._lagen(np.asarray(q))
        teile = [_bewegt(glieder[k - 1], p) for k, p in self.raum.huelle.wenig.items()] + ([_bewegt(hand, self.raum.wenig)] if mit_ding else [])
        return any(self._belegt[self.karte.stellen(p)].any() for p in teile)

    def ungesehen(self, kette):
        """Maske der Zellen, die auf diesem Weg noch jemand sehen muss."""
        suche = Wegsuche(self.raum)
        q = _dichter(np.vstack([suche.strecke(self.q[a], self.q[b]) for a, b in zip(kette, kette[1:])]), math.radians(1.0))
        return self.karte.ungesehen_um(np.concatenate([self.karte.stellen(p).ravel() for p in self.raum.oberflaeche(q)]))

    def _anbauen(self, netz, von, ziele, ueberall):
        """Zu keinem der Ziele führt ein Weg: Mehr Haltungen dort, wo beide Teile des Netzes sich am nächsten kommen, und manchmal überall.

        Neben einer Wand kommt er vor der Fläche nur mit ganz gebeugtem J4 hoch. So eine Haltung würfelt man fast nie, deshalb stehen
        von den neuen viele mit einem Gelenk an der Grenze (Fund der L2-Sitzung, 29.12.2026). ueberall=False: Bleibt er im schon
        Gesehenen, träfe davon kaum eine.
        """
        self.anbauten += 1
        if ueberall and self.anbauten % 4 == 1:
            self._dazu(self._wuerfeln(KNOTEN // 3, AM_ENDE), NACHBARN)
            return
        teil = connected_components(netz, directed=False)[1]
        hier, dort = np.flatnonzero(teil == teil[von]), np.flatnonzero(np.isin(teil, teil[ziele]))
        weit, nah = cKDTree(self.q[hier, :4]).query(self.q[dort, :4], p=np.inf)
        enge = np.argsort(weit, kind='stable')[:LUECKEN]
        self.verdichten(np.stack([hier[nah[enge]], dort[enge]], axis=1), 2 * STREUUNG)

    def verdichten(self, kette, streuung=STREUUNG):
        """Mehr Haltungen um diesen Weg herum: Oft geht es knapp daneben ganz durch gesehenen Raum. Oder um mehrere, (n, 2)."""
        strecken = np.asarray(kette) if np.ndim(kette) == 2 else np.stack([kette[:-1], kette[1:]], axis=1)
        a = self.zufall.integers(0, len(strecken), DICHTER)
        von, nach = (self.q[strecken[a, k]] for k in (0, 1))
        q4 = von[:, :4] + self.zufall.random((DICHTER, 1)) * (nach[:, :4] - von[:, :4]) + self.zufall.normal(0.0, streuung, (DICHTER, 4))
        arm, raum = self.leer.arm, self.raum or self.leer
        q = mit_hand(arm, self._in_grenzen(q4), self.leer.ding.neigung, von[:, 4])
        q = q[np.isfinite(q).all(axis=1)]
        raum.anpassen()
        q = q[raum.frei(q, nur_grob=True)] if len(q) else q
        if len(q):
            self._dazu(q, NACHBARN)

    def sperren(self, a, b):
        """Diesen Weg hat jemand anderes abgelehnt. Das gilt bis zum nächsten Bild."""
        k = self.nummer[min(a, b), max(a, b)]
        self.fehlt[k], self.genau[k] = np.inf, True

    def fertig(self, kette):
        """Haltungen entlang dieser Nummern, abgekürzt und mit runden Ecken, zum Fahren (n, 6), oder None.

        Beim Suchen ist nur alle 3 Grad eine Haltung geprüft, dazwischen kann noch eine Ecke stecken. Dann steht das von jetzt an im
        Netz, und der nächste Weg führt woanders entlang. Sonst käme immer wieder derselbe heraus, einmal minutenlang (30.12.2026).
        """
        suche, weg, gut = Wegsuche(self.raum, self.zufall), [self.q[k] for k in kette], True
        if not self.raum.anpassen(weg[0], weg[-1]):
            self.sperren(*kette[-2:])
            return None
        for a, b in zip(kette, kette[1:]):
            k = self.nummer[min(a, b), max(a, b)]
            if not self.dicht[k]:
                q = suche.strecke(self.q[a], self.q[b])
                frei = q is not None and self.raum.alle_frei(_dichter(q), fertig=True, ungesehenes=False)
                self.fehlt[k] = self.raum.ungesehen(_dichter(q), daneben=False) if frei else np.inf
                self.genau[k], self.dicht[k] = True, self.fehlt[k] == 0
                gut &= bool(self.dicht[k])
        if not gut:
            return None
        self.atem()
        kurz = suche._rund(suche._kuerzen(weg, time.monotonic() + KUERZEN_S))
        fertig = kurz if kurz is not None else suche._rund(weg)
        if fertig is None:
            self.sperren(*kette[-2:])
        return fertig


def _dichter(q, schritt=math.radians(0.5)):
    """Dieselben Haltungen und die dazwischen, durch die der Arm beim Fahren kommt. In 2 Grad bewegt sich die Hand bis zu 2 cm."""
    dicht = [q[:1]]
    for a, b in zip(q, q[1:]):
        n = max(1, int(math.ceil(np.abs(b - a).max() / schritt)))
        dicht.append(a + np.linspace(0.0, 1.0, n + 1)[1:, None] * (b - a))
    return np.vstack(dicht)


def _zurueck(baum, k):
    """Die Knoten von k bis zur Wurzel."""
    out = []
    while k >= 0:
        out.append(baum[0][k])
        k = baum[1][k]
    return out


def fahrplan(q, tempo=TEMPO, beschleunigung=BESCHLEUNIGUNG):
    """So schnell wie erlaubt durch diese Haltungen, an beiden Enden in Ruhe: (Zeiten, Geschwindigkeiten, Beschleunigungen).

    An jedem Punkt zählt das Gelenk, das am weitesten muss. Für die Biegung des Wegs ist höchstens die Hälfte der erlaubten
    Beschleunigung da, der Rest bleibt zum Gasgeben und Bremsen. So gibt es für jeden Weg einen Plan: Der genauere blieb an einer
    Ecke mitten im Weg stehen und rechnete von dort mit 154 500 s (29.12.2026).
    """
    q = np.asarray(q, float)
    if len(q) < 3:                                              # ein kurzes Stück: Dazwischen rechnet der Regler selbst
        weit = np.abs(q[-1] - q[0]).max()
        dauer = max(math.sqrt(6 * weit / beschleunigung), 1.5 * weit / tempo, 0.1)
        return np.array([0.0, dauer])[:len(q)], np.zeros_like(q), np.zeros_like(q)
    s = np.append(0.0, np.cumsum(np.maximum(np.linalg.norm(np.diff(q, axis=0), axis=1), 1e-9)))
    erste = np.gradient(q, s, axis=0, edge_order=1)
    zweite = np.gradient(erste, s, axis=0, edge_order=1)
    x = np.minimum((tempo / np.maximum(np.abs(erste).max(axis=1), 1e-9)) ** 2,          # Tempo² entlang des Wegs, höchstens
                   0.5 * beschleunigung / np.maximum(np.abs(zweite).max(axis=1), 1e-9))
    uebrig = ((beschleunigung - np.abs(zweite) * x[:, None]) / np.maximum(np.abs(erste), 1e-9)).min(axis=1)
    mehr = 2 * np.diff(s) * np.minimum(uebrig[1:], uebrig[:-1])                         # so viel wächst es höchstens bis zum nächsten Punkt
    x[0] = x[-1] = 0.0
    for i in range(len(q) - 2, 0, -1):                          # so schnell, dass er danach noch bremsen kann
        x[i] = min(x[i], x[i + 1] + mehr[i])
    for i in range(1, len(q)):
        x[i] = min(x[i], x[i - 1] + mehr[i - 1])
    v = np.sqrt(x)
    zeiten = np.append(0.0, np.cumsum(2 * np.diff(s) / (v[1:] + v[:-1])))
    u = np.append(np.diff(x) / (2 * np.diff(s)), 0.0)
    return zeiten, erste * v[:, None], erste * u[:, None] + zweite * x[:, None]
