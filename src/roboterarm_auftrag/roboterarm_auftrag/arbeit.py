"""Was der Arm tut, wenn er einen Auftrag hat: holen, abstellen, eine Haltung einnehmen (contracts/auftrag.md). Braucht ROS.

Der Ablauf steht hier einmal, für den Roboter (arm.py) und für die Prüfungen. Jede Fahrt ist vorher geplant und geprüft
(roboterarm_nachmessen.ablauf). Nichts hier gibt den Arm oder den Greifer frei, das tut nur eine Person.

Jeder Schritt hinterlässt, wie der Arm jetzt steht (self.wo) und was er hält (self.gehalten). So findet er auch nach einem
Abbruch an beliebiger Stelle wieder heraus.
"""
import json
import math
import traceback
from dataclasses import dataclass, replace

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from roboterarm_nachmessen.ablauf import ABSTAND, Steckengeblieben
from roboterarm_nachmessen.platz import UMKREIS
from roboterarm_planning import aufrecht, flaeche, gewicht, griff, griffablauf, griffmeldung, karte, szene
from roboterarm_planning.flaeche_lesen import Flaechenleser
from roboterarm_planning.planer import Abgebrochen
from roboterarm_planning.pruefung import held_surface
from roboterarm_robstride import akku, joints, waechter
from std_msgs.msg import String

from . import ausgang, greifer
from .ausgang import ABSTELLEN, HALTUNG, HOLEN, STEHEN, UEBERALL, ZURUECK, Ausgang
from .gedaechtnis import Gedaechtnis
from .stelle import Umrechner, Unbekannt

FORMEN = 'dose', 'becher', 'schachtel'
KRAFT = 20.0                    # N je Finger
# Grad: So weit zeigt der Greifer beim Holen am liebsten nach unten. Beim Abstellen sieht die Kamera dann schräg an dem Gegenstand
# vorbei auf die Fläche: 2 bis 4 statt 5 bis 7 Blicke für eine Dose, und er reicht bis auf Tische von 0,55 m hinunter (29.12.2026).
NEIGUNG = 20
HEBEN = 0.03                    # m, so hoch hebt er zuerst, um zu wiegen
AUFGESETZT, HOCH = 0.015, 0.04  # m: Näher über der Fläche hebt er den Gegenstand erst so hoch, bevor er einen Weg sucht
SPIEL = 0.020                   # m, so viel weiter als der Gegenstand öffnet der Greifer vor dem Zustellen
ANDERS = 0.010                  # m: Schließt der Greifer so viel weiter oder enger als gemessen, hat er etwas anderes
HOEHE_ANDERS = 0.07             # m: Misst der Roboter die Fläche so viel höher oder tiefer als gemeldet, ist es eine andere
NAH = 0.47                      # m von der Schulter zur Kante: Näher kommt der Arm mit Gegenstand nicht in die Fahrhaltung (contracts/gelenke.md)
NOCH_DA = 0.010, math.radians(0.7)      # m, rad: So wenig hat sich die Fläche verschoben, dann steht der Roboter noch dort
GEDULD_S = 15.0                 # so lange wartet er auf eine brauchbare Messung, etwa bis jemand neben dem Roboter weggeht
STEHT_DA = math.radians(3.0)    # so genau steht er in einer Haltung
VERSUCHE = 3                    # so oft sucht MoveIt einen Weg zurück in die Ruhe

# Wie steht der Arm?
IN_RUHE = 'ruhe'                # er hängt
UNTERWEGS = 'unterwegs'         # mit leerer Hand irgendwo, rundherum ist Platz
AM_DING = 'am Gegenstand'       # die Finger stehen um einen Gegenstand, der noch steht: nur gerade zurück
HAELT = 'hält'                  # mit dem Gegenstand über der Fläche
AM_TISCH = 'am Tisch'           # so, dass der Roboter gerade wegfahren darf
IN_FAHRHALTUNG = 'fahren'


class Ende(Exception):
    """Der Auftrag endet hier. grund: ein Wort aus ausgang.py."""

    def __init__(self, grund, text='', ort=None, last=None):
        super().__init__(text or grund)
        self.grund, self.text, self.ort, self.last = grund, text, ort, last


@dataclass(frozen=True)
class Gehalten:
    """Was der Greifer hält."""
    name: str
    form: str
    koerper: object             # Hülle, wie er stand (szene.Cylinder)
    ding: aufrecht.Ding
    haut: object                # Punkte darauf im Rahmen arm_grasp_point
    breite: float               # m zwischen den Fingern
    im_griff: tuple             # Winkel des Arms, als die Finger sich schlossen
    kg: float = 0.0
    luft: float = ABSTAND       # m, so viel Abstand hält der Arm mit ihm: Mit Last hängt er weiter durch

    @classmethod
    def aus(cls, koerper, name, form, unten, neigung, breite, im_griff, kg=0.0, luft=ABSTAND):
        """unten: m vom Boden des Gegenstands bis zum Greifpunkt. neigung: so weit zeigt der Greifer nach unten, rad."""
        return cls(name, form, koerper, aufrecht.Ding.aus(koerper, unten, neigung), held_surface(koerper, unten, pitch=neigung), breite,
                   tuple(im_griff), kg, luft)

    def zettel(self):
        """Alles, was aus() braucht, für das Gedächtnis."""
        return dict(name=self.name, form=self.form, unten=self.ding.unten, neigung=self.ding.neigung, breite=self.breite,
                    im_griff=self.im_griff, kg=self.kg, luft=self.luft)

    @property
    def traegt(self):
        return [('arm_grasp_point', 'ziel_gehalten', self.haut)]


class Arbeit:
    def __init__(self, looker, schritt=lambda name, text: None, beobachter=lambda name, **werte: None, gedaechtnis=None):
        """looker: roboterarm_nachmessen.ablauf.Looker. schritt: sagt, was der Arm gerade tut. beobachter: für Prüfungen.

        gedaechtnis: was der Greifer hält, über einen Neustart hinweg (gedaechtnis.Gedaechtnis).
        """
        self.looker, self.planer, self.node, self.world = looker, looker.planer, looker.node, looker.world
        self.schritt, self.beobachter, self.log = schritt, beobachter, self.node.get_logger()
        self.ausgangsszene = self.world.scene                   # der Körper des Roboters, ohne gemessene Fläche
        self.greifer = greifer.Greifer(self.node, self._drehen)
        self.leser = Flaechenleser(self.node)
        self.melder = griffmeldung.Griffmeldung(self.node)
        self.waage = gewicht.Waage(self.world.arm, [j.limit_torque * j.gear_ratio for j in joints.load().joints])
        self.waechter = {}
        self.node.create_subscription(String, 'arm/waechter', lambda m: setattr(self, 'waechter', json.loads(m.data)),
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.gedaechtnis = gedaechtnis or Gedaechtnis()
        self._zettel = self.gedaechtnis.lesen()                 # vom letzten Mal, bis der Greifer sagt, ob er noch etwas hält
        self.gehalten, self._wo = None, UNTERWEGS
        self.kennt_umgebung = False                             # erst wenn er einmal gemessen hat, was vor ihm steht
        self._abgleich = False                                  # nach einem Abbruch: MoveIt weiß vielleicht noch etwas Falsches
        self._griff = self._halten = self._ziel = None          # der letzte Griff, wohin er zum Stillhalten hebt, und was dort steht
        self._danach = None                                     # wie er absetzt, siehe _absetzen_planen
        self.zu_kurz = False                                    # das letzte Holen scheiterte nur am Blick des Roboters nach hinten
        self._begonnen = False                                  # alles war bereit: Ab jetzt bricht ab, was der Wächter selbst tut
        self._umrechner = Umrechner(self.node)

    def vorbereiten(self):
        """Was beim ersten Auftrag sonst einige Sekunden kostet."""
        self.looker._umsicht_bereit()
        self.looker.huelle = self.looker.huelle or aufrecht.Huelle(self.world.geometry)

    # ---- Zustand -----------------------------------------------------------------------------------------------------

    def _jetzt(self):
        """Zeit des Knotens in s, im Gleichtakt die der Simulation."""
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _drehen(self, sekunden):
        rclpy.spin_once(self.node, timeout_sec=sekunden)

    def _warten(self, sekunden):
        """Wie _drehen, hört aber auf einen Abbruch."""
        self.planer.check_abbruch()
        self._drehen(sekunden)

    def lage(self):
        """(fahren, in_der_hand, gegenstand) für arm/auftrag und jedes Ergebnis."""
        q = self.looker.joints
        soll = {IN_RUHE: griffablauf.RUHE,
                IN_FAHRHALTUNG: aufrecht.fahrhaltung(self.gehalten.ding.neigung if self.gehalten else 0.0)}.get(self.wo)
        if self.waechter.get('zustand') in (waechter.SENKT, waechter.HAELT):
            fahren = STEHEN                                     # gleich, nicht erst, wenn er sichtbar gesunken ist
        elif soll is not None and q is not None and np.abs(np.subtract(q, soll)).max() < STEHT_DA:
            fahren = UEBERALL
        else:
            fahren = ZURUECK if self.wo == AM_TISCH else STEHEN
        return fahren, self.gehalten is not None or self.greifer.haelt, self.gehalten.name if self.gehalten else ''

    @property
    def wo(self):
        """Wie steht der Arm?"""
        return self._wo

    @wo.setter
    def wo(self, wert):
        self._wo = wert
        if self.gehalten is not None:
            self.gedaechtnis.merken(self.gehalten.koerper, wert, self.looker.joints, **self.gehalten.zettel())

    def _erinnern(self):
        """Nach einem Neustart: Hält der Greifer noch, was zuletzt aufgeschrieben wurde, und steht der Arm noch dort?"""
        if self._zettel is None or not self.greifer.da or self.looker.joints is None:
            return
        (koerper, wo, winkel, werte), self._zettel = self._zettel, None
        if not self.greifer.haelt:
            self.gedaechtnis.vergessen()
            return
        try:
            gehalten = Gehalten.aus(koerper, **werte)
        except (TypeError, ValueError, AttributeError) as grund:
            self.log.warning(f'Der Greifer hält etwas, aber der Zettel dazu ist nicht zu gebrauchen: {grund}')
            return
        dort = np.abs(np.subtract(self.looker.joints, winkel)).max() < STEHT_DA
        self.gehalten, self._abgleich = gehalten, True
        self.wo = wo if dort and wo in (AM_TISCH, IN_FAHRHALTUNG) else HAELT
        self.log.info(f'nach dem Neustart: „{gehalten.name}“ ist noch im Greifer, der Arm steht: {self.wo}')

    def nachsehen(self):
        """Vor dem ersten Auftrag, und nachdem jemand den Arm bewegt haben kann: Hängt er?"""
        self._erinnern()
        q = self.looker.joints
        if q is not None and self.gehalten is None and self.wo in (UNTERWEGS, IN_RUHE):
            self.wo = IN_RUHE if np.abs(q).max() < STEHT_DA else UNTERWEGS

    def bereit(self):
        """Hat eine Person Arm und Greifer freigegeben, und antworten alle? Sonst endet der Auftrag."""
        ende = self._jetzt() + 2.0
        while not (self.waechter and self.greifer.da and self.looker.joints is not None) and self._jetzt() < ende:
            self._warten(0.05)
        zustand = self.waechter.get('zustand')
        if zustand is None or self.looker.joints is None:
            raise Ende(ausgang.STOERUNG, 'Der Arm antwortet nicht. Bitte nachsehen, ob er Strom hat.')
        if zustand in (waechter.HAELT, waechter.SENKT) or zustand == waechter.AUS and self.waechter.get('ursache') == waechter.AKKU:
            raise self._vom_waechter()
        if zustand != 'geregelt' or self.planer.reference() is None:
            raise Ende(ausgang.NICHT_FREIGEGEBEN)
        if not self.greifer.da:
            raise Ende(ausgang.STOERUNG, 'Der Greifer antwortet nicht. Bitte sein USB-Kabel und seinen Strom prüfen.')
        if not self.greifer.bereit:
            raise Ende(ausgang.NICHT_FREIGEGEBEN, 'Der Greifer ist nicht freigegeben. Bitte den Greifer in der App freigeben.')
        self.nachsehen()
        if self._abgleich:
            self._abgleichen()
        if self.gehalten is not None and self.greifer.verloren:     # zwischen zwei Aufträgen, zum Beispiel beim Absenken
            raise Ende(griffmeldung.VERLOREN)
        self._begonnen = True

    def _abgleichen(self):
        """MoveIt wieder sagen, was stimmt: Ein Abbruch kann mitten in einer Planung kommen."""
        self.planer.remove(['ziel'])
        self.planer.allow('ziel', 'arm_link6', False)
        if self.gehalten is not None:
            self.planer.attach('ziel', body=self.gehalten.koerper, at=self.gehalten.im_griff)
        self._abgleich = False

    # ---- ein Auftrag -------------------------------------------------------------------------------------------------

    def ausfuehren(self, art, ziel, abbruch=lambda: False):
        """Führt einen Auftrag aus und gibt seinen Ausgang zurück. Danach steht der Arm, was auch geschah."""
        verlor = self.greifer.verloren                          # ein alter Verlust zählt nicht noch einmal
        self._begonnen = False                                  # vorher sagt bereit() selbst, was fehlt
        self.planer.abbruch = lambda: (abbruch() or self.gehalten is not None and self.greifer.verloren and not verlor
                                       or self._begonnen and self._uebernommen())
        try:
            ende = {HOLEN: self.holen, ABSTELLEN: self.abstellen, HALTUNG: self.haltung}[art](ziel)
        except Ende as grund:
            ende = self._aufraeumen(grund)
        except Abgebrochen:
            self._abgleich = True
            ende = Ende(griffmeldung.ABGEBROCHEN if abbruch() or self._uebernommen() else griffmeldung.VERLOREN)
        except ExternalShutdownException:
            raise
        except Exception as grund:                              # noqa: BLE001  MoveIt antwortet nicht, oder hier ist ein Fehler
            # Beendete sich das Programm, wüsste danach niemand mehr, was der Greifer hält. Der Arm steht schon.
            self._abgleich = True
            self.log.error(f'{art}: {traceback.format_exc()}')
            ende = Ende(ausgang.STOERUNG, f'Ein Programm des Arms macht nicht mit: {grund}')
        finally:
            self.planer.abbruch = None
        ende = self._am_waechter(ende)
        name = getattr(ziel, 'gegenstand', '') or (self.gehalten.name if self.gehalten else '')
        if ende.grund == griffmeldung.VERLOREN:
            self._leer()
        fahren, haelt, _ = self.lage()
        text = ende.text or ausgang.satz(ende.grund, name, ende.last, haelt)
        if art == HOLEN and ende.grund in griffmeldung.ERGEBNISSE:
            self.melder.melden(ende.grund, name or None, ende.last, ende.ort)
        self.log.info(f'{art}: {ende.grund}. {text}')
        return Ausgang(ende.grund, fahren, haelt, text, ende.last.kg if ende.last else 0.0, ende.ort)

    def _uebernommen(self):
        """Hält oder senkt der Wächter den Arm gerade selbst, oder ist er aus? Dann gehen die Bahnen dieses Programms nicht mehr durch."""
        return self.waechter.get('zustand') in (waechter.HAELT, waechter.SENKT, waechter.AUS)

    def _vom_waechter(self):
        """Warum der Wächter den Arm hält, senkt oder abgeschaltet hat, als Ende des Auftrags."""
        zustand, ursache = self.waechter.get('zustand'), self.waechter.get('ursache')
        if ursache == waechter.AKKU:
            if zustand == waechter.AUS and self.waechter.get('akku') == akku.GUT:
                return Ende(ausgang.NICHT_FREIGEGEBEN, 'Der Arm hat sich abgelegt, weil der Akku fast leer war. Jetzt reicht er wieder. Bitte '
                                                       'den Arm in der App freigeben.')
            text = 'Der Arm legt sich ab. ' if zustand == waechter.SENKT else 'Der Arm hat sich abgelegt. '
            text += self.waechter.get('akku_text') or 'Der Akku ist fast leer. Bitte laden.'
            if self.gehalten is not None and self.greifer.haelt:
                text += f' {f"„{self.gehalten.name}“" if self.gehalten.name else "Der Gegenstand"} ist noch im Greifer.'
            return Ende(ausgang.AKKU_LEER, text)
        if ursache == waechter.PERSON and zustand != waechter.HAELT:
            return Ende(ausgang.NICHT_FREIGEGEBEN, 'Eine Person hat den Arm abgeschaltet.')
        return Ende(ausgang.STOERUNG, f'Der Arm hat eine Störung: {self.waechter.get("grund") or zustand}')

    def _am_waechter(self, ende):
        """Hat der Wächter den Arm übernommen, scheiterte der Auftrag daran, auch wenn hier nur eine Fahrt abbrach."""
        if ende.grund in (*ausgang.GELUNGEN, griffmeldung.VERLOREN):
            return ende
        for _ in range(5):                                      # bis auch seine letzte Meldung da ist
            self._drehen(0.02)
        if not self._uebernommen():
            return ende
        if self.wo != IN_RUHE:                                  # wohin er ihn senkte, hat hier niemand geplant
            self.wo = UNTERWEGS if self.gehalten is None else HAELT
        return self._vom_waechter() if self.waechter.get('ursache') and ende.grund != ausgang.NICHT_FREIGEGEBEN else ende

    def _aufraeumen(self, ende):
        """Mit leerer Hand geht der Arm nach einem misslungenen Auftrag von selbst zurück in die Ruhe."""
        if self.gehalten is None and self.wo in (UNTERWEGS, AM_DING) and not self._uebernommen() and ende.grund not in (
                griffmeldung.VERLOREN, ausgang.STOERUNG, ausgang.NICHT_FREIGEGEBEN):
            try:
                self.in_ruhe()
            except (Ende, RuntimeError) as auch:                # auch ein Abbruch: Dann bleibt er stehen, wo er ist
                self._abgleich = True
                self.log.warning(f'Der Arm kommt nicht zurück in die Ruhe: {auch}')
        return ende

    def _leer(self):
        """Der Greifer hält nichts mehr."""
        self.gehalten = None
        self.gedaechtnis.vergessen()
        self.planer.remove(['ziel'])
        if self.wo in (HAELT, AM_TISCH, IN_FAHRHALTUNG):
            self.wo = UNTERWEGS

    def fahre(self, bahn, wozu, **pruefen):
        """Eine geplante Bahn fahren, sonst endet der Auftrag."""
        geht, text = self.looker.run(bahn, **pruefen)
        if not geht:
            self.log.warning(f'{wozu}: {text}')
            raise Ende(griffmeldung.ABGEBROCHEN)

    def _nachstellen(self, q, winkel=None):
        geht, text = self.looker.nachstellen(q, winkel)
        if not geht:
            self.log.warning(f'nachstellen: {text}')
            raise Ende(griffmeldung.ABGEBROCHEN)

    # ---- Fläche und Orte ---------------------------------------------------------------------------------------------

    def messen(self, platz=True):
        """Die Fläche vor dem Roboter (flaeche.Flaeche). Ist sie gerade nicht zu messen, wartet er kurz."""
        ende = self._jetzt() + GEDULD_S
        while True:
            try:
                kante = self.leser.messen(self._warten, platz=platz)
                kante.in_szene(self.ausgangsszene)              # auch ob der Arm davor Platz hat
                return kante
            except flaeche.Unbrauchbar as grund:
                if self._jetzt() > ende:
                    raise Ende(ausgang.KEINE_FLAECHE, str(grund)) from grund
                self.schritt('warten', f'Der Arm wartet: {grund}')
                self.looker.spin(1.0)

    def im_roboter(self, punkt):
        """Ein Punkt aus einem Auftrag (PointStamped) im Rahmen base_footprint: (x, y, z)."""
        try:
            return self._umrechner.im_roboter(punkt, self._warten)
        except Unbekannt as grund:
            raise Ende(ausgang.UNGUELTIG, str(grund)) from grund

    # ---- Haltungen ---------------------------------------------------------------------------------------------------

    def in_ruhe(self):
        """Mit leerer Hand zurück in die Ruhe, aus jeder Stellung, in der ein Auftrag enden kann."""
        self.nachsehen()
        if self.wo == IN_RUHE:
            return
        if not self.kennt_umgebung:
            raise Ende(ausgang.STOERUNG, 'Der Arm hängt nicht, und nach einem Neustart weiß er nicht, was um ihn herum steht. '
                                         'Bitte den Arm in der App absenken.')
        steht = [self._ziel] if self._ziel is not None else []
        if self.wo == AM_DING:                                  # die Finger stehen um den Gegenstand: erst gerade zurück, wie sie kamen
            if not self.looker.ein_stueck_zurueck():
                g, start = self._griff, self.planer.start(self.looker.joints)
                zurueck = self.planer.pose(g.pre, g.quaternion, start=start, linear=True)
                geht, text = self.looker.run(zurueck, extra=steht, skip={('arm_link6', 'ziel')})
                if not geht:
                    raise Ende(ausgang.KEIN_WEG, f'Der Arm kommt nicht vom Gegenstand weg: {text}')
            self.wo = UNTERWEGS
            self.planer.allow('ziel', 'arm_link6', False)
        if self.looker.suche is not None and self._ziel is not None:
            # Nach dem Abstellen erst dorthin, wo er vor der Fläche begann, durch alles, was er frei gesehen hat. MoveIt sucht
            # zwischen anderen Dingen lange nach einem Weg oder findet keinen.
            geht, text = self.looker.heim(steht=self._ziel)
            self.log.info(f'vor die Fläche: {text}')
        for _ in range(VERSUCHE):
            self.planer.check_abbruch()
            geht, text = self.looker.zurueck(griffablauf.RUHE, extra=steht)
            if geht:
                self.wo, self._ziel, self.looker.suche = IN_RUHE, None, None
                self.planer.remove(['ziel'])
                return
            self.log.warning(f'zurück in die Ruhe: {text}')
        raise Ende(ausgang.KEIN_WEG)

    def haltung(self, ziel):
        if ziel.haltung not in ('', ziel.FAHREN):
            raise Ende(ausgang.UNGUELTIG)
        self.bereit()
        self.schritt('haltung', 'Der Arm macht sich bereit zum Fahren.')
        if self.gehalten is None:
            if self.greifer.haelt:                              # nach einem Neustart: Was er hält, weiß er nicht mehr
                raise Ende(ausgang.HAND_VOLL, 'Der Greifer hält etwas, aber der Arm weiß nicht, was. Bitte nachsehen.')
            self.in_ruhe()
        elif self.lage()[0] != UEBERALL:
            self._in_fahrhaltung()
        return Ende(ausgang.EINGENOMMEN)

    def _in_fahrhaltung(self):
        """Mit dem Gegenstand, nachdem der Roboter gerade zurückgefahren ist. Zum Abstellen steht er weit genug weg, dann geht es auch dort."""
        g = self.gehalten
        scene = self.messen(platz=False).in_szene(self.ausgangsszene)
        self._umgebung_bekannt(scene)
        self._abheben()
        if self._steht_noch(scene) and self._gleich_hier():
            return
        if scene.table_front_x < NAH:                           # noch am Tisch: höchstens so, dass er wegfahren darf
            if self.wo != AM_TISCH:
                self._an_den_tisch()
            raise Ende(ausgang.ZU_NAH)
        geht, text = self.looker.tragen(scene, g.traegt, g.luft, g.ding)
        if not geht:
            self.log.warning(f'in die Fahrhaltung: {text}')
            raise Ende(ausgang.KEIN_WEG)
        self._da()

    def _umgebung_bekannt(self, scene):
        """Endet, wenn der Arm nach einem Neustart mit dem Gegenstand noch irgendwo über der Fläche steht: Was dort noch ist, weiß er nicht mehr."""
        if not self.kennt_umgebung and self.wo == HAELT and scene.table_front_x < NAH:
            raise Ende(ausgang.STOERUNG, 'Nach einem Neustart weiß der Arm nicht mehr, was um ihn herum steht. Bitte nachsehen.')

    def _abheben(self):
        """Steht der Gegenstand nach einem Abbruch noch fast auf der Fläche, geht es zuerst gerade nach oben: Von dort kam er."""
        g, eng = self.gehalten, self.looker.eng_hier(self.gehalten.traegt, AUFGESETZT)
        if eng is None or eng[:2] != ('ziel_gehalten', 'tisch'):
            return
        start = self.planer.start(self.looker.joints)
        hand = self.world.arm.links(start)[-1].reshape(4, 4) @ self.world.arm.grasp
        self.planer.allow('ziel', 'tisch', True)
        hoch = self.planer.pose(hand[:3, 3] + [0.0, 0.0, HOCH], griff.quat_from_matrix(hand[:3, :3]), start=start, linear=True)
        self.fahre(hoch, 'abheben', skip={('ziel_gehalten', 'tisch')}, attached=g.traegt)
        self.planer.allow('ziel', 'tisch', False)
        self.looker.spin(0.5)

    def _da(self):
        """In der Fahrhaltung angekommen."""
        self.looker.spin(1.0)
        self._nachstellen(aufrecht.fahrhaltung(self.gehalten.ding.neigung), self.looker.stand().winkel)
        self.wo, self._halten, self.looker.suche = IN_FAHRHALTUNG, None, None

    def _steht_noch(self, scene):
        """Steht der Roboter noch dort, wo der Arm sich umgesehen hat? Dann gilt die Karte noch."""
        alt = self.world.scene
        if not any(b.name == karte.Karte.name for b in alt.obstacles):
            return False
        tisch, jetzt = (next(b for b in s.obstacles if b.name == 'tisch') for s in (alt, scene))
        return (abs(alt.table_front_x - scene.table_front_x) < NOCH_DA[0] and abs(alt.table_top_z - scene.table_top_z) < NOCH_DA[0]
                and abs(tisch.yaw - jetzt.yaw) < NOCH_DA[1])

    def _gleich_hier(self):
        """Vor der Fläche direkt in die Fahrhaltung, durch alles, was der Arm frei gesehen hat. True, wenn dort Platz ist."""
        g, dort = self.gehalten, aufrecht.fahrhaltung(self.gehalten.ding.neigung)
        geht, text = np.abs(np.subtract(self.looker.joints, dort)).max() < STEHT_DA, 'er steht schon so'
        if not geht and self.looker.suche is not None:          # beim Abstellen begann er dort
            geht, text = self.looker.heim(g.traegt, g.luft)
            geht = geht and np.abs(np.subtract(self.planer.start(self.looker.joints), dort)).max() < STEHT_DA
        if not geht:
            geht, text = self.looker.aufrecht(dort, g.ding, g.traegt, g.luft, seen_only=True)
        if geht:
            self._da()
        else:
            self.log.info(f'nicht gleich hier in die Fahrhaltung: {text}')
        return geht

    def _an_den_tisch(self):
        """Den Gegenstand so halten, dass der Roboter gerade wegfahren kann: „Tragen am Tisch“ oder still über der Fläche."""
        g = self.gehalten
        geht, text = self.looker.tragen_am_tisch(g.traegt, g.luft, g.ding)
        dort = aufrecht.mit_hand(self.world.arm, griffablauf.TRAGEN_AM_TISCH[:4], g.ding.neigung, griffablauf.TRAGEN_AM_TISCH[4])[0]
        if not geht:
            self.log.info(f'nicht nach „Tragen am Tisch“: {text}')
            if self._halten is None:                            # er hat ihn hier nicht gegriffen
                raise Ende(ausgang.KEIN_WEG)
            dort = self._halten.end
            start = self.planer.start(self.looker.joints)
            if np.abs(np.subtract(start, self._halten.positions[0])).max() < 0.01:
                self.fahre(self._halten, 'still über der Fläche halten', attached=g.traegt)
            else:                                               # nach einem Abbruch steht er irgendwo dazwischen
                geht, text = self.looker.aufrecht(dort, g.ding, g.traegt, g.luft)
                if not geht:
                    self.log.warning(f'still über der Fläche halten: {text}')
                    raise Ende(ausgang.KEIN_WEG)
        self.looker.spin(1.0)
        self._nachstellen(dort, self.looker.stand().winkel)     # genau dort, wo Platz ist, auch mit Last
        self.looker.spin(0.5)
        self.wo = AM_TISCH
        self.looker.frei_hier(attached=g.traegt)
        self.beobachter('am_tisch', am_tisch=geht, dort=dort)

    # ---- holen -------------------------------------------------------------------------------------------------------

    def holen(self, ziel):
        if ziel.form not in FORMEN or not ziel.ort.header.frame_id:
            raise Ende(ausgang.UNGUELTIG)
        self.bereit()
        if self.gehalten is not None or self.greifer.haelt:
            raise Ende(ausgang.HAND_VOLL)
        ende = self._jetzt() + 5.0
        while self.waechter.get('akku') == akku.UNBEKANNT and self._jetzt() < ende:     # ein Aussetzer soll keinen Auftrag kosten
            self._warten(0.05)
        if self.waechter.get('akku') in (akku.NIEDRIG, akku.LEER):
            raise Ende(ausgang.AKKU_LEER)                       # Abstellen und Ablegen gehen noch, Neues fängt er nicht mehr an
        if self.waechter.get('akku') == akku.UNBEKANNT:
            raise Ende(ausgang.STOERUNG, f'Der Arm hat eine Störung: {self.waechter.get("akku_text")}')
        self.in_ruhe()                                          # erst hängen: Sonst verdeckt der Arm, was neben ihm steht
        ort = self.im_roboter(ziel.ort)
        self.schritt('messen', 'Der Roboter misst die Fläche.')
        kante = self.messen()
        self._richtige_flaeche(ort, kante)
        scene = kante.in_szene(self.ausgangsszene)
        self.looker.use(scene)
        self.looker.suche = None
        self.kennt_umgebung = True
        fund = self._umsehen(np.array(flaeche.zum_arm(scene, ort)[:2]), ziel)
        self._zugreifen(fund, ziel)
        last = self._anheben(fund, ziel)
        self.schritt('tragen', 'Der Arm nimmt den Gegenstand mit.')
        self._an_den_tisch()
        return Ende(griffmeldung.GEGRIFFEN, last=last)

    def _umsehen(self, ort, ziel):
        self.schritt('umsehen', 'Der Arm sieht sich um.')
        # Beim ersten Mal sagt er es gleich, dann fährt der Roboter von weiter weg heran. Hilft das nicht, versucht er, was geht.
        self.wo, geduldig, self.zu_kurz = UNTERWEGS, self.zu_kurz, False
        try:
            fund = self.looker.umsehen(ort, ziel.form, HEBEN, ziel.ungenau if ziel.ungenau > 0.0 else None, NEIGUNG, geduldig)
        except flaeche.Unbrauchbar as grund:
            raise Ende(ausgang.KEINE_FLAECHE, str(grund)) from grund
        self.beobachter('umgesehen', fund=fund)
        if not fund.plan:
            self.log.info(f'kein Griff: {fund.grund}')
            self.zu_kurz = fund.meldung == griffmeldung.ZU_KURZ
            raise Ende(fund.meldung, ort=fund.ort(self.world.scene))
        self._ziel, self._griff, self._halten = fund.ziel, fund.plan.grasp, dict(fund.plan.steps).get('Halten')
        return fund

    def _zugreifen(self, fund, ziel):
        """Bis die Finger den Gegenstand halten. self.gehalten sagt danach, was."""
        looker, planer, steht, g, schritte = self.looker, self.planer, fund.ziel, fund.plan.grasp, dict(fund.plan.steps)
        self.schritt('hinfahren', 'Der Arm fährt zum Gegenstand.')
        self.fahre(schritte['Vorgriff'], 'zum Vorgriff', extra=[steht])
        looker.spin(1.0)
        self._nachstellen(schritte['Vorgriff'].end)
        looker.spin(0.5)
        self.schritt('greifen', 'Der Arm greift zu.')
        if not looker.arbeitet():                               # die Platine weiß es, bevor er dem Gegenstand nahe kommt
            raise Ende(ausgang.STOERUNG, 'Der Wächter des Arms antwortet nicht.')
        breite = g.width or fund.messung.width
        if not self.greifer.oeffnen(breite + SPIEL):
            raise Ende(ausgang.STOERUNG, 'Der Greifer öffnet sich nicht. Bitte nachsehen.')
        self.beobachter('geoeffnet')
        planer.allow('ziel', 'arm_link6', True)
        self.wo = AM_DING
        # Die geraden Stücke fährt er genau so, wie sie vor dem Griff geplant und geprüft wurden. Neu geplant säße der Gegenstand
        # um Bruchteile eines mm anders im Greifer, und zwischen anderen Dingen lehnte MoveIt den Weg nach oben manchmal ab.
        self.fahre(schritte['Anfahrt'], 'gerade heran', extra=[steht], skip={('arm_link6', 'ziel')})
        looker.spin(1.0)
        self.leer = looker.stand()                              # für das Wiegen, noch ohne Gegenstand
        self.beobachter('im_griff', griff=g)
        planer.check_abbruch()
        wie, offen, kraft = self.greifer.greifen(breite, KRAFT)
        self.beobachter('geschlossen', wie=wie, offen=offen, kraft=kraft)
        if wie == greifer.GEGRIFFEN and not self._passt(offen, breite, g):
            self.log.warning(f'gegriffen bei {offen * 1000:.0f} mm, gemessen waren {breite * 1000:.0f} mm')
            self.greifer.oeffnen(max(breite, offen) + SPIEL)
            wie = greifer.LEER
        if wie == greifer.LEER:
            raise Ende(griffmeldung.LEER)
        if wie != greifer.GEGRIFFEN:
            raise Ende(ausgang.STOERUNG, 'Der Greifer klemmt oder antwortet nicht. Bitte nachsehen.')
        # So hoch über seinem Boden sitzt der Greifpunkt. Die Handkamera hat die Fläche genauer gemessen als der Roboter.
        unten, neigung = g.position[2] - (fund.messung.table_z or self.world.scene.table_top_z), math.radians(g.pitch_deg)
        self.gehalten = Gehalten.aus(steht, ziel.gegenstand, ziel.form, unten, neigung, offen, schritte['Anfahrt'].end)
        self.wo = HAELT
        planer.attach('ziel')

    @staticmethod
    def _passt(offen, breite, g):
        """Eine Schachtel dreht sich beim Schließen gerade oder bleibt schräg, dann ist sie breiter oder schmaler als gemessen."""
        schmal = min(breite, g.side) if g.side else breite
        return schmal - ANDERS <= offen <= breite + ANDERS

    def _anheben(self, fund, ziel):
        """Ein Stück hoch und wiegen. Zu schwer: denselben Weg zurück, dann endet der Auftrag. Gibt das Gewicht zurück."""
        looker, g, lift = self.looker, self.gehalten, dict(fund.plan.steps)['Anheben']
        self.schritt('wiegen', 'Der Arm hebt den Gegenstand ein Stück an und wiegt ihn.')
        self.beobachter('vor_dem_anheben', dauer=lift.duration)
        geht, text = looker.run(lift, skip={('ziel_gehalten', 'tisch')}, attached=g.traegt)     # er steht ja noch darauf
        looker.spin(1.0)
        try:
            voll = looker.stand()
            last = self.waage.wiegen(self.leer, voll)
        except gewicht.NichtGewogen as grund:
            self.log.warning(f'nicht gewogen: {grund}')
            self._zurueckstellen(lift)
            raise Ende(ausgang.STOERUNG, 'Der Arm konnte den Gegenstand nicht wiegen und hat ihn wieder abgestellt.') from grund
        self.beobachter('gewogen', last=last, geht=geht)
        if last.zu_schwer:                                      # auch wenn die Fahrt nach oben deshalb abbrach
            self._zurueckstellen(lift)
            raise Ende(griffmeldung.ZU_SCHWER, last=last)
        if not geht:
            self.log.warning(f'anheben: {text}')
            raise Ende(griffmeldung.ABGEBROCHEN)
        # Mit der Last hängt der Arm weiter durch. Nachstellen, und beim Tragen so viel mehr Abstand halten.
        durchhang = self.waage.durchhang(self.planer.reference() or lift.end, voll.winkel)
        self._nachstellen(lift.end, voll.winkel)
        looker.spin(0.5)
        if not self.greifer.haelt:
            raise Ende(griffmeldung.VERLOREN)
        self.gehalten = replace(g, kg=last.kg, luft=max(ABSTAND, durchhang + 0.005))
        self.beobachter('angehoben')
        return last

    def _zurueckstellen(self, lift):
        """Den Gegenstand dorthin zurückstellen, wo er stand, und loslassen. Danach stehen die Finger noch um ihn."""
        g, griff_ = self.gehalten, self._griff
        if not self.planer.drive_back(lift):
            start = self.planer.start(self.looker.joints)
            self.fahre(self.planer.pose(griff_.position, griff_.quaternion, start=start, linear=True), 'zurückstellen',
                       skip={('ziel_gehalten', 'tisch')}, attached=g.traegt)
        self._loslassen()

    def _loslassen(self):
        """Der Gegenstand steht: Finger auf. Danach hält der Arm nichts mehr, die Finger stehen noch um ihn herum."""
        if self._uebernommen():                                 # dann steht er nicht mehr dort, und der Gegenstand fiele
            raise Ende(griffmeldung.ABGEBROCHEN)
        self.planer.detach('ziel')
        if not self.greifer.oeffnen(self.gehalten.breite + SPIEL):
            raise Ende(ausgang.STOERUNG, 'Der Greifer öffnet sich nicht. Bitte nachsehen.')
        self.gehalten, self.wo = None, AM_DING
        self.gedaechtnis.vergessen()
        self.looker.spin(0.5)
        self.beobachter('losgelassen')

    # ---- abstellen ---------------------------------------------------------------------------------------------------

    def abstellen(self, ziel):
        self.bereit()
        g = self.gehalten
        if g is None:
            raise Ende(ausgang.HAND_VOLL if self.greifer.haelt else ausgang.HAND_LEER)
        ort = self.im_roboter(ziel.ort) if ziel.ort.header.frame_id else None
        self.schritt('messen', 'Der Roboter misst die Fläche.')
        kante = self.messen()
        if ort is not None:
            self._richtige_flaeche(ort, kante)
        scene = kante.in_szene(self.ausgangsszene)
        self._umgebung_bekannt(scene)
        if not self._steht_noch(scene):
            self.looker.use(scene)
        self.kennt_umgebung = True
        self._abheben()
        eng = self.looker.eng_hier(g.traegt)
        if eng is not None:
            self.log.info(f'zu nah: {eng[0]} ist {eng[2] * 1000:.0f} mm von {eng[1]} weg')
            raise Ende(ausgang.ZU_NAH, 'Der Roboter steht zum Abstellen zu nah an der Fläche. Er fährt ein Stück zurück.')
        self.schritt('umsehen', 'Der Arm sucht einen freien Platz.')
        self.wo = HAELT
        wunsch = None if ort is None else flaeche.zum_arm(scene, ort)[:2]
        umkreis = ziel.umkreis if ziel.umkreis > 0.0 else UMKREIS
        try:
            platz = self.looker.platz_suchen(g.ding, g.traegt, wunsch, umkreis, g.luft, self._absetzen_planen)
        except flaeche.Unbrauchbar as grund:
            self._zurueck_in_fahrhaltung()
            raise Ende(ausgang.KEINE_FLAECHE, str(grund)) from grund
        except Steckengeblieben as grund:
            self.log.warning(f'beim Umsehen: {grund}')
            raise Ende(griffmeldung.ABGEBROCHEN) from grund
        self.beobachter('platz', platz=platz)
        if platz.stelle is None:
            self.log.info(f'kein Platz: {platz.grund}')
            self._zurueck_in_fahrhaltung()
            if platz.erreichbar or ort is None:
                raise Ende(ausgang.KEIN_PLATZ, ort=ort)
            raise Ende(griffmeldung.NICHT_ERREICHBAR, 'Die Stelle zum Abstellen ist für den Arm von hier nicht erreichbar. '
                                                      f'{f"„{g.name}“" if g.name else "Der Gegenstand"} ist noch im Greifer.', ort)
        self.schritt('hinfahren', 'Der Arm fährt über den Platz.')
        self.fahre(platz.bahn, 'über den Platz', attached=g.traegt)
        return self._absetzen(platz)

    def _zurueck_in_fahrhaltung(self):
        """Er behält, was er hat. Wo der Roboter zum Abstellen steht, ist dafür Platz."""
        if not self._gleich_hier():
            self.log.warning('der Arm bleibt mit dem Gegenstand, wo er ist')

    def _richtige_flaeche(self, ort, kante):
        """Endet, wenn die gemessene Fläche nicht die gemeinte ist."""
        if ort[2] > 0.0 and abs(ort[2] - kante.hoehe) > HOEHE_ANDERS:
            raise Ende(ausgang.KEINE_FLAECHE, f'Die Fläche vor dem Roboter ist {kante.hoehe:.2f} m hoch, gemeldet waren '
                                              f'{ort[2]:.2f} m.'.replace('.', ',', 2))

    def _absetzen_planen(self, platz):
        """Hinunter und die leere Hand zurück, geplant, bevor sich etwas über die Fläche bewegt. False: Es geht dort nicht.

        Die Höhe der Platte kommt von der Handkamera. Der Roboter misst sie auf wenige mm.
        """
        g, stelle, oben = self.gehalten, platz.stelle, self.world.scene.table_top_z
        hoehe = platz.hoehe if platz.hoehe is not None else oben
        tiefer, d = np.array([0.0, 0.0, hoehe - oben]), g.ding
        griff_ = replace(stelle.griff, position=tuple(stelle.griff.position + tiefer), pre=tuple(stelle.griff.pre + tiefer))
        steht = szene.Cylinder('ziel', (*stelle.ort, hoehe + 0.001 + d.hoehe / 2), d.radius, d.hoehe - 0.002)
        teile, text = griffablauf.plan_put_down(self.planer, 'ziel', griff_, stelle.darueber, steht, g.koerper, g.im_griff)
        if teile is None:
            self.log.info(f'absetzen: {text}')
            return False
        # Genau so prüft er gleich beim Fahren. Ginge es dort nicht, bliebe er mit dem Gegenstand über dem Platz stehen.
        pruefen = dict(skip={('ziel_gehalten', 'tisch')}, attached=g.traegt), dict(extra=[steht], skip={('arm_link6', 'ziel')})
        for bahn, wie in zip(teile, pruefen):
            text = self.looker.touches(bahn, **wie)
            if text:
                self.log.info(f'absetzen: {text}')
                return False
        self._danach = griff_, steht, *zip(teile, pruefen)
        return True

    def _absetzen(self, platz):
        looker, g, (griff_, steht, (hinunter, voll), (zurueck, leer)) = self.looker, self.gehalten, self._danach
        looker.spin(1.0)
        self._nachstellen(platz.stelle.darueber, looker.stand().winkel)     # genau darüber, auch mit Last
        looker.spin(0.5)
        self.schritt('absetzen', 'Der Arm stellt den Gegenstand ab.')
        if not looker.arbeitet():
            raise Ende(ausgang.STOERUNG, 'Der Wächter des Arms antwortet nicht.')
        self.fahre(hinunter, 'absetzen', **voll)
        looker.spin(1.0)
        self.beobachter('steht', ort=platz.stelle.ort)
        self._griff, self._ziel = griff_, steht
        self._loslassen()
        self.planer.allow('ziel', 'arm_link6', True)
        self.fahre(zurueck, 'die Hand zurückziehen', **leer)
        self.planer.allow('ziel', 'arm_link6', False)
        self.planer.allow('ziel', 'tisch', False)
        self.wo = UNTERWEGS
        ort = flaeche.zum_roboter(self.world.scene, (*platz.stelle.ort, platz.hoehe or self.world.scene.table_top_z))
        try:
            self.in_ruhe()
        except Ende as grund:                                   # abgestellt ist er trotzdem
            self.log.warning(f'nach dem Abstellen: {grund}')
        return Ende(ausgang.ABGESTELLT, text=ausgang.satz(ausgang.ABGESTELLT, g.name), ort=ort)
