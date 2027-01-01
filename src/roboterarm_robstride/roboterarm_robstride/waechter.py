"""Wächter zwischen Treiber und Bus: Der Arm fällt nur, wenn ihm der Strom fehlt (A4). Ohne ROS.

Oberste Regel (Entscheidung vom 24.12.2026): Kein Aussetzer an Bus, Adapter oder Programmen lässt den Arm fallen. Er hält
seine Stellung oder senkt sich langsam ab. Loslassen braucht einen Grund, halten nicht. Dafür sorgen zwei Dinge:

  Im Motor     Seine Überwachung (canTimeout) ist aus. Hört er nichts mehr, hält er von selbst seinen letzten Sollwert,
               egal ob Kabel, Adapter, Rechner oder ein Programm ausfällt, auch dieser Wächter. Das stellt nur der
               Wächter ein. Den Wert des Treibers, der eine Überwachung verlangt, gibt er nicht weiter (antwort).
  Hier         Der Treiber robstride_ros2 schaltet bei jedem Fehler alle Motoren ab. Hält ein Motor den Arm, lässt der
               Wächter keinen Befehl durch, der ihm die Kraft nähme: keinen Halt, keinen Sollwert ohne Lageregelung,
               keine neue Betriebsart. Stattdessen hält er selbst, bis eine Person entscheidet.

Dazu die Regel, dass nur eine anwesende Person freigibt. Der Treiber gibt einen Motor, der Run verlässt, von selbst wieder
frei ("Run-mode recovery"), und das lässt sich nicht abschalten. Freigabebefehle (Typ 3) gehen deshalb nur durch, solange
eine Person die Hardware freigibt (das Fenster).

Stufen:
  unklar     nach dem Start des Wächters: Vielleicht halten Motoren noch von vorher. Wie halten, bis er es weiß.
  aus        kein Motor hält, der Arm hängt oder liegt auf. Sollwerte gehen nur ohne Moment weiter.
  frei       in Run, aber ohne Moment, bis der Bahnregler läuft. Nach einem Fehler behält der Treiber den alten
             Sollwinkel und schickte ihn nach der nächsten Freigabe sofort wieder. Deshalb gehen Sollwerte so lange ohne
             Lageverstärkung und Vorsteuerung weiter, nur die Dämpfung bleibt.
  geregelt   die Sollwerte des Treibers gehen durch.
  pause      es kommen keine Sollwerte mit Lageregelung mehr, weil der Treiber hängt oder der Bahnregler aus ist. Der
             Wächter hält den letzten. Kommen wieder welche, geht es ohne Person weiter: Kein Motor hat losgelassen.
  haelt      ein Fehler. Der Wächter hält, bis eine Person neu freigibt (weiter ab dieser Stellung) oder abschaltet.
  senkt      eine Person schaltet ab, ein Motor wird zu heiß, oder der Akku ist fast leer (akku.py): langsam nach unten, dann
             aus. Liegt der Arm vorher auf, bleibt er gebremst, bis er hängt (absenken.py).

Vor jeder Freigabe schreibt er jedem Motor Momentgrenze und Überwachung und liest beides zurück. Fehlt eine Bestätigung,
gibt er nicht frei. Außerdem prüft er, ob die Winkel der Motoren glaubwürdig sind (winkel_einwand).

Laufend beantwortet er noch eine Frage, für die Stromplatine: Darf der Arm Strom behalten, wenn der ganze Rechner ausfällt
(nicht_frei, frei.py)?
"""
import math
import time
from dataclasses import dataclass

from . import protocol as p
from . import akku
from .absenken import Absenken
from .frei import FreierWeg

UNKLAR, AUS, FREI, GEREGELT, PAUSE, HAELT, SENKT = 'unklar', 'aus', 'frei', 'geregelt', 'pause', 'haelt', 'senkt'
OHNE_KRAFT = (AUS, FREI)    # In jeder anderen Stufe könnte ein Motor den Arm gerade halten
OBEN = (GEREGELT, PAUSE, HAELT)     # hier hält ihn jemand, und er geht nicht schon nach unten
PERSON, AKKU, HITZE, STROM, FEHLER = 'person', 'akku', 'hitze', 'strom', 'fehler'   # Ursachen, für andere Programme
STILLE = 0.5                # so lange dürfen Sollwerte ausbleiben, bevor der Wächter selbst hält, s. Eilig ist es nicht:
                            # Die Motoren halten auch ohne ihn
AKTUELL = 0.5               # so alt darf eine Rückmeldung sein, die noch etwas über den Motor sagt, s
ANHALTEN = 1.0              # so lange wiederholt er am Ende den Halt, bis jeder Motor ihn bestätigt, s
BUS_WEG = 3.0               # antwortet beim Absenken so lange niemand, hält der Wächter dort, s. Sonst senkte sich der Arm
                            # unerwartet weiter, wenn viel später jemand das Kabel wieder einsteckt
DRUECKT = 0.9               # ab diesem Teil seiner Momentgrenze drückt ein Motor gegen etwas. Trägt der Arm 0,85 kg, braucht J4
                            # am meisten, 77 % (gerechnet am Armmodell, 27.12.2026)
DURCHHANG = 0.06            # so weit springt der Sollwert höchstens, wenn der Bahnregler einen gehaltenen Arm übernimmt, rad:
                            # Er beginnt dort, wo der Arm hängt, nicht dort, wohin die Motoren zeigten (planer.SAG)

@dataclass(frozen=True)
class Sperre:
    zeit: float                 # monotone Uhr, s
    motor: int                  # CAN-Nummer des Motors, den der Treiber freigeben wollte


def momentgrenzen_rahmen(grenzen, host):
    """Schreib- und Lesebefehl für die Momentgrenze jedes Motors. grenzen: {Motor: Nm am Motor}."""
    out = []
    for motor, wert in sorted(grenzen.items()):
        out += [p.make_write_param(motor, host, p.PARAM_LIMIT_TORQUE, wert),
                p.make_read_param(motor, host, p.PARAM_LIMIT_TORQUE)]
    return out


def ueberwachung_rahmen(motoren, host, takte=0):
    """Schreib- und Lesebefehl für die Überwachung (canTimeout). 0 ist aus: Ohne Bus hält der Motor."""
    out = []
    for motor in sorted(motoren):
        out += [p.make_write_param(motor, host, p.PARAM_CAN_TIMEOUT, takte),
                p.make_read_param(motor, host, p.PARAM_CAN_TIMEOUT)]
    return out


def unbestaetigt(grenzen, gelesen, toleranz=1e-3):
    """Motoren, deren zurückgelesene Momentgrenze fehlt oder abweicht. gelesen: {Motor: Nm}."""
    return [m for m, wert in sorted(grenzen.items())
            if m not in gelesen or abs(gelesen[m] - wert) > toleranz]


def ohne_strom(joints, momentgrenzen):
    """Motoren, die seit der letzten Freigabe ohne Strom waren. momentgrenzen: {Motor: Nm}, gelesen, bevor der
    Wächter sie neu schreibt. Ohne Strom vergisst ein Motor sie, dann steht dort wieder der Wert ab Werk."""
    neu = unbestaetigt({j.can_id: j.limit_torque for j in joints}, momentgrenzen)
    return {j.can_id for j in joints if j.can_id in neu or j.limit_torque >= j.profile.torque}


def _grad(rad):
    return f'{math.degrees(rad):.1f}°'.replace('.', ',')


def winkel_einwand(joints, winkel, stromlos, davor=None, ruhe=math.radians(2.0)):
    """Warum die gemeldeten Gelenkwinkel keine Freigabe erlauben, als Text für die Person. None: glaubwürdig.

    winkel: {Motor: rad am Gelenk}, davor: dasselbe, kurz vorher gelesen. stromlos: siehe ohne_strom.

    Ohne Strom vergisst ein Motor seine Umdrehungen und kennt danach nur den Winkel innerhalb einer Umdrehung. Bei
    einem direkten Gelenk fällt eine Umdrehung zu viel auf, sie liegt hinter seinen Grenzen. J2 dreht mit Getriebe
    über mehr als eine Motorumdrehung: Eine zu viel sind 72° am Gelenk, mitten im erlaubten Bereich. Sein Winkel
    gilt deshalb nach einem Stromausfall erst, wenn der Arm frei hängt. Dann zieht die Schwerkraft J2 und J4 auf
    etwa 0°, und nur das lässt sich prüfen. Liegt der gestreckte Arm fast waagerecht auf, fällt das hier nicht auf.
    """
    haengen = any(j.ambiguous and j.can_id in stromlos for j in joints)

    def erlaubt(j, q):
        return j.lower - j.limit_margin <= q <= j.upper + j.limit_margin and \
            not (haengen and j.hang_tol is not None and abs(q) > j.hang_tol)

    gedreht, haengt_nicht, hinter_grenze = [], [], []
    for j in joints:
        q = winkel[j.can_id]
        if erlaubt(j, q):
            continue
        wahr = next((q - k * j.turn for k in (1, -1, 2, -2) if erlaubt(j, q - k * j.turn)), None)
        if wahr is not None:
            gedreht.append(f'{j.name} meldet {_grad(q)} und steht vermutlich bei {_grad(wahr)}')
        elif haengen and j.hang_tol is not None:
            haengt_nicht.append(f'{j.name} meldet {_grad(q)}')
        else:
            hinter_grenze.append(f'{j.name} meldet {_grad(q)}, erlaubt sind {_grad(j.lower - j.limit_margin)} bis '
                                 f'{_grad(j.upper + j.limit_margin)}')
    saetze = []
    if gedreht:
        saetze.append(f'{", ".join(gedreht)}: ganze Motorumdrehungen daneben. Den Arm frei hängen lassen, den '
                      'Motorstrom aus- und wieder einschalten, dann neu freigeben. Bleibt es dabei, zählt der Motor '
                      'noch wie ab Werk (zero_sta, docs/treiber.md).')
    if haengt_nicht:
        saetze.append(f'Die Motoren waren ohne Strom, und der Arm hängt nicht frei: {", ".join(haengt_nicht)}. '
                      'Den Arm frei hängen lassen, dann neu freigeben.')
    if hinter_grenze:
        saetze.append(f'{"; ".join(hinter_grenze)}. Von Hand in den erlaubten Bereich drehen, dann neu freigeben.')
    if not saetze and haengen and davor is not None and \
            any(abs(winkel[j.can_id] - davor[j.can_id]) > ruhe for j in joints if j.hang_tol is not None):
        saetze.append('Der Arm bewegt sich noch. Warten, bis er ruhig hängt, dann neu freigeben.')
    return ' '.join(saetze) or None


class Waechter:
    def __init__(self, cfg, clock=time.monotonic, fenster_max_s=15.0, stopp_pause_s=0.1, stufe=AUS, versorgung=None):
        """cfg: ArmConfig, alle Motoren am Bus. fenster_max_s: so lange bleibt ein Fenster höchstens offen, auch wenn das
        Schließen ausbleibt. stopp_pause_s: so oft hält der Wächter einen kraftlosen Arm höchstens an. versorgung: akku.Akku."""
        if not cfg.joints:
            raise ValueError('ohne Motoren gibt es nichts zu bewachen')
        self.cfg = cfg
        self.gelenke = {j.can_id: j for j in cfg.joints}
        self.clock = clock
        self.fenster_max_s = fenster_max_s
        self.stopp_pause_s = stopp_pause_s
        self.stufe, self.grund, self.ursache = stufe, None, None    # grund liest die Person, ursache das Programm
        self.uebergabe = False                  # im Halten: Eine Person hat neu freigegeben, der Bahnregler darf übernehmen
        self.soll = {}                          # {Motor: letzter Sollwert mit Lageregelung}, das hält der Wächter
        self.lage = {}                          # {Motor: (Zeit, Rückmeldung)}, nur solange er zuhört
        self.temperatur = {}                    # {Motor: °C}
        self.akku = versorgung or akku.Akku(0.0, 0.0, clock)
        self.schweigt = []                      # Motoren, die im geregelten Betrieb nicht mehr antworten
        self.gesehen = {}                       # {Motor: (Zeit, Rückmeldung)}, zehnmal in der Sekunde, auch im Betrieb
        self.weg = FreierWeg()                  # hier ist rund um den Arm Luft
        self._beginn = None                     # Der Bahnregler übernimmt gerade: (davor, Motoren mit neuem Sollwert)
        self.absenkung = None
        self._zuletzt = float('-inf')           # wann der letzte Sollwert durchging
        self._fenster_bis = None
        self._letzter_stopp = None
        self._anhalten_seit = None              # am Ende: den Halt wiederholen, bis alle ihn bestätigen
        self.nicht_bestaetigt = []              # Motoren, die das beim letzten Mal nicht taten
        self._regler_da = False                 # der Bahnregler läuft, sein erster Sollwert übernimmt
        self._treiber_takte = {}                # {Motor: Überwachung, die der Treiber einstellen wollte}
        self.durchgelassen = 0
        self.sperren = []
        self.aufgehalten = 0                    # Befehle des Treibers, die einem haltenden Motor die Kraft genommen hätten
        self.ohne_moment = 0                    # Sollwerte mit Lageverstärkung, die ohne Moment weitergingen
        self.momentgrenzen = None               # zuletzt bestätigt: {Motor: Nm}

    # ---- Freigabe durch eine Person ----------------------------------------------------------------------------------

    @property
    def fenster_offen(self):
        return self._fenster_bis is not None and self.clock() < self._fenster_bis

    @property
    def wartet_auf_regler(self):
        return self.stufe == FREI or self.stufe == HAELT and self.uebergabe

    def oeffnen(self):
        """Eine anwesende Person gibt die Hardware frei: Freigabebefehle dürfen durch. Hält der Wächter den Arm gerade,
        hält er ihn weiter, bis der Bahnregler läuft. Sonst bekommen die Sollwerte bis dahin kein Moment."""
        self._fenster_bis = self.clock() + self.fenster_max_s
        self._anhalten_seit, self._regler_da = None, False
        self.temperatur.clear()                 # die alten Werte sagen nichts mehr
        if self.stufe in OHNE_KRAFT:
            self.stufe, self.grund, self.ursache = FREI, None, None
            self.soll.clear()
            self.weg = FreierWeg()
        elif self.stufe == HAELT:
            self.uebergabe = True

    def schliessen(self, gelungen=True):
        self._fenster_bis = None
        if not gelungen:
            self.uebergabe = False
            if self.stufe == FREI:
                self.stufe = AUS

    def regler_laeuft(self):
        """Der Bahnregler ist eingeschaltet und gibt die gemessene Stellung vor: Ab dem nächsten gilt sein Sollwert."""
        self._regler_da = self.wartet_auf_regler

    # ---- vom Treiber zu den Motoren ----------------------------------------------------------------------------------

    def weiter(self, frame):
        """Was für einen Rahmen des Treibers auf den Bus geht: er selbst, nichts, ein Halt an alle oder ein Sollwert ohne
        Moment."""
        art = frame.type
        if art == p.TYPE_MOTION:
            return self._sollwert(frame)
        if art == p.TYPE_READ_PARAM or art == p.TYPE_GET_ID:
            return [frame] if self.antwort(frame) is None else []
        if art == p.TYPE_ENABLE:
            return self._freigabebefehl(frame)
        if art == p.TYPE_WRITE_PARAM and self._index(frame) == p.PARAM_CAN_TIMEOUT:
            self._treiber_takte[frame.destination] = p.param_unpack(p.PARAM_CAN_TIMEOUT, frame.data[4:8])
            return []
        if self.stufe in OHNE_KRAFT:
            if art == p.TYPE_STOP and self.stufe == FREI and not self.fenster_offen:
                self.stufe = AUS
            return [frame]
        self.aufgehalten += 1
        if art == p.TYPE_STOP:
            self.halten('Der Treiber hat aufgegeben und wollte alle Motoren abschalten.')
        return []

    def antwort(self, frame):
        """Fragt der Treiber nach der Überwachung, antwortet der Wächter ihm selbst, was er eingestellt haben wollte. Der
        Treiber startet sonst nicht, und im Motor bleibt sie aus. None: Diese Frage geht an den Motor."""
        if frame.type != p.TYPE_READ_PARAM or self._index(frame) != p.PARAM_CAN_TIMEOUT or \
                frame.destination not in self._treiber_takte:
            return None
        return p.make_param_reply(frame.destination, frame.area & 0xFF, p.PARAM_CAN_TIMEOUT,
                                  self._treiber_takte[frame.destination])

    @staticmethod
    def _index(frame):
        return int.from_bytes(frame.data[:2], 'little')

    def _freigabebefehl(self, frame):
        if self.fenster_offen:
            if self.stufe not in OHNE_KRAFT:
                return []                       # er ist in Run und hält. Ein neuer Freigabebefehl nähme ihm kurz die Kraft
            self.durchgelassen += 1
            return [frame]
        now = self.clock()
        self.sperren.append(Sperre(now, frame.destination))
        if self.stufe not in OHNE_KRAFT:
            j = self.gelenke.get(frame.destination)
            self.halten(f'{j.name if j else frame.destination} hat sich abgeschaltet. Die anderen halten.')
            return []
        if self._letzter_stopp is not None and now - self._letzter_stopp < self.stopp_pause_s:
            return []
        self._letzter_stopp = now
        return self._stopp(frame.area & 0xFF)   # der Treiber als Absender: die Motoren antworten ihm

    def _stopp(self, host=None, motoren=None):
        return [p.make_stop(m, self.cfg.host_id if host is None else host) for m in sorted(motoren or self.gelenke)]

    def _sollwert(self, frame):
        haelt_lage = p.holds_position(frame)
        if haelt_lage and (self.stufe == PAUSE or self._regler_da and self.wartet_auf_regler):
            self._beginn = (self.stufe, None if self.stufe == FREI or self.nicht_frei() else self._sollwinkel()), set()
            self.stufe, self.uebergabe, self._regler_da = GEREGELT, False, False
        if self.stufe in (GEREGELT, PAUSE):
            if not haelt_lage:
                self._pausieren('Der Bahnregler ist aus.')
                return []
            self.soll[frame.destination] = frame
            if self._beginn is not None:
                self._beginn[1].add(frame.destination)
            self._zuletzt = self.clock()
            self.stufe, self.grund, self.ursache = GEREGELT, None, None
            return [frame]
        if self.stufe not in OHNE_KRAFT:
            return []
        j = self.gelenke.get(frame.destination)
        if j is None:
            return []                           # ein Motor, den es an diesem Arm nicht gibt
        m = p.decode_motion(frame, j.profile)
        if not haelt_lage and abs(m.torque) < 0.01:
            return [frame]                      # zieht ohnehin nicht (die Null liegt zwischen zwei Stufen)
        self.ohne_moment += 1
        return [p.make_motion(frame.destination, j.profile, m.position, 0.0, 0.0, 0.0, m.kd)]

    # ---- selbst halten und absenken ----------------------------------------------------------------------------------

    def _pausieren(self, grund):
        if self.stufe == GEREGELT:
            self.stufe, self.grund, self.ursache = PAUSE, grund, FEHLER

    def halten(self, grund, ursache=FEHLER):
        """Ab jetzt hält der Wächter den Arm, bis eine Person entscheidet. Der erste Grund bleibt stehen."""
        if self.stufe in (GEREGELT, PAUSE):
            self.stufe, self.grund, self.ursache = HAELT, grund, ursache
        self.uebergabe = False

    def uebernehmen(self):
        """Nach einem Neustart des Wächters: Halten Motoren noch von vorher, hält er sie ab jetzt. Sonst ist der Arm aus.
        Ihre letzten Sollwerte kennt er nicht, sie ergeben sich aus Winkel und Moment."""
        for m, (_, fb) in self.lage.items():
            if fb.mode == p.MODE_RUN:
                j = self.gelenke[m]
                moment = min(max(fb.torque, -j.limit_torque), j.limit_torque)
                self.soll[m] = p.make_motion(m, j.profile, fb.position + moment / j.kp, 0.0, 0.0, j.kp, j.kd)
        if self.soll:
            self.stufe, self.grund, self.ursache = HAELT, 'Der Wächter wurde neu gestartet, der Arm hält noch von vorher.', FEHLER
        else:
            self._aus(None)

    @property
    def liegt_auf(self):
        """Beim Absenken kam der Arm auf einer Unterlage zur Ruhe. Die Motoren sind an und bremsen nur."""
        return self.stufe == SENKT and self.absenkung.liegt_auf

    def aufnehmen(self):
        """Eine Person gibt einen aufliegenden Arm neu frei: ab jetzt dort halten, wo er liegt."""
        if self.liegt_auf:
            self.soll = {m: p.make_motion(m, self.gelenke[m].profile, fb.position, 0.0, 0.0, self.gelenke[m].kp,
                                          self.gelenke[m].kd)
                         for m, (_, fb) in self._frisch().items() if fb.mode == p.MODE_RUN}
            self.stufe, self.grund, self.ursache = HAELT, 'Eine Person nimmt den aufliegenden Arm wieder auf.', PERSON

    def senken(self, grund, ursache):
        """Den Arm langsam nach unten führen, danach die Motoren aus. False: Es hält gar keiner."""
        if self.stufe == SENKT:
            return True
        if self.stufe in OHNE_KRAFT or not self.soll:
            return False
        self.weg.setzen([])                     # wohin er sinkt, hat niemand geprüft
        self.absenkung = Absenken(self.cfg.joints, self.soll, self._frisch(), self.cfg.lowering_speed)
        self.stufe, self.grund, self.ursache, self.uebergabe = SENKT, grund, ursache, False
        return True

    def takt(self):
        """100-mal in der Sekunde: was der Wächter selbst an die Motoren schickt."""
        now = self.clock()
        if self.stufe == GEREGELT and now - self._zuletzt > STILLE:
            self._pausieren('Vom Treiber kommen keine Sollwerte.')
        if self.stufe in (PAUSE, HAELT):
            return [p.standing(self.soll[m]) for m in sorted(self.soll)]
        if self.stufe == SENKT:
            rahmen = self.absenkung.schritt(now, self.lage)
            if self.absenkung.wartet > BUS_WEG and self.absenkung.fuehrt:
                self.stufe, self.ursache = HAELT, FEHLER
                self.grund = 'Beim Absenken fiel der Bus aus. Der Arm hält dort, wo er war.'
                self.soll = {r.destination: r for r in rahmen}
                return []
            if not self.absenkung.fertig:
                return rahmen
            self._aus(f'Abgesenkt. {self.grund}')
            self.anhalten()
        if self._anhalten_seit is not None:
            self.nicht_bestaetigt = [m for m in sorted(self.gelenke) if m not in self.lage or
                                     self.lage[m][0] < self._anhalten_seit or self.lage[m][1].mode == p.MODE_RUN]
            if self.nicht_bestaetigt and now - self._anhalten_seit < ANHALTEN:
                return self._stopp(motoren=self.nicht_bestaetigt)
            self._anhalten_seit = None
        return []

    def anhalten(self):
        """Ein kraftloser Arm: jeden Motor in Reset schicken, bis er es bestätigt. Von selbst ginge keiner mehr aus."""
        if self.stufe in OHNE_KRAFT:
            self.stufe, self._anhalten_seit = AUS, self.clock()

    @property
    def haelt_an(self):
        return self._anhalten_seit is not None

    def _aus(self, grund, ursache=None):
        """Ohne ursache gilt die weiter, aus der er abgesenkt hat."""
        self.stufe, self.grund, self.uebergabe, self._fenster_bis = AUS, grund, False, None
        self.ursache = ursache or self.ursache
        self.soll.clear()
        self.nicht_bestaetigt = []

    # ---- von den Motoren ---------------------------------------------------------------------------------------------

    @property
    def hoert_zu(self):
        """Braucht der Wächter gerade die Rückmeldungen der Motoren? Im Betrieb nicht, sie kosten nur Rechenzeit."""
        return self.stufe in (PAUSE, HAELT, SENKT) or self._anhalten_seit is not None

    def rueckmeldung(self, frame):
        j = self.gelenke.get(frame.area & 0xFF)
        fb = p.decode_feedback(frame, j.profile) if j else None
        if fb:
            self.lage[j.can_id] = (self.clock(), fb)
            self.temperatur[j.can_id] = fb.temperature

    def _frisch(self):
        now = self.clock()
        return {m: (t, fb) for m, (t, fb) in self.lage.items() if now - t <= AKTUELL}

    # ---- für die Stromplatine ----------------------------------------------------------------------------------------

    def nicht_frei(self):
        """Warum die Motoren ohne Strom sein müssten, sobald der Rechner ausfällt, als Text. None: Der Arm ist frei, sie dürfen
        weiter halten (contracts/frei.md)."""
        if self.stufe == FREI:
            return None                         # in Run, aber ohne Moment: Er kann nicht drücken
        if self.stufe == AUS:
            return 'nicht jeder Motor hat bestätigt, dass er aus ist' if self.haelt_an or self.nicht_bestaetigt else None
        if self.stufe == UNKLAR:
            return 'der Wächter weiß noch nicht, ob die Motoren halten'
        if self.stufe == SENKT:
            return 'der Arm senkt sich ab, und niemand hat geprüft, was darunter ist'
        zuletzt = {m: fb for m, (t, fb) in {**self.gesehen, **self._frisch()}.items() if self.clock() - t <= AKTUELL}
        lose = [self.gelenke[m].name for m, fb in sorted(zuletzt.items()) if fb.mode != p.MODE_RUN]
        if lose:
            return f'{", ".join(lose)} hält nicht'
        drueckt = [self.gelenke[m].name for m, fb in sorted(zuletzt.items())
                   if abs(fb.torque) >= DRUECKT * self.gelenke[m].limit_torque]
        if drueckt:
            return f'{", ".join(drueckt)} drückt mit aller erlaubten Kraft'
        if len(self.soll) < len(self.gelenke) or self._beginn is not None and len(self._beginn[1]) < len(self.gelenke):
            return 'der Bahnregler übernimmt gerade'
        q = self._sollwinkel()
        if self._beginn is not None:
            self._anfang(q, *self._beginn[0])
        return None if self.weg.frei(q) else 'er arbeitet, oder niemand hat gesagt, dass um ihn herum Luft ist'

    def _anfang(self, q, stufe, davor):
        """Der Bahnregler hat übernommen und hält jetzt q. Hing der Arm eben noch lose, ist dort Luft, bis ein Programm etwas
        anderes sagt. War ein gehaltener Arm frei, bleibt er es."""
        self._beginn = None
        if stufe == FREI:
            if not self.weg.gesagt and all(abs(v) <= j.hang_tol for v, j in zip(q, self.cfg.joints) if j.hang_tol is not None):
                self.weg.setzen([q])
        elif davor is not None and self.weg.punkte and max(abs(a - b) for a, b in zip(q, davor)) <= DURCHHANG:
            if not self.weg.frei(q):
                self.weg.setzen([q])

    def _sollwinkel(self):
        """Wohin die Motoren gerade zeigen, rad je Gelenk."""
        return [j.joint_position(p.decode_motion(self.soll[j.can_id], j.profile).position) for j in self.cfg.joints]

    def pruefen(self):
        """Etwa zehnmal in der Sekunde: Hält überhaupt noch jemand, wird ein Motor zu heiß oder der Akku leer?"""
        frisch = self._frisch()
        if self.stufe in (PAUSE, HAELT) and len(frisch) == len(self.gelenke) and \
                all(fb.mode != p.MODE_RUN for _, fb in frisch.values()):
            self._aus('Alle Motoren sind aus, vermutlich war der Strom weg. Der Arm ist gefallen.', STROM)
        if self.temperatur and self.stufe in OBEN:
            m = max(self.temperatur, key=self.temperatur.get)
            if self.temperatur[m] >= self.cfg.hot:
                self.senken(f'{self.gelenke[m].name} ist {self.temperatur[m]:.0f} °C heiß.', HITZE)
        _, voll, satz = self.akku.lage()
        if self.stufe in OBEN and voll == akku.LEER:
            self.senken(satz, AKKU)

    def akku_lage(self):
        """(V, Stufe, Satz für die Person) des Akkus. Ist der Arm aus, darf auch der Strom der Motoren aus sein: Dann fehlt nichts."""
        volt, voll, satz = self.akku.lage()
        return (volt, None, None) if voll == akku.UNBEKANNT and self.stufe not in OBEN else (volt, voll, satz)

    def zustand(self):
        letzte = self.sperren[-1] if self.sperren else None
        grenzen = None
        if self.momentgrenzen:
            grenzen = {str(m): round(v, 3) for m, v in sorted(self.momentgrenzen.items())}
        frisch = self._frisch() if self.hoert_zu else {}
        warm = {self.gelenke[m].name: round(t, 1) for m, t in sorted(self.temperatur.items()) if t >= self.cfg.warm}
        volt, voll, satz = self.akku_lage()
        return {'zustand': self.stufe, 'grund': self.grund, 'ursache': self.ursache, 'aufgehalten': self.aufgehalten,
                'ohne_kraft': [self.gelenke[m].name for m, (_, fb) in sorted(frisch.items()) if fb.mode != p.MODE_RUN],
                'stumm': [j.name for m, j in sorted(self.gelenke.items())
                          if (m not in frisch if self.hoert_zu else m in self.schweigt)],
                'zu_warm': warm or None, 'liegt_auf': self.liegt_auf,
                'akku': voll, 'akku_text': satz, 'spannung_v': None if volt is None else round(volt, 2),
                'fenster_offen': self.fenster_offen, 'durchgelassen': self.durchgelassen,
                'gesperrt': len(self.sperren), 'letzte_sperre_motor': letzte.motor if letzte else None,
                'ohne_moment_bis_regler': self.stufe == FREI, 'ohne_moment': self.ohne_moment,
                'momentgrenzen': grenzen}
