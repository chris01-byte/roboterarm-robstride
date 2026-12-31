"""Was der Knoten `greifer` tut, ohne ROS: verbinden, freigeben, fahren, greifen, überwachen und Aussetzer überstehen.

Reißt die Verbindung ab, etwa am USB-Kabel, hält die Spindel, was der Greifer hat. Nach 0,5 s ohne Nachricht steht der
Servo still (Bus-Watchdog), sein Moment bleibt an. Die Steuerung sucht ihn weiter. Ist er wieder da, gilt:

  höchstens weiter_s weg    Es geht von selbst weiter. Dafür schaltet niemand ein Moment ein, es war nie aus.
  länger weg                Moment aus. Eine Person gibt neu frei, die Referenz gilt noch.
  Servo war ohne Strom      Eine Person gibt neu frei. Steht er noch, wo er stand, gilt die Referenz weiter
                            (gedaechtnis.py), sonst kommt danach die Referenzfahrt.
  mitten in einer Fahrt     Die Fahrt ist abgebrochen, er bleibt stehen und nimmt den nächsten Befehl an. Darf es derselbe
                            sein, sagt es wiederholen in greifer/status.

Dasselbe gilt, wenn nicht das Kabel, sondern der Rechner so lange hing.
"""
import threading
import time
from contextlib import contextmanager

from homemy_gripper.backend import DynamixelError, describe_hardware_error
from homemy_gripper.gripper import GripperError, GripState

from .anbindung import LEITUNG, ArmGreifer
from .gedaechtnis import Gedaechtnis

NEU_SUCHEN = 0.5            # Abstand zwischen zwei Versuchen, den Servo zu erreichen, s
MERKSCHRITT = 10            # erst ab so vielen Pulsen Unterschied neu aufschreiben, das schont den Speicher
FEHLER = (DynamixelError, GripperError, OSError, ValueError)
PERSON = 'Eine Person gibt ihn neu frei.'


def _kurz(grund):
    """Was das System zum Fehler sagt, ohne dessen Nummer."""
    return grund.args[-1] if grund.args else type(grund).__name__


class Steuerung:
    """Threadsicher: Dienste und Aktion rufen freigeben, referenz und befehl, ein Zeitgeber fünfmal je Sekunde takt."""

    def __init__(self, oeffnen, einstellungen, schaetzer=None, kraft_max_n=28.0, weiter_s=5.0, melden=None, datei=None):
        """oeffnen: liefert einen verbundenen ArmServo oder wirft. melden(text, gut): für die Person. datei: wo die
        Stellung einen Neustart übersteht, None: nur im Speicher."""
        self.oeffnen, self.einstellungen, self.schaetzer = oeffnen, einstellungen, schaetzer
        self.kraft_max_n, self.weiter_s = kraft_max_n, weiter_s
        self.melden = melden or (lambda text, gut: None)
        self.gedaechtnis = Gedaechtnis(datei, self.melden)
        self.bus = threading.RLock()
        self.servo = None                   # None: keine Verbindung
        self.greifer = None                 # None: noch nie verbunden, seit dieses Programm läuft
        self.freigegeben = False
        self.stand = None                   # letzter GripStatus
        self.fehler = ''
        self.fehler_davor = ''              # was vor dem Aussetzer schon offen war
        self.aussetzer = 0                  # wie oft die Verbindung abriss
        self.weg_seit = None                # letzte Antwort vor dem Aussetzer
        self.unterbrochen = False           # der Aussetzer kam mitten in einer Fahrt
        self.wiederholen = False            # die letzte Fahrt fiel nur wegen eines Aussetzers aus, derselbe Befehl gilt noch einmal
        self.naechster_versuch = float('-inf')

    # ---- Verbindung ------------------------------------------------------------------------------------------------

    def _stoerung(self, text):
        if text != self.fehler:
            self.fehler = text
            self.melden(text, False)

    def _abgerissen(self, grund, fahrt=False, seit=None):
        """seit: wann der Aussetzer begann, falls er nur kurz unterbrochen war. Sonst die letzte Antwort."""
        self.unterbrochen |= fahrt
        self.wiederholen |= fahrt
        if self.servo is not None:
            self.weg_seit, self.aussetzer = seit or self.servo.gehoert, self.aussetzer + 1
            if seit is None:
                self.fehler_davor = self.fehler
            try:
                self.servo.close()
            except LEITUNG:
                pass
            self.servo = None
        self.naechster_versuch = float('-inf')
        self._stoerung('Keine Verbindung zum Greifer. Er hält, was er hat. Ich suche weiter: Steckt das USB-Kabel? '
                       f'({_kurz(grund)})')

    def _verbinden(self):
        jetzt = time.monotonic()
        if jetzt < self.naechster_versuch:
            return
        self.naechster_versuch = jetzt + NEU_SUCHEN
        try:
            servo = self.oeffnen()
        except (*LEITUNG, DynamixelError) as grund:
            if self.greifer is None:
                self._stoerung(f'Greifer nicht gefunden, ich suche weiter: Steckt das USB-Kabel? ({_kurz(grund)})')
            return
        self.servo = servo
        try:
            if self.greifer is None:
                servo.set_torque(False)                     # der Start schaltet das Moment ab, die Spindel hält
                neu = self._neuer_greifer()
                gilt = servo.eindeutig and neu.erinnern(self.gedaechtnis.lesen(), servo.watchdog_value() == 0)
                if not gilt:
                    self.gedaechtnis.vergessen()
                self._kennzeichnen()
                self.greifer, self.fehler = neu, ''
                self.melden('Greifer verbunden, Moment aus. Freigabe nur durch eine Person'
                            + (', er steht noch, wo er war.' if gilt else ', danach die Referenzfahrt.'), True)
            else:
                self.greifer.servo = servo
                self._wieder_da(time.monotonic() - self.weg_seit)
            self.stand = self.greifer.status()
        except LEITUNG as grund:                            # Wackelkontakt, gleich wieder weg: Die Uhr läuft weiter
            self._abgerissen(grund, seit=self.weg_seit)
        except FEHLER as grund:
            self._stoerung(str(grund))

    def _neuer_greifer(self):
        return ArmGreifer(self.servo, self.einstellungen, self.schaetzer)

    def _kennzeichnen(self):
        """Schärft den Bus-Watchdog. Er wirkt nur mit Moment, zeigt aber immer, ob der Servo seitdem durchgehend Strom hatte:
        Nach dem Einschalten steht dort 0."""
        self.servo.watchdog_loesen()
        self.servo.watchdog_schaerfen()

    def _war_stromlos(self):
        """Nach dem Einschalten steht der Watchdog auf 0, und das Moment ist aus. Nur 0 reicht nicht: So bleibt er auch, wenn
        die Verbindung zwischen Lösen und Schärfen abreißt."""
        return self.servo.watchdog_value() == 0 and not self.servo.torque_enabled()

    def _ohne_strom(self):
        """Der Servo hat neu gestartet. Sein Moment ist aus, und er zählt wieder ab null, aber die Spindel steht.

        Gekennzeichnet wird er zuletzt: Reißt vorher die Verbindung ab, geht es beim nächsten Mal noch einmal genauso."""
        hatte, war_frei, zettel = self.greifer.encoder is not None, self.freigegeben, self.gedaechtnis.zettel
        neu = self._neuer_greifer()
        gilt = neu.erinnern(zettel, True)
        self.greifer, self.freigegeben = neu, False
        if gilt and war_frei:
            self._stoerung('Der Servo des Greifers war ohne Strom. Er hält, was er hat, und steht noch, wo er war. ' + PERSON)
        elif gilt or not hatte and not war_frei:
            self.melden('Der Servo des Greifers war ohne Strom und ist wieder da.', True)
        else:
            self.gedaechtnis.vergessen()
            self._stoerung('Der Servo des Greifers war ohne Strom' + (
                ' und steht nicht mehr, wo er war. Bitte nachsehen, was er hält.' if zettel else
                '. Wo er jetzt steht, ist unklar, bitte nachsehen.' if hatte else '.')
                + f' {PERSON} Danach die Referenzfahrt, dabei öffnet er ganz.')
        self._kennzeichnen()

    def _wieder_da(self, dauer):
        """Der Servo antwortet nach dauer Sekunden wieder. Darf es von selbst weitergehen?"""
        servo, moment = self.servo, self.servo.torque_enabled()
        lange = f'{dauer:.1f} s'.replace('.', ',')
        if not servo.eindeutig:                     # vielleicht der Greifer des anderen Arms: nichts schreiben, nichts glauben
            self.greifer, self.freigegeben = self._neuer_greifer(), False
            self.gedaechtnis.vergessen()
            self._stoerung('Zwei Greifer-Adapter stecken, und nach dem Aussetzer ist nicht sicher, welcher dieser ist. '
                           f'{PERSON} Danach die Referenzfahrt, sie zeigt, welcher sich bewegt. In greifer.yaml gehört der '
                           'feste Name unter /dev/serial/by-id.')
        elif self._war_stromlos():
            self.fehler = self.fehler_davor
            self._ohne_strom()
        elif self.freigegeben and not moment:
            self.freigegeben, hart = False, servo.read_state().hardware_error
            self._stoerung('Der Servo des Greifers hat sein Moment abgeschaltet' + (
                f' ({describe_hardware_error(hart)})' if hart else '') + f'. {PERSON}')
        elif self.freigegeben and dauer > self.weiter_s:
            servo.set_torque(False)
            self.freigegeben = False
            self._stoerung(f'Der Greifer war {lange} nicht erreichbar. Er hält, was er hat. {PERSON}')
        else:
            if self.freigegeben:
                self.greifer.weiter(self.unterbrochen)
            elif moment:                            # jemand hat inzwischen „aus“ verlangt
                servo.set_torque(False)
            self.fehler = self.fehler_davor
            text = f'Greifer nach {lange} wieder erreichbar.'
            if self.unterbrochen and self.freigegeben:
                self.fehler = 'Die Verbindung riss mitten in der Fahrt ab. Der Greifer steht, bitte den Befehl wiederholen.'
                text += ' ' + self.fehler
            self.melden(text, not self.unterbrochen)
        self.unterbrochen, self.fehler_davor = False, ''

    # ---- laufend ---------------------------------------------------------------------------------------------------

    def takt(self):
        """Fünfmal je Sekunde: verbinden, sonst Verlust, Fehler und Hitze erkennen. Das Lesen hält auch den Bus-Watchdog
        wach. False: Gerade läuft ein Befehl, der liest selbst."""
        if not self.bus.acquire(blocking=False):
            return False
        try:
            if self.servo is None:
                self._verbinden()
            else:
                self._ueberwachen()
        finally:
            self.bus.release()
        return True

    def _ueberwachen(self):
        try:
            gehoert = self.servo.gehoert
            if self._war_stromlos():                                    # so kurz, dass keine Frage offen blieb
                self._ohne_strom()
            elif self.freigegeben and self.servo.watchdog_tripped():    # der Rechner hing, nicht das Kabel
                self.fehler_davor = self.fehler
                self._wieder_da(time.monotonic() - gehoert)
            vorher = self.greifer.state
            self.stand = self.greifer.monitor() if self.freigegeben else self.greifer.status()
            if self.stand.state != vorher and self.stand.state == GripState.LOST:
                self.melden(self.stand.detail, False)                   # ein Zustand, kein Fehler des Greifers
            if self.stand.state != vorher and self.stand.state == GripState.ERROR:
                self._stoerung(self.stand.detail)
                if not self.servo.torque_enabled():
                    self.freigegeben = False                            # zu heiß oder Hardwarefehler: Moment ist aus
            self._merken()
        except LEITUNG as grund:
            self._abgerissen(grund)
        except FEHLER as grund:
            self._stoerung(str(grund))

    def _merken(self):
        """In Ruhe aufschreiben, wo er steht. Bewegt er sich oder ist etwas unklar, gilt nichts mehr."""
        neu, alt = self.greifer.zettel(), self.gedaechtnis.zettel
        if neu is None:
            self.gedaechtnis.vergessen()
        elif alt is None or alt.zustand != neu.zustand or alt.auf != neu.auf or abs(alt.stellung - neu.stellung) > MERKSCHRITT:
            self.gedaechtnis.merken(neu)

    # ---- Befehle ---------------------------------------------------------------------------------------------------

    def _nach_haenger(self, fahrt):
        """Hing der Rechner mitten in der Fahrt, steht der Servo, und was die Fahrt meldet, gilt nicht: GripperError."""
        if fahrt and self.freigegeben and self.servo.watchdog_tripped():
            self.unterbrochen, self.wiederholen, self.fehler_davor = True, True, ''
            self._wieder_da(0.0)
            raise GripperError(self.fehler)

    @contextmanager
    def _am_servo(self, fahrt=False):
        """Ein Befehl an den Servo. Reißt die Verbindung dabei ab, endet er mit GripperError, und takt() sucht ihn neu."""
        with self.bus:
            if fahrt:
                self.wiederholen = self.servo is None                   # auch wenn der Befehl den Servo gar nicht erreicht
            if self.servo is None:
                raise GripperError(self.fehler or 'Greifer nicht verbunden')
            try:
                try:
                    yield
                except LEITUNG:
                    raise
                except FEHLER as grund:
                    self._nach_haenger(fahrt)
                    self._stoerung(str(grund))
                    raise GripperError(str(grund)) from grund
                self._nach_haenger(fahrt)
            except LEITUNG as grund:
                self._abgerissen(grund, fahrt)
                raise GripperError(self.fehler) from grund

    def freigeben(self, an):
        """Moment ein oder aus, ein nur durch eine Person. Der Text für sie."""
        with self.bus:
            self.wiederholen = False
            if not an and self.servo is None and self.freigegeben:
                self.freigegeben = False                                # gilt, sobald er wieder da ist
                raise GripperError('Keine Verbindung zum Greifer. Sobald er wieder da ist, geht sein Moment aus.')
        with self._am_servo():
            if not an:
                self.greifer.stop()
                self.freigegeben = False
                self.stand = self.greifer.status()
                return 'Moment aus. Die Spindel hält.'
            if self._war_stromlos():                                    # seit dem letzten Takt
                self._ohne_strom()
            self.greifer.start()
            self.freigegeben, self.fehler = True, ''
            self.stand = self.greifer.status()
            if self.greifer.encoder is None:
                return 'Greifer freigegeben. Vor dem Fahren die Referenzfahrt.'
            return 'Greifer freigegeben, Referenz gilt.' + (
                ' Er drückt wieder zu.' if self.greifer.state == GripState.GRASPED else '')

    def referenz(self):
        """Gegen den Anschlag AUF, danach 85 mm offen. Der Text für die Person, sonst GripperError."""
        with self._am_servo(fahrt=True):
            if not self.freigegeben:
                raise GripperError('nicht freigegeben')
            self.gedaechtnis.vergessen()
            self.stand = self.greifer.reference()
            if self.stand.state != GripState.IDLE:
                raise GripperError(self.stand.detail)
            self.fehler = ''
            return (f'Anschlag AUF gefunden, jetzt {self.stand.opening_mm:.1f} mm offen. Eine Person prüft, dass der '
                    'Greifer weit offen steht.')

    def befehl(self, ziel_mm, kraft_n):
        """Greifen (kraft_n > 0 und enger als jetzt) oder öffnen: (GripStatus, gelungen). Sonst GripperError."""
        with self._am_servo(fahrt=True):
            if not self.freigegeben or self.greifer.encoder is None:
                raise GripperError('erst freigeben und Referenzfahrt')
            if self.greifer.state == GripState.ERROR:
                raise GripperError(f'Fehler: {self.greifer.status().detail}. Erst öffnen oder neu referenzieren.')
            enger = ziel_mm < self.greifer.status().opening_mm - 1.0
            self.gedaechtnis.vergessen()                                # ab hier bewegt er sich
            if kraft_n > 0 and enger:
                self.stand = self.greifer.grasp(force_n=min(kraft_n, self.kraft_max_n))
                gelungen = self.stand.state == GripState.GRASPED
            else:
                self.stand = self.greifer.open(ziel_mm)
                gelungen = self.stand.state == GripState.IDLE and abs(self.stand.opening_mm - ziel_mm) <= 1.0
            if gelungen or self.stand.state != GripState.ERROR:
                self.fehler = ''                                        # ein Befehl ging durch: kein offener Fehler mehr
            return self.stand, gelungen

    def beenden(self):
        """Das Programm endet: Moment aus, die Spindel hält, was der Greifer hat."""
        with self.bus:
            if self.servo is not None:
                self.servo.set_torque(False)
                self.servo.close()
                self.servo = None

    # ---- für die anderen Programme -----------------------------------------------------------------------------------

    def zustand(self):
        """Der Inhalt von greifer/status. Ohne Verbindung sind freigegeben und haelt None, der Rest der letzte Stand. Ob er
        etwas hält, weiß er nur mit Moment: Dann drückt er zu und merkt, wenn nichts mehr dazwischen ist."""
        st, da = self.stand, self.servo is not None
        state = st.state if st else GripState.UNREFERENCED
        return dict(verbunden=da, freigegeben=self.freigegeben if da or self.greifer is None else None,
                    referenziert=bool(self.greifer and self.greifer.encoder is not None),
                    zustand=state.value, gegriffen=state == GripState.GRASPED,
                    haelt={GripState.GRASPED: self.freigegeben or None, GripState.LOST: False}.get(state) if da else None,
                    verloren=state == GripState.LOST, fehler=self.fehler,
                    wiederholen=da and self.freigegeben and self.wiederholen,
                    oeffnung_m=round(st.opening_mm / 1000, 5) if st and st.opening_mm is not None else None,
                    kraft_n=round(st.force_n, 2) if st and st.force_n is not None else 0.0,
                    kraft_geeicht=bool(st and st.force_calibrated),
                    strom_ma=round(st.current_ma, 1) if st else 0.0,
                    temperatur_c=st.temperature_c if st else None, detail=st.detail if st else '', aussetzer=self.aussetzer)
