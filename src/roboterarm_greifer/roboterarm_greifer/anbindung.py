"""Anbindung von `homemy_gripper` an dieses Repo, ohne ROS.

`homemy_gripper` bringt Treiber, Griffprüfung und Kraftschätzung. Hier kommt dazu, was
contracts/zustaende.md verlangt: Der Servo muss ein XL330-M077 sein, und der Bus-Watchdog
hält ihn an, wenn der Rechner länger als 0,5 s schweigt. Eine einzelne verlorene Antwort
stört nicht, und nach einem Aussetzer der Verbindung kann der Greifer weitermachen; ob er
es darf, entscheidet steuerung.py. Dazu das Einlesen von greifer.yaml.
"""
import re
import termios
import time
from pathlib import Path

import yaml
from homemy_gripper.backend import ADDR_TORQUE_ENABLE, DynamixelBackend, DynamixelError
from homemy_gripper.gripper import Gripper, GripperConfig, GripState
from homemy_gripper.kinematics import EncoderMap
from roboterarm_robstride import anschluss

from .gedaechtnis import Zettel

ADDR_MODEL_NUMBER = 0
ADDR_BUS_WATCHDOG = 98
MODEL_XL330_M077 = 1190
WATCHDOG_UNIT_S = 0.020
WATCHDOG_TRIPPED = 0xFF            # -1 im Register: ausgelöst, Sollwerte gesperrt
VERSUCHE = 3                       # so oft fragt der Treiber, bevor er die Verbindung aufgibt
ATEM = 0.01                        # Pause davor, s: Eine verspätete Antwort soll nicht als die nächste gelten
WAVESHARE = (0x1A86, 0x55D3)       # USB-Kennung des Adapters Bus Servo Adapter (A)
NUMMERIERT = re.compile(r'/dev/tty(ACM|USB)\d+')


class LeitungWeg(DynamixelError):
    """Der Servo antwortet nicht: Kabel, Adapter oder seine Versorgung. Nichts, was er selbst als Fehler meldet."""


LEITUNG = (LeitungWeg, OSError, termios.error)      # danach hilft nur, neu zu verbinden


def geraet_jetzt(geraet, liste=None):
    """(Pfad, eindeutig): wo der Adapter gerade steckt.

    Linux gibt ihm nach dem Stecken manchmal eine andere Nummer, etwa ttyACM1 statt ttyACM0. Nur solche Namen werden
    ersetzt, und nur, wenn genau ein passender Adapter steckt. Ein Name unter /dev/serial/by-id folgt ihm von selbst, und
    aus der Simulation heraus darf nie ein echter Servo gefunden werden. eindeutig False: Stecken zwei, könnte es nach
    einem Aussetzer der Greifer des anderen Arms sein."""
    if not NUMMERIERT.fullmatch(geraet):
        return geraet, True
    da = [g for g, kennung, _ in (anschluss.gefunden() if liste is None else liste) if kennung == WAVESHARE]
    return (da[0] if len(da) == 1 else geraet), len(da) < 2


class _Geduldig:
    """PacketHandler, der nach einer ausgebliebenen oder verstümmelten Antwort noch einmal fragt.

    Ein Register zweimal zu lesen oder zu schreiben schadet nicht. gehoert() ruft er nach jeder guten Antwort."""

    def __init__(self, paket, sdk, gehoert):
        self._paket, self._gut, self._gehoert = paket, sdk.COMM_SUCCESS, gehoert
        self._noch_einmal = (sdk.COMM_RX_TIMEOUT, sdk.COMM_RX_CORRUPT)
        self._verstuemmelt = sdk.COMM_RX_CORRUPT

    def __getattr__(self, name):
        methode = getattr(self._paket, name)
        if not name.endswith('TxRx'):
            return methode

        def mehrmals(*args):
            for versuch in range(VERSUCHE):
                if versuch:
                    time.sleep(ATEM)
                try:
                    antwort = methode(*args)
                except IndexError:                  # eine Antwort ohne Daten, sie gehört zu einer anderen Frage
                    antwort = (0, self._verstuemmelt, 0)
                if name == 'readTxRx' and antwort[-2] == self._gut and len(antwort[0]) != args[-1]:
                    antwort = (antwort[0], self._verstuemmelt, antwort[-1])
                if antwort[-2] not in self._noch_einmal:
                    break
            if antwort[-2] == self._gut:
                self._gehoert()
            return antwort
        return mehrmals


class ArmServo(DynamixelBackend):
    """DynamixelBackend mit Modellprüfung, Bus-Watchdog und Geduld bei einzelnen verlorenen Antworten."""

    def __init__(self, port, dxl_id=1, baudrate=57600, watchdog_s=0.5):
        super().__init__(port, dxl_id, baudrate)
        self.eindeutig = True                       # False: Es könnte auch der Greifer des anderen Arms sein
        self.gehoert = time.monotonic()             # wann der Servo zuletzt geantwortet hat
        self.zuletzt = None                         # der letzte ServoState
        self._packet = _Geduldig(self._packet, self._sdk, lambda: setattr(self, 'gehoert', time.monotonic()))
        if not 0 < watchdog_s <= 127 * WATCHDOG_UNIT_S:
            self.close()
            raise ValueError('watchdog_s muss zwischen 0,02 und 2,54 s liegen')
        self.watchdog_s = watchdog_s
        model, result, error = self._packet.read2ByteTxRx(self._port, self._id, ADDR_MODEL_NUMBER)
        try:
            self._check(result, error, 'Modell lesen')
        except DynamixelError:
            self.close()
            raise
        if model != MODEL_XL330_M077:
            self.close()
            raise DynamixelError(f'Servo {dxl_id} meldet Modell {model}, erwartet XL330-M077 ({MODEL_XL330_M077})')

    def _check(self, result, error, what):
        if result != self._sdk.COMM_SUCCESS:
            raise LeitungWeg(f'{what}: {self._packet.getTxRxResult(result)}')
        super()._check(result, error, what)

    def read_state(self):
        self.zuletzt = super().read_state()
        return self.zuletzt

    def configure(self, current_limit_ma):
        """Wie homemy_gripper, dazu den Bus-Watchdog zurücksetzen und scharf schalten. Moment bleibt aus."""
        super().configure(current_limit_ma)
        self.watchdog_loesen()
        self.watchdog_schaerfen()

    def watchdog_loesen(self):
        """Nach dem Auslösen nimmt der Servo erst wieder Sollwerte an, wenn hier 0 stand."""
        self._write(ADDR_BUS_WATCHDOG, 1, 0)

    def watchdog_schaerfen(self):
        self._write(ADDR_BUS_WATCHDOG, 1, max(1, round(self.watchdog_s / WATCHDOG_UNIT_S)))

    def _read1(self, address, what):
        value, result, error = self._packet.read1ByteTxRx(self._port, self._id, address)
        self._check(result, error, what)
        return value

    def watchdog_value(self):
        """0 nach dem Einschalten des Servos (RAM), sonst der gesetzte Wert, 0xFF nach dem Auslösen."""
        return self._read1(ADDR_BUS_WATCHDOG, 'Watchdog lesen')

    def watchdog_tripped(self):
        return self.watchdog_value() == WATCHDOG_TRIPPED

    def torque_enabled(self):
        return self._read1(ADDR_TORQUE_ENABLE, 'Moment lesen') == 1


def oeffner(cfg, geraet=''):
    """Eine Funktion, die den Servo aus greifer.yaml verbindet, wo er gerade steckt. geraet ersetzt den Pfad daraus."""
    s = cfg['servo']

    def oeffnen():
        pfad, eindeutig = geraet_jetzt(geraet or s['geraet'])
        servo = ArmServo(pfad, s['id'], s['baud'], s['watchdog_s'])
        servo.eindeutig = eindeutig
        return servo
    return oeffnen


class ArmGreifer(Gripper):
    """Gripper, der nach einem Aussetzer der Verbindung oder des Stroms dort weitermacht, wo er war."""

    IN_RUHE = (GripState.IDLE, GripState.EMPTY, GripState.GRASPED, GripState.LOST)     # nach einem Fehler gilt nichts

    def zettel(self):
        """Was für später zu merken ist. None: Er bewegt sich, hat keine Referenz oder einen Fehler."""
        st = self.servo.zuletzt
        if self.encoder is None or self.state not in self.IN_RUHE or st.moving or abs(st.velocity_rpm) > self.config.still_rpm:
            return None
        griff = (self._grip_opening, self._grip_force, self._grip_current) if self.state == GripState.GRASPED else ()
        return Zettel(self.encoder.close_sign, self.encoder.stop_position, st.position, self.state.value, *griff)

    def erinnern(self, zettel, neu_eingeschaltet):
        """Die Referenz und den Zustand vom Zettel übernehmen, wenn der Servo noch dort steht. Sonst False."""
        if zettel is None or zettel.richtung != self.config.close_sign:
            return False
        auf = zettel.auf_jetzt(self.servo.read_state().position, neu_eingeschaltet)
        if auf is None:
            return False
        self.encoder, self.state = EncoderMap(auf, zettel.richtung), GripState(zettel.zustand)
        self._grip_opening, self._grip_force, self._grip_current = zettel.oeffnung_mm, zettel.kraft_n, zettel.strom_ma
        self._detail = 'Stellung gemerkt'
        return True

    def _haelt(self):
        """Weiter zudrücken wie nach dem Griff: Nur so schließen die Finger weiter, wenn der Gegenstand herausrutscht."""
        self._set_goal_current(self.config.hold_current_ma)
        self.servo.set_goal_position(self.encoder.position_for_finger_travel(self.config.close_target_finger_travel))

    def start(self):
        super().start()
        if self.state == GripState.GRASPED:
            self._haelt()

    def weiter(self, unterbrochen=False):
        """Der Servo hatte die ganze Zeit Strom und Moment, stand aber still, weil niemand mit ihm sprach.

        unterbrochen: mitten in einer Fahrt. Die setzt er nicht fort, er bleibt stehen, wo er ist."""
        if unterbrochen:
            self.state = GripState.IDLE if self.encoder is not None else GripState.UNREFERENCED
            self._grip_opening = self._grip_force = self._grip_current = None
            self._detail = 'Fahrt unterbrochen'
        hier = self.servo.read_state().position
        self.servo.watchdog_loesen()
        if self.state == GripState.GRASPED:
            self._haelt()
        else:
            self.servo.set_goal_position(hier)
            self._set_goal_current(self.config.hold_current_ma)
        self.servo.watchdog_schaerfen()


def config(path=None):
    if not path:
        local = Path(__file__).resolve().parents[1] / 'config' / 'greifer.yaml'
        if local.exists():
            path = local
        else:
            from ament_index_python.packages import get_package_share_directory
            path = Path(get_package_share_directory('roboterarm_greifer')) / 'config' / 'greifer.yaml'
    return yaml.safe_load(Path(path).read_text(encoding='utf-8'))


def gripper_config(cfg):
    """Die Einstellungen aus greifer.yaml für homemy_gripper. Alles Übrige bleibt bei dessen Vorgaben."""
    s, r, f, g = cfg['servo'], cfg['referenz'], cfg['fahren'], cfg['greifen']
    return GripperConfig(close_sign=int(s['richtung']),
                         max_current_ma=round(s['stromgrenze_a'] * 1000),
                         homing_current_ma=round(r['strom_a'] * 1000),
                         open_current_ma=round(f['strom_a'] * 1000),
                         hold_current_ma=round(g['haltestrom_a'] * 1000),
                         empty_opening_mm=g['leer_m'] * 1000,
                         slip_opening_mm=g['verloren_m'] * 1000,
                         max_temperature_c=int(g['temperatur_max_c']))
