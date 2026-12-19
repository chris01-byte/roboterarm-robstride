"""Treiber für den 85-mm-Greifer mit XL330-M077-T über dynamixel_sdk. Ohne ROS.

Regeln:

- Verbinden schaltet das Moment ab, wenn es an ist. Die Spindel hemmt selbst, der
  Greifer hält also, was er hat. Start und Neustart geben nie frei.
- Freigeben schaltet das Moment ein. Das tut nur eine anwesende Person.
- Vor dem ersten Fahren nach dem Einschalten kommt die Referenzfahrt gegen den
  Anschlag AUF. Der Servo vergisst beim Abschalten seine Umdrehungen.
- Der Servo bekommt eine Stromgrenze im EEPROM. Mehr als stromgrenze_a gibt er nie.
- Der Bus-Watchdog des Servos hält ihn an, wenn der Treiber schweigt.

Alle Längen in m, Kräfte in N je Finger, Ströme in A.
"""
import time
from dataclasses import dataclass

from . import kinematik as kin
from . import xl330 as x


class Fehler(Exception):
    pass


@dataclass
class Zustand:
    position: int = 0           # Ticks
    strom: float = 0.0          # A, mit Vorzeichen
    geschwindigkeit: float = 0.0    # U/min
    bewegt: bool = False
    moment: bool = False
    watchdog: bool = False      # ausgelöst
    hardwarefehler: int = 0


@dataclass
class Griff:
    gegriffen: bool
    grund: str
    breite: float = 0.0         # Öffnung nach dem Schließen
    kraft: float = 0.0          # je Finger, geschätzt aus dem Strom


class Greifer:
    def __init__(self, cfg, geraet=None):
        from dynamixel_sdk import PacketHandler, PortHandler
        self.cfg = cfg
        sv = cfg['servo']
        self.id = sv['id']
        self.dir = sv['richtung']
        self.port = PortHandler(geraet or sv['geraet'])
        self.packet = PacketHandler(2.0)
        self.baud = sv['baud']
        self.stop_ticks = None          # Lage des Anschlags AUF, nach der Referenzfahrt
        self.griff = None               # Öffnung beim letzten Griff
        self.freigegeben = False

    # ---- Bus
    def _check(self, result, error, what):
        if result != 0:
            raise Fehler(f'{what}: {self.packet.getTxRxResult(result)}')
        if error & 0x7F:
            raise Fehler(f'{what}: {self.packet.getRxPacketError(error)}')

    def read(self, reg):
        addr, size = reg
        fn = {1: self.packet.read1ByteTxRx, 2: self.packet.read2ByteTxRx, 4: self.packet.read4ByteTxRx}[size]
        for attempt in range(3):
            value, result, error = fn(self.port, self.id, addr)
            if result == 0:
                break
        self._check(result, error, f'Lesen {addr}')
        return x.from_bytes(x.to_bytes(value, size), reg in x.SIGNED)

    def write(self, reg, value):
        addr, size = reg
        fn = {1: self.packet.write1ByteTxRx, 2: self.packet.write2ByteTxRx, 4: self.packet.write4ByteTxRx}[size]
        raw = x.from_bytes(x.to_bytes(int(value), size))
        for attempt in range(3):
            result, error = fn(self.port, self.id, addr, raw)
            if result == 0:
                break
        self._check(result, error, f'Schreiben {addr}')

    def verbinden(self, timeout=10.0):
        """Anschluss öffnen, Servo erkennen, Moment aus."""
        end = time.time() + timeout
        while True:
            try:
                if self.port.openPort() and self.port.setBaudRate(self.baud):
                    break
            except Exception:       # Gerät noch nicht da
                pass
            if time.time() > end:
                raise Fehler(f'Anschluss {self.port.getPortName()} lässt sich nicht öffnen')
            time.sleep(0.2)
        model, result, error = self.packet.ping(self.port, self.id)
        self._check(result, error, 'Ping')
        if model != x.MODEL_NUMBER:
            raise Fehler(f'unbekannter Servo: Modell {model}, erwartet {x.MODEL_NUMBER} (XL330-M077)')
        self.abschalten()

    def trennen(self):
        self.port.closePort()

    def lesen(self):
        z = Zustand(position=self.read(x.PRESENT_POSITION),
                    strom=self.read(x.PRESENT_CURRENT) * x.CURRENT_UNIT,
                    geschwindigkeit=self.read(x.PRESENT_VELOCITY) * x.VELOCITY_UNIT,
                    bewegt=self.read(x.MOVING) == 1,
                    moment=self.read(x.TORQUE_ENABLE) == 1,
                    watchdog=self.read(x.BUS_WATCHDOG) == -1,
                    hardwarefehler=self.read(x.HARDWARE_ERROR))
        if z.watchdog:
            self.freigegeben = False
            raise Fehler('Bus-Watchdog ausgelöst: der Servo steht. Neu freigeben.')
        if z.hardwarefehler:
            raise Fehler(f'Hardwarefehler {z.hardwarefehler:#04x}')
        return z

    # ---- Freigabe, nur durch eine Person
    def abschalten(self):
        """Moment aus. Die Spindel hält, was der Greifer hat."""
        self.write(x.TORQUE_ENABLE, 0)
        self.freigegeben = False

    def freigeben(self):
        """Moment ein, mit Stromgrenze und Watchdog. Nur auf Anweisung einer anwesenden Person."""
        sv = self.cfg['servo']
        self.write(x.TORQUE_ENABLE, 0)
        if self.read(x.BUS_WATCHDOG) != 0:
            self.write(x.BUS_WATCHDOG, 0)
        self.write(x.OPERATING_MODE, x.MODE_CURRENT_POSITION)
        self.write(x.CURRENT_LIMIT, round(sv['stromgrenze_a'] / x.CURRENT_UNIT))
        self.write(x.GOAL_CURRENT, round(self.cfg['fahren']['strom_a'] / x.CURRENT_UNIT))
        self.write(x.PROFILE_VELOCITY, self._profile_velocity())
        self.write(x.TORQUE_ENABLE, 1)
        self.write(x.BUS_WATCHDOG, max(1, round(sv['watchdog_s'] / x.WATCHDOG_UNIT)))
        self.freigegeben = True

    def _profile_velocity(self):
        turns = kin.turns_from_stop(0.0) - kin.turns_from_stop(kin.TRAVEL)
        rpm = turns / self.cfg['fahren']['zeit_voller_hub_s'] * 60.0
        return max(1, round(rpm / x.VELOCITY_UNIT))

    def _need_release(self):
        if not self.freigegeben:
            raise Fehler('nicht freigegeben')

    # ---- Referenz und Öffnung
    def referenzfahrt(self):
        """Mit kleinem Strom gegen den Anschlag AUF fahren und ihn als Bezug nehmen."""
        self._need_release()
        ref = self.cfg['referenz']
        start = self.lesen().position
        self.write(x.GOAL_CURRENT, round(ref['strom_a'] / x.CURRENT_UNIT))
        far = round(8.0 * x.TICKS)                          # mehr als der ganze Hub
        self.write(x.GOAL_POSITION, start - self.dir * far)
        position = self._wait_still(ref['zeit_s'], ref['stillstand_s'], ref['strom_a'] * 0.7)
        if position is None:
            raise Fehler('Referenzfahrt: kein Anschlag gefunden')
        self.stop_ticks = position
        self.write(x.GOAL_POSITION, position)               # dort stehen bleiben, nicht weiter drücken
        self.write(x.GOAL_CURRENT, round(self.cfg['fahren']['strom_a'] / x.CURRENT_UNIT))
        self.griff = None
        return kin.opening(kin.S_STOP)

    @property
    def referenziert(self):
        return self.stop_ticks is not None

    def ticks_of(self, opening):
        return round(self.stop_ticks + self.dir * kin.turns_from_stop(kin.s_of_opening(opening)) * x.TICKS)

    def oeffnung(self, position=None):
        if self.stop_ticks is None:
            raise Fehler('keine Referenz')
        position = self.lesen().position if position is None else position
        return kin.opening(kin.s_from_turns(self.dir * (position - self.stop_ticks) / x.TICKS))

    def _wait_still(self, timeout, still, min_current=None, goal=None, tol=None):
        """Warten, bis der Servo steht oder das Ziel erreicht ist. Lage oder None bei Zeitüberschreitung."""
        end = time.time() + timeout
        since, last = None, None
        while time.time() < end:
            z = self.lesen()
            if goal is not None and abs(z.position - goal) <= tol:
                return z.position
            moving = abs(z.geschwindigkeit) > 0.5 or (last is not None and abs(z.position - last) > 2)
            pushing = min_current is None or abs(z.strom) >= min_current
            if not moving and pushing:
                since = since or time.time()
                if time.time() - since >= still:
                    return z.position
            else:
                since = None
            last = z.position
            time.sleep(0.02)
        return None

    def fahren(self, opening, strom=None, timeout=None):
        """Auf eine Öffnung fahren, mit Stromgrenze. Gibt die erreichte Öffnung zurück."""
        self._need_release()
        if not self.referenziert:
            raise Fehler('keine Referenz')
        if not 0.0 <= opening <= kin.opening(kin.TRAVEL) + 1e-9:
            raise Fehler(f'Öffnung {opening * 1000:.1f} mm außerhalb 0 bis 85 mm')
        f = self.cfg['fahren']
        goal = self.ticks_of(opening)
        tol = abs(self.ticks_of(opening) - self.ticks_of(max(0.0, opening - f['toleranz_m'] / 2)))
        self.write(x.GOAL_CURRENT, round((strom or f['strom_a']) / x.CURRENT_UNIT))
        self.write(x.GOAL_POSITION, goal)
        self.griff = None
        self._wait_still(timeout or f['zeit_voller_hub_s'] * 1.5 + 1.0, 0.15, goal=goal, tol=max(tol, 4))
        return self.oeffnung()

    # ---- Greifen
    def greifen(self, breite, kraft=None):
        """Schließen, bis die Finger mit der Kraft je Finger anliegen. breite: erwartete Breite in m."""
        self._need_release()
        if not self.referenziert:
            raise Fehler('keine Referenz')
        g = self.cfg['greifen']
        kraft = min(g['kraft_n'] if kraft is None else kraft, g['kraft_max_n'])
        strom = min(kin.current_for_force(kraft, kin.s_of_opening(breite)), self.cfg['servo']['stromgrenze_a'])
        ziel = max(breite - g['zu_weit_m'], -0.002)
        self.write(x.GOAL_CURRENT, round(strom / x.CURRENT_UNIT))
        self.write(x.GOAL_POSITION, round(self.stop_ticks + self.dir * kin.turns_from_stop(kin.s_of_opening(ziel))
                                          * x.TICKS))
        position = self._wait_still(self.cfg['fahren']['zeit_voller_hub_s'] * 1.5 + 1.0, g['stillstand_s'])
        z = self.lesen()
        weite = self.oeffnung(z.position)
        if position is None:
            return Griff(False, 'Zeit überschritten', weite)
        if weite < g['min_breite_m']:
            return Griff(False, 'nichts gegriffen: ganz geschlossen', weite)
        if abs(z.strom) < 0.7 * strom:
            return Griff(False, 'nichts gegriffen: kein Widerstand', weite)
        self.griff = weite
        # die Spindel hält selbst: weniger Strom genügt, der Servo bleibt kühl
        self.write(x.GOAL_CURRENT, round(min(g['haltestrom_a'], strom) / x.CURRENT_UNIT))
        return Griff(True, '', weite, kin.force_per_finger(abs(z.strom), kin.s_of_opening(weite)))

    def haelt(self):
        """Hält der Greifer noch, was er gegriffen hat? None, wenn nichts gegriffen ist."""
        if self.griff is None:
            return None
        return self.oeffnung() > self.griff - self.cfg['greifen']['verloren_m']

    def loslassen(self, opening):
        self.griff = None
        return self.fahren(opening)
