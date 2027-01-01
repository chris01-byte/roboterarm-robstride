"""Attrappe des Greifers für die Simulation. Ohne ROS.

Drei Teile:

- Servo: ein XL330-M077 mit Steuertabelle, der über ein Pseudo-Terminal Protocol 2.0
  spricht. Der echte Treiber öffnet es wie einen USB-Adapter und merkt keinen
  Unterschied.
- Greifer: Spindel, Gestänge und Finger dahinter. Die Spindel hemmt selbst, ein
  Gegenstand kann die Finger nicht aufdrücken. Der Servo fährt, bis er das Ziel
  erreicht oder seine Stromgrenze nicht mehr reicht.
- Welt: die Gegenstände auf dem Tisch. Ein Finger schiebt einen Gegenstand beim
  Schließen zur Mitte, geklemmt geht er mit dem Greifer mit, beim Öffnen bleibt er
  stehen oder fällt.

Steifigkeit, Reibwert und Massen sind Annahmen, keine Messwerte.
"""
import math
import os
import select
import threading
import time
import tty
from dataclasses import dataclass

import numpy as np

from . import kinematik as kin
from . import xl330 as x

G = 9.81


class Servo:
    """Steuertabelle und Motor eines XL330. Die Welle zählt intern in Ticks, stetig."""

    def __init__(self, dxl_id=1, shaft=0.0):
        self.id = dxl_id
        self.mem = bytearray(256)
        self.shaft = float(shaft)
        self.velocity = 0.0
        self.current = 0.0
        self.last_packet = time.monotonic()
        self.packets = 0
        self.writes = []                    # (Adresse, Wert): was der Treiber geschrieben hat
        self.strom = True
        self.power_on()

    # --- Register
    def get(self, reg):
        addr, size = reg
        return x.from_bytes(self.mem[addr:addr + size], reg in x.SIGNED)

    def set(self, reg, value):
        addr, size = reg
        self.mem[addr:addr + size] = x.to_bytes(int(value), size)

    def power_on(self):
        """Wie nach dem Einschalten: Moment aus, die Zahl der Umdrehungen ist vergessen."""
        self.strom = True
        self.mem[:] = bytes(256)
        self.set(x.MODEL, x.MODEL_NUMBER)
        self.set(x.FIRMWARE, 52)
        self.set(x.ID, self.id)
        self.set(x.BAUD_RATE, 1)
        self.set(x.OPERATING_MODE, x.MODE_POSITION)
        self.set(x.MOVING_THRESHOLD, 10)
        self.set(x.CURRENT_LIMIT, x.CURRENT_LIMIT_MAX)
        self.set(x.VELOCITY_LIMIT, 445)
        self.set(x.STATUS_RETURN_LEVEL, 2)
        self.set(x.GOAL_CURRENT, x.CURRENT_LIMIT_MAX)
        self.set(x.PRESENT_VOLTAGE, 50)
        self.set(x.PRESENT_TEMPERATURE, 30)
        self.turn_offset = math.floor(self.shaft / x.TICKS) * x.TICKS
        self.velocity = self.current = 0.0
        self.update_present()

    def power_off(self):
        """Die 5 V sind weg: Er antwortet nicht mehr, das Moment ist aus, die Spindel hält."""
        self.strom, self.mem[x.TORQUE_ENABLE[0]] = False, 0
        self.velocity = self.current = 0.0

    @property
    def torque(self):
        return self.mem[x.TORQUE_ENABLE[0]] == 1

    @property
    def watchdog_tripped(self):
        return self.get(x.BUS_WATCHDOG) == -1

    def present(self):
        return int(round(self.shaft - self.turn_offset + self.get(x.HOMING_OFFSET)))

    def goal_shaft(self):
        return self.get(x.GOAL_POSITION) - self.get(x.HOMING_OFFSET) + self.turn_offset

    def update_present(self):
        self.set(x.PRESENT_POSITION, self.present())
        self.set(x.PRESENT_CURRENT, round(self.current / x.CURRENT_UNIT))
        rpm = self.velocity / x.TICKS * 60.0
        self.set(x.PRESENT_VELOCITY, round(rpm / x.VELOCITY_UNIT))
        self.mem[x.MOVING[0]] = 1 if abs(rpm / x.VELOCITY_UNIT) > self.get(x.MOVING_THRESHOLD) else 0

    def check_watchdog(self, now):
        wd = self.get(x.BUS_WATCHDOG)
        if self.torque and wd > 0 and now - self.last_packet > wd * x.WATCHDOG_UNIT:
            self.set(x.BUS_WATCHDOG, -1)
            self.set(x.GOAL_POSITION, self.present())

    # --- Protocol 2.0
    def handle(self, dxl_id, inst, params):
        """Antwortpaket auf ein Befehlspaket, oder None."""
        if not self.strom or dxl_id != self.id and not (dxl_id == x.BROADCAST_ID and inst == x.INST_PING):
            return None
        self.last_packet = time.monotonic()
        self.packets += 1
        if inst == 'crc':
            return x.status_packet(self.id, x.ERR_CRC)
        alert = x.ERR_ALERT if self.get(x.HARDWARE_ERROR) else 0
        if inst == x.INST_PING:
            return x.status_packet(self.id, alert, x.to_bytes(x.MODEL_NUMBER, 2) + bytes([self.get(x.FIRMWARE)]))
        if inst == x.INST_READ and len(params) == 4:
            addr, size = params[0] | params[1] << 8, params[2] | params[3] << 8
            if addr + size > 256:
                return x.status_packet(self.id, x.ERR_DATA_RANGE | alert)
            return x.status_packet(self.id, alert, bytes(self.mem[addr:addr + size]))
        if inst == x.INST_WRITE and len(params) >= 3:
            addr, data = params[0] | params[1] << 8, bytes(params[2:])
            return x.status_packet(self.id, self._write(addr, data) | alert)
        if inst == x.INST_REBOOT:
            reply = x.status_packet(self.id, alert)
            self.power_on()
            return reply
        return x.status_packet(self.id, x.ERR_INSTRUCTION | alert)

    def _write(self, addr, data):
        end = addr + len(data)
        if end > 256 or addr < x.ID[0] or x.HARDWARE_ERROR[0] <= addr < x.HARDWARE_ERROR[0] + 1 \
                or addr >= x.MOVING[0]:
            return x.ERR_ACCESS                                  # nur lesbar
        if addr < x.EEPROM_END and self.torque:
            return x.ERR_ACCESS                                  # EEPROM nur ohne Moment
        if addr <= x.GOAL_CURRENT[0] < end and len(data) >= 2:
            if abs(x.from_bytes(data[x.GOAL_CURRENT[0] - addr:x.GOAL_CURRENT[0] - addr + 2], True)) \
                    > self.get(x.CURRENT_LIMIT):
                return x.ERR_DATA_LIMIT
        if self.watchdog_tripped and any(addr <= g < end for g in (x.GOAL_CURRENT[0], x.GOAL_POSITION[0])):
            return x.ERR_DATA_RANGE                              # gesperrt, bis der Watchdog gelöst ist (Handbuch, 98)
        torque_before = self.torque
        self.mem[addr:end] = data
        self.writes.append((addr, x.from_bytes(data)))
        if self.torque and not torque_before:
            self.set(x.GOAL_POSITION, self.present())            # beim Einschalten hält er, wo er steht
        if addr <= x.HOMING_OFFSET[0] < end:
            self.update_present()
        return 0


class Greifer:
    """Servo, Spindel, Gestänge, Finger."""

    def __init__(self, cfg, close_dir=1, stop_shaft=10_000.3, start_opening=None):
        sim = cfg['attrappe']
        self.k = sim['steifigkeit_n_mm']
        self.idle = sim['leerlaufstrom_a']
        self.sensing = sim.get('strommessung', 'motor')   # versorgung: der Servo misst und regelt den Eingangsstrom
        self.r = sim.get('wicklung_ohm', 5.0 / 1.47)
        self.dir = close_dir
        self.stop_shaft = stop_shaft
        self.contact_width = None                    # mm: Breite des Gegenstands zwischen den Pads
        opening = sim['start_oeffnung_m'] if start_opening is None else start_opening
        self.servo = Servo(cfg['servo']['id'], self.shaft_of(kin.s_of_opening(opening)))

    def s(self, shaft=None):
        shaft = self.servo.shaft if shaft is None else shaft
        return kin.s_from_turns(self.dir * (shaft - self.stop_shaft) / x.TICKS)

    def shaft_of(self, s):
        return self.stop_shaft + self.dir * kin.turns_from_stop(s) * x.TICKS

    def opening(self):
        return kin.opening(self.s())

    def finger_force(self, s=None):
        """Kraft je Finger, N. Ohne Gegenstand drücken sich die Pads ab Öffnung 0 zusammen."""
        s = self.s() if s is None else s
        width = 0.0 if self.contact_width is None else self.contact_width
        return self.k * max(0.0, width - 2 * s) / 2

    def need(self, s):
        """Motorstrom, den der Servo braucht, um bei s zu stehen, A."""
        f = self.finger_force(s)
        return kin.current_for_force(f, s) if f > 0 else 0.0

    def _volt(self):
        return self.servo.get(x.PRESENT_VOLTAGE) / 10.0

    def motor_current(self, i_in):
        """Motorstrom, den ein Eingangsstrom i_in im Stand erlaubt, A. Im Stand geht die ganze Leistung in die
        Wicklung: U * I_ein = I_motor² * R. Mit strommessung: motor sind beide gleich."""
        if self.sensing != 'versorgung':
            return i_in
        return min(math.sqrt(max(i_in, 0.0) * self._volt() / self.r), self._volt() / self.r)

    def input_current(self, i_motor):
        """Eingangsstrom, den der Servo meldet, wenn der Motor i_motor führt, A."""
        if self.sensing != 'versorgung':
            return i_motor
        return i_motor ** 2 * self.r / self._volt()

    def step(self, dt, now=None):
        sv = self.servo
        sv.check_watchdog(time.monotonic() if now is None else now)
        mode = sv.get(x.OPERATING_MODE)
        if not sv.torque or sv.watchdog_tripped or mode not in (x.MODE_POSITION, x.MODE_EXTENDED,
                                                                  x.MODE_CURRENT_POSITION):
            sv.velocity, sv.current = 0.0, 0.0
            sv.update_present()
            return
        limit = sv.get(x.CURRENT_LIMIT) * x.CURRENT_UNIT
        i_lim = min(abs(sv.get(x.GOAL_CURRENT)) * x.CURRENT_UNIT, limit) if mode == x.MODE_CURRENT_POSITION else limit
        pv = sv.get(x.PROFILE_VELOCITY)
        rpm = min(pv * x.VELOCITY_UNIT if pv > 0 else kin.W0, sv.get(x.VELOCITY_LIMIT) * x.VELOCITY_UNIT)
        vmax = rpm / 60.0 * x.TICKS
        target = sv.goal_shaft()
        s_now = self.s()
        new = sv.shaft + float(np.clip(target - sv.shaft, -vmax * dt, vmax * dt))
        s_new = self.s(new)
        pushing = False
        if s_new >= kin.S_STOP:                                   # Anschlag AUF
            s_new, pushing = kin.S_STOP, self.dir * (target - self.shaft_of(kin.S_STOP)) < -0.5
            new = self.shaft_of(s_new)
        if s_new <= kin.S_MIN_MECH:
            s_new, new = kin.S_MIN_MECH, self.shaft_of(kin.S_MIN_MECH)
        # die Stromgrenze reicht nicht weiter: im Stand drückt der Servo mit dem ganzen Grenzstrom
        i_cap = self.motor_current(i_lim)
        if s_new < s_now and self.need(s_new) > i_cap:
            if self.need(s_now) >= i_cap:
                s_new = s_now
            else:
                lo, hi = s_new, s_now
                for _ in range(40):
                    mid = 0.5 * (lo + hi)
                    if self.need(mid) > i_cap:
                        lo = mid
                    else:
                        hi = mid
                s_new = hi
            new, pushing = self.shaft_of(s_new), True
        moved = new - sv.shaft
        current = i_lim if pushing else min(i_lim, self.input_current(self.need(s_new))
                                            + (self.idle if abs(moved) > 1e-6 else 0.0))
        towards = target - new
        sign = math.copysign(1.0, towards) if abs(towards) > 0.5 else (self.dir if self.need(s_new) > 0 else 0.0)
        sv.shaft = new
        sv.velocity = moved / dt
        sv.current = current if self.sensing == 'versorgung' else sign * current   # Eingangsstrom ist nie negativ
        sv.update_present()


def reibwert(cfg, art):
    """Reibwert der Backen auf einem Gegenstand dieser Art, aus greifer.yaml."""
    a = cfg['attrappe']
    return float(a.get('reibwert_je_art', {}).get(art, a['reibwert']))


@dataclass
class Gegenstand:
    kind: str
    name: str
    x: float
    y: float
    yaw: float
    z: float
    state: str = 'steht'            # steht, gehalten, gefallen, weg
    kg: float = None                # None: wie seine Art laut greifer.yaml

    def pose(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        m = np.eye(4)
        m[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
        m[:3, 3] = [self.x, self.y, self.z]
        return m


class Welt:
    """Gegenstände auf dem Tisch und was der Greifer mit ihnen macht."""

    PAD_HALF_LENGTH = 0.018         # Pad 36 mm lang
    EDGE = 0.005                    # so weit von Boden und Deckel muss die Padmitte bleiben

    def __init__(self, specs, cfg, table_z):
        self.specs = specs
        self.mass = cfg['attrappe']['massen_kg']
        self.cfg = cfg
        self.table_z = table_z
        self.verschoben = 0.0, 0.0      # siehe umgebung_setzen
        self.objects = {}
        self.held = None
        self.rel = None
        self.width = None
        self.changed = True

    def place(self, placements):
        self.objects = {}
        for p in placements:
            kind, name, ox, oy, yaw = p[:5]
            z = p[5] if len(p) > 5 and p[5] is not None else self.table_z
            self.objects[name] = Gegenstand(kind, name, float(ox), float(oy), float(yaw), float(z),
                                            kg=float(p[6]) if len(p) > 6 else None)
        self.held, self.rel, self.width = None, None, None
        self.changed = True

    def umgebung_setzen(self, vor, hoch):
        """Die Fläche steht jetzt so viel weiter weg und höher als am Anfang (sim/umgebung). Was darauf steht, fährt mit."""
        dx, dz = vor - self.verschoben[0], hoch - self.verschoben[1]
        self.verschoben, self.table_z = (vor, hoch), self.table_z + dz
        for o in self.objects.values():
            if o.name != self.held:
                o.x, o.z = o.x + dx, o.z + dz
        self.changed = True

    def listing(self):
        return [[o.kind, o.name, round(o.x, 5), round(o.y, 5), round(o.yaw, 5), round(o.z, 5)]
                for o in self.objects.values() if o.state != 'weg']

    def held_mass(self):
        if not self.held:
            return 0.0
        o = self.objects[self.held]
        return o.kg if o.kg is not None else self.mass.get(o.kind, 0.3)

    def half_width(self, o, u):
        spec = self.specs[o.kind]
        if 'durchmesser' in spec:
            return spec['durchmesser'] / 2
        a = math.atan2(u[1], u[0]) - o.yaw
        return spec['tiefe'] / 2 * abs(math.cos(a)) + spec['breite'] / 2 * abs(math.sin(a))

    def in_jaws(self, grasp, s):
        """Gegenstand zwischen den Pads: (Gegenstand, Versatz quer, halbe Breite, Backenachse) oder None."""
        pad = grasp[:3, 3] - kin.pad_shift(s) * grasp[:3, 2]
        u = grasp[:3, 1].copy()
        u[2] = 0.0
        a = grasp[:3, 2].copy()
        a[2] = 0.0
        if np.linalg.norm(u) < 0.5 or np.linalg.norm(a) < 0.3:
            return None
        u, a = u / np.linalg.norm(u), a / np.linalg.norm(a)
        gap = kin.opening(s)
        best = None
        for o in self.objects.values():
            if o.state not in ('steht',):
                continue
            h = self.specs[o.kind]['hoehe']
            if not (o.z + self.EDGE <= pad[2] <= o.z + h - self.EDGE):
                continue
            d = np.array([o.x - pad[0], o.y - pad[1], 0.0])
            across, along = float(d @ u), float(d @ a)
            if abs(along) > self.PAD_HALF_LENGTH or abs(across) >= gap / 2:
                continue
            if best is None or abs(across) < abs(best[1]):
                best = (o, across, self.half_width(o, u), u)
        return best

    def update(self, grasp, greifer):
        """Nach jedem Schritt der Mechanik: schieben, klemmen, mitnehmen, loslassen."""
        s = greifer.s()
        gap = kin.opening(s)
        if self.held:
            o = self.objects[self.held]
            force = greifer.finger_force(s)
            if force <= 0.0:
                self._release(o)
                greifer.contact_width = None
                return
            t = grasp @ self.rel
            o.x, o.y, o.z = float(t[0, 3]), float(t[1, 3]), max(self.table_z, float(t[2, 3]))
            o.yaw = math.atan2(t[1, 0], t[0, 0])
            self.changed = True
            lifted = o.z - self.table_z > 0.002                   # auf dem Tisch trägt der Tisch mit
            if lifted and 2 * reibwert(self.cfg, o.kind) * force < self.held_mass() * G:
                self._drop(o, 'gefallen')
                greifer.contact_width = None
            return
        found = self.in_jaws(grasp, s)
        if found is None:
            greifer.contact_width = None
            return
        o, across, half, u = found
        if 2 * half >= gap:
            shift = -across                                       # beide Pads liegen an: Mitte
        elif across + half > gap / 2:
            shift = gap / 2 - half - across                       # ein Pad schiebt
        elif across - half < -gap / 2:
            shift = -gap / 2 + half - across
        else:
            shift = 0.0
        if abs(shift) > 1e-7:
            o.x += shift * u[0]
            o.y += shift * u[1]
            self.changed = True
        greifer.contact_width = 2 * half * 1000.0
        if greifer.finger_force(s) > 1.0:
            o.state = 'gehalten'
            self.held, self.width = o.name, 2 * half
            self.rel = np.linalg.inv(grasp) @ o.pose()
            self.changed = True

    def _release(self, o):
        if o.z - self.table_z <= 0.01:
            o.state, o.z = 'steht', self.table_z
        else:
            o.state, o.z = 'gefallen', self.table_z
        self.held, self.rel, self.width = None, None, None
        self.changed = True

    def _drop(self, o, state):
        o.state = state
        if state == 'gefallen':
            o.z = self.table_z
        self.held, self.rel, self.width = None, None, None
        self.changed = True

    def lose(self):
        """Fehlerfall für Prüfungen: der gehaltene Gegenstand rutscht heraus und ist weg."""
        if not self.held:
            return False
        self._drop(self.objects[self.held], 'weg')
        return True


class Attrappe:
    """Servo am Pseudo-Terminal und die Mechanik in einem eigenen Faden."""

    def __init__(self, greifer, welt=None, link=None, pose=None, rate=200.0):
        self.greifer = greifer
        self.welt = welt
        self.pose = pose                    # Funktion: Lage des Greifpunkts (4x4) oder None
        self.rate = rate
        self.lock = threading.Lock()
        self.link = link
        self.kabel = True                   # False: jemand zieht das USB-Kabel
        self.verschluckt = 0                # so viele Antworten gehen als Nächstes verloren
        self.master = self.slave = self.path = None
        self._stecken()
        self.running = True
        self.threads = [threading.Thread(target=self._serve, daemon=True),
                        threading.Thread(target=self._physics, daemon=True)]
        for t in self.threads:
            t.start()

    @property
    def device(self):
        return self.link or self.path

    def _stecken(self):
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        self.path = os.ttyname(self.slave)
        self.reader = x.PacketReader()
        if self.link:
            if os.path.islink(self.link):
                os.unlink(self.link)
            os.symlink(self.path, self.link)

    def _ziehen(self):
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass
        self.master = None
        if self.link and os.path.islink(self.link):
            os.unlink(self.link)

    def _serve(self):
        while self.running:
            if self.kabel != (self.master is not None):
                self._stecken() if self.kabel else self._ziehen()
            if self.master is None:
                time.sleep(0.01)
                continue
            ready, _, _ = select.select([self.master], [], [], 0.02)
            if not ready:
                continue
            try:
                data = os.read(self.master, 4096)
            except OSError:
                return
            for dxl_id, inst, params in self.reader.feed(data):
                with self.lock:
                    reply = self.greifer.servo.handle(dxl_id, inst, params)
                if reply and self.verschluckt:
                    self.verschluckt -= 1
                elif reply:
                    os.write(self.master, reply)

    def _physics(self):
        last = time.monotonic()
        while self.running:
            time.sleep(1.0 / self.rate)
            now = time.monotonic()
            dt = min(now - last, 0.02)
            last = now
            grasp = self.pose() if self.pose else None
            with self.lock:
                if self.welt is not None and grasp is not None:
                    self.welt.update(grasp, self.greifer)
                self.greifer.step(dt, now)

    def close(self):
        self.running = False
        for t in self.threads:
            t.join(timeout=1.0)
        if self.master is not None:
            self._ziehen()
