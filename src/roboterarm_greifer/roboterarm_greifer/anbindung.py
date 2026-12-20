"""Anbindung von `homemy_gripper` an dieses Repo, ohne ROS.

`homemy_gripper` bringt Treiber, Griffprüfung und Kraftschätzung. Hier kommt dazu, was
contracts/zustaende.md verlangt: Der Servo muss ein XL330-M077 sein, und der Bus-Watchdog
hält ihn an, wenn der Rechner länger als 0,5 s schweigt. Dazu das Einlesen von greifer.yaml.
"""
from pathlib import Path

import yaml
from homemy_gripper.backend import ADDR_TORQUE_ENABLE, DynamixelBackend, DynamixelError
from homemy_gripper.gripper import GripperConfig

ADDR_MODEL_NUMBER = 0
ADDR_BUS_WATCHDOG = 98
MODEL_XL330_M077 = 1190
WATCHDOG_UNIT_S = 0.020
WATCHDOG_TRIPPED = 0xFF            # -1 im Register: ausgelöst, Sollwerte gesperrt


class ArmServo(DynamixelBackend):
    """DynamixelBackend mit Modellprüfung und Bus-Watchdog."""

    def __init__(self, port, dxl_id=1, baudrate=57600, watchdog_s=0.5):
        super().__init__(port, dxl_id, baudrate)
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

    def configure(self, current_limit_ma):
        """Wie homemy_gripper, dazu den Bus-Watchdog zurücksetzen und scharf schalten. Moment bleibt aus."""
        super().configure(current_limit_ma)
        self._write(ADDR_BUS_WATCHDOG, 1, 0)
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
