"""Joint to motor mapping, read from config/motoren.yaml. No ROS dependency.

The transform is the one of robstride_ros2:

    motor position = direction * (joint position - position_offset) * gear_ratio
    joint effort   = direction * motor effort * gear_ratio
"""
import math
from dataclasses import dataclass
from pathlib import Path

import yaml

from .protocol import PROFILES


@dataclass(frozen=True)
class Joint:
    name: str
    can_id: int
    model: str
    gear_ratio: float
    direction: int
    position_offset: float
    lower: float
    upper: float
    velocity: float
    effort: float
    kp: float
    kd: float
    limit_torque: float = 0.0       # Momentgrenze im Motor (limit_torque), Nm am Motor vor dem Getriebe; 0: keine
    limit_margin: float = None      # so weit hinter der Vertragsgrenze schaltet der Treiber ab, rad; None: allgemein
    hang_tol: float = None          # so nahe an 0 steht das Gelenk am frei hängenden Arm, rad; None: irgendwo
    sinks: bool = False             # beim Absenken fährt es nach 0, die anderen halten bis zum Schluss

    @property
    def profile(self):
        return PROFILES[self.model]

    @property
    def turn(self):
        """One whole motor turn, at the joint, rad."""
        return math.tau / self.gear_ratio

    @property
    def ambiguous(self):
        """True if the joint moves over more than one motor turn. After power-on the motor does not know which."""
        return self.upper - self.lower + 2 * self.limit_margin >= self.turn

    def motor_position(self, joint_position):
        return self.direction * (joint_position - self.position_offset) * self.gear_ratio

    def joint_position(self, motor_position):
        return self.direction * motor_position / self.gear_ratio + self.position_offset

    def motor_velocity(self, joint_velocity):
        return self.direction * joint_velocity * self.gear_ratio

    def joint_velocity(self, motor_velocity):
        return self.direction * motor_velocity / self.gear_ratio

    def joint_effort(self, motor_effort):
        return self.direction * motor_effort * self.gear_ratio


@dataclass(frozen=True)
class ArmConfig:
    host_id: int
    reader_host_id: int
    watchdog_ticks: int             # Überwachung im Motor, 0: aus, er hält ohne Bus seinen letzten Sollwert
    limit_margin: float
    joints: tuple
    lowering_speed: float = 0.35    # so schnell senkt der Wächter den Arm höchstens ab, rad/s am Gelenk
    warm: float = 80.0              # ab hier warnt der Wächter, °C
    hot: float = 100.0              # ab hier senkt er den Arm ab, bevor sich ein Motor selbst abschaltet, °C

    def by_can_id(self, can_id):
        for joint in self.joints:
            if joint.can_id == can_id:
                return joint
        return None


def default_path():
    """config/motoren.yaml next to the sources, or in the installed share directory."""
    local = Path(__file__).resolve().parents[1] / 'config' / 'motoren.yaml'
    if local.exists():
        return local
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('roboterarm_robstride')) / 'config' / 'motoren.yaml'


def load(path=None):
    raw = yaml.safe_load(Path(path or default_path()).read_text(encoding='utf-8'))
    joints = []
    for name, j in raw['joints'].items():
        if j['model'] not in PROFILES:
            raise ValueError(f'{name}: unknown motor model {j["model"]}')
        if j['direction'] not in (1, -1) or j['gear_ratio'] <= 0:
            raise ValueError(f'{name}: direction must be 1 or -1, gear_ratio positive')
        if not j['lower_deg'] < j['upper_deg']:
            raise ValueError(f'{name}: limits reversed')
        if not 0.0 < float(j['limit_torque']) <= PROFILES[j['model']].torque:
            raise ValueError(f'{name}: limit_torque must be above 0 and at most the torque range of the motor')
        joints.append(Joint(name, int(j['can_id']), j['model'], float(j['gear_ratio']), int(j['direction']),
                            float(j['position_offset']), math.radians(j['lower_deg']), math.radians(j['upper_deg']),
                            float(j['velocity']), float(j['effort']), float(j['kp']), float(j['kd']),
                            float(j['limit_torque']), math.radians(j.get('limit_margin_deg', raw['limit_margin_deg'])),
                            math.radians(j['hang_tol_deg']) if 'hang_tol_deg' in j else None,
                            name in raw['absenken']['gelenke']))
    ids = [j.can_id for j in joints]
    if len(set(ids)) != len(ids) or not all(1 <= i <= 127 for i in ids):
        raise ValueError('CAN ids must be unique and in 1..127')
    for j in joints:
        span = j.profile.position
        if not (-span <= j.motor_position(j.lower) <= span and -span <= j.motor_position(j.upper) <= span):
            raise ValueError(f'{j.name}: joint range does not fit the motor position range')
        if j.ambiguous and j.hang_tol is None:
            raise ValueError(f'{j.name}: moves over more than one motor turn and needs hang_tol_deg')
        ends = (j.motor_position(j.lower - j.limit_margin), j.motor_position(j.upper + j.limit_margin))
        if not j.ambiguous and max(abs(e) for e in ends) >= math.pi:
            raise ValueError(f'{j.name}: motor leaves -180..180 degrees, its angle is not unique after power-on. '
                             'Put position_offset near the middle of the range')
        if j.hang_tol is not None and not 0.0 < j.hang_tol < j.turn / 4:
            raise ValueError(f'{j.name}: hang_tol_deg must be above 0 and below a quarter of a motor turn')
    if int(raw['watchdog_ticks']) != 0:
        raise ValueError('watchdog_ticks must stay 0: otherwise the motors let go when the bus fails, and the arm falls')
    lowering, heat = raw['absenken'], raw['temperatur_c']
    if unknown := set(lowering['gelenke']) - {j.name for j in joints}:
        raise ValueError(f'absenken: unknown joints {sorted(unknown)}')
    if not 0.0 < lowering['drehzahl'] <= 0.5 or not 40.0 <= heat['warnung'] < heat['absenken'] <= 110.0:
        raise ValueError('absenken: drehzahl must be above 0 and at most 0.5 rad/s; temperatur_c: 40 <= warnung < '
                         'absenken <= 110, the motors switch themselves off from about 130 on')
    return ArmConfig(int(raw['host_id']), int(raw['reader_host_id']), int(raw['watchdog_ticks']),
                     math.radians(raw['limit_margin_deg']), tuple(joints), float(lowering['drehzahl']),
                     float(heat['warnung']), float(heat['absenken']))
