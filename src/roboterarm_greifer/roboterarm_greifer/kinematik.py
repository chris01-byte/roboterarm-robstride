"""Kinematik und Kraft des 85-mm-Greifers mit DYNAMIXEL XL330-M077-T. Ohne ROS.

Quelle der Maße: HomeMy-Repo, Branch claude/robotergreifer, Commit 1aedb9a,
hardware/gripper/85mm-xl330/Skripte/greifer_modell.py (Funktion pose) und
analyse.py (Kraftrechnung). Die Zahlen sind von dort übernommen, die Rechnung ist
hier neu geschrieben. Ändert sich der Greifer, gehört die neue Quelle hierher.

Antrieb: Servo -> Spindel Tr8x2 -> Mutternschlitten -> Koppeln -> Winkelhebel am
inneren Lenker -> Parallelogramm. Die Finger bleiben parallel, die Spitzen heben
sich beim Öffnen auf einem Kreisbogen.

s = Weg je Finger ab geschlossen in mm. Die Öffnung zwischen den Pads ist 2 s.
Nach außen gibt das Modul Meter, Newton und Ampere.
"""
import math

# --- Gestänge (mm), aus greifer_modell.py
L = 48.0                    # Lenkerlänge innen = außen
AI = (20.5, 0.0)            # innerer Gestell-Drehpunkt
RL = 14.0                   # Hebelarm am inneren Lenker
PSI_M = math.pi             # Hebelrichtung in Hubmitte
P_LUG = 9.5                 # x der Koppel-Anlenkung am Schlitten
R_ROD = 13.5                # Koppellänge
XB_C = 7.9                  # x des inneren Fingergelenks bei geschlossenem Greifer
TRAVEL = 42.5               # Hub je Finger, 85 mm Öffnung
S_MIN_MECH = -2.5           # Pads drücken sich zusammen
S_STOP = 45.5               # Endanschlag AUF: Außenlenker liegt am Gehäuse an
FINGER_LEN = 48.0           # Fingerspitze unter dem inneren Fingergelenk
PAD_Z0, PAD_Z1 = -46.0, -10.0   # Pad unter dem Fingergelenk
S_HALF = TRAVEL / 2         # so steht der Greifer im Armmodell (gemessen: Spalt 42,5 bis 42,9 mm)

TH_C = math.asin((XB_C - AI[0]) / L)
TH_O = math.asin((XB_C + TRAVEL - AI[0]) / L)
GAMMA = PSI_M + math.pi / 2 - 0.5 * (TH_C + TH_O)

# --- Spindel und Servo, aus analyse.py
PITCH = 2.0                 # mm je Umdrehung, Tr8x2
TICKS = 4096                # je Umdrehung
KT = 0.146                  # Nm/A, XL330-M077 bei 5 V
T_STALL = 0.215             # Nm
I_STALL = 1.47              # A
W0 = 383.0                  # U/min ohne Last
ETA_SPINDLE = 0.463         # Wirkungsgrad der Spindel im Stand (Reibwert 0,10)
ETA_LINK = 0.90             # Gelenke und Führung


def theta(s):
    return math.asin((XB_C + s - AI[0]) / L)


def joint_z(s):
    """Höhe des inneren Fingergelenks über dem Gestell-Drehpunkt (mm, negativ = darunter)."""
    return AI[1] - L * math.cos(theta(s))


def nut(s):
    """Höhe der Spindelmutter (mm). Sie steigt beim Schließen."""
    th = theta(s)
    psi = th - math.pi / 2 + GAMMA
    ex, ez = AI[0] + RL * math.cos(psi), AI[1] + RL * math.sin(psi)
    return ez + math.sqrt(R_ROD ** 2 - (P_LUG - ex) ** 2)


def s_from_nut(c):
    """Weg je Finger zur Mutterhöhe c, durch Halbieren. Die Mutterhöhe fällt mit s."""
    lo, hi = S_MIN_MECH - 1.0, S_STOP + 1.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if nut(mid) > c:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def ratio(s, h=1e-3):
    """Mutterweg je Fingerweg, dimensionslos."""
    return -(nut(s + h) - nut(s - h)) / (2 * h)


def turns_from_stop(s):
    """Servo-Umdrehungen vom Anschlag AUF bis zur Stellung s, positiv in Richtung zu."""
    return (nut(s) - nut(S_STOP)) / PITCH


def s_from_turns(turns):
    return s_from_nut(nut(S_STOP) + turns * PITCH)


def opening(s):
    """Öffnung zwischen den Pads in m."""
    return 2 * s / 1000.0


def s_of_opening(width):
    return width * 1000.0 / 2


def pad_shift(s):
    """Wie weit die Padmitte gegenüber dem halb offenen Greifer zum Handgelenk hin wandert, in m.

    Beim Öffnen hebt sie sich, beim Schließen senkt sie sich. In Greifrichtung
    gesehen liegt die Padmitte also bei z = -pad_shift(s).
    """
    return (joint_z(s) - joint_z(S_HALF)) / 1000.0


def tip_rise(steps=200):
    """Höhenunterschied der Fingerspitze über den ganzen Hub, m.

    Am tiefsten steht sie bei etwa 25 mm Öffnung, wo der Lenker senkrecht hängt.
    """
    z = [joint_z(TRAVEL * i / steps) for i in range(steps + 1)]
    return (max(z) - min(z)) / 1000.0


def force_per_finger(current, s):
    """Greifkraft je Finger im Stand bei Strom current (A), N."""
    torque = KT * max(0.0, current)
    axial = 2 * math.pi * ETA_SPINDLE * torque / (PITCH * 1e-3)
    return axial * ratio(s) / 2 * ETA_LINK


def current_for_force(force, s):
    """Strom (A), der im Stand die Kraft force je Finger ergibt."""
    return force / force_per_finger(1.0, s)
