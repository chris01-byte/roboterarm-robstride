"""Der einzige Weg zum Bus für den Haltetest: Dieses Programm gibt einen Motor frei, aber nur zum Festhalten.

Fragen und Halt gehen immer durch. Schreiben lassen sich nur drei Werte, jeder mit genau einem Inhalt: Momentgrenze
GRENZE, Überwachung aus, Betriebsart 0. Freigabe und Sollwert gehen erst durch, wenn eine Person freigegeben hat, und nur für
die Stellung, in der der Motor da stand. Eine Bewegung lässt sich damit nicht befehlen.
"""
import math

from roboterarm_robstride import protocol as p

GRENZE = 1.0                    # mehr Moment bekommt der Motor nie, Nm am Abtrieb
KP, KD = 20.0, 1.0              # Feder und Dämpfung beim Halten: Nach 3 Grad steht er an der Grenze
BREMSE = 0.3                    # Dämpfung beim Bremsen, Nm s/rad: 1 Nm bei einer halben Umdrehung in der Sekunde
SPIEL = math.radians(1.0)       # so nah muss jeder Sollwert an der freigegebenen Stellung liegen
WERTE = {p.PARAM_LIMIT_TORQUE: GRENZE, p.PARAM_CAN_TIMEOUT: 0, p.PARAM_RUN_MODE: 0}


class Verboten(Exception):
    pass


class Haltsperre:
    def __init__(self, senden):
        self._senden, self.profil, self.stellung = senden, None, None
        self.sent = {}

    def freigeben(self, profil, stellung):
        """Eine anwesende Person hat freigegeben. stellung: Winkel des Motors jetzt, rad."""
        self.profil, self.stellung = profil, stellung

    def sperren(self):
        self.profil = self.stellung = None

    def _erlaubt(self, rahmen):
        if rahmen.type in (p.TYPE_GET_ID, p.TYPE_READ_PARAM):
            return True
        if rahmen.type == p.TYPE_STOP:
            return not any(rahmen.data)                             # Halt, der keinen Fehler löscht
        if rahmen.type == p.TYPE_WRITE_PARAM:
            index = int.from_bytes(rahmen.data[:2], 'little')
            return index in WERTE and rahmen == p.make_write_param(rahmen.destination, rahmen.area, index, WERTE[index])
        if self.stellung is None:
            return False
        if rahmen.type == p.TYPE_ENABLE:
            return not any(rahmen.data)
        if rahmen.type != p.TYPE_MOTION:
            return False
        s = p.decode_motion(rahmen, self.profil)
        steht = abs(s.velocity) < 1e-2 and abs(s.torque) < 1e-2
        return steht and s.kp <= KP + 0.01 and s.kd <= KD + 0.001 and \
            (s.kp == 0.0 or abs(s.position - self.stellung) <= SPIEL)

    def send(self, rahmen):
        if not self._erlaubt(rahmen):
            raise Verboten(f'Typ {rahmen.type} ({p.TYPE_NAMES.get(rahmen.type, "?")}) ist hier nicht erlaubt')
        self.sent[rahmen.type] = self.sent.get(rahmen.type, 0) + 1
        self._senden(rahmen)
