"""Der einzige Weg zum Bus für das Einrichtprogramm.

Fragen und Halt gehen immer durch. Alles andere muss ein Schritt vorher erlauben, jede Nachricht einzeln. Erlauben
lassen sich nur fünf Dinge: CAN-Nummer, Nullpunkt, Zählung, Momentgrenze und Speichern. Freigabe, Sollwert, Baudrate
und Protokoll lassen sich nicht erlauben.
"""
from contextlib import contextmanager

from roboterarm_robstride import protocol as p

GROESSTE_GRENZE = max(profil.torque for profil in p.PROFILES.values())


class Verboten(Exception):
    pass


def harmlos(rahmen):
    """Fragen, und Halt, der keinen Fehler löscht."""
    return rahmen.type in (p.TYPE_GET_ID, p.TYPE_READ_PARAM) or (rahmen.type == p.TYPE_STOP and not any(rahmen.data))


def erlaubbar(rahmen):
    if rahmen.type == p.TYPE_SET_CAN_ID:
        return 1 <= rahmen.area >> 8 <= 127 and not any(rahmen.data)
    if rahmen.type in (p.TYPE_SET_ZERO, p.TYPE_SAVE):
        muster = p.make_set_zero if rahmen.type == p.TYPE_SET_ZERO else p.make_save
        return rahmen == muster(rahmen.destination, rahmen.area)
    if rahmen.type != p.TYPE_WRITE_PARAM:
        return False
    index = int.from_bytes(rahmen.data[:2], 'little')
    if index not in (p.PARAM_ZERO_STA, p.PARAM_LIMIT_TORQUE):
        return False
    wert = p.param_unpack(index, rahmen.data[4:])
    return rahmen == p.make_write_param(rahmen.destination, rahmen.area, index, wert) and \
        (wert in (0, 1) if index == p.PARAM_ZERO_STA else 0 < wert <= GROESSTE_GRENZE)


class Einrichtsperre:
    def __init__(self, senden):
        self._senden, self._frei = senden, None
        self.sent = {}

    @contextmanager
    def erlaubt(self, rahmen):
        """Lässt genau diese Nachricht durch, solange der Block läuft."""
        if not erlaubbar(rahmen):
            raise Verboten(f'Typ {rahmen.type} ({p.TYPE_NAMES.get(rahmen.type, "?")}) lässt sich nicht erlauben')
        self._frei = rahmen
        try:
            yield
        finally:
            self._frei = None

    def send(self, rahmen):
        if not harmlos(rahmen) and rahmen != self._frei:
            raise Verboten(f'Typ {rahmen.type} ({p.TYPE_NAMES.get(rahmen.type, "?")}) ist gerade nicht erlaubt')
        self.sent[rahmen.type] = self.sent.get(rahmen.type, 0) + 1
        self._senden(rahmen)
