"""Gespräch mit der Person am Tisch, Messwerte sichern, Ergebnis zeigen. Für den Tischtest und das Einrichtprogramm."""
import json
import sys
import time

MARKE = {'gut': '  ok   ', 'schlecht': ' FEHLER', 'offen': ' offen '}


def _vorab_verwerfen():
    """Eine Antwort gilt erst, wenn die Frage dasteht. Am 25.12.2026 stand das „ja“ schon in der Wartezeit davor da."""
    if sys.stdin and sys.stdin.isatty():
        import termios              # nur macOS und Linux, wie diese Programme
        termios.tcflush(sys.stdin, termios.TCIFLUSH)


class Dialog:
    def sagen(self, text=''):
        print(text, flush=True)

    def weiter(self, text):
        _vorab_verwerfen()
        input(f'{text} [Enter] ')

    def frage(self, text, antworten):
        _vorab_verwerfen()
        while (antwort := input(f'{text} ').strip().lower()) not in tuple(antworten):
            print('Bitte ' + ' oder '.join(antworten) + ' eingeben.')
        return antwort

    # Was die Person tun soll. Wann sie fertig ist, sagt sie mit Enter (drehen) oder merkt das Programm selbst.

    def drehen(self, text, soll, ein=False):
        self.weiter(text)

    def bewegen(self, text, gelenk=None):
        self.sagen(text)

    def ausschalten(self, text):
        self.sagen(text)

    def einschalten(self, text):
        self.sagen(text)


def als_json(wert):
    """Rohbytes als Hex, Nummern der Werte als 0x...."""
    if isinstance(wert, dict):
        return {f'0x{k:04X}' if isinstance(k, int) else k: als_json(v) for k, v in wert.items()}
    if isinstance(wert, (list, tuple)):
        return [als_json(v) for v in wert]
    return wert.hex() if isinstance(wert, bytes) else wert


def ablage(ordner, name, **kopf):
    """Eine neue Datei für Messwerte und sichern(ergebnis), das sie schreibt."""
    datei = ordner / f'{time.strftime("%Y-%m-%d_%H%M%S")}_{name}.json'

    def sichern(ergebnis):
        ordner.mkdir(parents=True, exist_ok=True)
        inhalt = {**kopf, 'zeit': time.strftime('%Y-%m-%dT%H:%M:%S%z'), **als_json(ergebnis)}
        datei.write_text(json.dumps(inhalt, ensure_ascii=False, indent=1), encoding='utf-8')
    return datei, sichern


def zeigen(dialog, titel, zeilen):
    """Gibt das Ergebnis aus. True, wenn nichts schlecht ist."""
    dialog.sagen(f'\nErgebnis {titel}')
    for name, text, urteil in zeilen:
        dialog.sagen(f'[{MARKE[urteil]}] {name} {text}' if name.endswith('?') else f'[{MARKE[urteil]}] {name}: {text}')
    return not any(urteil == 'schlecht' for *_, urteil in zeilen)
