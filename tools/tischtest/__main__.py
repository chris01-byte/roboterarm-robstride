"""Tischtest: Motor oder Servo nur lesen. Gibt nichts frei und verstellt nichts.

    python3 tools/tischtest                 fragt, was angeschlossen ist
    python3 tools/tischtest rs02            oder gleich: rs02, rs00, xl330

    python3 tools/tischtest rs02 --kurz     ohne Rückfragen, nur lesen, was im Stand geht

Läuft unter macOS und Linux, ohne ROS. Braucht pyserial, in tischtest.pyz steckt es schon. Anleitung:
tools/tischtest/README.md
"""
import argparse
import json
import sys
import time
from pathlib import Path

HIER = Path(__file__).resolve().parent
for ordner in (HIER, *(HIER.parents[1] / 'src' / paket for paket in ('roboterarm_robstride', 'roboterarm_greifer'))):
    sys.path.insert(0, str(ordner))

try:
    import serial  # noqa: F401
except ImportError:
    sys.exit('Das Paket pyserial fehlt (Ubuntu: sudo apt install python3-serial). In tischtest.pyz steckt es schon drin.')

import anschluss as a  # noqa: E402
import motor as m  # noqa: E402
import servo as s  # noqa: E402
from roboterarm_robstride import usb_board  # noqa: E402

GERAETE = {'rs02': 'Motor RS02', 'rs00': 'Motor RS00', 'xl330': 'Servo Dynamixel XL330'}
MARKE = {'gut': '  ok   ', 'schlecht': ' FEHLER', 'offen': ' offen '}


class Dialog:
    """Gespräch mit der Person am Tisch."""

    def sagen(self, text=''):
        print(text, flush=True)

    def weiter(self, text):
        input(f'{text} [Enter] ')

    def frage(self, text, antworten):
        while (antwort := input(f'{text} ').strip().lower()) not in tuple(antworten):
            print('Bitte ' + ' oder '.join(antworten) + ' eingeben.')
        return antwort

    def drehen(self, text, soll, ein=False):
        self.weiter(text)

    def ausschalten(self, text):
        self.sagen(text)


def als_json(wert):
    """Rohbytes als Hex, Nummern der Werte als 0x...."""
    if isinstance(wert, dict):
        return {f'0x{k:04X}' if isinstance(k, int) else k: als_json(v) for k, v in wert.items()}
    if isinstance(wert, (list, tuple)):
        return [als_json(v) for v in wert]
    return wert.hex() if isinstance(wert, bytes) else wert


def main(argv=None, dialog=None):
    ap = argparse.ArgumentParser(prog='tools/tischtest', description='Motor oder Servo am Tisch nur lesen.')
    ap.add_argument('geraet', nargs='?', choices=GERAETE)
    ap.add_argument('--kurz', action='store_true', help='ohne Rückfragen, nur lesen, was im Stand geht')
    ap.add_argument('--anschluss', help='zum Beispiel /dev/ttyUSB0; sonst sucht das Programm selbst')
    ap.add_argument('--ordner', type=Path, default=Path.home() / 'tischtest', help='Ziel der Messwerte')
    args = ap.parse_args(argv)
    dialog = dialog or Dialog()
    dialog.sagen('Tischtest: nur lesen. Das Programm gibt nichts frei und verstellt nichts.\n')
    if not args.geraet:
        namen = list(GERAETE)
        for nr, name in enumerate(namen, 1):
            dialog.sagen(f'  {nr}  {GERAETE[name]}')
        args.geraet = namen[int(dialog.frage('Was ist angeschlossen? Nummer:', '123')) - 1]
        dialog.sagen()
    datei = args.ordner / f'{time.strftime("%Y-%m-%d_%H%M%S")}_{args.geraet}.json'

    def sichern(ergebnis):
        args.ordner.mkdir(parents=True, exist_ok=True)
        inhalt = {'geraet': args.geraet, 'zeit': time.strftime('%Y-%m-%dT%H:%M:%S%z'), **als_json(ergebnis)}
        datei.write_text(json.dumps(inhalt, ensure_ascii=False, indent=1), encoding='utf-8')
    try:
        if args.geraet == 'xl330':
            geraet = args.anschluss or a.suche(a.SERVO_CHIPS, 'Adapter für den Servo')
            ergebnis = s.ablauf(geraet, dialog, sichern, args.kurz)
        else:
            def oeffnen():
                return a.Anschluss(args.anschluss or a.suche(a.BOARD_CHIPS, 'RobStride-Board'), usb_board.BAUD)
            motor = m.Motor(oeffnen)
            try:
                ergebnis = m.ablauf(motor, args.geraet.upper(), dialog, sichern, args.kurz)
            finally:
                motor.anschluss.schliessen()
    except (a.AnschlussFehler, m.KeineAntwort) as fehler:
        dialog.sagen(f'\n{fehler}' if isinstance(fehler, a.AnschlussFehler) else
                     '\nDer Motor hat aufgehört zu antworten. Netzteil und Stecker prüfen, dann neu starten.')
        ergebnis = None
    except (KeyboardInterrupt, EOFError):
        dialog.sagen('\nAbgebrochen.')
        ergebnis = None
    if ergebnis is None:
        if datei.exists():
            dialog.sagen(f'Bis hier gesichert: {datei}')
        return 1
    dialog.sagen(f'\nErgebnis {GERAETE[args.geraet]}')
    for name, text, urteil in ergebnis['zeilen']:
        dialog.sagen(f'[{MARKE[urteil]}] {name} {text}' if name.endswith('?') else f'[{MARKE[urteil]}] {name}: {text}')
    dialog.sagen(f'\nGespeichert: {datei}\nSchick Claude diese Datei.')
    dialog.sagen(s.NACHHER if args.geraet == 'xl330' else 'Schalte jetzt das Netzteil aus.')
    return 1 if any(urteil == 'schlecht' for *_, urteil in ergebnis['zeilen']) else 0


if __name__ == '__main__':
    sys.exit(main())
