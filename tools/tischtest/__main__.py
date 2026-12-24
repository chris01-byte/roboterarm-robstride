"""Tischtest: Motor oder Servo nur lesen. Gibt nichts frei und verstellt nichts.

    python3 tools/tischtest                 fragt, was angeschlossen ist
    python3 tools/tischtest rs02            oder gleich: rs02, rs00, xl330

    python3 tools/tischtest rs02 --kurz     ohne Rückfragen, nur lesen, was im Stand geht
    python3 tools/tischtest rs02 --last     ohne Rückfragen, nur die Dauerlast am Board

Läuft unter macOS und Linux, ohne ROS. Braucht pyserial, in tischtest.pyz steckt es schon. Anleitung:
tools/tischtest/README.md
"""
import argparse
import sys
from pathlib import Path

HIER = Path(__file__).resolve().parent
for ordner in (HIER, *(HIER.parents[1] / 'src' / paket for paket in ('roboterarm_robstride', 'roboterarm_greifer'))):
    sys.path.insert(0, str(ordner))

try:
    import serial  # noqa: F401
except ImportError:
    sys.exit('Das Paket pyserial fehlt (Ubuntu: sudo apt install python3-serial). In tischtest.pyz steckt es schon drin.')

import motor as m  # noqa: E402
import servo as s  # noqa: E402
from dialog import Dialog, ablage, zeigen  # noqa: E402
from roboterarm_robstride import anschluss as a  # noqa: E402
from roboterarm_robstride import usb_board  # noqa: E402

GERAETE = {'rs02': 'Motor RS02', 'rs00': 'Motor RS00', 'xl330': 'Servo Dynamixel XL330'}


def main(argv=None, dialog=None):
    ap = argparse.ArgumentParser(prog='tools/tischtest', description='Motor oder Servo am Tisch nur lesen.')
    ap.add_argument('geraet', nargs='?', choices=GERAETE)
    ap.add_argument('--kurz', action='store_true', help='ohne Rückfragen, nur lesen, was im Stand geht')
    ap.add_argument('--last', action='store_true', help='ohne Rückfragen, nur die Dauerlast am Board (Motoren)')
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
    datei, sichern = ablage(args.ordner, args.geraet, geraet=args.geraet)
    try:
        if args.geraet == 'xl330':
            geraet = args.anschluss or a.suche(a.SERVO_CHIPS, 'Adapter für den Servo')
            ergebnis = s.ablauf(geraet, dialog, sichern, args.kurz)
        else:
            def oeffnen():
                return a.Anschluss(args.anschluss or a.suche(a.BOARD_CHIPS, 'RobStride-Board'), usb_board.BAUD)
            motor = m.Motor(oeffnen)
            try:
                ergebnis = m.ablauf(motor, args.geraet.upper(), dialog, sichern, args.kurz, args.last)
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
    gut = zeigen(dialog, GERAETE[args.geraet], ergebnis['zeilen'])
    dialog.sagen(f'\nGespeichert: {datei}\nSchick Claude diese Datei.')
    dialog.sagen(s.NACHHER if args.geraet == 'xl330' else 'Schalte jetzt das Netzteil aus.')
    return 0 if gut else 1


if __name__ == '__main__':
    sys.exit(main())
