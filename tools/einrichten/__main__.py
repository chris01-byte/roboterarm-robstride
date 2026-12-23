"""RobStride-Motoren einrichten: CAN-Nummer, Zählung, Nullpunkt. Gibt keinen Motor frei.

    python3 tools/einrichten                    fragt, was zu tun ist
    python3 tools/einrichten nummer J2          ein Motor allein am Tisch: Nummer und Zählung
    python3 tools/einrichten nullpunkt          der hängende Arm: Zuordnung, Drehrichtung, Nullpunkt
    python3 tools/einrichten nullpunkt J5       nur dieses Gelenk
    python3 tools/einrichten pruefen            nur lesen, was am Bus steckt
    python3 tools/einrichten zurueck DATEI      Nummer und Zählung wie vor dem Einrichten

Für den linken Arm mit --links. Läuft unter macOS und Linux, ohne ROS. Braucht pyserial, in einrichten.pyz steckt es
schon. Anleitung: tools/einrichten/README.md
"""
import argparse
import json
import sys
from pathlib import Path

HIER = Path(__file__).resolve().parent
for ordner in (HIER, HIER / '../tischtest', HIER / '../../src/roboterarm_robstride'):
    sys.path.insert(0, str(ordner))

try:
    import serial  # noqa: F401
except ImportError:
    sys.exit('Das Paket pyserial fehlt (Ubuntu: sudo apt install python3-serial). In einrichten.pyz steckt es schon drin.')

import motor as m  # noqa: E402
import schritte as s  # noqa: E402
from dialog import Dialog, ablage, zeigen  # noqa: E402
from gelenke import lade  # noqa: E402
from roboterarm_robstride import anschluss as a  # noqa: E402
from roboterarm_robstride import usb_board  # noqa: E402

AKTIONEN = {'nummer': 'Einen Motor am Tisch nummerieren', 'nullpunkt': 'Am hängenden Arm den Nullpunkt setzen',
            'pruefen': 'Nur lesen, was am Bus steckt', 'zurueck': 'Nummer und Zählung zurückstellen'}


def gelenknamen(namen, gelenke):
    """'j2', '2' und 'arm_j2' meinen J2."""
    namen = ['J' + name.lower().removeprefix('arm_').removeprefix('j') for name in namen]
    if unbekannt := [name for name in namen if name not in gelenke]:
        raise s.Abbruch(f'{unbekannt[0]} gibt es nicht, nur {", ".join(gelenke)}.')
    return [g for name, g in gelenke.items() if name in namen]


def main(argv=None, dialog=None):
    ap = argparse.ArgumentParser(prog='tools/einrichten', description='RobStride-Motoren einrichten, ohne Freigabe.')
    ap.add_argument('aktion', nargs='?', choices=AKTIONEN)
    ap.add_argument('was', nargs='*', help='nummer: ein Gelenk (J1 bis J6). nullpunkt: Gelenke, sonst alle. zurueck: Datei')
    ap.add_argument('--links', action='store_true', help='linker Arm: Nummern 11 bis 16 statt 1 bis 6')
    ap.add_argument('--ja', action='store_true', help='nummer und zurueck ohne Rückfrage')
    ap.add_argument('--anschluss', help='zum Beispiel /dev/ttyUSB0; sonst sucht das Programm selbst')
    ap.add_argument('--ordner', type=Path, default=Path.home() / 'einrichten', help='Ziel der Dateien')
    args = ap.parse_args(argv)
    dialog = dialog or Dialog()
    dialog.sagen('Motoren einrichten. Das Programm gibt keinen Motor frei.\n')
    bus = datei = None

    def oeffnen():
        return a.Anschluss(args.anschluss or a.suche(a.BOARD_CHIPS, 'RobStride-Board'), usb_board.BAUD)
    try:
        if not args.aktion:
            namen = list(AKTIONEN)[:3]
            for nr, name in enumerate(namen, 1):
                dialog.sagen(f'  {nr}  {AKTIONEN[name]}')
            args.aktion = namen[int(dialog.frage('Was möchtest du tun? Nummer:', '123')) - 1]
            if args.aktion != 'pruefen':
                args.links = dialog.frage('Rechter oder linker Arm? (r/l)', 'rl') == 'l'
        gelenke, takte = lade(args.links)
        if args.aktion == 'nummer' and not args.was:
            args.was = [dialog.frage('Für welches Gelenk? (J1 bis J6)', [name.lower() for name in gelenke])]
        if args.aktion in ('nummer', 'zurueck') and len(args.was) != 1:
            raise s.Abbruch(f'„{args.aktion}“ braucht genau eine Angabe, siehe --help.')
        wahl = gelenknamen(args.was, gelenke) if args.aktion in ('nummer', 'nullpunkt') else []
        name = '_'.join([args.aktion, *(g.name for g in wahl), *(['links'] if args.links else [])])
        datei, sichern = ablage(args.ordner, name, aktion=args.aktion, arm='links' if args.links else 'rechts')

        if args.aktion == 'pruefen':
            bus = m.Motor(oeffnen, absender=s.ABSENDER)             # mit der Lesesperre, kann nur fragen
            ergebnis = s.pruefen(bus, [*lade()[0].values(), *lade(True)[0].values()], dialog, sichern)
        elif args.aktion == 'zurueck':
            alt = json.loads(Path(args.was[0]).read_text(encoding='utf-8'))
            if alt.get('aktion') != 'nummer':
                raise s.Abbruch('Zurückstellen geht nur mit einer Datei von „nummer“. Einen Nullpunkt setzt du neu.')
            bus = s.Bus(oeffnen)
            ergebnis = s.zurueck(bus, alt, takte, dialog, sichern, not args.ja)
        elif args.aktion == 'nummer':
            dialog.sagen(f'{wahl[0].name} am {"linken" if args.links else "rechten"} Arm: {wahl[0].typ} mit der '
                         f'Nummer {wahl[0].nummer}\n')
            bus = s.Bus(oeffnen)
            ergebnis = s.nummer(bus, wahl[0], takte, dialog, sichern, not args.ja)
        else:
            bus = s.Bus(oeffnen)
            ergebnis = s.nullpunkt(bus, wahl or list(gelenke.values()), list(gelenke.values()), takte, dialog, sichern)
    except (a.AnschlussFehler, s.Abbruch, OSError) as fehler:
        dialog.sagen(f'\n{fehler}')
        ergebnis = None
    except m.KeineAntwort:
        dialog.sagen(f'\nMotor {bus.nummer} hat aufgehört zu antworten. Strom und Stecker prüfen, dann neu starten.')
        ergebnis = None
    except (KeyboardInterrupt, EOFError):
        dialog.sagen('\nAbgebrochen. Was noch nicht gespeichert war, ist nach Aus- und Einschalten weg.')
        ergebnis = None
    finally:
        if bus:
            bus.anschluss.schliessen()
    if ergebnis is None:
        if datei and datei.exists():
            dialog.sagen(f'Die alten Werte liegen in {datei}')
        return 1

    gut = zeigen(dialog, f'„{args.aktion}“', ergebnis['zeilen'])
    seite = 'links' if args.links else 'rechts'
    danach = {'nummer': f'Kleb ein Schild „{wahl[0].name if wahl else ""} {seite}“ auf den Motor. Schalte das Netzteil aus, '
                        'bevor du den nächsten ansteckst.',
              'nullpunkt': 'Dreh die Kamera wieder nach innen.',
              'pruefen': 'Hängt der Arm mit der Kamera innen, müssen alle sechs etwa 0° melden.'}
    if gut and args.aktion in danach:
        dialog.sagen('\n' + danach[args.aktion])
    dialog.sagen(f'\nGespeichert: {datei}\nSchick Claude diese Datei.')
    return 0 if gut else 1


if __name__ == '__main__':
    sys.exit(main())
