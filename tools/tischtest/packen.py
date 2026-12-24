"""Packt eines der drei Programme für den Tisch in eine Datei, mit den Modulen dieses Repos und pyserial (BSD).

    python3 tools/tischtest/packen.py tischtest.pyz         nur lesen
    python3 tools/tischtest/packen.py einrichten.pyz        Motoren einrichten
    python3 tools/tischtest/packen.py haltetest.pyz         hält ein Motor ohne Bus? Mit höchstens 1 Nm

Eine Nummer hinter dem Namen ist erlaubt, zum Beispiel tischtest3.pyz.
"""
import sys
import zipfile
from pathlib import Path

import serial

REPO = Path(__file__).resolve().parents[2]
TISCH, EINRICHTEN, HALTEN = (REPO / 'tools' / name for name in ('tischtest', 'einrichten', 'haltetest'))
MOTOR, GREIFER = REPO / 'src/roboterarm_robstride', REPO / 'src/roboterarm_greifer'
GEMEINSAM = [(TISCH, 'dialog.py'), (TISCH, 'motor.py'), (TISCH, 'LIZENZ.pyserial.txt'),
             *((MOTOR, f'roboterarm_robstride/{n}.py') for n in ('__init__', 'anschluss', 'bruecke', 'protocol', 'reader', 'usb_board'))]
PROGRAMME = {
    'tischtest': [(TISCH, '__main__.py'), (TISCH, 'servo.py'), *GEMEINSAM,
                  *((GREIFER, f'roboterarm_greifer/{n}.py') for n in ('__init__', 'xl330'))],
    'einrichten': [*((EINRICHTEN, n) for n in ('__main__.py', 'schritte.py', 'sperre.py', 'gelenke.py')), *GEMEINSAM,
                   (MOTOR / 'config', 'motoren.yaml')],
    'haltetest': [*((HALTEN, n) for n in ('__main__.py', 'halten.py', 'haltsperre.py')), *GEMEINSAM],
}


def programm_zu(ziel):
    """Welches Programm in diese Datei gehört, nach ihrem Namen. None: keines."""
    name = Path(ziel).stem.rstrip('0123456789')
    return name if name in PROGRAMME else None


def packen(ziel, programm):
    with zipfile.ZipFile(ziel, 'w', zipfile.ZIP_DEFLATED) as z:
        for ordner, name in PROGRAMME[programm]:
            z.write(ordner / name, name)
        paket = Path(serial.__file__).parent
        for datei in sorted(paket.rglob('*.py')):
            z.write(datei, 'serial/' + datei.relative_to(paket).as_posix())


if __name__ == '__main__':
    if len(sys.argv) != 2 or programm_zu(sys.argv[1]) is None:
        sys.exit(__doc__)
    packen(sys.argv[1], programm_zu(sys.argv[1]))
