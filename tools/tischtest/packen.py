"""Packt eines der beiden Programme für den Tisch in eine Datei, mit den Modulen dieses Repos und pyserial (BSD).

    python3 tools/tischtest/packen.py tischtest.pyz         nur lesen
    python3 tools/tischtest/packen.py einrichten.pyz        Motoren einrichten
"""
import sys
import zipfile
from pathlib import Path

import serial

REPO = Path(__file__).resolve().parents[2]
TISCH, EINRICHTEN = REPO / 'tools/tischtest', REPO / 'tools/einrichten'
MOTOR, GREIFER = REPO / 'src/roboterarm_robstride', REPO / 'src/roboterarm_greifer'
GEMEINSAM = [(TISCH, 'anschluss.py'), (TISCH, 'dialog.py'), (TISCH, 'motor.py'), (TISCH, 'LIZENZ.pyserial.txt'),
             *((MOTOR, f'roboterarm_robstride/{n}.py') for n in ('__init__', 'protocol', 'reader', 'usb_board'))]
PROGRAMME = {
    'tischtest': [(TISCH, '__main__.py'), (TISCH, 'servo.py'), *GEMEINSAM,
                  *((GREIFER, f'roboterarm_greifer/{n}.py') for n in ('__init__', 'xl330'))],
    'einrichten': [*((EINRICHTEN, n) for n in ('__main__.py', 'schritte.py', 'sperre.py', 'gelenke.py')), *GEMEINSAM,
                   (MOTOR / 'config', 'motoren.yaml')],
}


def packen(ziel, programm):
    with zipfile.ZipFile(ziel, 'w', zipfile.ZIP_DEFLATED) as z:
        for ordner, name in PROGRAMME[programm]:
            z.write(ordner / name, name)
        paket = Path(serial.__file__).parent
        for datei in sorted(paket.rglob('*.py')):
            z.write(datei, 'serial/' + datei.relative_to(paket).as_posix())


if __name__ == '__main__':
    if len(sys.argv) != 2 or Path(sys.argv[1]).stem not in PROGRAMME:
        sys.exit(__doc__)
    packen(sys.argv[1], Path(sys.argv[1]).stem)
