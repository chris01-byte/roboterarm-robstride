"""Packt den Tischtest mit allem, was er braucht, in eine Datei: die Module dieses Repos und pyserial (BSD).

    python3 tools/tischtest/packen.py tischtest.pyz
"""
import sys
import zipfile
from pathlib import Path

import serial

HIER = Path(__file__).resolve().parent
QUELLEN = HIER.parents[1] / 'src'
MODULE = ['roboterarm_robstride/roboterarm_robstride/' + n for n in ('__init__', 'protocol', 'reader', 'usb_board')] + \
         ['roboterarm_greifer/roboterarm_greifer/' + n for n in ('__init__', 'xl330')]


def packen(ziel):
    with zipfile.ZipFile(ziel, 'w', zipfile.ZIP_DEFLATED) as z:
        for name in ('__main__.py', 'anschluss.py', 'motor.py', 'servo.py', 'LIZENZ.pyserial.txt'):
            z.write(HIER / name, name)
        for modul in MODULE:
            z.write(QUELLEN / f'{modul}.py', modul.split('/', 1)[1] + '.py')
        paket = Path(serial.__file__).parent
        for datei in sorted(paket.rglob('*.py')):
            z.write(datei, 'serial/' + datei.relative_to(paket).as_posix())


if __name__ == '__main__':
    packen(sys.argv[1])
