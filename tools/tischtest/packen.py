"""Packt den Tischtest mit den Modulen, die er braucht, in eine Datei.

    python3 tools/tischtest/packen.py tischtest.pyz
"""
import sys
import zipfile
from pathlib import Path

HIER = Path(__file__).resolve().parent
QUELLEN = HIER.parents[1] / 'src'
MODULE = ['roboterarm_robstride/roboterarm_robstride/' + n for n in ('__init__', 'protocol', 'reader', 'usb_board')] + \
         ['roboterarm_greifer/roboterarm_greifer/' + n for n in ('__init__', 'xl330')]


def packen(ziel):
    with zipfile.ZipFile(ziel, 'w', zipfile.ZIP_DEFLATED) as z:
        for name in ('__main__', 'anschluss', 'motor', 'servo'):
            z.write(HIER / f'{name}.py', f'{name}.py')
        for modul in MODULE:
            z.write(QUELLEN / f'{modul}.py', modul.split('/', 1)[1] + '.py')


if __name__ == '__main__':
    packen(sys.argv[1])
