"""Nimmt jedes Python-Paket alle seine Dateien mit, wenn es installiert wird?

Aus dem Quellordner geht immer alles. In setup.py fehlte einmal config/abstellen.yaml: Auf dem Roboter hätte er nichts abgestellt
(Fund der L2-Sitzung, 29.12.2026).
"""
import runpy
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

PAKETE = sorted(p.parent for p in Path(__file__).resolve().parents[2].glob('*/setup.py'))


@pytest.mark.parametrize('paket', PAKETE, ids=lambda p: p.name)
def test_every_file_of_the_package_is_installed(paket, monkeypatch):
    gesagt = {}
    monkeypatch.setitem(sys.modules, 'setuptools', SimpleNamespace(setup=lambda **alles: gesagt.update(alles),
                                                                   find_packages=lambda **_: [paket.name]))
    monkeypatch.chdir(paket)
    runpy.run_path('setup.py')
    dabei = {datei for _, dateien in gesagt['data_files'] for datei in dateien}
    noetig = {str(p.relative_to(paket)) for ordner in ('config', 'launch', 'resource') for p in (paket / ordner).rglob('*') if p.is_file()}
    assert dabei >= noetig and all((paket / datei).is_file() for datei in dabei)
    module = {str(p.parent.relative_to(paket)).replace('/', '.') for p in (paket / paket.name).rglob('*.py')}
    assert set(gesagt['packages']) >= module
