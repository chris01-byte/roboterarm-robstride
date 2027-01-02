"""Zählt die Auswertung der Griffserie richtig, und fällt ihr auf, was nicht stimmt?"""
import json
import subprocess
import sys
from pathlib import Path

import pytest

HIER = Path(__file__).resolve().parents[1]


def griff(nr, gut=True, **mehr):
    return {'nr': nr, 'platz': (nr - 1) // 3 % 10 + 1, 'art': ('dose', 'becher', 'schachtel')[(nr - 1) % 3], 'bestanden': gut,
            'gruende': [] if gut else ['den Weg zu einem Griff gesehen und geplant: kein Weg'], 'stoesse': [], 'messung_mm': 1.0,
            'blicke': 4} | ({} if gut else {'halt': True}) | mehr


def auswerten(tmp_path, griffe, faelle=(), verlangt=0):
    dateien = []
    for teil in range(3):
        dateien.append(tmp_path / f'teil_{teil}.json')
        dateien[-1].write_text(json.dumps({'griffe': griffe[teil::3], 'fehlerfaelle': list(faelle) if teil == 0 else []}), encoding='utf-8')
    r = subprocess.run([sys.executable, str(HIER / 'auswerten.py'), '--griffe', '90', '--fehlerfaelle', str(verlangt), *map(str, dateien)],
                       capture_output=True, text=True, check=False)
    return r.returncode, r.stdout


@pytest.mark.parametrize('schlecht, bestanden', [(0, True), (9, True), (10, False)])
def test_nine_of_ten_are_enough(tmp_path, schlecht, bestanden):
    code, text = auswerten(tmp_path, [griff(n, n > schlecht) for n in range(1, 91)])
    assert (code == 0) == bestanden and f'{90 - schlecht} von 90' in text and ('**Bestanden.**' in text) == bestanden
    assert text.count('- Griff') == schlecht


def test_a_missing_part_does_not_pass_unnoticed(tmp_path):
    code, text = auswerten(tmp_path, [griff(n) for n in range(1, 91) if n % 9 != 4])
    assert code == 1 and '10 Griffe fehlen: 4, 13, 22' in text


@pytest.mark.parametrize('mehr, satz', [({'gut': False, 'halt': False}, 'Griff 7 endet nicht im Halt'),
                                        ({'stoesse': ['arm_link6 an tisch mit 12 N']}, 'Griff 7: arm_link6 an tisch mit 12 N')])
def test_one_grasp_that_ends_badly_is_one_too_many(tmp_path, mehr, satz):
    code, text = auswerten(tmp_path, [griff(n, **(mehr if n == 7 else {})) for n in range(1, 91)])
    assert code == 1 and satz in text


def test_every_case_of_failure_has_to_end_as_asked(tmp_path):
    alle, gut = [griff(n) for n in range(1, 91)], [{'fall': 'nicht_gefunden', 'art': 'dose', 'bestanden': True, 'gruende': []}]
    assert auswerten(tmp_path, alle, gut, 1)[0] == 0
    code, text = auswerten(tmp_path, alle, gut, 2)
    assert code == 1 and '1 von 2 Fehlerfällen gelaufen' in text
    code, text = auswerten(tmp_path, alle, [gut[0] | {'bestanden': False, 'gruende': ['gemeldet: zugestellt']}], 1)
    assert code == 1 and 'nicht_gefunden (dose) geht anders aus: gemeldet: zugestellt' in text
