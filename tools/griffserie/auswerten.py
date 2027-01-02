#!/usr/bin/env python3
"""Zählt die Teile der Griffserie C6 zusammen.

    python3 tools/griffserie/auswerten.py --griffe 90 --fehlerfaelle 9 teil_1.json teil_2.json …

Bestanden ist sie, wenn alle Griffe da sind, mindestens 90 % davon gelingen, jeder misslungene im Halt endet, der Arm nirgends anstößt
und jeder Fehlerfall so ausgeht wie verlangt. Die Teile schreibt ablauf_serie.py (roboterarm_bringup).
"""
import argparse
import json
import sys
from pathlib import Path

MINDESTENS = 0.90
ARTEN = ('dose', 'becher', 'schachtel')


def lesen(dateien):
    """(Griffe nach Nummer, Fehlerfälle) aus allen Teilen."""
    griffe, faelle = {}, []
    for datei in dateien:
        teil = json.loads(Path(datei).read_text(encoding='utf-8'))
        griffe.update({g['nr']: g for g in teil.get('griffe', ())})
        faelle += teil.get('fehlerfaelle', ())
    return dict(sorted(griffe.items())), faelle


def urteil(griffe, faelle, wie_viele, faelle_verlangt):
    """Was nicht stimmt, als Liste von Sätzen. Leer: bestanden."""
    gut, mangel = sum(g['bestanden'] for g in griffe.values()), []
    if len(griffe) < wie_viele:
        fehlt = sorted(set(range(1, wie_viele + 1)) - set(griffe))
        mangel.append(f'{len(fehlt)} Griffe fehlen: {", ".join(map(str, fehlt))}')
    if gut < MINDESTENS * wie_viele:
        mangel.append(f'{gut} von {wie_viele} Griffen gelingen, verlangt sind {MINDESTENS:.0%}')
    mangel += [f'Griff {nr} endet nicht im Halt' for nr, g in griffe.items() if not g['bestanden'] and not g.get('halt')]
    mangel += [f'Griff {nr}: {stoss}' for nr, g in griffe.items() for stoss in g.get('stoesse', ())]
    if len(faelle) < faelle_verlangt:
        mangel.append(f'{len(faelle)} von {faelle_verlangt} Fehlerfällen gelaufen')
    mangel += [f'Fehlerfall {f["fall"]} ({f["art"]}) geht anders aus: {"; ".join(f.get("gruende", ())) or "ohne Grund"}'
               for f in faelle if not f['bestanden']]
    return mangel


def tabelle(griffe):
    """Markdown: gelungene Griffe je Art und Platz, und woran die anderen scheiterten."""
    plaetze = sorted({g['platz'] for g in griffe.values()})
    zeilen = ['| | ' + ' | '.join(f'P{p}' for p in plaetze) + ' | zusammen |', '| --- |' + ' --- |' * (len(plaetze) + 1)]
    for art in ARTEN:
        je = [[g['bestanden'] for g in griffe.values() if g['art'] == art and g['platz'] == p] for p in plaetze]
        alle = [b for z in je for b in z]
        if alle:
            zeilen.append(f'| {art} | ' + ' | '.join(f'{sum(z)}/{len(z)}' for z in je) + f' | {sum(alle)}/{len(alle)} |')
    lage = [g['messung_mm'] for g in griffe.values() if 'messung_mm' in g]
    if lage:
        zeilen += ['', f'Lage gemessen: im Mittel {sum(lage) / len(lage):.1f} mm daneben, höchstens {max(lage):.1f} mm. '
                       f'Blicke je Griff: {sum(g.get("blicke", 0) for g in griffe.values()) / len(griffe):.1f}.']
    schlecht = [f'- Griff {nr}, {g["art"]}, Platz {g["platz"]}: {"; ".join([*g.get("gruende", ()), *g.get("stoesse", ())]) or "ohne Grund"}'
                for nr, g in griffe.items() if not g['bestanden']]
    return '\n'.join(zeilen + ([''] + schlecht if schlecht else []))


def main():
    parser = argparse.ArgumentParser(description='Zählt die Teile der Griffserie zusammen')
    parser.add_argument('dateien', nargs='*')
    parser.add_argument('--griffe', type=int, default=90)
    parser.add_argument('--fehlerfaelle', type=int, default=0)
    args = parser.parse_args()
    griffe, faelle = lesen(args.dateien)
    mangel = urteil(griffe, faelle, args.griffe, args.fehlerfaelle)
    print(f'## {sum(g["bestanden"] for g in griffe.values())} von {args.griffe} Griffen gelingen\n')
    print(tabelle(griffe))
    if faelle:
        print(f'\nFehlerfälle: {sum(f["bestanden"] for f in faelle)} von {len(faelle)} gehen aus wie verlangt.')
    print('\n' + ('**Bestanden.**' if not mangel else '**Nicht bestanden:**\n\n' + '\n'.join(f'- {m}' for m in mangel)))
    return 1 if mangel else 0


if __name__ == '__main__':
    sys.exit(main())
