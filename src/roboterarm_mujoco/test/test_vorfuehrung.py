"""Die Vorführung ohne Fenster: Sie greift wirklich alle drei Gegenstände und verliert am Ende die Schachtel.

Braucht mujoco, xacro, numpy und scipy, kein ROS und keine Hardware. Ohne mujoco (Jetson) übersprungen.
"""
import pytest

pytest.importorskip('mujoco')

from roboterarm_mujoco import vorfuehrung  # noqa: E402


def test_ein_durchgang_hebt_jeden_gegenstand_und_verliert_nur_die_schachtel():
    welt = vorfuehrung.lade_welt()
    v = vorfuehrung.Vorfuehrung(welt)
    hub = dict.fromkeys(vorfuehrung.PLAETZE, 0.0)
    gehalten = set()

    def merken():
        if welt.held:
            gehalten.add(welt.held)
            hub[welt.held] = max(hub[welt.held], welt.unterkante(welt.held) - welt.szene.table_top_z)

    v.stand.bei_schritt = merken
    v.durchgang()
    assert gehalten == set(vorfuehrung.PLAETZE)
    assert min(hub.values()) > 0.06, hub
    assert {o.state for o in welt.objects.values()} == {'steht'}, 'am Ende stehen alle auf dem Tisch'
    for art, (x, y, _dreh) in vorfuehrung.PLAETZE.items():
        weg = ((welt.lage(art)[0, 3] - x) ** 2 + (welt.lage(art)[1, 3] - y) ** 2) ** 0.5
        assert weg < 0.005 if art != 'schachtel' else weg > 0.03, (art, weg)
    links, rechts = v.texte()
    assert len(links.split('\n')) == len(rechts.split('\n'))
