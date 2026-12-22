"""Zeichnet winkelscheibe.pdf: Papierring mit Gradteilung und Zeigerstreifen für den Tischtest. Braucht matplotlib.

    python3 tools/tischtest/winkelscheibe.py
"""
from pathlib import Path

import matplotlib
matplotlib.use('pdf')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, Polygon  # noqa: E402

AUSSEN, MITTE = 95.0, (105.0, 184.0)        # mm auf A4
DUNKEL, GRAU = '#111111', '#777777'

fig = plt.figure(figsize=(210 / 25.4, 297 / 25.4))
ax = fig.add_axes((0, 0, 1, 1), xlim=(0, 210), ylim=(0, 297), aspect='equal')
ax.axis('off')


def punkt(grad, r):
    """0° oben, gegen den Uhrzeigersinn."""
    w = np.radians(grad + 90)
    return MITTE[0] + r * np.cos(w), MITTE[1] + r * np.sin(w)


ax.add_patch(Circle(MITTE, AUSSEN, fill=False, lw=0.8, color=DUNKEL))
for grad in range(360):
    lang = 9 if grad % 10 == 0 else 6 if grad % 5 == 0 else 3.5
    (x1, y1), (x2, y2) = punkt(grad, AUSSEN), punkt(grad, AUSSEN - lang)
    ax.plot([x1, x2], [y1, y2], lw=0.7 if grad % 10 == 0 else 0.35, color=DUNKEL, solid_capstyle='butt')
    if grad % 10 == 0:
        haupt = grad % 90 == 0
        ax.text(*punkt(grad, AUSSEN - (16 if haupt else 13.5)), f'{grad}', ha='center', va='center', color=DUNKEL,
                fontsize=13 if haupt else 8, fontweight='bold' if haupt else 'normal')
for d in (50, 60, 70, 80, 90, 100):
    ax.add_patch(Circle(MITTE, d / 2, fill=False, lw=0.4, ls=(0, (6, 4)), color=GRAU))
    ax.text(*punkt(-60, d / 2), f'{d}', fontsize=6.5, ha='center', va='center', color=GRAU,
            bbox={'fc': 'white', 'ec': 'none', 'pad': 0.6})
ax.plot(*zip(punkt(0, 4), punkt(180, 4)), lw=0.4, color=GRAU)
ax.plot(*zip(punkt(90, 4), punkt(270, 4)), lw=0.4, color=GRAU)
bogen = np.linspace(20, 62, 40)
ax.plot(*np.array([punkt(g, 62) for g in bogen]).T, lw=1.4, color=DUNKEL)
spitze = [punkt(66, 62), punkt(61.5, 64.2), punkt(61.5, 59.8)]
ax.add_patch(Polygon(spitze, color=DUNKEL))
ax.text(*punkt(41, 68.5), 'in diese Richtung drehen', rotation=41, ha='center', va='center', fontsize=9, color=DUNKEL)

ax.text(105, 78, 'Innen an der gestrichelten Linie ausschneiden, die um den Motor passt (Durchmesser in mm).\n'
        'Den Ring am Gehäuse oder an der Zwinge festkleben. Er darf sich nicht mitdrehen.', ha='center', va='center',
        fontsize=9, linespacing=1.5, color=DUNKEL)
x0, y0, lang, halb = 50.0, 48.0, 92.0, 6.0
ax.add_patch(Polygon([(x0 - 12, y0 - halb), (x0 + lang - 10, y0 - halb), (x0 + lang, y0), (x0 + lang - 10, y0 + halb),
                      (x0 - 12, y0 + halb)], fill=False, lw=0.8, color=DUNKEL))
ax.plot([x0 - 12, x0 + lang], [y0, y0], lw=0.6, color=DUNKEL)
ax.plot([x0, x0], [y0 - halb, y0 + halb], lw=0.6, color=DUNKEL)
ax.text(105, 32, 'Zeiger: auf Pappe kleben und ausschneiden. Das Kreuz sitzt auf der Achse des Abtriebs,\n'
        'die Spitze zeigt auf die Gradteilung.', ha='center', va='center', fontsize=9, linespacing=1.5, color=DUNKEL)
ax.text(105, 14, 'Tischtest am Arm. Auf A4 mit 100 % drucken, je Motor einmal.', ha='center', fontsize=7.5, color=GRAU)
fig.savefig(Path(__file__).with_name('winkelscheibe.pdf'), metadata={'Title': 'Winkelscheibe Tischtest', 'CreationDate': None})
