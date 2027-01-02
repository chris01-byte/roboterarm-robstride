# Griffserie

Die Serie C6 des Masterplans auf viele Rechner verteilt: Dose, Becher und Schachtel an zehn Plätzen, je dreimal, mit Bahnplanung und Kontaktphysik, dazu die Fehlerfälle. Nur Simulation, kein Motor ist beteiligt.

| Datei | Inhalt |
| --- | --- |
| `lauf.sh` | Startet die Simulation und [`ablauf_serie.py`](../../src/roboterarm_bringup/test/ablauf_serie.py) darin, beendet sie wieder |
| `auswerten.py` | Zählt die Teile zusammen und sagt, ob es reicht: 81 von 90, jeder Fehlgriff endet im Halt, kein Stoß |
| `anlass.md` | Ein neuer Eintrag startet die Serie auf GitHub |
| `test/` | Prüfungen der Auswertung |

**Wann?** Nach jeder Änderung daran, wie der Arm misst, sich umsieht, plant oder greift. Vom 26.12.2026 an gelangen nur noch 74 von 90 Griffen, und es fiel erst sechs Tage später auf, weil die Serie auf einem Rechner drei Stunden dauert und niemand sie laufen ließ.

**Auf GitHub:** einen Satz in `anlass.md` schreiben und hochladen. Nach etwa einer halben Stunde steht das Ergebnis im Lauf „Griffserie“, samt den Gründen für jeden Fehlgriff.

**Am eigenen Rechner,** nach `source install/setup.bash`, zum Beispiel drei einzelne Griffe:

```bash
tools/griffserie/lauf.sh ergebnis.json --ohne-fehlerfaelle --nur 26,39,54
```
