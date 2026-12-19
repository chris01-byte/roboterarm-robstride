# roboterarm_sim

Die Motor-Attrappe: Sie verhält sich am Bus wie die sechs RobStride-Motoren des Arms. Dahinter rechnet ein einfaches Armmodell. So lässt sich die Software prüfen, bevor ein Motor Strom bekommt.

Es ist kein echter Bus und kein echter Motor beteiligt.

## Was die Attrappe kann

- Sie beantwortet die Nachrichten des Treibers und des Lesewerkzeugs: Freigabe, Halt, Sollwert, Werte lesen und schreiben, Nullpunkt, Kennung.
- Sie kennt Reset und Run. Ohne Freigabe wirkt kein Sollwert.
- Sie hat die Überwachung des Motors: Ohne Sollwert geht er nach der eingestellten Zeit in Reset.
- Sie rechnet je Gelenk Schwerkraft, Reibung, Trägheit und Anschläge. Ohne Freigabe sackt der Arm in die Hängestellung.
- Am Prüfstand lassen sich Motorstrom und Busleitung trennen, Fehler setzen und eine Nutzlast anhängen.

## Was sie nicht kann

- Es ist keine Physik-Simulation. Jedes Gelenk wird für sich gerechnet, die Gelenke beeinflussen einander nicht.
- Massen und Schwerpunkte sind grob. Gewogen sind nur drei Summen aus der Armprüfung, der Rest ist geschätzt.
- Reibung und Trägheit der Motoren sind geschätzt.
- Motortemperatur und Strom ändern sich nicht.
- Kamerabilder gibt es hier nicht.

## Annahmen, die erst die Hardware klärt

| Annahme | Klärung |
| --- | --- |
| Mit gesetztem Fehler lässt sich der Motor nicht freigeben. | A4 |
| Geschriebene Werte gehen beim Ausschalten verloren, die Überwachung ist danach wieder aus. | A2 |
| Der Motor meldet nach dem Einschalten denselben Winkel wie vorher. | A2, das ist dort die Hauptfrage |

## Prüfstand

| Name | Art | Wirkung |
| --- | --- | --- |
| `sim/joint_states` | Thema | wahre Gelenkwinkel der Attrappe |
| `sim/zustand` | Thema | Betriebsart je Motor und gezählte Nachrichten |
| `sim/strom` | Dienst | Motorstrom ein oder aus |
| `sim/bus` | Dienst | Busleitung verbunden oder getrennt |
| `sim/nutzlast` | Thema | Masse am Greifpunkt in kg |

## Prüfen

Im Hauptordner des Repos:

```bash
pytest src/roboterarm_sim/test
```

24 Prüfungen ohne ROS, darunter: Der Arm fällt ohne Freigabe, hält freigegeben eine Stellung, fällt bei Busausfall und Stromausfall, und das Lesewerkzeug gibt nie frei.
