# roboterarm_sim

Die Motor-Attrappe: Sie verhält sich am Bus wie die sechs RobStride-Motoren des Arms. Dahinter rechnet ein einfaches Armmodell. So lässt sich die Software prüfen, bevor ein Motor Strom bekommt.

Es ist kein echter Bus und kein echter Motor beteiligt.

## Was die Attrappe kann

- Sie beantwortet die Nachrichten des Treibers und des Lesewerkzeugs: Freigabe, Halt, Sollwert, Werte lesen und schreiben, Nullpunkt, Kennung.
- Sie kennt Reset und Run. Ohne Freigabe wirkt kein Sollwert.
- Sie hat die Überwachung des Motors: Ohne Sollwert geht er nach der eingestellten Zeit in Reset.
- Sie rechnet je Gelenk Schwerkraft, Reibung, Trägheit und Anschläge. Ohne Freigabe sackt der Arm in die Hängestellung.
- Am Prüfstand lassen sich Motorstrom und Busleitung trennen, Fehler setzen und eine Nutzlast anhängen.

Die Rahmen vom Bus holt ein eigener Knoten in einem eigenen Thread ab, neben der Physik. Unter Last ließ die Attrappe sonst Sollwerte bis 343 ms liegen, während ihre Physik weiterlief; dann schlug die Überwachung der simulierten Motoren an, obwohl die Sollwerte rechtzeitig gesendet waren. Der Mehrthread-Executor von rclpy schafft die 600 Rahmen je Sekunde nicht, deshalb zwei Einzelthread-Executoren. Der Bus-Thread läuft mit Echtzeit-Vorrang 40, wenn der Prozess das Recht dazu hat.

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
| `sim/zustand` | Thema | Betriebsart und Momentgrenze je Motor, gezählte Nachrichten und `verzug_ms`: wie alt die Rahmen vom Bus in den letzten 5 s ankamen, gemessen am Zeitstempel des Treibers |
| `sim/strom` | Dienst | Motorstrom ein oder aus |
| `sim/bus` | Dienst | Busleitung verbunden oder getrennt |
| `sim/nutzlast` | Thema | Masse am Greifpunkt in kg |

## Prüfen

Im Hauptordner des Repos:

```bash
pytest src/roboterarm_sim/test
```

33 Prüfungen ohne ROS, darunter: Der Arm fällt ohne Freigabe, hält freigegeben eine Stellung, fällt bei Busausfall und Stromausfall, jeder Motor bestätigt seine Momentgrenze, 0,85 kg halten die Gelenke unter ihren Grenzen, bei zu schwerer Last gibt der Arm nach statt die Motoren zu überlasten, der alte Sollwinkel nach einem Fehler bekommt kein Moment, und das Lesewerkzeug gibt nie frei.
