# roboterarm_sim

Die Motor-Attrappe: Sie verhält sich am Bus wie die sechs RobStride-Motoren des Arms. Dahinter rechnet ein einfaches Armmodell. So lässt sich die Software prüfen, bevor ein Motor Strom bekommt.

Es ist kein echter Bus und kein echter Motor beteiligt.

## Was die Attrappe kann

- Sie beantwortet die Nachrichten des Treibers und des Lesewerkzeugs: Freigabe, Halt, Sollwert, Werte lesen und schreiben, Nullpunkt, Kennung, CAN-Nummer, Speichern.
- Sie kennt Reset und Run. Ohne Freigabe wirkt kein Sollwert.
- Sie hat die Überwachung des Motors: Ist sie eingestellt, geht er ohne Sollwert nach dieser Zeit in Reset. Am Arm ist sie aus, dann hält er seinen letzten Sollwert.
- Sie rechnet je Gelenk Schwerkraft, Reibung, Trägheit und Anschläge. Ohne Freigabe sackt der Arm in die Hängestellung.
- Nummer, Nullpunkt und geschriebene Werte überstehen einen Stromausfall nur, wenn sie vorher gespeichert wurden.
- Ohne Strom vergisst sie ihre Umdrehungen. Danach zählt sie von −180 bis 180° (`zero_sta` 1 in `sim.yaml`), nach `sim/werkszaehlung` wie ab Werk von 0 bis 360°.
- Am Prüfstand lassen sich Motorstrom und Busleitung trennen, Fehler und Temperatur setzen und eine Nutzlast anhängen.

Die Rahmen vom Bus holt ein eigener Knoten in einem eigenen Thread ab, neben der Physik. Das gilt in beiden Betriebsarten. Unter Last ließ die Attrappe sonst Sollwerte bis 343 ms liegen, während ihre Physik weiterlief, obwohl sie rechtzeitig gesendet waren. Der Mehrthread-Executor von rclpy schafft die 600 Rahmen je Sekunde nicht, deshalb zwei Einzelthread-Executoren. Der Bus-Thread läuft mit Echtzeit-Vorrang 40, wenn der Prozess das Recht dazu hat.

## Gleichtakt

Mit dem Parameter `gleichtakt` gibt die Attrappe die Uhr vor (`/clock`). Die Startdateien schalten ihn ein, die anderen Knoten laufen dann mit `use_sim_time`. Zwei bleiben bei der Wanduhr: der Wächter, weil er zur Sicherheitskette gehört und seine Fristen echte Zeit sind, und der Greifer mit seiner Attrappe. So läuft der Takt:

1. Die Attrappe rechnet einen Reglertakt (`takt_s`, 10 ms wie `update_rate` 100 in `controllers.yaml`) in Schritten zu 1 ms.
2. Sie gibt die neue Zeit heraus. ros2_control wacht darauf auf, liest, regelt und schickt die Sollwerte.
3. Die Attrappe wartet, bis jeder Motor in Run seinen nächsten Sollwert hat, höchstens `warte_max_s` (0,1 s) Wanduhr. Erst dann rechnet sie den nächsten Takt.

Ist der Rechner überlastet, läuft so alles gemeinsam langsamer, statt dass Sollwerte zu spät kommen. Schneller als die Wanduhr läuft die Simulation nie (`echtzeit_max` 1,0). Schweigt der Treiber, läuft die Zeit nach `warte_max_s` weiter, und die Motoren halten wie echte ihren letzten Sollwert.

`sim/zustand` meldet dann unter `takt`:
- die Zahl der Takte
- die Takte ohne alle Sollwerte
- die Antwortzeit des Treibers je Takt in Wanduhr
- die längste Lücke zwischen zwei Sollwerten für einen Motor in Run, `luecke_ms`
- den Echtzeitfaktor

Der Treiber misst seine eigenen Fristen immer nach der Wanduhr. Antwortet ein Motor 5 s lang nicht (`feedback_timeout_ms`), gibt er auf. `luecke_ms` zeigt, wie nah die Kette dem kommt; `ablauf_sim.py` lässt höchstens 250 ms zu.

`verzug_ms` und alle Zeitstempel sind dann Simulationszeit.

Prüfskripte warten im Gleichtakt in Simulationszeit, über `roboterarm_sim.uhr`: `folge_simulationsuhr(node)` schaltet `use_sim_time` ein, sobald `/clock` gesendet wird, `warte(node, s)` und `Frist(node, s)` zählen in der Uhr des Knotens. Greifer-Treiber und Greifer-Attrappe rechnen intern nach der Wanduhr und laufen deshalb auch im Gleichtakt ohne `use_sim_time`.

Ohne `gleichtakt` läuft die Physik wie früher nach der Wanduhr (Rückfallweg: `gleichtakt:=false` an der Startdatei).

## Das USB-Board davor

`board.py` bildet das USB-Board von RobStride nach: ein Pseudo-Terminal im Format des echten Boards, davor sitzt die Brücke `usb_bruecke`. Jeder Rahmen braucht dort so lange wie auf der echten Leitung. Und es hat denselben Fehler wie das echte: Solange es eine Antwort an den Rechner weitergibt, geht verloren, was von ihm kommt ([Messung](../../docs/motormessung.md)). `sim/zustand` zählt unter `usb_board`, was dabei zerstört wurde und wie oft aus zwei Resten eine falsche Nachricht entstand. Die Startdateien schalten das Board mit `board:=true` ein. Der Dienst `sim/usb` zieht das USB-Kabel (false) und steckt es wieder ein (true).

## Was sie nicht kann

- Es ist keine Physik-Simulation. Jedes Gelenk wird für sich gerechnet, die Gelenke beeinflussen einander nicht.
- Massen und Schwerpunkte kommen aus dem CAD des Besitzers vom 01.01.2027, mit massiv gerechneten Druckteilen. Gewogen ist der fertige Arm noch nicht.
- Reibung und Trägheit der Motoren sind geschätzt.
- Motortemperatur und Strom ändern sich nicht.
- Kamerabilder gibt es hier nicht.

## Annahmen, die erst die Hardware klärt

| Annahme | Klärung |
| --- | --- |
| Mit gesetztem Fehler lässt sich der Motor nicht freigeben. | A4 |
| Nummer, Nullpunkt und geschriebene Werte gehen beim Ausschalten verloren, wenn sie nicht gespeichert sind. Die Überwachung ist danach wieder aus. | beim Einrichten |
| Der Motor kennt nach dem Einschalten seinen Winkel innerhalb einer Umdrehung und vergisst ganze Umdrehungen. | bestätigt am 24.12.2026 an RS02 und RS00 ([Messung](../../docs/motormessung.md)) |
| Er zählt danach so, wie `zero_sta` es sagt. | 0 bis 360° mit `zero_sta` 0 bestätigt, −180 bis 180° mit 1 beim Einrichten |

## Prüfstand

| Name | Art | Wirkung |
| --- | --- | --- |
| `sim/joint_states` | Thema | wahre Gelenkwinkel der Attrappe |
| `sim/zustand` | Thema | Betriebsart und Momentgrenze je Motor, gezählte Nachrichten `verzug_ms`: wie alt die Rahmen vom Bus in den letzten 5 s ankamen, gemessen am Zeitstempel des Treibers, und `schnellste`: höchste Drehzahl eines Gelenks seit der letzten Meldung |
| `sim/strom` | Dienst | Motorstrom ein oder aus |
| `sim/bus` | Dienst | Busleitung verbunden oder getrennt |
| `sim/nutzlast` | Thema | Masse am Greifpunkt in kg |
| `sim/temperatur` | Thema | so warm melden sich alle Motoren, in °C |
| `sim/spannung` | Thema | so viel Volt messen alle Motoren, zu Beginn 48 |
| `sim/motorfehler` | Thema | dieses Gelenk schaltet seinen Motor wegen eines Fehlers ab; leer löscht alle Fehler |
| `sim/kabelbruch` | Thema | vor diesem Gelenk löst sich im Arm das Buskabel, ab da hört kein Motor mehr etwas; leer steckt es wieder ein |

## Prüfen

Im Hauptordner des Repos:

```bash
pytest src/roboterarm_sim/test
```

138 Prüfungen: 44 der Attrappe in `test_sim.py`, 6 zum Wiegen mit Reibung in `test_wiegen.py`, 36 zur obersten Regel in `test_halten.py` (fällt der Arm bei keinem Aussetzer, senkt er sich langsam ab?), 10 in `test_frei_am_arm.py` (meldet er sich nur dann frei, wenn er ohne Rechner stehen bleiben darf?), 11 des Gleichtakts in `test_takt.py`, 31 der Brücke zum USB-Board in `test_bruecke.py`. Zehn der letzten brauchen ROS. Darunter: Der Arm fällt ohne Freigabe, hält freigegeben eine Stellung, fällt bei Stromausfall und sonst bei keiner Ursache, senkt sich langsam ab, jeder Motor bestätigt seine Momentgrenze, 0,85 kg halten die Gelenke unter ihren Grenzen, bei zu schwerer Last gibt der Arm nach statt die Motoren zu überlasten, der alte Sollwinkel nach einem Fehler bekommt kein Moment, das Lesewerkzeug gibt nie frei, und der Gleichtakt wartet auf alle Sollwerte, lässt die Zeit aber weiterlaufen, wenn der Treiber schweigt, und läuft nie vor der Wanduhr.
