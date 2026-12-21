# roboterarm_planning

Bahnplanung für den Arm: eine Prüfszene, Griffe für Gegenstände auf dem Tisch, ein kleiner Zugang zu MoveIt und eine unabhängige Kollisionsprüfung.

## Inhalt

| Pfad | Inhalt |
| --- | --- |
| `config/pruefszene.yaml` | Rumpf, Tisch, Boden und Testgegenstände. Beispiel nach den Maßen von HomeMy. |
| `roboterarm_planning/szene.py` | Liest die Prüfszene, ohne ROS. |
| `roboterarm_planning/griff.py` | Griffstellungen für einen Gegenstand auf dem Tisch, ohne ROS. |
| `roboterarm_planning/pruefung.py` | Prüft Bahnen mit der genauen Oberfläche der Glieder gegen die Szene, ohne ROS. |
| `roboterarm_planning/planer.py` | Zugang zu MoveIt: planen, ausführen, Szene ändern. Neue Bahnen beginnen am Sollwert des Bahnreglers. Startstellungen bis 2° jenseits einer Grenze setzt er auf die Grenze. |
| `roboterarm_planning/griffablauf.py` | Plant einen Griff Schritt für Schritt und fährt auf Wunsch genau die geprüften Bahnen. |
| `roboterarm_planning/szene_node.py` | Lädt die Prüfszene in MoveIt, Knoten `pruefszene`. |
| `test/test_planung.py` | 26 Prüfungen, ohne ROS. |

## Prüfszene

Der Rumpf ist aus Quadern angenähert, die überall etwas größer sind als die echte Rundung: Sockel, die schlankere Glocke in sechs Stufen und die Säule. Die Säule steht 85 mm neben der J1-Achse. Der Tisch ist 0,75 m hoch und beginnt 0,25 m vor der Schulter.

Vorn mittig an der Säule sitzt das Gehäuse des Unitree L2, den HomeMy am 20.12.2026 beschlossen hat. Es steht als Anbau in der Prüfszene: ein Quader von 85 × 90 × 90 mm um Gehäuse und Kuppel, 0,915 bis 1,005 m hoch. Er ragt bis 0,215 m vor die Robotermitte, die Säule endet bei 0,138 m. Keine feste Haltung, keine der 24 Kalibrierlagen und keine Arbeitshaltung am Tisch kommt ihm näher als 3 cm. Von zufälligen Haltungen träfen ihn 0,8 %, um diese plant MoveIt herum. Weitere feste Teile gehören in dieselbe Liste `anbauten`.

Bei 0,20 m Abstand stößt schon die Haltung „Bereit“ an die Tischkante. Der Roboter muss deshalb mindestens 0,25 m von der Schulter bis zur Tischkante halten, oder der Arm geht vor dem Heranfahren in „Bereit“.

Das echte Körpermodell und die Anbaulage gehören ins Roboter-Repo und ersetzen diese Datei.

## Griff

Seitengriff: Der Greifer kommt waagrecht oder leicht von oben, die Backen schließen waagrecht, die Kamera sitzt oben. Die Grundrichtung zeigt von der Schulter zum Gegenstand. Ausprobiert wird, in dieser Reihenfolge, eine Neigung von 0°, 20° und 40° nach unten und je eine Drehung von 0°, ±15°, ±30° und ±45°.

| Schritt | Planer | Ziel |
| --- | --- | --- |
| Vorgriff | Pilz PTP, sonst OMPL | 10 cm vor dem Griff |
| Anfahrt | Pilz LIN | Greifpunkt in der Mitte des Gegenstands |
| Anheben | Pilz LIN | 5 cm nach oben, Gegenstand hängt am Greifer |
| Rückweg | Pilz PTP, sonst OMPL | Bereit |

Bei der Anfahrt darf der Greifer den Gegenstand berühren, sonst wäre jeder Griff eine Kollision.

Der Vorgriff bleibt mindestens 1° vor jeder Gelenkgrenze (`LIMIT_MARGIN`). Am Vorgriff wird gegen den Durchhang nachgestellt, in der Simulation um bis zu 0,6°. Läge ein Gelenk auf seiner Grenze, lehnte MoveIt das ab. Mit 2° fiel die vorderste Reihe der Griffkarte weg, dort steht J3 im Vorgriff bei 148° bis 149°.

## Unabhängige Prüfung

MoveIt prüft mit den einfachen Kollisionskörpern. `pruefung.py` legt Punkte im Abstand von etwa 4 mm auf die genaue Oberfläche jedes Glieds und prüft jede Bahn in Schritten von höchstens 1° gegen die Szene. So fällt ein Fehler in den Kollisionskörpern oder in MoveIt auf. Was der Arm hält, prüft sie mit: `held_surface` legt Punkte auf den Gegenstand am Greifpunkt, `check_path(..., attached=...)` führt ihn mit dem Greifer mit.

## Griffkarte

Ergebnis von `roboterarm_bringup/test/ablauf_planung.py` am 21.12.2026, mit den Gelenkgrenzen aus A3, Dose 65 mm, Tisch 0,25 m vor der Schulter, Hub ganz oben, Start in Ruhe. Seitlich gemessen ab der J1-Achse, „innen“ ist zur Robotermitte hin.

| hinter der Kante | außen 25 cm | außen 15 cm | außen 5 cm | innen 5 cm | innen 15 cm |
| --- | --- | --- | --- | --- | --- |
| 5 cm | ja | ja | ja | ja | ja |
| 12 cm | ja | ja | ja | ja | ja |
| 19 cm | ja | ja | ja | ja | ja |
| 26 cm | ja | ja | ja | ja | ja |
| 33 cm | nein, zu weit | nein, kein freier Vorgriff | ja | ja | nein, zu weit |
| 40 cm | nein, zu weit | nein, zu weit | nein, zu weit | nein, zu weit | nein, zu weit |

22 von 30 Stellen sind greifbar. Sicher erreichbar ist die Dose bis etwa 0,26 m hinter der Kante, also bis 0,51 m vor der Schulter. Am 19.12.2026 waren es 21: Bei 12 cm, innen 15 cm, fand sich damals kein freier Vorgriff.

| Wert | Ergebnis |
| --- | --- |
| Fahrzeit je Griff, Vorgriff bis Anheben | 15 bis 20 s |
| Rechenzeit je Stelle | 3 bis 18 s, im Mittel 5,7 s |
| Vorgriff | immer mit OMPL, die gerade Gelenkfahrt aus Ruhe trifft den Tisch |
| Anfahrt und Anheben | immer Pilz LIN |
| Abweichungen zwischen MoveIt und der genauen Prüfung | keine |

Die Werte gelten für die Prüfszene und das Armmodell, nicht für den echten Arm.
