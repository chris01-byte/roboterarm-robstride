# roboterarm_planning

Bahnplanung für den Arm: eine Prüfszene, Griffe für Gegenstände auf dem Tisch, ein kleiner Zugang zu MoveIt und eine unabhängige Kollisionsprüfung.

## Inhalt

| Pfad | Inhalt |
| --- | --- |
| `config/pruefszene.yaml` | Tisch, Testgegenstände und welches Körpermodell gilt, mit Arm und Hub. |
| `config/koerper_beispiel.yaml` | Beispiel-Körpermodell nach den Maßen von HomeMy, Format 1 ([Vertrag](../../contracts/koerpermodell.md)). Für die Prüfungen dieses Repos. |
| `roboterarm_planning/koerper.py` | Liest ein Körpermodell, lehnt fehlerhafte ab, rechnet es in den Armrahmen um. Ohne ROS. |
| `roboterarm_planning/koerper_pruefen.py` | Prüft ein Körpermodell gegen den Arm: feste Haltungen, Kalibrierlagen, Arbeit am Tisch. Ohne ROS. |
| `roboterarm_planning/szene.py` | Baut die Szene aus Körpermodell, Tisch und Boden, ohne ROS. |
| `roboterarm_planning/griff.py` | Griffstellungen für einen Gegenstand auf dem Tisch, ohne ROS. Für runde Gegenstände `candidates`, für eine gedrehte Schachtel `box_candidates`. |
| `roboterarm_planning/pruefung.py` | Prüft Bahnen mit der genauen Oberfläche der Glieder gegen die Szene und misst ihre Abstände, ohne ROS. |
| `roboterarm_planning/planer.py` | Zugang zu MoveIt: planen, ausführen, Szene ändern. Neue Bahnen beginnen am Sollwert des Bahnreglers. Startstellungen bis 2° jenseits einer Grenze setzt er auf die Grenze. Mit `extra` stehen Körper nur für diese eine Planung im Weg. |
| `roboterarm_planning/griffablauf.py` | Plant einen Griff Schritt für Schritt und fährt auf Wunsch genau die geprüften Bahnen. |
| `roboterarm_planning/gewicht.py`, `config/gewicht.yaml` | Wiegt beim Anheben, was im Greifer ist: aus den Momenten der Gelenke, einmal ohne und einmal mit Gegenstand. Ohne ROS. |
| `roboterarm_planning/griffmeldung.py` | Meldet auf `arm/griff`, wie ein Griff ausging, mit einem Satz für die Person ([Vertrag](../../contracts/griff.md)). |
| `roboterarm_planning/szene_node.py` | Lädt die Szene in MoveIt, Knoten `pruefszene`, Parameter `koerpermodell` und `arm`. |
| `test/test_planung.py` | 100 Prüfungen, ohne ROS. |
| `test/test_gewicht.py` | 37 Prüfungen von Wiegen und Meldung, ohne ROS. Wie genau es am Arm mit Reibung wiegt, prüft `test_gewicht.py` in [`roboterarm_sim`](../roboterarm_sim/README.md). |
| `test/test_planer.py` | Was in der Anfrage an MoveIt steht. Braucht die ROS-Nachrichten, aber kein laufendes MoveIt. |

## Szene und Körpermodell

Die Szene besteht aus dem Körper des Roboters, dem Tisch und dem Boden. Den Körper liefert das Roboter-Repo als Körpermodell im Format 1 ([`contracts/koerpermodell.md`](../../contracts/koerpermodell.md)): Quader im Roboterrahmen, die Lage der Arme und der Hubweg. `szene.py` rechnet es in den Armrahmen um.

Welches Modell gilt: `szene.load(koerper=…)`, sonst die Umgebungsvariable `ROBOTERARM_KOERPER`, sonst das Modell, das `pruefszene.yaml` nennt. Mehrere Prozesse lesen die Szene, deshalb gilt für den Roboter und für Simulationen die Umgebungsvariable, gesetzt für Startdatei und Ablaufskript. Die Parameter `koerpermodell` und `arm` des Knotens `pruefszene` ändern nur die MoveIt-Szene. Fehlt eine angegebene Datei, plant nichts; es gibt keinen stillen Rückfall auf das Beispiel.

Das Beispiel `koerper_beispiel.yaml` gibt genau die Quader der früheren Prüfszene: Sockel, die schlankere Glocke in sechs Stufen, die Säule und das L2-Gehäuse. Die Quader sind überall etwas größer als die echte Rundung. Die Säule steht 85 mm neben der J1-Achse. Der Tisch ist 0,75 m hoch und beginnt 0,25 m vor der Schulter.

Einen anderen Tisch geben `szene.load(tisch=(0.28, 0.72))` oder für alle Prozesse `ROBOTERARM_TISCH="0.28 0.72"`: Kante 0,28 m vor der Schulter, Oberkante 0,72 m über dem Boden. Am Roboter fehlt das noch: Der Tisch steht fest in der Datei, statt aus der Messung des Roboters zu kommen (Masterplan D2).

Ein Körpermodell prüfen:

```bash
python3 -m roboterarm_planning.koerper_pruefen <datei> [--arm rechts] [--hub 0] [--ohne-arbeit] [--json bericht.json]
```

Es nennt je Haltung zwei Abstände zum Körper: die genaue Oberfläche des Arms mit halb offenem Greifer wie im Armmodell, und den Umriss, mit dem MoveIt plant, mit ganz offenem Greifer. Der offene Greifer reicht bis 7 cm nach jeder Seite. Eine Berührung ist ein Fehler (Rückgabe 1), ein fehlerhaftes Modell gibt 2. Unter 3 cm genauem Abstand gibt es einen Hinweis, außer in der Ruhe, die mit Absicht nah am Körper hängt. Mit Arbeit am Tisch dauert es auf vier Kernen etwa eine halbe Minute, ohne etwa eine Sekunde.

Das HomeMy-Modell liegt im HomeMy-Repo unter `hardware/arm-body-model/homemy.yaml`. Am 21.12.2026, Hub ganz oben:

| Haltungen | Zahl | genaue Oberfläche | Umriss wie MoveIt, Greifer offen |
| --- | --- | --- | --- |
| Feste Haltungen | 5 | 11 mm, die Hand vor der Glocke in Ruhe | 10 mm, dieselbe Stelle |
| Kalibrierlagen | 24 | 36 mm | 20 mm |
| Arbeit am Tisch | 258 | 27 mm | 20 mm |

Auch `ablauf_planung.py` besteht mit diesem Modell (`ROBOTERARM_KOERPER` gesetzt): 22 von 30 Stellen greifbar wie mit dem Beispiel, der ganze Griff fährt frei.

Zwei Regeln folgen daraus, beide mit offenem Greifer gerechnet:
- **Hub:** In Ruhe darf er höchstens 5 cm sinken, in „Kamera vorn“ höchstens 15 cm. „Tragen“, „Bereit“ und „Tragen am Tisch“ sind über den ganzen Hub frei.
- **Hand an der Glocke:** Solange der Arm hängt, dreht sich J5 nie. Aus der Ruhe hebt der Arm erst J4 auf 50°, dann dreht J5 nach „Kamera vorn“ ([`contracts/gelenke.md`](../../contracts/gelenke.md)). `ablauf_planung.py` fährt das und prüft, dass MoveIt die falschen Wege ablehnt.

Vorn mittig an der Säule sitzt das Gehäuse des Unitree L2, den HomeMy am 20.12.2026 beschlossen hat. Im Beispiel ist es ein Quader von 85 × 90 × 90 mm um Gehäuse und Kuppel, 0,915 bis 1,005 m hoch. Er ragt bis 0,215 m vor die Robotermitte, die Säule endet bei 0,138 m. Keine feste Haltung, keine der 24 Kalibrierlagen und keine Arbeitshaltung am Tisch kommt ihm näher als 3 cm. Von zufälligen Haltungen träfen ihn 0,8 %, um diese plant MoveIt herum. Im HomeMy-Modell ist der Quader mit dem 20°-Keil größer: bis 0,230 m vor die Mitte, 0,915 bis 1,015 m hoch.

Bei 0,20 m Abstand stößt schon die Haltung „Bereit“ an die Tischkante. Der Roboter muss deshalb mindestens 0,25 m von der Schulter bis zur Tischkante halten, oder der Arm geht vor dem Heranfahren in „Bereit“.

## Griff

Seitengriff: Der Greifer kommt waagrecht oder leicht von oben, die Backen schließen waagrecht, die Kamera sitzt oben. Die Grundrichtung zeigt von der Schulter zum Gegenstand. Ausprobiert wird, in dieser Reihenfolge, eine Neigung von 0°, 20° und 40° nach unten und je eine Drehung von 0°, ±15°, ±30° und ±45°.

| Schritt | Planer | Ziel |
| --- | --- | --- |
| Vorgriff | Pilz PTP, sonst OMPL | 10 cm vor dem Griff. Weniger als 0,45 m vor der Schulter auch 8 cm, wenn für 10 cm der Platz fehlt |
| Anfahrt | Pilz LIN | Greifpunkt in der Mitte des Gegenstands |
| Anheben | Pilz LIN | 5 cm nach oben, Gegenstand hängt am Greifer |
| Rückweg | Pilz PTP, sonst OMPL | Bereit |

Bei der Anfahrt darf der Greifer den Gegenstand berühren, sonst wäre jeder Griff eine Kollision.

Pilz lehnt knapp 1 % der geraden Bahnen ab, weil ein Gelenk seine Beschleunigungsgrenze durch Rechenrauschen um wenige Prozent überschreitet. 33 cm hinter der Tischkante traf es beim Zustellen jede fünfte (9 von 45). Dieselbe Gerade wird dann mit halbem Tempo noch einmal geplant, damit gelangen alle 9.

**Höhe:** Der Greifpunkt liegt 6 cm über dem Tisch, bei niedrigen Gegenständen 2,5 cm unter der Oberkante, nie unter 3 cm (`grip_height`). Bis zum 23.12.2026 war es die halbe Höhe des Gegenstands. Beim Becher kam der Arm der Tischplatte damit an einigen Plätzen bis auf 3 mm nahe, und er hängt am Greifpunkt um 5 mm durch.

**Schachtel:** Sie steht meist gedreht. `box_candidates` probiert mit waagrechter Hand zuerst die Richtungen, in denen die Backen flach anliegen, dann immer schrägere bis 45°, also über Eck. Geneigte Griffe kommen zuletzt, weil die Schachtel damit in „Tragen am Tisch“ schief hängt. Mit MuJoCo gerechnet (40 × 60 mm, 20 N, Reibwerte 0,4 bis 1,0) hält sie in jeder Drehung: Steht sie wenig schräg, dreht sie sich beim Schließen gerade. Steht sie sehr schräg, sitzt sie fest über Eck. Dazwischen verkantet sie und rutscht bis 2,2 mm. Nur flache Griffe erreicht der Arm an den zehn Plätzen der Griffserie (`ablauf_serie.py`) bei 40 % der Drehungen.

Der Vorgriff bleibt mindestens 1° vor jeder Gelenkgrenze (`LIMIT_MARGIN`). Am Vorgriff wird gegen den Durchhang nachgestellt, in der Simulation um bis zu 0,6°. Läge ein Gelenk auf seiner Grenze, lehnte MoveIt das ab. Mit 2° fiel die vorderste Reihe der Griffkarte weg, dort steht J3 im Vorgriff bei 148° bis 149°.

**Wiegen:** Der Arm hebt zuerst nur 3 cm und wiegt dabei. Was über 0,85 kg liegt, mit 0,10 kg Spielraum für die Messung, stellt er denselben Weg gerade wieder ab: Ab 1,27 kg gäbe J4 in der ungünstigsten Stellung nach. In der Simulation liegt die Messung höchstens 0,03 kg daneben, mit dreifacher Reibung 0,05 kg. J2 allein läge wegen seines Getriebes bis 0,5 kg daneben, deshalb zählt jedes Gelenk nach Hebel und Reibung. Am echten Arm sind Reibung und Eichung noch zu bestimmen.

## Unabhängige Prüfung

MoveIt prüft mit den einfachen Kollisionskörpern. `pruefung.py` legt Punkte im Abstand von etwa 4 mm auf die genaue Oberfläche jedes Glieds und prüft jede Bahn in Schritten von höchstens 1° gegen die Szene. So fällt ein Fehler in den Kollisionskörpern oder in MoveIt auf. Was der Arm hält, prüft sie mit: `held_surface` legt Punkte auf den Gegenstand am Greifpunkt, `check_path(..., attached=...)` führt ihn mit dem Greifer mit.

`check_path` meldet nur Berührungen der geplanten Bahn. Der wirkliche Arm hängt aber etwas darunter. Deshalb nennt `clearances` die Abstände einer Stellung und `too_near` die engste Stelle einer Bahn, die näher als gefordert kommt. `roboterarm_nachmessen` fährt damit nur Bahnen, die 10 mm Luft lassen, siehe dort unter „Wie der Arm fährt“.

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

### Vom Standplatz des HomeMy

HomeMy fährt allein an den Tisch und hält mit der Schulter 28 cm vor der Kante, in der Simulation 28,0 bis 29,5 cm (HomeMy, `contracts/ros/table-approach.md`). Den Gegenstand hat er dann 5 cm außerhalb der Schulter vor sich, mit bis zu 10 cm Fehler nach jeder Seite. Gerechnet am 25.12.2026 mit seinem Körpermodell, Hub ganz oben, Dose 65 mm, Raster 2 cm. So weit hinter der Kante ist überall ein Griff da:

| Tischhöhe | seitlich 15 cm außen bis 5 cm innen | seitlich 25 cm außen bis 15 cm innen |
| --- | --- | --- |
| 0,72 bis 0,79 m | bis 29 cm | bis 25 cm |
| 0,65 m | bis 25 cm | bis 21 cm |
| 0,60 m | bis 23 cm | bis 19 cm |
| 0,55 m | bis 19 cm | bis 15 cm |

- **Steht er 30 cm vor der Kante,** sind es 2 cm weniger. Am Tisch von 0,75 m zählt der Abstand von der Schulter nach vorn: bis 57 cm in der Mitte, 55 cm im ganzen Feld.
- **Näher als 5 cm an der Kante** fehlt manchmal ein Griff. An Tischen ab 0,75 m findet auch die Kamera nicht immer einen Suchblick, wenn die gemeldete Stelle näher als 9 cm an der Kante liegt.
- **An Tischen ab 0,78 m** gab es in einem Bogen 38 cm vor der Schulter keinen Griff, also etwa 10 cm hinter der Kante: Für den Vorgriff 10 cm davor hätte sich der Ellbogen zu weit beugen müssen. Mit 8 cm geht es, die Lücke ist zu.
- **Von einer Ankunft bis „Tragen am Tisch“** plant `ablauf_ankunft.py` in [`roboterarm_bringup`](../roboterarm_bringup/README.md).
