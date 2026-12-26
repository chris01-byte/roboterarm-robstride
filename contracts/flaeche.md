# Gemessene Abstellfläche

Der Arm greift von jeder Abstellfläche: Tisch, Küchenzeile, Kommode, Schrankfach. Ihre Höhe kennt er vorher nicht (Wunsch des Besitzers vom 26.12.2026). Der Roboter misst sie, und der Arm plant mit dem Gemessenen. Bisher stand der Tisch fest in einer Datei, 0,75 m hoch. An einem 0,78 m hohen Tisch wäre der Arm damit bei 3 von 12 gerechneten Griffen in die Platte gefahren, bei 0,79 m bei 7.

## Thema

`flaeche/kante`, `geometry_msgs/PoseWithCovarianceStamped`, vom Roboter. Am HomeMy ist es `l2/table_edge`, umgeleitet.

| Feld | Inhalt |
| --- | --- |
| `header.frame_id` | `base_footprint`, derselbe Rahmen wie im [Körpermodell](koerpermodell.md): x vorn, y links, Ursprung am Boden unter der Mitte |
| `header.stamp` | wann gemessen wurde |
| `position` | ein Punkt der Vorderkante, z ist die Höhe der Oberseite über dem Boden |
| `orientation` | x zeigt in die Fläche hinein. Drehung 0: Der Roboter steht gerade davor, positiv: die Fläche liegt nach links gedreht |
| `covariance` | Varianzen von x, z und der Drehung um z. Ohne sie plant der Arm nicht |

Keine Nachricht heißt: keine brauchbare Kante. Der Arm hört nur zu, während er fragt.

## Regeln

1. **Erst stehen, dann messen.** Der Roboter steht, bevor der Arm fragt. Es zählen fünf Messungen, die nach der Frage begannen, davon der Median.
2. **Ohne gute Messung keine Bewegung.** Der Arm bleibt hängen und sagt den Grund: keine Messung, sie schwankt, unmögliche Höhe, zu schief, zu nah, zu ungenau.
3. **Reserve.** Für die Planung rückt die Kante um die doppelte Ungenauigkeit zum Arm, mindestens 10 mm. Dazu kommen die 10 mm Luft jeder freien Fahrt.
4. **Was niemand gemessen hat, gilt als belegt.** Unter der Fläche ist bis zum Boden alles zu, ob Unterschrank, Schublade oder Stuhl. Nach hinten und zur Seite gilt sie als groß.
5. **Die Handkamera prüft nach.** Beim ersten Blick sieht sie die Fläche selbst. Liegt sie mehr als 10 mm höher oder tiefer als gemessen, bleibt der Arm stehen. Bis dahin nimmt er sie 2 cm höher an, falls vorn ein Tablett liegt.
6. Fährt der Roboter, gilt die Messung nicht mehr.

| Grenze | Wert |
| --- | --- |
| Höhe | 0,40 bis 1,20 m. Wie weit der Arm wo reicht, steht in [`roboterarm_planning`](../src/roboterarm_planning/README.md) |
| Schulter bis Kante | 0,22 bis 0,80 m |
| Drehung | höchstens 10 Grad |
| Schwankung der fünf Messungen | 2 cm, 3 Grad, 1 cm Höhe |

Geschrieben in [`flaeche.py`](../src/roboterarm_planning/roboterarm_planning/flaeche.py) ohne ROS und [`flaeche_lesen.py`](../src/roboterarm_planning/roboterarm_planning/flaeche_lesen.py).

## Was damit noch fehlt

- **Andere Dinge** auf der Fläche, Hängeschränke darüber und die Wände eines Fachs kennt der Arm damit nicht. Dafür braucht er eine Karte aus seinen eigenen Bildern, das ist der nächste Schritt.
- **Flächen über 0,94 m** sieht der L2 des HomeMy nicht mehr von oben. Dort muss die Handkamera messen.
- **Am Amadeus** ist offen, welcher Sensor die Kante misst.
