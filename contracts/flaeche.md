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

`flaeche/platz`, `geometry_msgs/PolygonStamped`, vom Roboter: der freie Platz vor der Kante (D2c, 27.12.2026).

| Feld | Inhalt |
| --- | --- |
| `header` | wie oben, derselbe Rahmen und wann gemessen wurde |
| `polygon.points` | die Ecken. Der Arm nimmt je Seite das engste y und stellt dort eine Wand in seine Planung, vom Boden bis über sich und von der Kante bis hinter sich. Ein Rechteck reicht: links und rechts je ein Wert. Hinten soll es bis 0,4 m hinter die Schulter reichen, denn dort ist der Arm, wenn der Roboter weggefahren ist und er nach „Tragen“ geht. Hinter dem kleinsten x hat niemand nachgesehen: Dort bleibt dem Arm nur der Platz, durch den er hängend selbst kam, 8 cm neben der Schulter |

Die Ecken sagen, bis wohin gemessen und frei ist. Der L2 des HomeMy misst höchstens 0,80 m neben die Mitte des Roboters, das sind 54 cm neben die Schulter. Steht nichts daneben, meldet er diese 0,80 m, und das heißt „mindestens so viel“. Hat der Roboter nicht gemessen, sendet er nichts, nie eine leere oder erfundene Fläche. Dann bleibt der Arm stehen: Er nimmt nicht an, dass Platz ist.

## Regeln

1. **Erst stehen, dann messen.** Der Roboter steht, bevor der Arm fragt. Es zählen fünf Messungen, die nach der Frage begannen, davon der Median.
2. **Ohne gute Messung keine Bewegung.** Der Arm bleibt hängen und sagt den Grund: keine Messung, sie schwankt, unmögliche Höhe, zu schief, zu nah, zu ungenau.
3. **Reserve.** Für die Planung rückt die Kante um die doppelte Ungenauigkeit zum Arm, mindestens 10 mm. Dazu kommen die 10 mm Luft jeder freien Fahrt.
4. **Was niemand gemessen hat, gilt als belegt.** Unter der Fläche ist bis zum Boden alles zu, ob Unterschrank, Schublade oder Stuhl. Nach hinten und zur Seite gilt sie als groß.
5. **Die Handkamera prüft nach.** Beim ersten Blick sieht sie die Fläche selbst. Liegt sie mehr als 10 mm höher oder tiefer als gemessen, bleibt der Arm stehen. Bis dahin ist er noch ganz vor der Kante, ein Fehler in der Höhe schadet also nicht.
6. Fährt der Roboter, gilt die Messung nicht mehr. Ist er nach dem Griff gerade zurückgefahren, misst er die Kante neu. Zum Platz sagt er dann nichts mehr, und der Arm fragt nicht danach (`messen(platz=False)`): Was neben ihm stand, nimmt er selbst mit.
7. **Neben dem Roboter gemessen wird mit hängendem Arm,** bevor er sich bewegt. Danach verdeckt er dem Sensor die Sicht. Es zählt der engste von drei Werten. Beim Wegfahren nimmt der Arm die Wände mit, 1 cm enger.
8. **Steht außen neben dem Arm etwas,** etwa eine offene Schranktür, stellt sich der Roboter so, dass der Gegenstand 20 cm außen neben der Schulter liegt. Dann steht es weiter weg, und der Arm reicht noch hin: In 60 Fächern mit offener Tür gelangen so alle 57 Griffe, die es gibt, mit 15 cm 52 von 58 (gerechnet ohne MoveIt). Ab 35 cm Platz neben der Schulter, das sind 61 cm neben der Robotermitte, greift der Arm wie sonst auch. Unter 30 cm kann er meist nicht hineinsehen, ohne anzustoßen, und bleibt stehen ([Zahlen](../src/roboterarm_planning/README.md#neben-einer-offenen-tür)). Auf der anderen Seite genügt der Platz, den schon der Roboter braucht: 36 cm neben seiner Mitte sind 62 cm neben der Schulter. Deshalb greift meist der Arm auf der Seite der Tür, denn für den anderen stünde sie dem Roboter selbst im Weg. Hat ein Schrank zwei Türen, muss die andere zu oder ganz zurückgeklappt sein.
9. **Im Schrankfach oder Regal** zählt die Kante des Bodens, auf dem der Gegenstand steht, nicht die eines Bodens darüber oder darunter. Der Roboter steht so weit davor wie vor einem Tisch dieser Höhe und muss dem Arm nicht sagen, dass es ein Fach ist: Wände und Böden sieht der Arm selbst (D2b).
   Der L2 des HomeMy erfüllt das noch nicht. Er nimmt den untersten Boden, den er ab 0,55 m findet, und das war in der Simulation nur in 48 von 82 Fällen der richtige. Abstand und Richtung der Kante stimmten dabei auf höchstens 3 cm und 1,5°, denn die Böden sind vorn bündig (Messung der L2-Sitzung, 27.12.2026). Damit er den richtigen nimmt, muss ihm jemand die ungefähre Höhe sagen. Böden liegen mindestens 26 cm auseinander, 5 bis 10 cm genau reicht also.

| Grenze | Wert |
| --- | --- |
| Höhe | 0,40 bis 1,20 m. Wie weit der Arm wo reicht, steht in [`roboterarm_planning`](../src/roboterarm_planning/README.md) |
| Schulter bis Kante | 0,22 bis 0,80 m |
| Drehung | höchstens 10 Grad |
| Schwankung der fünf Messungen | 2 cm, 3 Grad, 1 cm Höhe |

Geschrieben in [`flaeche.py`](../src/roboterarm_planning/roboterarm_planning/flaeche.py) ohne ROS und [`flaeche_lesen.py`](../src/roboterarm_planning/roboterarm_planning/flaeche_lesen.py).

## Was damit noch fehlt

- **Andere Dinge** auf der Fläche, Hängeschränke darüber und Schränke daneben sagt ihm niemand. Er sieht sie selbst ([Umsehen](../src/roboterarm_nachmessen/README.md#umsehen)).
- **Was der Roboter neben sich nicht sieht.** Der L2 des HomeMy erkennt eine offene Tür, eine Wand und einen vorstehenden Kühlschrank (252 von 252 Fällen, Simulation der L2-Sitzung). Er sieht kein Glas und nichts, was nur oben hängt, etwa eine Dunstabzugshaube. Den Platz meldet er noch nicht, das braucht dort ein Ja des Besitzers.
- **Neben und hinter der Schulter** sieht der L2 am Standplatz nichts. Auf 0,8 m Höhe misst er erst ab 5 cm vor der Schulter, auf 1,2 m ab 20 cm. Den Rest müsste er sich vom Heranfahren merken. Auch dann bleiben zwei Lücken: Kommt danach jemand neben die Schulter, merkt er es nicht, denn der kleine LiDAR sieht dort nur auf 16 cm Höhe. Und wird der Roboter von Hand geschoben oder sein Programm neu gestartet, ist das Gemerkte weg; dann sendet er nichts, und der Arm bleibt stehen.
- **Hängeschränke über einer Arbeitsplatte** sind meist zu hoch und liegen hinter deren Kante. Aus ihnen greift der Arm nicht.
- **Flächen über 0,94 m** sieht der L2 des HomeMy nicht mehr von oben. Dort muss die Handkamera messen.
- **Am Amadeus** ist offen, welcher Sensor die Kante misst.
