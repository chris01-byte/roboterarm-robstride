# Gemessene Abstellfläche

Der Arm greift von jeder Abstellfläche: Tisch, Küchenzeile, Kommode, Schrankfach. Ihre Höhe kennt er vorher nicht (Wunsch des Besitzers vom 26.12.2026). Der Roboter misst sie, und der Arm plant mit dem Gemessenen. Bisher stand der Tisch fest in einer Datei, 0,75 m hoch. An einem 0,78 m hohen Tisch wäre der Arm damit bei 3 von 12 gerechneten Griffen in die Platte gefahren, bei 0,79 m bei 7.

## Thema

`flaeche/kante`, `geometry_msgs/PoseWithCovarianceStamped`, vom Roboter. Am HomeMy ist es `l2/table_edge`, umgeleitet.

| Feld | Inhalt |
| --- | --- |
| `header.frame_id` | `base_footprint`, derselbe Rahmen wie im [Körpermodell](koerpermodell.md): x vorn, y links, Ursprung am Boden unter der Mitte |
| `header.stamp` | wann gemessen wurde |
| `position` | ein Punkt der Vorderkante, am besten der, an dem sie am genauesten bekannt ist. Er darf neben der Mitte des Roboters liegen. z ist die Höhe der Oberseite über dem Boden |
| `orientation` | x zeigt in die Fläche hinein. Drehung 0: Der Roboter steht gerade davor, positiv: die Fläche liegt nach links gedreht |
| `covariance` | Varianzen von x, z und der Drehung um z, x an diesem Punkt. Ohne sie plant der Arm nicht |

Keine Nachricht heißt: keine brauchbare Kante. Der Arm hört nur zu, während er fragt.

`flaeche/platz`, `geometry_msgs/PolygonStamped`, vom Roboter: der freie Platz vor der Kante (D2c, 27.12.2026).

| Feld | Inhalt |
| --- | --- |
| `header` | wie oben, derselbe Rahmen und wann gemessen wurde |
| `polygon.points` | die Ecken. Der Arm nimmt je Seite das engste y und stellt dort eine Wand in seine Planung, vom Boden bis über sich und von der Kante bis hinter sich. Ein Rechteck reicht: links und rechts je ein Wert. Hinten soll es bis 0,5 m hinter die Schulter reichen, siehe Regel 9. Hinter dem kleinsten x hat niemand nachgesehen: Dort bleibt dem Arm nur der Platz, durch den er hängend selbst kam, 8 cm neben der Schulter |

Die Ecken sagen, bis wohin gemessen und frei ist. Der L2 des HomeMy misst höchstens 0,80 m neben die Mitte des Roboters, das sind 54 cm neben die Schulter. Steht nichts daneben, meldet er diese 0,80 m, und das heißt „mindestens so viel“. Hat der Roboter nicht gemessen, sendet er nichts, nie eine leere oder erfundene Fläche. Dann bleibt der Arm stehen: Er nimmt nicht an, dass Platz ist.

## Regeln

1. **Erst stehen, dann messen.** Der Roboter steht, bevor der Arm fragt. Es zählen fünf Messungen, die nach der Frage begannen, davon der Median.
2. **Ohne gute Messung keine Bewegung.** Der Arm bleibt hängen und sagt den Grund: keine Messung, sie schwankt, unmögliche Höhe, zu schief, zu nah, zu ungenau.
3. **Reserve.** Für die Planung rückt die Kante um die doppelte Ungenauigkeit zum Arm, mindestens 10 mm, höchstens 30. Dazu kommen die 10 mm Luft jeder freien Fahrt. Die Ungenauigkeit ist die des Abstands und dazu die der Drehung auf 35 cm.
   Der L2 des HomeMy meldet seit dem 29.12.2026 den Punkt, an dem er die Kante am besten kennt. Nachgerechnet mit seinem Programm an 357 gewürfelten Tischen, Regalen und Schränken: 99 von 100 Kanten sind dem Arm genau genug, vorher 90. Wo der Gegenstand steht, lag die wahre Kante nie näher, als der Arm annahm. 35 cm neben der Schulter war es einmal, um 0,8 mm.
4. **Was niemand gemessen hat, gilt als belegt.** Unter der Fläche ist bis zum Boden alles zu, ob Unterschrank, Schublade oder Stuhl, und ab 5 cm darunter auch die 8 cm vor der Kante. Nach hinten und zur Seite gilt sie als groß.
   Geschlossene Türen, Schubladen und Griffe dürfen bis 9 cm vor die gemeldete Kante ragen. Der Roboter muss sie nicht melden, der Arm sieht dort selbst nach, bevor er hindurchgreift (D2d). Unter der Fläche sind es 8 cm und der Zentimeter Luft, den er zu allem hält. Was weiter vorsteht, gehört in `flaeche/platz`: Der L2 des HomeMy lässt genau diese 9 cm aus. Wer eine der beiden Zahlen ändert, ändert auch die andere.
5. **Die Handkamera prüft nach.** Sobald sie die Fläche zum ersten Mal sieht, meist beim ersten Blick, vergleicht der Arm die Höhe. Liegt sie mehr als 10 mm höher oder tiefer als gemessen, bleibt er stehen. Vorher greift er nie, und er bewegt sich nur vor der Kante und durch Raum, den er gesehen hat: Ein Fehler in der Höhe schadet also nicht.
6. Fährt der Roboter, gilt die Messung nicht mehr. Ist er nach dem Griff gerade zurückgefahren, misst er die Kante neu. Zum Platz sagt er dann nichts mehr, und der Arm fragt nicht danach (`messen(platz=False)`): Was neben ihm stand, nimmt er selbst mit.
7. **Neben dem Roboter gemessen wird mit hängendem Arm,** bevor er sich bewegt. Danach verdeckt er dem Sensor die Sicht. Es zählt der engste von drei Werten. Beim Wegfahren nimmt der Arm die Wände mit, 1 cm enger.
8. **Steht außen neben dem Arm etwas,** etwa eine offene Schranktür, stellt sich der Roboter so, dass der Gegenstand 20 cm außen neben der Schulter liegt. Dann steht es weiter weg, und der Arm reicht noch hin: In 60 Fächern mit offener Tür gelangen so alle 57 Griffe, die es gibt, mit 15 cm 52 von 58 (gerechnet ohne MoveIt). Ab 35 cm Platz neben der Schulter, das sind 61 cm neben der Robotermitte, greift der Arm wie sonst auch. An hohen Flächen braucht er mindestens 32 cm, um hineinzusehen, ohne anzustoßen, am Tisch 26 cm; ist es enger, bleibt er stehen ([Zahlen](../src/roboterarm_planning/README.md#neben-einer-offenen-tür)). Auf der anderen Seite genügt der Platz, den schon der Roboter braucht: 36 cm neben seiner Mitte sind 62 cm neben der Schulter. Deshalb greift meist der Arm auf der Seite der Tür, denn für den anderen stünde sie dem Roboter selbst im Weg. Hat ein Schrank zwei Türen, muss die andere zu oder ganz zurückgeklappt sein.
9. **Nach hinten muss der Roboter 0,5 m weit gesehen haben.** Beim Griff steht der Ellbogen außen ab. Fährt der Roboter mit stillem Arm zurück, bis die Schulter 0,68 m vor der Kante steht, zieht er ihn neben und hinter der alten Stelle der Schulter vorbei. Der Arm nimmt nur Griffe, bei denen er dort nicht blind hindurchkommt. Mit 0,5 m bleiben an 60 Flächen und 40 Fächern alle möglich, mit 0,4 m gibt es an 12 von 60 Flächen keinen mehr. Die Grenze ist scharf: Von einem leeren Tisch holt der Arm einen Becher mit 47 cm in 12 von 12 Fällen nach zwei bis vier Blicken, mit 42 cm in 2 von 12, und dann nur waagrecht (01.01.2027).
   Am Standplatz selbst sieht der L2 dort nichts, er weiß es vom Heranfahren. Dafür beginnt die Anfahrt etwa 0,77 m weiter weg, als der Roboter am Ende steht: am Tisch 1,05 m vor der Kante, an der Arbeitsplatte 1,15 bis 1,20 m. Für den zweiten Gegenstand am selben Tisch genügt der Anlauf nach dem Wegfahren, der L2 des HomeMy merkt sich, was er beim ersten gesehen hat. Was er vor mehr als 5 Minuten gesehen hat, zählt nicht mehr, denn seitdem kann jemand gekommen sein. Reicht es nicht, sendet er nichts oder ein kürzeres Rechteck. Dann bleibt der Arm stehen, meldet `nicht_erreichbar` oder nimmt einen Griff mit angelegtem Ellbogen, und der Roboter fährt noch einmal von weiter weg heran.
10. **Im Schrankfach oder Regal** zählt die Kante des Bodens, auf dem der Gegenstand steht, nicht die eines Bodens darüber oder darunter. Der Roboter steht so weit davor wie vor einem Tisch dieser Höhe und muss dem Arm nicht sagen, dass es ein Fach ist: Wände und Böden sieht der Arm selbst (D2b).
   Welcher Boden es ist, muss dem Roboter jemand sagen. Ohne Angabe nahm der L2 des HomeMy den untersten ab 0,55 m, in der Simulation in 48 von 82 Fällen den richtigen. Seit dem 27.12.2026 nennt der Auftrag die Höhe der Fläche auf 5 cm genau (`/table_approach`). Böden liegen mindestens 26 cm auseinander, das genügt.
11. **Runde Tische** haben keine gerade Kante. Der Roboter meldet eine Gerade, die den Tisch vorn berührt: Alles vom Tisch liegt dahinter, kein Punkt davor. Am einfachsten ist die quer zum Roboter: Dann ist die Drehung 0, und `position` ist der vorderste Punkt des Tisches, auch wenn er neben der Mitte des Roboters liegt. Mehr muss er dem Arm nicht sagen. Neben der Rundung weicht der Tisch zurück, dort kann ein Stuhl stehen: Hinter der Geraden sieht der Arm selbst nach, wie an jeder Kante.
   Am besten fährt er in der Richtung vom Gegenstand zur Tischmitte heran, dann liegt der Gegenstand am wenigsten weit hinter der Geraden. Er darf daneben bleiben, wenn er so schneller da ist: bis 40 Grad, wenn die Tischmitte vom Gegenstand aus zur Robotermitte hin liegt, bis 25 Grad, wenn sie außen liegt, beim rechten Arm also rechts. In diesem Bereich gelangen 112 von 113 Griffen, weiter außen als 30 Grad nur 18 von 29 (29.12.2026, ohne MoveIt). Dort weicht der Tisch genau da zurück, wo die Hand hindurch muss, und hinter diesem Stück Luft ist nur der ferne Boden, den die Handkamera nicht misst: Der Arm bleibt stehen und meldet `zugestellt`. Ein zweiter Versuch geht dann in Richtung Tischmitte.
   Wie weit der Roboter vor der Geraden steht, sagt derselbe `standplatz.py`. Für ovale Tische und abgerundete Ecken gilt dasselbe.
   Mit dem L2 fährt der HomeMy seit dem 29.12.2026 an runde Tische heran (Wunsch des Besitzers). Er meldet die Gerade im Mittel 3 bis 6 mm zu weit hinten, höchstens 1 cm. Das deckt die Reserve.

| Grenze | Wert |
| --- | --- |
| Höhe | 0,40 bis 1,20 m. Wie weit der Arm wo reicht, steht in [`roboterarm_planning`](../src/roboterarm_planning/README.md) |
| Schulter bis Kante | 0,22 bis 0,80 m |
| Drehung | höchstens 10 Grad |
| Schwankung der fünf Messungen | 2 cm, 3 Grad, 1 cm Höhe |

Geschrieben in [`flaeche.py`](../src/roboterarm_planning/roboterarm_planning/flaeche.py) ohne ROS und [`flaeche_lesen.py`](../src/roboterarm_planning/roboterarm_planning/flaeche_lesen.py).

## Was damit noch fehlt

- **Andere Dinge** auf der Fläche, Hängeschränke darüber und Schränke daneben sagt ihm niemand. Er sieht sie selbst ([Umsehen](../src/roboterarm_nachmessen/README.md#umsehen)).
- **Was der Roboter neben sich nicht sieht.** Der L2 des HomeMy erkennt eine offene Tür, eine Wand und einen vorstehenden Kühlschrank (252 von 252 Fällen, Simulation der L2-Sitzung). Er sieht kein Glas und nichts, was nur über 1,45 m hängt, etwa eine Dunstabzugshaube.
- **Neben und hinter der Schulter** sieht der L2 am Standplatz nichts. Auf 0,8 m Höhe misst er erst ab 5 cm vor der Schulter, auf 1,2 m ab 20 cm. Den Rest merkt er sich vom Heranfahren. Eine Lücke bleibt: Kommt danach jemand neben oder hinter die Schulter, merkt er es bis zu 5 Minuten lang nicht. Der kleine LiDAR könnte dort Beine sehen, das hat die L2-Sitzung als eigenen Baustein vorgeschlagen. Wird der Roboter von Hand geschoben oder sein Programm neu gestartet, ist das Gemerkte weg; dann sendet er nichts, und der Arm bleibt stehen.
- **Hängeschränke über einer Arbeitsplatte** sind meist zu hoch und liegen hinter deren Kante. Aus ihnen greift der Arm nicht.
- **Flächen über 0,94 m** sieht der L2 des HomeMy nicht mehr von oben. Dort muss die Handkamera messen.
- **Am Amadeus** ist offen, welcher Sensor die Kante misst.
