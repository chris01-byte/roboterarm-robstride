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
| `roboterarm_planning/flaeche.py`, `flaeche_lesen.py` | Die gemessene Abstellfläche: prüft die Messung des Roboters und setzt sie in die Szene ([Vertrag](../../contracts/flaeche.md)). Nur das Lesen braucht ROS. |
| `roboterarm_planning/karte.py` | Karte der Umgebung in Zellen von 5 mm: Was die Handkamera frei gesehen hat, ist frei, alles andere gesperrt. Ohne ROS. Wie der Arm sie füllt: [Umsehen](../roboterarm_nachmessen/README.md#umsehen). |
| `roboterarm_planning/erreichbar.py` | Ist ein Gegenstand von hier aus greifbar? Schnell, ohne ROS. |
| `roboterarm_planning/standplatz.py`, `config/standplatz.yaml` | Wie weit vor einer Fläche der Roboter stehen soll, je Höhe und Tiefe. Gerechnet mit `tools/greifraum/standplatz.py`. |
| `roboterarm_planning/griff.py` | Griffstellungen für einen Gegenstand auf dem Tisch, ohne ROS. Für runde Gegenstände `candidates`, für eine gedrehte Schachtel `box_candidates`. |
| `roboterarm_planning/pruefung.py` | Prüft Bahnen mit der genauen Oberfläche der Glieder gegen die Szene und misst ihre Abstände, ohne ROS. |
| `roboterarm_planning/planer.py` | Zugang zu MoveIt: planen, ausführen, Szene ändern. Neue Bahnen beginnen am Sollwert des Bahnreglers. Startstellungen bis 2° jenseits einer Grenze setzt er auf die Grenze. Mit `extra` stehen Körper nur für diese eine Planung im Weg. Vor jeder Fahrt hört der Wächter, wo der Arm unterwegs Luft hat (`announce`, [Vertrag](../../contracts/frei.md)). |
| `roboterarm_planning/griffablauf.py` | Plant einen Griff Schritt für Schritt und fährt auf Wunsch genau die geprüften Bahnen. |
| `roboterarm_planning/aufrecht.py` | Sucht Wege, auf denen der Gegenstand im Greifer senkrecht bleibt, und die Fahrhaltung: [Senkrecht tragen](#senkrecht-tragen). Ohne ROS. |
| `roboterarm_planning/gewicht.py`, `config/gewicht.yaml` | Wiegt beim Anheben, was im Greifer ist: aus den Momenten der Gelenke, einmal ohne und einmal mit Gegenstand. Ohne ROS. |
| `roboterarm_planning/griffmeldung.py` | Meldet auf `arm/griff`, wie ein Griff ausging, mit einem Satz für die Person ([Vertrag](../../contracts/griff.md)). |
| `roboterarm_planning/szene_node.py` | Lädt die Szene in MoveIt, Knoten `pruefszene`, Parameter `koerpermodell` und `arm`. |
| `test/test_planung.py` | 101 Prüfungen, ohne ROS. |
| `test/test_flaeche.py` | 40 Prüfungen der gemessenen Fläche, für beide Arme, ohne ROS. |
| `test/test_flaeche_lesen.py` | 12 Prüfungen, wie der Arm nach ihr fragt. Braucht ROS, aber keine Simulation. |
| `test/test_standplatz.py`, `test/test_erreichbar.py` | 33 Prüfungen des Standplatzes, ohne ROS. Eine rechnet Stichproben der Tabelle nach. |
| `test/test_aufrecht.py` | 19 Prüfungen der senkrechten Wege, ohne ROS. |
| `test/test_installiert.py` | Nimmt jedes Python-Paket alle seine Dateien mit, wenn es installiert wird? |
| `test/test_gewicht.py` | 39 Prüfungen von Wiegen und Meldung, ohne ROS. Wie genau es am Arm mit Reibung wiegt, prüft `test_wiegen.py` in [`roboterarm_sim`](../roboterarm_sim/README.md). |
| `test/test_planer.py` | Was in der Anfrage an MoveIt steht, wie der Arm sich nach dem Durchhang einstellt, und was der Wächter vor jeder Fahrt hört. Braucht die ROS-Nachrichten, aber kein laufendes MoveIt. |

## Szene und Körpermodell

Die Szene besteht aus dem Körper des Roboters, dem Tisch und dem Boden. Den Körper liefert das Roboter-Repo als Körpermodell im Format 1 ([`contracts/koerpermodell.md`](../../contracts/koerpermodell.md)): Quader im Roboterrahmen, die Lage der Arme und der Hubweg. `szene.py` rechnet es in den Armrahmen um.

Welches Modell gilt: `szene.load(koerper=…)`, sonst die Umgebungsvariable `ROBOTERARM_KOERPER`, sonst das Modell, das `pruefszene.yaml` nennt. Mehrere Prozesse lesen die Szene, deshalb gilt für den Roboter und für Simulationen die Umgebungsvariable, gesetzt für Startdatei und Ablaufskript. Die Parameter `koerpermodell` und `arm` des Knotens `pruefszene` ändern nur die MoveIt-Szene. Fehlt eine angegebene Datei, plant nichts; es gibt keinen stillen Rückfall auf das Beispiel.

Das Beispiel `koerper_beispiel.yaml` gibt genau die Quader der früheren Prüfszene: Sockel, die schlankere Glocke in sechs Stufen, die Säule und das L2-Gehäuse. Die Quader sind überall etwas größer als die echte Rundung. Die Säule steht 85 mm neben der J1-Achse. Der Tisch ist 0,75 m hoch und beginnt 0,25 m vor der Schulter.

Einen anderen Tisch geben `szene.load(tisch=(0.28, 0.72))` oder für alle Prozesse `ROBOTERARM_TISCH="0.28 0.72"`: Kante 0,28 m vor der Schulter, Oberkante 0,72 m über dem Boden. Das ist für Prüfungen und Simulationen. Am Roboter kommt die Fläche aus seiner Messung, siehe „Jede Fläche“.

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

**Schachtel:** Sie steht meist gedreht. `box_candidates` probiert mit waagrechter Hand zuerst die Richtungen, in denen die Backen flach anliegen, dann immer schrägere bis 45°, also über Eck. Geneigte Griffe kommen zuletzt, weil die Schachtel damit in „Tragen am Tisch“ schief hängt. Mit MuJoCo gerechnet (40 × 60 mm, 20 N, Reibwerte 0,4 bis 1,0) hält sie in jeder Drehung: Steht sie wenig schräg, dreht sie sich beim Schließen gerade. Steht sie sehr schräg, sitzt sie fest über Eck. Dazwischen verkantet sie und rutscht bis 2,2 mm. Bis sie flach anliegt, schieben die Backen sie vom Greifer weg, bei 30° um bis zu 13 mm; dafür hält der Arm dahinter 15 mm frei (26.12.2026). Nur flache Griffe erreicht der Arm an den zehn Plätzen der Griffserie (`ablauf_serie.py`) bei 40 % der Drehungen.

Der Vorgriff bleibt mindestens 1° vor jeder Gelenkgrenze (`LIMIT_MARGIN`). Am Vorgriff wird gegen den Durchhang nachgestellt, in der Simulation um bis zu 0,6°. Läge ein Gelenk auf seiner Grenze, lehnte MoveIt das ab. Mit 2° fiel die vorderste Reihe der Griffkarte weg, dort steht J3 im Vorgriff bei 148° bis 149°.

**Wiegen:** Der Arm hebt zuerst nur 3 cm und wiegt dabei. Was über 0,85 kg liegt, mit 0,10 kg Spielraum für die Messung, stellt er denselben Weg gerade wieder ab: Ab 1,19 kg gäbe J4 in der ungünstigsten Stellung nach. In der Simulation liegt die Messung höchstens 0,03 kg daneben, mit dreifacher Reibung 0,05 kg. J2 allein läge wegen seines Getriebes bis 0,5 kg daneben, deshalb zählt jedes Gelenk nach Hebel und Reibung. Am echten Arm sind Reibung und Eichung noch zu bestimmen.

## Senkrecht tragen

Auf freien Fahrten dreht MoveIt alle sechs Gelenke gleichmäßig. Eine Tasse kippte dabei: vom angehobenen Griff nach „Tragen am Tisch“ im Mittel um 25, höchstens um 54 Grad, von dort nach „Tragen“ um 46 bis 63 Grad (20 Griffe, gerechnet am 29.12.2026).

`aufrecht.py` sucht den Weg deshalb nur in J1 bis J4. J5 und J6 folgen daraus: Zu zwei von drei Stellungen der ersten vier Gelenke gibt es eine Hand, in der der Gegenstand senkrecht steht, fast nie zwei. So steht er auf dem ganzen Weg genau senkrecht, nicht nur ungefähr.

1. **Gerade** in J1 bis J4, das reicht am Tisch immer.
2. **Über einen Zwischenhalt** wie in „Tragen“: erst zurück, dann hinunter. Das braucht er über einer Küchenzeile, wo der gerade Weg durch die Platte führte.
3. **Gesucht** mit zwei Bäumen, die aufeinander zuwachsen (RRT-Connect), wenn beides nicht geht.

Danach rundet er die Ecken und gibt jedem Punkt seine Zeit, mit denselben Grenzen wie MoveIt. Geprüft wird unterwegs die genaue Oberfläche des Arms, die Hülle, mit der MoveIt plant, und ob der Gegenstand den eigenen Arm trifft. Wie jede Bahn geht der Weg danach noch durch die unabhängige Prüfung.

**Über einer Fläche, die er erst kennenlernt,** reicht das nicht: Der schon gesehene Raum ist anfangs schmal, und die zufällige Suche fand darin oft minutenlang nichts. Dort gibt es ein **Wegenetz** (`Wegenetz`): 1500 Haltungen mit senkrechtem Gegenstand und die geraden Wege zwischen Nachbarn, einmal je Fläche in 5 s gerechnet. Nach jedem Bild schlägt der Arm darin nur noch nach, was versperrt ist und durch wie viel Ungesehenes ein Weg führt. Genau geprüft wird nur der beste. Er sagt auch, wohin die Kamera als Nächstes sehen muss.

- **Führt zu keinem Ziel ein Weg, baut er das Netz aus:** dort, wo seine Teile sich am nächsten kommen, und mit Haltungen, in denen ein Gelenk fast an seiner Grenze steht. Neben einer Wand kommt er vor der Fläche nur mit ganz gebeugtem J4 hoch, und so eine Haltung würfelt man fast nie. Mit 35 cm Platz neben der Schulter gab es danach in 32 von 32 Versuchen einen Weg, mit 30 cm in 14 von 16, vorher in keinem von 24 (Fund der L2-Sitzung, 29.12.2026).
- **Ein Stück, an dem erst die genaue Prüfung scheitert, merkt es sich** bis zum nächsten Bild. Vorher legte der Arm manchmal minutenlang denselben Weg wieder vor (30.12.2026).

Gerechnet an Flächen von 0,55 bis 0,92 m, 39 Griffe, der Roboter 68 und 60 cm vor der Kante: Alle 78 Wege in die Fahrhaltung gelingen, gefunden in höchstens 2,6 s, gefahren in 4 bis 10 s.

## Unabhängige Prüfung

MoveIt prüft mit den einfachen Kollisionskörpern. `pruefung.py` legt Punkte im Abstand von etwa 4 mm auf die genaue Oberfläche jedes Glieds und prüft jede Bahn in Schritten von höchstens 1° gegen die Szene. Der Greifer zählt dabei doppelt: halb offen wie in der CAD-Datei und ganz offen, denn dann ist er 43 mm breiter (`greifer_offen.py`). So fällt ein Fehler in den Kollisionskörpern oder in MoveIt auf. Was der Arm hält, prüft sie mit: `held_surface` legt Punkte auf den Gegenstand am Greifpunkt, `check_path(..., attached=...)` führt ihn mit dem Greifer mit.

`check_path` meldet nur Berührungen der geplanten Bahn. Der wirkliche Arm hängt aber etwas darunter. Deshalb nennt `clearances` die Abstände einer Stellung und `too_near` die engste Stelle einer Bahn, die näher als gefordert kommt. `roboterarm_nachmessen` fährt damit nur Bahnen, die 10 mm Luft lassen, siehe dort unter „Wie der Arm fährt“.

### Wo der Arm ist und wohin der Regler zeigt

Der Regler gleicht die Schwerkraft nicht aus. Am Greifpunkt hängt der Arm deshalb bis 5,5 mm unter seinem Sollwert, mit 0,4 kg im Greifer etwa 8 mm. MoveIt kennt nur einen von beiden Orten, und zwischen anderen Dingen kommt es auf diese Millimeter an. Deshalb wird immer geplant und geprüft, wo der Arm wirklich ist:

- `Planer.trim` schiebt den Sollwert um den Durchhang nach, bis der Arm selbst dort steht, wo seine letzte Bahn endete. Dabei kommt er dem geprüften Ort nur näher. Hängt ein Gelenk weiter daneben, als es ein Motor an seiner Momentgrenze könnte (0,06 rad), klemmt etwas, und nichts bewegt sich.
- Die nächste Bahn beginnt dort (`Planer.start`). Beim Fahren führt `execute` ohne Ruck vom Sollwert in sie hinein.
- Auf den kurzen geraden Strecken am Gegenstand bleibt der Vorhalt bis zum Ende. Sonst fasst der Arm ihn 5 mm tiefer an als geplant, und beim Heben ragt er 5 mm höher als gerechnet.
- `drive_back` fährt die letzte Bahn denselben Weg zurück, etwa um einen Gegenstand wieder hinzustellen.

Bevor der Roboter wegfährt, stellt der Arm noch einmal nach. In der Simulation steht er dann mit Last auf 0,5 mm dort, wo der Rückweg geprüft ist.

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

## Jede Fläche

Der Arm greift von Tisch, Küchenzeile oder Kommode, ohne ihre Höhe vorher zu kennen (Wunsch des Besitzers vom 26.12.2026). Kein Möbel ist ein Sonderfall, überall läuft dasselbe:

1. **Messen.** Der Roboter steht und meldet Kante, Drehung und Höhe ([Vertrag](../../contracts/flaeche.md)). Ohne gute Messung bleibt der Arm hängen und sagt, warum.
2. **Einsetzen.** Die Fläche kommt mit Reserve in die Planung. Darunter gilt alles als zu, bis zum Boden.
3. **Umsehen, greifen.** Was auf der Fläche und darüber ist, sieht der Arm selbst ([Umsehen](../roboterarm_nachmessen/README.md#umsehen)). Hinter die Kante kommt er nur, wo die Handkamera freien Raum gesehen hat. Passt schon beim ersten Blick die Höhe der Fläche nicht, bleibt er stehen.
4. **Wegtragen.** An Tischen bis 0,79 m nimmt der Arm den Gegenstand in „Tragen am Tisch“, wenn dort nichts steht. Sonst hebt er ihn 8 cm an, zwischen hohen Dingen auch nur 4 cm, und hält still. Dass der Roboter so gerade zurückfahren kann, steht schon fest, bevor der Arm zugreift.
5. **Nach „Tragen“.** Der Roboter steht wieder, 0,68 m vor der Kante, ohne Platz hinter sich 0,60 m. Der Arm misst die Kante neu und plant mit der Karte von vorhin. Hängt der Gegenstand noch über der Fläche, zieht er ihn erst gerade weiter zurück.

### Der Standplatz

Je höher die Fläche, desto weiter weg steht der Roboter. Neben einer Küchenzeile ist die Schulter nur 15 cm höher als die Platte, und nahe Gegenstände lägen im Ellbogen. `standplatz.bester(hoehe, tiefe)` nennt den Abstand der Schulter zur Kante mit dem größten Spielraum. Gerechnet am 28.12.2026 und mit dem Armmodell vom 01.01.2027 nachgerechnet, mit dem Körpermodell des HomeMy und mit Griffen, die unter der Kante bis 8 cm vorstehen können, Hub ganz oben, Dose 65 mm, 15 cm außen bis 5 cm innen neben der Schulter:

| Höhe der Fläche | Schulter bis Kante | dort greifbar mit waagrechter Hand |
| --- | --- | --- |
| 0,55 m | 28 cm | nur schräg von oben, bis 16 cm hinter der Kante |
| 0,60 m | 28 cm | bis 16 cm |
| 0,65 m | 28 cm | bis 20 cm |
| 0,70 m | 28 cm | bis 24 cm |
| 0,75 m | 28 cm | bis 28 cm |
| 0,80 m | 31 cm | bis 24 cm |
| 0,85 m | 40 cm | bis 20 cm |
| 0,91 bis 1,00 m | 43 cm | bis 16 cm |
| 1,05 m | 46 cm, bis zum 31.12.2026 43 cm | bis 12 cm |

- **Steht der Gegenstand weiter hinten,** rückt der Roboter an der Küchenzeile etwas näher, bei 0,85 bis 0,93 m auf 40 cm. Dann reicht der Arm bis 20 cm.
- **Unter 0,55 m und über 1,05 m** ist nicht gerechnet. Für niedrige Flächen müsste der Hub herunter: 20 cm tiefer ist ein Couchtisch von 0,55 m für den Arm wie einer von 0,75 m.
- **Für ein Schrankfach oder Regal** gelten dieselben Abstände. Der Roboter muss also nicht wissen, ob vor ihm ein Tisch oder ein Fach ist. Der Boden liegt dabei zwischen 0,55 und 1,05 m hoch, das Fach ist mindestens 33 cm breit und innen 26 cm hoch, und der Gegenstand steht höchstens 20 cm hinter der Kante. Eine offene Tür daneben kennt der Arm, wenn der Roboter sie misst, siehe [unten](#neben-einer-offenen-tür).
- **Bis Tisch 0,79 m und 28 cm Abstand** hatte der Arm am 25.12.2026 eine Lücke, 38 cm vor der Schulter. Dort nimmt er seitdem einen Vorgriff von 8 statt 10 cm.

### Neben einer offenen Tür

Der Arm schwenkt vor der Kante bis 45 cm nach außen. Steht dort eine offene Schranktür, eine Wand oder ein vorstehender Kühlschrank, sagt ihm der Roboter, wie weit Platz ist (`flaeche/platz`, [Vertrag](../../contracts/flaeche.md)), und er plant mit einer senkrechten Wand an dieser Stelle. Gerechnet am 28.12.2026 an 24 Fächern mit offener Tür und 20 Flächen neben Wand oder Kühlschrank, der Gegenstand 20 cm außen neben der Schulter, mit dem ganzen Ablauf samt MoveIt:

| Der Roboter hat hinter die Schulter gesehen | Platz außen neben der Schulter | gelungen, von den Griffen, die es dort gibt |
| --- | --- | --- |
| 0,5 m, wie es der Vertrag verlangt | ab 35 cm | 17 von 18 |
| | 30 bis 35 cm | 4 von 4 |
| | 25 bis 30 cm | 0 von 1 |
| nur 0,21 bis 0,26 m, nach zu kurzer Anfahrt | alle | 3 von 5; in 12 weiteren Fällen gibt es keinen, meist weil der Ellbogen beim Wegfahren durch ungesehenen Raum käme |

Unter 25 cm gab es in allen 4 Fällen keinen Griff. Am Tag davor, noch ohne den Streifen vor der Kante, waren es 25 statt 24 Griffe. Keine Bahn kam näher als 19 mm an Tür, Wand oder Kühlschrank, in früheren Durchgängen 10 mm. Auch in den Raum, in den niemand gesehen hat, kam er nie. Drei der engsten Griffe ist er in MuJoCo mit echtem Kontakt gefahren, ohne anzustoßen.

Zu eng wird es beim ersten Blick: Dabei muss der ganze Arm vor der Kante bleiben, und der Ellbogen ragt nach außen. So viel Platz außen neben der Schulter braucht er, je nachdem, wie weit die Schulter vor der Kante steht:

| Höhe der Fläche | 28 cm davor | 33 cm | 38 cm | 43 cm |
| --- | --- | --- | --- | --- |
| 0,60 m | 18 cm | 16 cm | 14 cm | 10 cm |
| 0,70 m | 24 cm | 22 cm | 22 cm | 16 cm |
| 0,75 m | 24 cm | 26 cm | 24 cm | 28 cm |
| 0,80 m | 28 cm | 30 cm | 28 cm | 30 cm |
| 0,90 m | 32 cm | 32 cm | 32 cm | 30 cm |
| 1,00 m | 32 cm | 32 cm | 30 cm | 26 cm |

Weiter weg zu stehen hilft also nur an niedrigen Flächen. Ob nach dem ersten Blick auch ein Griff gelingt, zeigen 40 Arbeitsplatten von 0,84 bis 0,93 m mit einer Wand oder einem Kühlschrank daneben (ohne MoveIt): ab 30 cm Platz 5 von 8, mit 28 und 29 cm 1 von 8, darunter keiner. Mit nur 8 cm Streifen vor der Kante waren es mit 28 und 29 cm 6 von 8. Das ist der Preis dafür, dass zwischen dem, was der L2 meldet, und dem, was der Arm selbst ansieht, nichts übrig bleibt.

### Vor geschlossenen Türen

Geschlossene Nachbartüren und Schubladen liegen vor den Brettern eines Schranks auf, und ihre Griffe stehen noch weiter vor, zusammen bis 9 cm. Davon sagt dem Arm niemand etwas. Er hält den Raum bis 9 cm vor der Kante für belegt, bis er ihn gesehen hat ([so geht es](../roboterarm_nachmessen/README.md#umsehen)). Mehr als 5 cm unter der Fläche sind 8 cm immer belegt, dazu kommt der Zentimeter Luft, den er zu allem hält (D2d). Ohne das hätte er in 10 von 20 solchen Fällen eine Tür oder einen Griff berührt. Auch wenn alle Griffe und Pfannenstiele 8,5 bis 9 cm vorstehen und der L2 nichts davon meldet, bleibt er in 60 Fällen mindestens 18 mm davon weg (ohne MoveIt). Mit 9 cm auch unter der Fläche käme er an Platten um 0,92 m nur noch 16 statt 20 cm tief: Dort taucht der Ellbogen vor der Kante ein. Drei Griffe ist er mit echtem Kontakt gefahren, damals mit 8 cm Streifen, zwei davon mit 9 cm noch einmal, ohne anzustoßen: zwei neben der eigenen offenen Tür des Fachs, einen neben einem Pfannenstiel.

### Ergebnis

Gerechnet mit `ablauf_ankunft.py` ([`roboterarm_bringup`](../roboterarm_bringup/README.md)) am 28. und 29.12.2026, 292 Fälle, jeweils aus der hängenden Ruhe bis „Tragen“ nach dem Wegfahren, einmal 0,68 und einmal 0,60 m vor der Kante, mit den Messfehlern des L2 und 5 mm Abweichung zur Seite. „Gelungen“ zählt von den Griffen, die es dort gibt:

| Reihe | gelungen | zur wahren Fläche | zu Fremdem |
| --- | --- | --- | --- |
| Tische aus der Fahrsimulation, 0,72 bis 0,78 m, jeder vierte | 10 von 10 | 31 mm | |
| gewürfelt, 0,55 bis 0,94 m, vom Couchtisch bis zur Küchenzeile, jeder zweite | 30 von 30 | 20 mm | |
| dieselben Flächen, eng vollgestellt mit fremden Dingen (D2a) | 34 von 37, in 13 weiteren gibt es keinen | 29 mm | 14 mm |
| Schrankfächer und Regale, der Boden 0,55 bis 1,05 m hoch, 33 bis 80 cm breit, innen 26 bis 42 cm hoch, darin bis zu drei andere Dinge (D2b) | 39 von 39 | 31 mm | 14 mm |
| neben einer offenen Schranktür, einer Wand oder einem Kühlschrank (D2c) | 24 von 28, in 16 weiteren gibt es keinen ([Zahlen](#neben-einer-offenen-tür)) | 17 mm | 19 mm |
| zwischen geschlossenen Türen und über Schubladen mit Griffen (D2d) | 57 von 59 | 13 mm | 13 mm |
| runde Tische von 61 bis 149 cm Durchmesser, 0,55 bis 0,80 m hoch, an 25 von 40 stehen Stühle, der Roboter kommt bis 25 Grad (außen) oder 40 Grad (innen) schräg an (D2e, 29.12.2026, [Regel 11](../../contracts/flaeche.md)) | 40 von 40 | 21 mm | 22 mm |
| absichtlich falsche Messungen an drei Flächen, oder der Roboter sagt nichts über den Platz neben sich | 18 von 18-mal blieb der Arm stehen und nannte den Grund | | |

Ohne MoveIt gerechnet gelangen 40 von 40 Tischen und 59 von 60 gewürfelten Flächen.

Der Gegenstand stand dabei bis 9 cm neben der gemeldeten Stelle, und die Platte endete 60 cm hinter der Kante, was dem Arm niemand sagte. Die Handkamera sah die Fläche auf 1,8 mm dort, wo der Roboter sie gemessen hatte. Eine senkrechte Seite hält sie seit dem 29.12.2026 nicht mehr für die Fläche: Vorher maß sie an einem 1,02 m hohen Boden einmal 2,6 cm daneben, und der Arm blieb unnötig stehen. Meist reichten zwei Blicke, im Mittel 2,4 (ohne den Streifen vor der Kante 2,0: Den muss er mit ansehen). Am häufigsten fehlt ein Griff an hohen, frei stehenden Platten: Hinter ihnen ist nichts, wovor die Kamera freien Raum erkennen könnte, also bleibt der Arm stehen und meldet es. In einer Küche steht dort die Wand. Mit Kontaktphysik gefahren ist er bisher 27, mit Dose, Becher und Schachtel, ohne anzustoßen: drei an Flächen von 0,91 und 0,92 m, sieben zwischen fremden Dingen je drei aus Schrankfächern und neben Tür oder Kühlschrank, sechs an runden Tischen und fünf vor geschlossenen Türen.

Die freien Wege würfelt MoveIt jedes Mal neu, deshalb schwankt der kleinste Abstand: In acht Durchgängen der vollgestellten Flächen waren es 17, 14, 11, 15, 13, 15, 14 und 14 mm.

Bei den vollgestellten Flächen und den Schrankfächern weiß der Arm nichts von den fremden Dingen und Wänden, er muss sie selbst sehen ([Umsehen](../roboterarm_nachmessen/README.md#umsehen)). Ob es einen Griff gibt, rechnet das Skript vorher mit der ganzen Wahrheit aus. Der Ablauf vom Tag davor, noch ohne Karte, hätte in 32 der 50 Umgebungen etwas berührt und 29-mal davon nichts gemerkt.

Nach dem Wegfahren hängt der Gegenstand manchmal noch über dem Streifen vor der Kante. In zwei Durchgängen, mit 8 und mit 9 cm Streifen, fand der Arm bei 4 von 388 Griffen keinen Weg nach „Tragen“, bei einem davon nur auf 0,60 m nicht. Dann hält er still und sagt es. Bevor er den Streifen kannte, ging es in 14 ausgesuchten Umgebungen auch 0,56 und 0,52 m davor (26.12.2026); so nah reicht der Platz jetzt nicht mehr sicher.

Die Werte gelten für das Armmodell, nicht für den echten Arm.
