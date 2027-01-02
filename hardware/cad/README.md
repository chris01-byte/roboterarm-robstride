# CAD des Arms

| Datei | Inhalt |
| --- | --- |
| `arm_2027-01-01.step` | Rechter Arm mit Greifer und Handkamera, Export aus Fusion vom 01.01.2027 („HomeMy_Arm_rechts“). Veröffentlicht mit Zustimmung des Besitzers vom 02.01.2027. |
| `arm_2027-01-01_massbild.png` | Maßbild dazu mit den sechs Achsen, von vorn und von rechts, gezeichnet mit `tools/cad/massbild.py`. |
| `arm_v1.0.step`, `arm_v1.0_massbild.png` | Die Fassung vom 19.12.2026. Sie gilt nicht mehr. |

Die Fassung vom 01.01.2027 ist die gültige Geometrie des Arms, so wird er gebaut (Entscheidung des Besitzers vom 01.01.2027). Ältere Fassungen gelten nicht mehr. Nur die Halteplatte ist noch nicht fertig, siehe unten.

![Maßbild](arm_2027-01-01_massbild.png)

## Neu gegenüber V1.0 vom 19.12.2026

| | V1.0 | jetzt |
| --- | --- | --- |
| J2 bis J4 | 288,9 mm | 290,9 mm, die J2-Achse liegt 2 mm höher |
| J1-Motor, Oberkante | z 56,4 mm | z 63,4 mm |
| Halteplatte, nur ein Ansatz | z 8 bis 15 mm, reicht 80,9 mm zur Robotermitte | z 12 bis 22 mm, reicht 73,9 mm zur Robotermitte |
| Oberarm berührt die Basis | ab J2 = 108,5° | ab J2 = 110,5° |

Der J2-Halter ist neu. Alle Glieder ab J3 sind gleich geblieben, auch Greifer und Kamera.

**Die Halteplatte ist nur ein Ansatz.** Am Ende sitzt der Arm an einem Hublift, und die Adapterplatte vom Linearwagen zu J1 ist noch nicht entworfen (Angabe des Besitzers vom 02.01.2027). Länge und Dicke der Halteplatte sagen deshalb nichts darüber, wo der Arm am Roboter sitzt. Das legt das Roboter-Repo fest, am HomeMy mit der J1-Achse 0,26 m neben der Robotermitte. Dort hat der neue Arm Platz: `koerper_pruefen` findet in den sechs festen Haltungen, den 24 Kalibrierlagen und rund 258 Haltungen am Tisch keine Berührung. Am engsten ist es wie bisher in der Ruhe, mit 12 mm zur Glocke. Sitzt die Achse nur 25,5 cm neben der Mitte, sind es 7 mm, bei 25 cm 2 mm.

**Was die Adapterplatte halten muss,** ruhend gerechnet mit den Massen aus dem CAD: Waagrecht ausgestreckt und mit 0,85 kg in der Hand kippt der Arm mit 12,3 Nm um die J1-Achse, leer mit 7,0 Nm. Dazu kommt das Gewicht, 37 N ab J1 mit Last. Vor allem muss sie steif sein: Gibt sie um 0,1° nach, sinkt die Hand um 1 mm. Eine flache Platte wie der Ansatz (85 mm breit, 10 mm dick, angenommen 41 mm frei) gäbe aus PETG oder PLA grob 2° nach, sobald der Arm zur Seite zeigt. Das sind rund 2 cm an der Hand, ohne Last gut 1 cm. Zur Seite zeigt er auch beim Umsehen, und dort darf die Kamera nur 5 mm danebenliegen. Aus Aluminium wäre es unter 1 mm, aus Kunststoff braucht es Rippen.

## Koordinaten der Datei

- Ursprung 0,14 mm neben der J1-Achse, z nach oben, Maße in mm.
- Die Datei ist gegenüber dem Roboter um 180° um z gedreht gezeichnet. Die Halteplatte zeigt in der Datei nach +x, am Roboter zur Robotermitte.
- Am Roboter gilt deshalb: außen ist −x der Datei, vorn ist −y der Datei.
- Das gilt für den Anbau als rechter Arm wie im bisherigen Robotermodell von HomeMy.

## Achsen und Längen

Gemessen an den Zylinderflächen der Motoren, in Koordinaten der Datei. Alle Messwerte stehen in `src/roboterarm_description/config/cad_reference.json`.

| Gelenk | Aufgabe | Antrieb | Achse |
| --- | --- | --- | --- |
| J1 | Schulter drehen | RS02 | z durch x 0, y 0,14 |
| J2 | Arm heben | RS02 mit 5:1-Getriebe | x durch y −0,20, z −49,13 |
| J3 | Oberarm drehen | RS02 | z durch x −0,01, y 0,14 |
| J4 | Ellenbogen | RS02 | x durch y 0,14, z −340,00 |
| J5 | Unterarm drehen | RS00 | z durch x 0,10, y 0 |
| J6 | Handgelenk | RS00 | x durch y 0, z −501,79 |

| Strecke | Länge |
| --- | --- |
| J2 bis J4 | 290,9 mm |
| J4 bis J6 | 161,8 mm |
| J6 bis Greifpunkt | 187,2 mm |
| J6 bis Fingerspitze | 206,2 mm |

Der Greifpunkt ist die Mitte zwischen den Greifpads bei z −689,03. Er liegt 0,6 mm neben der J5-Achse.

## Gezeichnete Stellung

Der Arm hängt, die Backen sind halb offen mit 42,9 mm zwischen den Pads. Die Kamera sitzt am Roboter hinten am Greifer und blickt an den Fingern entlang nach unten, um 12° zur Greifermitte geneigt.

Das ist nicht die Nullstellung. In der Nullstellung sitzt die Kamera innen, zum Roboter hin. Die gezeichnete Stellung entspricht J5 = −90°, „Kamera vorn“ liegt bei J5 = +90° und J4 = 50°. Siehe [`contracts/gelenke.md`](../../contracts/gelenke.md).

## Abstützlagerung

An J1 sitzt ein Lager 50 × 65 × 7, am J2-Getriebe ein Kugellager 61711 und ein Axiallager 35 × 52, unter dem J3-Motor ein Axiallager 35 × 52 × 4. Die Lagerung ist noch nicht nachgerechnet.

## Aufbau der Datei

Die Baugruppen heißen nach den Gliedern, `Link0_Basis` bis `Link6_J6_Greifer`, die Teile nach ihrem Gelenk, zum Beispiel `J2_Motorhalter`. Doppelte oder verirrte Teile wie in V1.0 gibt es nicht mehr, das Armmodell nimmt alle 210 Körper.

Massen, Schwerpunkte und Trägheiten stehen nicht in der STEP-Datei. Der Besitzer hat sie als MuJoCo-Modell aus demselben Fusion-Stand übergeben, sie stehen in `src/roboterarm_sim/config/sim.yaml` und `src/roboterarm_mujoco/config/mujoco.yaml`. Die Gelenkachsen dieses Modells und die hier gemessenen stimmen auf 0,01 mm überein.

## Bezeichnungen

Ein Motorhalter heißt nach dem Gelenk, dessen Motor er trägt. Der Motor sitzt im Glied davor: `J3_Motorhalter` gehört zu Glied 2.
