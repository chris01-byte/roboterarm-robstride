# CAD des Arms

| Datei | Inhalt |
| --- | --- |
| `arm_v1.0.step` | Rechter Arm mit Greifer und Handkamera, Export aus Fusion vom 19.12.2026. |
| `arm_v1.0_massbild.png` | Maßbild mit den sechs Achsen, von vorn und von rechts. |

Diese Datei ist die gültige Geometrie des Arms. Ältere Fassungen gelten nicht mehr.

![Maßbild](arm_v1.0_massbild.png)

## Koordinaten der Datei

- Ursprung auf der J1-Achse, z nach oben, Maße in mm.
- Die Datei ist gegenüber dem Roboter um 180° um z gedreht gezeichnet. Die Halteplatte zeigt in der Datei nach +x, am Roboter zur Robotermitte.
- Am Roboter gilt deshalb: außen ist −x der Datei, vorn ist −y der Datei.
- Das gilt für den Anbau als rechter Arm wie im bisherigen Robotermodell von HomeMy.

## Achsen und Längen

Gemessen an den Zylinderflächen der Motoren, in Koordinaten der Datei. Alle Messwerte stehen in `src/roboterarm_description/config/cad_reference.json`.

| Gelenk | Aufgabe | Antrieb | Achse |
| --- | --- | --- | --- |
| J1 | Schulter drehen | RS02 | z durch x 0, y 0 |
| J2 | Arm heben | RS02 mit 5:1-Getriebe | x durch y −0,34, z −51,13 |
| J3 | Oberarm drehen | RS02 | z durch x 0, y 0 |
| J4 | Ellenbogen | RS02 | x durch y 0, z −340,00 |
| J5 | Unterarm drehen | RS00 | z durch x 0,10, y 0 |
| J6 | Handgelenk | RS00 | x durch y 0, z −501,79 |

| Strecke | Länge |
| --- | --- |
| J2 bis J4 | 288,9 mm |
| J4 bis J6 | 161,8 mm |
| J6 bis Greifpunkt | 187,2 mm |
| J6 bis Fingerspitze | 206,3 mm |

Der Greifpunkt ist die Mitte zwischen den Greifpads bei z −689,03. Er liegt 0,6 mm neben der J5-Achse.

## Gezeichnete Stellung

Der Arm hängt, die Backen sind halb offen mit 42,9 mm zwischen den Pads. Die Kamera sitzt am Roboter hinten am Greifer und blickt an den Fingern entlang nach unten, um 12° zur Greifermitte geneigt.

Das ist nicht die Nullstellung. In der Nullstellung sitzt die Kamera innen, zum Roboter hin. Die gezeichnete Stellung entspricht J5 = −90°, „Kamera vorn“ liegt bei J5 = +90° und J4 = 50°. Siehe [`contracts/gelenke.md`](../../contracts/gelenke.md).

## Abstützlagerung

Neu gegenüber älteren Fassungen: an J1 ein Lager 50 × 65 × 7, unter dem J3-Motor ein Axiallager 35 × 52 × 4. Die Lagerung ist noch nicht nachgerechnet.

## Bekannte Auffälligkeiten der Datei

| Befund | Wo |
| --- | --- |
| Teil doppelt an derselben Stelle | „J2 Motorhalter-Arm drehen“, Exemplare :1 und :2 |
| Greifpad doppelt | „Greifpad_R:2“ und „Komponente177“ |
| Zwei Teile liegen 350 mm neben dem Arm | Lager „8x19x6“ und die Abtriebsscheibe des Dynamixel |
| Vier Komponenten ohne Körper | „Spindel_Tr8x2“, „Kamerahalter_Alu_2mm“, „J6 Handgelenk henen/senken + Adapterplatte für Greifer“, „J5-Oberarm schwenken“ |

Das Armmodell lässt diese Teile weg.

## Bezeichnungen

Die Teilenamen in der Datei zählen die Motorhalter. Die Gelenknummern J1 bis J6 in diesem Repo zählen nach der Aufgabe, wie in der Tabelle oben.
