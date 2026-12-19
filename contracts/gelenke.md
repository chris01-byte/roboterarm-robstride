# Gelenke: Namen, Nullstellung, Drehrichtungen und Grenzen

Dieser Vertrag gilt für Treiber, Armmodell, Bahnplanung und die Roboter-Repos. Ein Test prüft das Armmodell gegen diese Tabellen: `src/roboterarm_description/test/test_model.py`.

## Rahmen des Arms

Der Rahmen `arm_base_link` sitzt am Fuß des Arms.

- Ursprung auf der J1-Achse, 8 mm unter der Unterseite der Halteplatte.
- x zeigt nach vorn, y nach links, z nach oben. Das gilt für den Anbau als rechter Arm.
- Die Halteplatte zeigt nach +y, also zur Robotermitte.

Wo dieser Rahmen am Roboter sitzt, legt das jeweilige Roboter-Repo fest.

## Nullstellung

Die Nullstellung ist die Stellung, in der der Arm ohne Strom hängt und in der der Roboter fährt. Alle sechs Winkel sind null, wenn:

- der Arm senkrecht nach unten hängt,
- der Greifer nach unten zeigt,
- die Kamera innen am Greifer sitzt, also zum Roboter hin auf der Seite +y,
- die Backen nach vorn und hinten öffnen.

So steht nichts seitlich über die Schulter hinaus, und der Roboter bleibt beim Fahren nicht an der Kamera hängen.

## Gelenke

| Gelenk | Name | Aufgabe | Plus dreht | Grenzen | Antrieb |
| --- | --- | --- | --- | --- | --- |
| J1 | `arm_j1` | Schulter drehen | den gehobenen Arm nach innen | −120° bis +10° | RS02 |
| J2 | `arm_j2` | Arm heben | den Arm nach vorn und oben | 0° bis +105° | RS02 mit 5:1-Getriebe |
| J3 | `arm_j3` | Oberarm drehen | den gebeugten Unterarm nach innen | −30° bis +150° | RS02 |
| J4 | `arm_j4` | Ellenbogen | den Unterarm nach vorn | −120° bis +120° | RS02 |
| J5 | `arm_j5` | Unterarm drehen | die Kamera von innen nach vorn | −10° bis +200° | RS00 |
| J6 | `arm_j6` | Handgelenk | den Greifer zur Kameraseite | −122° bis +100° | RS00 |

Programme rechnen in Radiant. Grad stehen nur in Dokumenten.

Die Grenzen stammen aus der Armprüfung am früheren CAD. Am CAD V1.0 sind sie noch nicht nachgeprüft.

### J5 im Einzelnen

| Winkel | Lage der Kamera | Wofür |
| --- | --- | --- |
| 0° | innen | Ruhe, Fahren, stromlos |
| +90° | vorn | Tragen, Bereit, Greifen |
| +180° | außen | Suchblicke |

Der Bereich von −10° bis +200° ist der Arbeitsstand vom 19.12.2026. Er deckt Ruhe, Arbeit und Suchblicke ab. Die genauen Bereiche aller Gelenke werden am gebauten Arm nachgeprüft. Die Mitte liegt bei „Kamera vorn“. Dort sollten die Kabel an J5 entspannt sein, dann verdrehen sie sich nach beiden Seiten um höchstens 105°.

## Feste Rahmen am letzten Glied

| Rahmen | Lage | Achsen |
| --- | --- | --- |
| `arm_grasp_point` | Mitte zwischen den Greifpads | z in Greifrichtung, y entlang der Backenbewegung, x zur Kameraseite |
| `arm_finger_tip` | Fingerspitzen, 19 mm vor dem Greifpunkt | wie der Greifpunkt |
| `arm_camera_nominal` | Mitte des Frontglases der Gemini 305 laut CAD | x in Blickrichtung |

`arm_camera_nominal` ist nur ein Startwert. Die echte Lage der Kamera liefert die Kalibrierung.

## Vorsatz

Alle Namen beginnen mit `arm_`. Das Modell nimmt einen anderen Vorsatz als Parameter an.
