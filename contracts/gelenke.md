# Gelenke: Namen, Nullstellung, Drehrichtungen und Grenzen

Dieser Vertrag gilt für Treiber, Armmodell, Bahnplanung und die Roboter-Repos. Ein Test prüft das Armmodell gegen diese Tabellen: `src/roboterarm_description/test/test_model.py`.

## Rahmen des Arms

Der Rahmen `arm_base_link` sitzt am Fuß des Arms.

- Ursprung auf der J1-Achse, 12 mm unter der Unterseite der Halteplatte. Am CAD V1.0 waren es bis zum 31.12.2026 8 mm.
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

### CAN-Nummern

| Arm | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | --- | --- | --- | --- | --- | --- |
| rechts | 1 | 2 | 3 | 4 | 5 | 6 |
| links, vorgeschlagen am 23.12.2026 | 11 | 12 | 13 | 14 | 15 | 16 |

Am HomeMy sollen beide Arme an einem CAN-Bus hängen, dann darf keine Nummer doppelt sein. `motoren.yaml` beschreibt bisher nur den rechten Arm. Der linke braucht eine eigene Datei mit seinen Nummern und Drehrichtungen.

### Nullpunkt der Motoren

Jeder Motor wird beim Einrichten in der Nullstellung auf null gesetzt, **nur J5 bei +90°** (Kamera vorn). Das macht [`tools/einrichten`](../tools/einrichten/README.md). Das steht als `position_offset` in `motoren.yaml` und geht an den Treiber. Nach dem Einschalten kennt ein Motor nur Winkel von −180° bis 180°. J5 dreht bis 200° und steht bei den Kamerablicken am Tisch bis 192°. Mit dem Nullpunkt in der Mitte seines Bereichs bleibt sein Winkel trotzdem eindeutig.

Nach dem Einrichten mit dem Lesewerkzeug prüfen: Hängt der Arm mit der Kamera innen, melden alle sechs Gelenke etwa 0°. Wäre J5 versehentlich hängend genullt, meldete es 90°, und kein Programm würde das merken.

## Gelenke

| Gelenk | Name | Aufgabe | Plus dreht | Grenzen | Antrieb |
| --- | --- | --- | --- | --- | --- |
| J1 | `arm_j1` | Schulter drehen | den gehobenen Arm nach innen | −120° bis +10° | RS02 |
| J2 | `arm_j2` | Arm heben | den Arm nach vorn und oben | 0° bis +102° | RS02 mit 5:1-Getriebe |
| J3 | `arm_j3` | Oberarm drehen | den gebeugten Unterarm nach innen | −30° bis +150° | RS02 |
| J4 | `arm_j4` | Ellenbogen | den Unterarm nach vorn | −118° bis +118° | RS02 |
| J5 | `arm_j5` | Unterarm drehen | die Kamera von innen nach vorn | −10° bis +200° | RS00 |
| J6 | `arm_j6` | Handgelenk | den Greifer zur Kameraseite | −119° bis +100° | RS00 |

Programme rechnen in Radiant. Grad stehen nur in Dokumenten.

Die Grenzen stammen aus der Armprüfung am früheren CAD. Am gültigen CAD sind sie am 01.01.2027 nachgeprüft (A3, `tools/cad/grenzen_pruefen.py`): Jedes Gelenk wurde gedreht, bis sein Glied das Nachbarglied oder das Glied davor berührt. Benachbarte Glieder prüft MoveIt nicht gegeneinander, die eigene Bahnprüfung auch nicht. Dort schützen allein die Grenzen. Der Treiber lässt 3° hinter der Grenze zu, bei J2 6°, und auch dort darf nichts berühren.

| Gelenk | Grenzen | Erste Berührung | Teile im CAD |
| --- | --- | --- | --- |
| J1 | −120° bis +10° | keine zwischen −180° und +70° | Die Grenzen kommen vom Roboterkörper, nicht vom Arm. |
| J2 | 0° bis +102°, vorher +105° | +110,5° an der Basis, bei jedem Winkel von J1; +118° an der Schulter | `J3_Motorhalter` gegen `J1_Motorhalter_Basis`; `RobStride02` gegen `J2_Motorhalter` |
| J3 | −30° bis +150° | keine zwischen −90° und +210° | Die Grenzen kommen von Kabeln und Bauform. |
| J4 | −118° bis +118°, vorher ±120° | −122° und +122,5° | `J5_Motorhalter` gegen `J4_Motorhalter` |
| J5 | −10° bis +200° | keine zwischen −70° und +260° | Die Grenzen kommen von den Kabeln. |
| J6 | −119° bis +100°, vorher −122° | −124° und +123,5° | `Komponente155` am Greifer gegen `J6_Motorhalter` |

Bei J4 und J6 hätte die Grenze des Treibers die Berührung zugelassen. Jetzt bleiben an der Grenze etwa 3 mm Luft und an der Grenze des Treibers noch etwa 1 bis 2 mm. Die Winkel sind auf etwa 1° genau.

**J2 (Entscheidung des Besitzers vom 01.01.2027):** Bis dahin waren 105° erlaubt, und der Treiber schaltete bei 111° ab. Der Oberarm berührt die Basis aber schon ab 110,5°, am CAD V1.0 ab 108,5°. Das Werkzeug hatte bis dahin nur Nachbarglieder geprüft. Mit 102° schaltet der Treiber bei 108° ab, dort sind noch 3 mm Luft. Gerechnet bleibt an Tischen von 0,60 bis 1,00 m jeder Platz erreichbar.

Zu den Nachweisen: Die Berührwinkel stehen in `src/roboterarm_description/config/grenzen_cad.json`, ein Test hält jede Grenze mindestens 4° davor. Fertigungstoleranzen und Kabel sind im CAD nicht enthalten; die Drehbereiche werden am gebauten Arm nachgemessen.

Die Griffplanung hält den Vorgriff mindestens 1° vor jeder Grenze (`LIMIT_MARGIN` in `griffablauf.py`). Dort wird gegen den Durchhang nachgestellt, in der Simulation um bis zu 0,6°. Der Abstand gehört zum gemessenen Durchhang und wird mit der Schwerkraft-Vorsteuerung (A5) neu festgelegt. Mit den engeren Grenzen lag im Nachmessen-Lauf ein Vorgriff mit J4 genau auf 118°: MoveIt lehnte das Nachstellen ab, und der Greifpunkt blieb 3,1 mm statt höchstens 3 mm daneben.

### J5 im Einzelnen

| Winkel | Lage der Kamera | Wofür |
| --- | --- | --- |
| 0° | innen | Ruhe, Fahren, stromlos |
| +90° | vorn | Tragen, Bereit, Greifen |
| +180° | außen | Suchblicke |

Der Bereich von −10° bis +200° ist der Arbeitsstand vom 19.12.2026. Er deckt Ruhe, Arbeit und Suchblicke ab. Die genauen Bereiche aller Gelenke werden am gebauten Arm nachgeprüft. Die Mitte liegt bei „Kamera vorn“. Dort sollten die Kabel an J5 entspannt sein, dann verdrehen sie sich nach beiden Seiten um höchstens 105°.

## Feste Haltungen

Die Haltungen stehen im SRDF `src/roboterarm_moveit_config/config/roboterarm.srdf`, erzeugt mit `tools/moveit/srdf_erzeugen.py`.

| Haltung | Name im SRDF | J1 bis J6 in Grad | Wofür |
| --- | --- | --- | --- |
| Ruhe | `ruhe` | 0, 0, 0, 0, 0, 0 | stromlos hängen, fahren |
| Kamera vorn | `kamera_vorn` | 0, 0, 0, 50, 90, 0 | Zwischenhalt zwischen Ruhe und Tragen oder Bereit |
| Tragen | `tragen` | 0, 0, 0, 90, 90, 0 | mit Gegenstand fahren, nicht am Tisch |
| Bereit | `bereit` | 0, 35, 0, 90, 90, −20 | vor der Arbeit am Tisch |
| Tragen am Tisch | `tragen_am_tisch` | −55, 88, 134, 107, 161, 41 | nach dem Anheben, solange der Roboter am Tisch steht |
| Fahren | `fahren` | 0, 0, 5, 25, 90, 65 | mit Gegenstand durch die Wohnung fahren (HomeMY) |

In „Fahren“ hängt der Arm, nur die Hand ist nach vorn gebogen (Fahr-Sitzung des HomeMY, 29.12.2026): Der Roboter bleibt so schmal wie mit hängenden Armen und dreht sich im selben Kreis. Zeigte der Greifer beim Greifen um n Grad nach unten, sind es J4 = 25 + n/4 und J6 = 90 − n − J4, dann steht der Gegenstand senkrecht. Nachgerechnet für n von 0 bis 40 mit Dose, Becher, Schachtel und einer 30 cm hohen Flasche: Der Arm bleibt mindestens 3 cm vom Körper des HomeMY weg, der Gegenstand 3,9 cm. MoveIts gröbere Hülle hat bei n = 40 noch 1 mm. „Tragen“ steht 9 cm weiter vor und ist die Haltung zum Warten vor einem Tisch.

Aus der Ruhe hebt der Arm erst J4 auf 50° an und dreht dann J5 auf 90°, zurück umgekehrt (Entscheidung vom 21.12.2026). J5 dreht sich nie, solange der Arm hängt: Die Finger stehen offen bis 7 cm nach jeder Seite und kommen der Glocke des Roboters bis auf 2 mm nahe, auch der schlankeren. MoveIt rechnet mit gröberen Hüllen und lehnt das ab. Am HomeMy bleiben mit offenem Greifer, gerechnet mit diesen Hüllen:

| Schritt | Abstand zum Körper | Abstand zum Tisch |
| --- | --- | --- |
| J4 heben | 10 mm, das ist der Abstand der Ruhe selbst | 11 cm |
| J5 drehen | 18 mm | 9 cm |
| „Kamera vorn“ | 40 mm | 9 cm |

Bis zum 21.12.2026 stand J4 in „Kamera vorn“ auf 0°. Dort hätte MoveIt die Haltung abgelehnt.

Fällt in „Kamera vorn“ der Strom aus, fällt J4 auf 0° zurück, J5 bleibt bei 90°, und die Finger stehen quer vor der Glocke. Abstand der genauen Form zur schlankeren Glocke des HomeMy, gerechnet am 22.12.2026, nicht am Arm gemessen: 2 mm mit ganz offenem Greifer, 16 mm halb offen, 36 mm geschlossen. An der V2-Glocke aus der STEP stecken ganz offene Finger 14 mm tief.

Regeln am Tisch, entschieden am 20.12.2026:

- Nach dem Anheben fährt der Arm in „Tragen am Tisch“, wenn die Fläche nicht höher als 0,79 m ist und die Handkamera dort Platz gesehen hat. Sonst hält er den Gegenstand still, 8 cm über der Fläche, notfalls 4 cm (26.12.2026). In „Tragen am Tisch“ steht der Gegenstand aufrecht. Der Greifpunkt liegt 14 cm über der Platte, 0,32 m vor der J1-Achse und 3 cm zur Robotermitte hin. Zur Platte bleiben mindestens 8 cm, zu Rumpf und L2-Gehäuse 3,5 cm.
- Die Haltung gilt, solange die Tischplatte mindestens 0,26 m unter dem Ursprung von `arm_base_link` liegt. Bei Hub ganz oben sind das Tische bis 0,79 m. An einem Tisch von 0,75 m darf der Hub bis 4 cm unter ganz oben stehen.
- „Tragen“ legt den Greifer am Tisch 1 cm unter die Platte. Der Arm wechselt deshalb erst nach „Tragen“, wenn der Roboter gerade zurückgefahren ist und wieder steht. HomeMy fährt bis auf 0,68 m vor die Kante, ohne Platz hinter sich bis auf 0,60 m. Ab 0,58 m kann er sich mit „Tragen“ nach beiden Seiten drehen (HomeMy, `contracts/ros/table-approach.md`, Regel 5).
- Auf dieses Maß verlässt sich der Arm nicht (26.12.2026). Er misst die Kante neu und plant den Weg nach „Tragen“ mit der Karte, die er vor dem Griff gesehen hat; sie bleibt an der Fläche stehen. Hängt der Gegenstand noch über der Fläche, zieht er ihn zuerst gerade weiter zurück. Findet er keinen Weg, hält er still. An einem Tisch von 0,75 m geht es frühestens ab 0,47 m.
- Der Roboter kommt beim Zurückfahren höchstens 5 mm zur Seite ab. Der Arm hat vor dem Griff nur diese gerade Gasse geprüft, mit 10 mm Luft zu allem, was er gesehen hat, und 5 mm zu Ungesehenem.
- Bis der Roboter am Tisch steht, hängt der Arm oder steht in „Kamera vorn“. In „Bereit“ käme die Hand der Platte so nah, dass HomeMy schon 33 cm vor der Kante anhält.
- Der Arm bewegt sich nur, wenn der Roboter steht. Beim Zurückfahren hält er still, in „Tragen am Tisch“ oder dort, wo er angehoben hat.
- Die unabhängige Bahnprüfung prüft den gehaltenen Gegenstand mit, so wie MoveIt.

Gerechnet in der Prüfszene, also für den Körper des HomeMy; für den Amadeus gilt das noch nicht. Der Gegenstand ist 6 cm über seinem Boden gegriffen, ein niedriger tiefer (`grip_height` in `griff.py`). Zur Platte sind es dann 81,8 mm. Prüfungen: `src/roboterarm_planning/test/test_planung.py`. J3 und J4 stehen dabei 16° und 11° vor ihren Grenzen.

## Feste Rahmen am letzten Glied

| Rahmen | Lage | Achsen |
| --- | --- | --- |
| `arm_grasp_point` | Mitte zwischen den Greifpads | z in Greifrichtung, y entlang der Backenbewegung, x zur Kameraseite |
| `arm_finger_tip` | Fingerspitzen, 19 mm vor dem Greifpunkt | wie der Greifpunkt |
| `arm_camera_nominal` | Mitte des Frontglases der Gemini 305 laut CAD | x in Blickrichtung |

`arm_camera_nominal` ist nur ein Startwert. Die echte Lage der Kamera liefert die Kalibrierung.

## Vorsatz

Alle Namen beginnen mit `arm_`. Das Modell nimmt einen anderen Vorsatz als Parameter an.
