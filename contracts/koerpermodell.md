# Körpermodell des Roboters für die Armplanung

Dieser Vertrag gilt zwischen dem Arm-Repo und jedem Roboter, der den Arm trägt (HomeMy, Amadeus). Das Roboter-Repo liefert sein Körpermodell und die Anbaulage seiner Arme in dieser Form; die Bahnplanung des Arm-Repos liest es. Format 1 vom 21.12.2026 (A9).

## Was das Roboter-Repo liefert

Eine YAML-Datei in UTF-8:

| Schlüssel | Inhalt |
| --- | --- |
| `format` | `1` |
| `roboter` | Name des Roboters |
| `arme` | Je Arm, etwa `rechts` und `links`: `fuss`, die Lage von `arm_base_link` im Roboterrahmen bei Hub ganz oben, x y z in m. `gespiegelt: true`, wenn dieser Arm das Spiegelbild des Arms im Arm-Repo ist. |
| `hubweg` | So weit kann der Hub die Arme absenken, m. |
| `koerper` | Quader, achsparallel im Roboterrahmen: `name` (Buchstaben, Ziffern, `_`), `von` und `bis` je x y z in m. Wahlweise `mit_hub: true` für Teile, die mit dem Hub fahren, und `gehoert_zu: <Arm>` für Teile eines Arms, die dessen eigene Planung nicht sieht. |

Roboterrahmen: x vorn, y links, z oben, Ursprung am Boden unter der Robotermitte (ROS `base_footprint`). Ein nicht gespiegelter Arm hat dieselben Achsen.

Ein Beispiel nach den Maßen des HomeMy liegt in [`roboterarm_planning/config/koerper_beispiel.yaml`](../src/roboterarm_planning/config/koerper_beispiel.yaml). Es dient den Prüfungen dieses Repos und ersetzt kein echtes Modell.

## Regeln

- Jeder Quader umschließt das echte Teil, lieber etwas zu groß als zu klein.
- Ein anderer Arm steht in seiner Ruhelage darin, mit `gehoert_zu` und `mit_hub`. Bewegt er sich, gilt das Modell nicht. Zwei Arme zugleich zu bewegen, ist nicht Teil von Format 1. Dafür gilt auch eine Grenze gegen Kippen: Beide Arme samt Last ziehen den HomeMy in der Fahrt höchstens mit 1,5 kg·m nach vorn, im Stand mit 2,2 (Masse mal Abstand vor der Robotermitte; Fahrsimulation, 27.12.2026, mit geschätztem Robotergewicht, nach dem Wiegen neu rechnen). Ein Arm allein kommt mit 0,85 kg auf höchstens 1,2. Eine Stütze vorn bekommt der HomeMy vorerst nicht, nichts finge ihn also auf. Zwei Arme arbeiten deshalb erst gleichzeitig, wenn die Planung diese Grenze prüft.
- Den Boden (z = 0) fügt die Planung selbst hinzu. Tisch und Gegenstände gehören nicht zum Körper, sondern zur Umgebung.
- Abgelehnt wird eine Datei mit unbekannten Schlüsseln, einem anderen Format, doppelten Namen, `von` nicht kleiner als `bis`, einem unbekannten Arm in `gehoert_zu` oder einem Arm-Fuß in einem Quader.
- Fehlt eine angegebene Datei, plant die Planung nicht. Sie greift nie still auf das Beispiel zurück.

## Wie die Planung es nimmt

| | |
| --- | --- |
| Auswahl | `szene.load(koerper=…)`, sonst die Umgebungsvariable `ROBOTERARM_KOERPER`, sonst das Beispiel, das die Prüfszene nennt. Mehrere Prozesse lesen die Szene: die MoveIt-Szene, die unabhängige Bahnprüfung, die Attrappen und die Ablaufskripte. Der Roboter setzt deshalb `ROBOTERARM_KOERPER` für alle diese Prozesse. Die Parameter `koerpermodell` und `arm` des Knotens `pruefszene` ändern nur die MoveIt-Szene. |
| Umrechnung | Punkt im Armrahmen = Punkt im Roboterrahmen minus `fuss`, z um den Hub angehoben; bei `gespiegelt` danach y gespiegelt. Teile mit `mit_hub` sinken mit dem Hub. |
| Namen | In MoveIt und in der eigenen Bahnprüfung heißen die Quader `koerper_<name>`. |
| Abstand | `arm_base_link` darf den Körper berühren, er ist an ihm befestigt. |

## Prüfen

`python3 -m roboterarm_planning.koerper_pruefen <datei>` prüft eine Datei gegen den Arm: das Format, die festen Haltungen aus der SRDF, die 24 Kalibrierlagen und Suchblicke und Griffe am Tisch. Jede Haltung zählt zweimal: mit der genauen Oberfläche des Arms, der Greifer halb offen wie im Armmodell, und mit den Kollisionskörpern, mit denen MoveIt plant, der Greifer ganz offen. Es nennt je Haltung beide Abstände. Eine Berührung ist ein Fehler, denn mit den Kollisionskörpern plant MoveIt dann weder hin noch weg; nur Griffe am Tisch, die MoveIt auslässt, zählt es bloß. Unter 3 cm genauem Abstand meldet es einen Hinweis; die Ruhe hängt mit Absicht nah am Körper.

## Rückfallweg

Ein neues Modell liegt im Roboter-Repo unter Versionsverwaltung. Bis es gilt, plant der Roboter mit dem vorigen Stand. Das Arm-Repo ändert Format 1 nicht; ein Format 2 käme mit neuem Vertrag und einer Übergangszeit, in der beide gelesen werden.
