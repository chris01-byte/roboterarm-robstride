# Was ein Griff meldet

Nach jedem Griff steht auf dem Thema `arm/griff`, wie er ausging. Das Programm des Roboters entscheidet danach, wie es weitergeht, und die App zeigt der Person den Satz in `text`. So bleibt niemand im Unklaren, warum ein Gegenstand nicht bewegt wurde (Wunsch des Besitzers vom 25.12.2026).

## Thema

`arm/griff`, `std_msgs/String`, ein JSON-Objekt, gehalten und jede Sekunde wiederholt. Vor dem ersten Griff kommt nichts. Geschrieben von `roboterarm_planning/griffmeldung.py`.

| Feld | Inhalt |
| --- | --- |
| `schema_version` | 1 |
| `id` | für jeden Griff eine neue, höchstens 64 Zeichen. Daran erkennt die App eine neue Meldung |
| `ergebnis` | siehe unten |
| `gegenstand` | Name für die Person, zum Beispiel „Dose“, oder null |
| `text` | ein bis drei Sätze für die Person: was war, und wo der Gegenstand jetzt steht |
| `gewicht_kg` | gemessen, null ohne Wiegen |
| `gewicht_mindestens` | true: Es kann mehr sein. Ein Motor stand an seiner Momentgrenze, oder etwas hält den Gegenstand fest. Seit dem 01.01.2027 auch ab 1,0 kg: Schwereres kann durch die Silikonbacken rutschen, dann spüren die Motoren nur die Reibung |
| `erlaubt_kg` | so viel darf der Arm heben, null ohne Wiegen |
| `ort` | wo der Gegenstand wirklich steht, gemessen mit der Handkamera: `rahmen` (`base_footprint`), `x`, `y`, `z` in m, `z` ist die Höhe der Fläche. Nur bei `nicht_erreichbar` und `zugestellt`, und nur, wenn der Arm ihn ganz gesehen hat, sonst null (26.12.2026) |
| `zeit` | Sekunden seit 1970 |

| `ergebnis` | Heißt | Danach |
| --- | --- | --- |
| `gegriffen` | der Gegenstand ist im Greifer, 3 cm über dem Tisch | der Arm trägt ihn weiter |
| `zu_schwer` | er wiegt mehr, als der Arm darf | der Arm hat ihn an seinem Platz wieder abgestellt und losgelassen |
| `nicht_gefunden` | an der gemeldeten Stelle steht nichts Passendes | der Arm hat nichts berührt |
| `nicht_erreichbar` | von hier aus gibt es keinen Griff, auch wenn sonst nichts da wäre | der Arm hat nichts berührt |
| `zugestellt` | der Arm fand keinen Weg, auf dem er sicher nichts anderes berührt: Etwas steht im Weg, oder er kann nicht sehen, ob dort Platz ist | der Arm hat nichts berührt. Jemand muss Platz machen oder den Gegenstand weiter nach vorn stellen |
| `zu_kurz_angefahren` | nichts steht im Weg, aber der Roboter hat beim Heranfahren neben der Schulter nicht weit genug nach hinten gesehen ([Fläche](flaeche.md), Regel 9) | der Arm hat nichts berührt. Der Roboter fährt von weiter weg noch einmal heran, die Person muss nichts tun |
| `leer` | beim Schließen war nichts zwischen den Backen | der Greifer ist leer |
| `verloren` | der Gegenstand ist aus dem Greifer gerutscht | der Arm hält an. Jemand muss nachsehen |
| `abgebrochen` | aus einem anderen Grund, zum Beispiel Not-Halt | wo der Gegenstand steht, ist nicht sicher |

Weitere Ergebnisse können dazukommen. Wer eines nicht kennt, zeigt den `text`.

## Regeln

- Jeder Griff wird gemeldet, auch der gelungene.
- Bei `zu_schwer` versucht es niemand von selbst noch einmal. Der Gegenstand wird beim nächsten Mal nicht leichter.
- Eine Meldung ist nie eine Bewegungsfreigabe.
- `ort` gilt, solange der Roboter so steht wie beim Messen. Wer damit neu anfahren will, rechnet ihn um, bevor der Roboter wegfährt, und fährt erst zurück, dann neu heran (HomeMy, `contracts/ros/table-approach.md`, Regel 6).

## Wiegen beim Anheben

Der Arm hebt jeden Gegenstand zuerst nur 3 cm. Aus den Momenten, die seine Motoren melden, bestimmt er das Gewicht: einmal gemessen vor dem Schließen des Greifers, einmal oben mit dem Gegenstand ([`gewicht.py`](../src/roboterarm_planning/roboterarm_planning/gewicht.py)). Ist er zu schwer, geht es denselben Weg gerade wieder hinunter.

| Wert | Größe | Warum |
| --- | --- | --- |
| Erlaubt | 0,85 kg | dafür ist der Arm ausgelegt |
| Zu schwer ab | 0,95 kg gemessen | 0,10 kg Spielraum für die Messung |
| Die Backen halten sicher bis | 1,0 kg | glattes Metall, 20 N je Finger, Reibwert 0,25 angenommen. Darüber kann es schon beim Anheben herausrutschen, dann heißt es `verloren` |
| Der Ellenbogen gibt nach ab | 1,19 kg | gerechnet in der ungünstigsten Stellung, Massen aus dem CAD |

Einstellungen: [`gewicht.yaml`](../src/roboterarm_planning/config/gewicht.yaml). Am echten Arm müssen Reibung und Eichung mit bekannten Gewichten bestimmt werden, bevor der Messung zu trauen ist.
