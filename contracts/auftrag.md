# Aufträge an den Arm

So ruft das Programm des Roboters den Arm: einen Gegenstand holen, ihn abstellen, eine Haltung zum Fahren einnehmen (Meilenstein D5, 29.12.2026). Jeder Arm nimmt seine Aufträge selbst an. Wohin der Roboter fährt und was er als Nächstes tut, entscheidet der Roboter.

**Stand:** vorgeschlagen. Die Attrappe ist gebaut und geprüft, der Arm selbst folgt, zuerst in der Simulation.

## Aktionen

Paket [`roboterarm_interfaces`](../src/roboterarm_interfaces), es braucht weder MoveIt noch den Treiber. Mit zwei Armen steht der Name des Arms davor, zum Beispiel `/arm_rechts/arm/holen`.

| Aktion | Typ | Tut |
| --- | --- | --- |
| `arm/holen` | `Holen` | umsehen, greifen, wiegen, so halten, dass der Roboter gerade wegfahren darf |
| `arm/abstellen` | `Abstellen` | freien Platz suchen, senkrecht absetzen, loslassen, wieder hängen |
| `arm/haltung` | `Haltung` | eine Haltung einnehmen, in der der Roboter überallhin fahren darf: Mit leerer Hand hängt der Arm, sonst hält er den Gegenstand senkrecht vor sich ([`gelenke.md`](gelenke.md#feste-haltungen)) |

| Feld im Auftrag | Bei | Inhalt |
| --- | --- | --- |
| `gegenstand` | `Holen` | Name für die Person, etwa „Dose“. Darf leer sein |
| `form` | `Holen` | `dose`: rund, oben zu, auch eine Flasche. `becher`: rund, oben offen, auch Glas und Tasse. `schachtel`: eckig |
| `ort` | `Holen` | wo er steht, seine Mitte. `z` ist die Höhe der **Fläche**, wie bei `/table_approach` des HomeMY. Rahmen `base_footprint` oder einer, den TF kennt, umgerechnet beim Start des Auftrags |
| `ungenau` | `Holen` | so weit liegt `ort` höchstens daneben, m. 0 heißt 5 cm |
| `ort` | `Abstellen` | wohin, ebenso. Ohne `frame_id`: der beste freie Platz vor dem Arm |
| `umkreis` | `Abstellen` | so weit daneben ist auch recht, m. 0 heißt 15 cm |
| `haltung` | `Haltung` | `fahren`, weitere können dazukommen |

Unterwegs meldet jede Aktion `schritt` (`umsehen`, `hinfahren`, `greifen`, `wiegen`, `tragen`, `absetzen`, `haltung`) und in `text` einen Satz für die Person.

## Ergebnis

Bei allen drei gleich, `Ergebnis.msg`. Es sagt nicht nur, ob es ging, sondern auch, was der Roboter tun soll und ob er fahren darf.

| Feld | Inhalt |
| --- | --- |
| `gelungen` | ging es? Dann endet die Aktion mit `SUCCEEDED`, sonst mit `ABORTED`, nach einem Abbruch mit `CANCELED` |
| `grund` | ein Wort aus der Tabelle unten |
| `text` | ein bis drei Sätze für die Person |
| `weiter` | `WEITER`: der nächste Schritt. `NOCHMAL`: derselbe Auftrag lohnt sich noch einmal, ohne wegzufahren. `ANDERS_STEHEN`: wegfahren und neu heranfahren, an `ort`, wenn dort eine Stelle steht. `PERSON`: Noch ein Versuch hilft nicht, `text` sagt warum |
| `fahren` | `STEHEN`: Der Arm ist im Weg, zuerst `arm/haltung`. `ZURUECK`: nur gerade von der Fläche weg, der Arm hält so lange still. `UEBERALL`: Der Arm hängt oder ist in der Fahrhaltung |
| `in_der_hand` | hält der Greifer jetzt etwas? |
| `gewicht_kg` | gewogen, sonst 0 |
| `ort` | wo der Gegenstand steht, gemessen, in `base_footprint`, `z` ist die Höhe der Fläche. Ohne `frame_id`: nicht gemessen. Er gilt, solange der Roboter so steht, also vor dem Wegfahren umrechnen |

| `grund` | Bei | `weiter` | Heißt |
| --- | --- | --- | --- |
| `gegriffen` | holen | `WEITER` | der Gegenstand ist in der Hand, `fahren` ist `ZURUECK` |
| `abgestellt` | abstellen | `WEITER` | er steht, der Arm hängt |
| `eingenommen` | haltung | `WEITER` | der Roboter darf fahren |
| `leer` | holen | `NOCHMAL` | beim Zugreifen war er nicht mehr da |
| `zugestellt` | holen | `ANDERS_STEHEN` | kein Weg, auf dem der Arm sicher nichts anderes berührt. Beim zweiten Mal muss jemand Platz machen |
| `nicht_erreichbar` | holen, abstellen | `ANDERS_STEHEN`, ohne `ort` `PERSON` | von hier aus kommt der Arm nicht hin |
| `kein_platz` | abstellen | `ANDERS_STEHEN` | vor dem Arm ist kein freier Platz. Er behält den Gegenstand |
| `zu_nah` | haltung | `ANDERS_STEHEN` | am Tisch ist für die Fahrhaltung kein Platz: erst gerade zurückfahren, dann noch einmal |
| `kein_weg` | alle | `ANDERS_STEHEN` | der Arm findet von hier keinen freien Weg |
| `keine_flaeche` | alle | `NOCHMAL` | der Roboter misst die Fläche gerade nicht oder zu ungenau ([`flaeche.md`](flaeche.md)) |
| `besetzt` | alle | `NOCHMAL` | der Arm hat schon einen Auftrag. Der läuft weiter |
| `abgebrochen` | alle | `NOCHMAL` | jemand hat den Auftrag zurückgenommen, oder eine Fahrt endete vorzeitig |
| `zu_schwer`, `nicht_gefunden`, `verloren` | holen, `verloren` auch abstellen | `PERSON` | wie in [`griff.md`](griff.md). Nach `verloren` hält der Arm an, `fahren` ist `STEHEN` |
| `nicht_freigegeben` | alle | `PERSON` | niemand hat den Arm freigegeben |
| `stoerung` | alle | `PERSON` | ein Motor, der Greifer oder der Bahnregler macht nicht mit. Der Arm hält |
| `hand_voll`, `hand_leer`, `ungueltig` | | `PERSON` | der Auftrag passt nicht: Er hält schon etwas, er hält nichts, oder ein Feld stimmt nicht |

Weitere Gründe können dazukommen. Wer einen nicht kennt, richtet sich nach `weiter` und `fahren` und zeigt den `text`. Nach jedem `holen` steht dasselbe Ergebnis für die App auf [`arm/griff`](griff.md).

## Stand

`arm/auftrag`, `std_msgs/String`, ein JSON-Objekt, gehalten, bei jedem Wechsel und jede Sekunde. Damit weiß auch ein Programm Bescheid, das gerade erst gestartet ist.

| Feld | Inhalt |
| --- | --- |
| `laeuft` | `holen`, `abstellen`, `haltung` oder null |
| `schritt`, `text` | wie unterwegs gemeldet |
| `fahren` | `stehen`, `zurueck`, `ueberall`, wie oben |
| `in_der_hand`, `gegenstand` | hält der Greifer etwas, und was |
| `zeit` | Sekunden seit 1970 |

## Regeln

1. **Ein Auftrag ist keine Freigabe.** Der Arm bewegt sich nur, wenn ihn vorher eine anwesende Person freigegeben hat (`arm/freigeben`, [`zustaende.md`](zustaende.md)). Kein Auftrag und kein Programm gibt ihn frei.
2. **Der Roboter steht,** vom Auftrag bis zum Ergebnis. Danach gilt `fahren`, auch nach einem misslungenen oder abgebrochenen Auftrag.
3. **Abbrechen geht jederzeit.** Der Arm bremst auf seinem Weg, hält an und behält, was er hat. Die Finger öffnen sich dabei nie. Danach steht er vielleicht im Weg: `arm/haltung` bringt ihn von überall her wieder in Ordnung.
4. **Der Gegenstand bleibt senkrecht,** vom Anheben bis zum Absetzen. J5 und J6 gleichen aus, was die anderen Gelenke drehen ([`aufrecht.py`](../src/roboterarm_planning/roboterarm_planning/aufrecht.py)). Vorher kippte er auf dem Weg vom Tisch in „Tragen“ um bis zu 63 Grad.
5. **Ein Auftrag nach dem anderen.** Ein zweiter endet sofort mit `besetzt`. Der andere Arm hängt währenddessen: In der Planung steht er so.
6. **Stürzt das Programm des Arms ab,** hält der Arm an, und der Greifer behält den Gegenstand. Es startet ohne den Auftrag neu; wer wartet, fragt das Ergebnis nach oder sieht auf `arm/auftrag` nach.
7. **Wie oft versucht wird, zählt der Roboter.** `NOCHMAL` höchstens zweimal, `ANDERS_STEHEN` höchstens zweimal, dann muss eine Person helfen.

## Holen und bringen

1. An den Tisch fahren, 28 cm vor die Kante, an einer Küchenzeile bis 43 cm ([`standplatz.py`](../src/roboterarm_planning/roboterarm_planning/standplatz.py)). Der Arm hängt.
2. `arm/holen`.
3. Gerade zurück, bis der Roboter sich drehen kann. Der Arm hält still.
4. `arm/haltung`: Der Arm nimmt den Gegenstand in die Fahrhaltung. Dafür misst der Roboter die Kante noch einmal.
5. Zum Ziel fahren und **42 cm** vor die Kante. Weiter weg als beim Holen, denn der Gegenstand steht 30 cm vor der Mitte des Roboters, und der Arm muss ihn vor der Kante hochheben.
6. `arm/abstellen`. Danach hängt der Arm.
7. Gerade zurück.

## Attrappe

`ros2 run roboterarm_auftrag attrappe` nimmt dieselben Aufträge an, ohne MoveIt, Kamera und Motoren, und meldet `joint_states`, `arm/griff` und `arm/auftrag`. Jeder Auftrag gelingt, solange man ihr nichts anderes ansagt.

| | |
| --- | --- |
| Parameter `tempo` | so viel schneller als der wirkliche Arm |
| Parameter `ausgaenge` | Liste von Gründen für die ersten Aufträge, leer heißt: gelingt |
| Thema `sim/ausgang`, `std_msgs/String` | Grund für den nächsten Auftrag |
| Parameter `freigegeben`, Dienst `arm/freigeben` | wie beim wirklichen Arm |
| Parameter `haelt` | Name eines Gegenstands, den sie schon beim Start in der Fahrhaltung trägt |
