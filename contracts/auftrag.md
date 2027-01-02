# Aufträge an den Arm

So ruft das Programm des Roboters den Arm: einen Gegenstand holen, ihn abstellen, eine Haltung zum Fahren einnehmen (Meilenstein D5, 29.12.2026). Jeder Arm nimmt seine Aufträge selbst an. Wohin der Roboter fährt und was er als Nächstes tut, entscheidet der Roboter.

**Stand:** vorgeschlagen. Die Attrappe und der Arm selbst sind gebaut und in der Simulation geprüft, auch mit Kontaktphysik. Am echten Arm lief noch nichts davon.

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

Unterwegs meldet jede Aktion `schritt` (`messen`, `umsehen`, `hinfahren`, `greifen`, `wiegen`, `tragen`, `absetzen`, `haltung`, `warten`) und in `text` einen Satz für die Person, bei jedem Wechsel und dazu jede Sekunde als Lebenszeichen. Kommt mehr als 5 s nichts, ist das Programm des Arms ausgefallen oder hängt.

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
| `zu_kurz_angefahren` | holen | `ANDERS_STEHEN` | es läge ein Griff bereit, aber neben der Schulter hat der Roboter nicht 0,5 m weit nach hinten gesehen ([`flaeche.md`](flaeche.md), Regel 9). Dieselbe Stelle noch einmal anfahren hilft nur von weiter weg, am Tisch ab 1,05 m vor der Kante. Beim ersten Mal sagt er es nach zwei bis drei Blicken, beim zweiten Mal hintereinander versucht er vorher, was geht |
| `nicht_erreichbar` | holen, abstellen | `ANDERS_STEHEN`, ohne `ort` `PERSON` | von hier aus kommt der Arm nicht hin |
| `kein_platz` | abstellen | `ANDERS_STEHEN` | vor dem Arm ist kein freier Platz. Er behält den Gegenstand |
| `zu_nah` | haltung, abstellen | `ANDERS_STEHEN` | am Tisch ist für die Fahrhaltung kein Platz: erst gerade zurückfahren, dann noch einmal. Beim Abstellen: Der Roboter steht näher als 39 cm vor der Kante |
| `kein_weg` | alle | `ANDERS_STEHEN` | der Arm findet von hier keinen freien Weg |
| `keine_flaeche` | alle | `NOCHMAL` | der Roboter misst die Fläche gerade nicht oder zu ungenau ([`flaeche.md`](flaeche.md)) |
| `besetzt` | alle | `NOCHMAL` | der Arm hat schon einen Auftrag. Der läuft weiter |
| `abgebrochen` | alle | `NOCHMAL` | jemand hat den Auftrag zurückgenommen, oder eine Fahrt endete vorzeitig |
| `zu_schwer`, `nicht_gefunden`, `verloren` | holen, `verloren` auch abstellen | `PERSON` | wie in [`griff.md`](griff.md). Nach `verloren` hält der Arm an, `fahren` ist `STEHEN`. Fiel der Gegenstand zwischen zwei Aufträgen heraus, zum Beispiel beim Absenken, sagt es der nächste Auftrag |
| `nicht_freigegeben` | alle | `PERSON` | niemand hat den Arm freigegeben, oder eine Person hat ihn mitten im Auftrag abgeschaltet |
| `akku_leer` | holen, sonst nur mitten im Auftrag | `PERSON` | der Akku wird leer. Neues holt der Arm dann nicht mehr, abstellen und die Fahrhaltung gehen noch. Ist der Akku fast leer, legt er sich mitten im Auftrag ab, `fahren` ist `STEHEN`, und was er in der Hand hat, behält er |
| `stoerung` | alle | `PERSON` | ein Motor, der Greifer oder der Bahnregler macht nicht mit. Der Arm hält, oder er senkt sich ab, wenn ein Motor zu heiß wird. Auch wenn die Motoren ihre Spannung nicht mehr melden: Dann holt er nichts Neues |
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
2. **Der Roboter steht,** vom Auftrag bis zum Ergebnis. Danach gilt `fahren`, auch nach einem misslungenen oder abgebrochenen Auftrag. Hält oder senkt der Wächter den Arm von sich aus, steht auch ohne Auftrag sofort `stehen` auf `arm/auftrag`. Hängt der Arm danach mit leerer Hand, darf der Roboter wieder überallhin, zum Beispiel zur Ladestation.
3. **Abbrechen geht jederzeit.** Der Arm bremst auf seinem Weg, hält an und behält, was er hat. Die Finger öffnen sich dabei nie. Danach steht er vielleicht im Weg: `arm/haltung` bringt ihn von überall her wieder in Ordnung.
4. **Der Gegenstand bleibt senkrecht,** vom Anheben bis zum Absetzen. J5 und J6 gleichen aus, was die anderen Gelenke drehen ([`aufrecht.py`](../src/roboterarm_planning/roboterarm_planning/aufrecht.py)). Vorher kippte er auf dem Weg vom Tisch in „Tragen“ um bis zu 63 Grad.
5. **Ein Auftrag nach dem anderen.** Ein zweiter endet sofort mit `besetzt`. Der andere Arm hängt währenddessen: In der Planung steht er so.
6. **Stürzt das Programm des Arms ab,** hält der Arm an, und der Greifer behält den Gegenstand. Es startet ohne den Auftrag neu und weiß noch, was der Greifer hält: Nach etwa 10 s steht es wieder auf `arm/auftrag`. Trug der Arm ihn in der Fahrhaltung, geht es weiter, als wäre nichts gewesen. Stand er noch irgendwo über der Fläche, bewegt er sich nicht und meldet `stoerung`, denn was dort sonst noch steht, weiß er nicht mehr.
7. **Wie oft versucht wird, zählt der Roboter.** `NOCHMAL` höchstens zweimal, `ANDERS_STEHEN` höchstens zweimal, dann muss eine Person helfen.

## Holen und bringen

1. An den Tisch fahren, 28 cm vor die Kante, an einer Küchenzeile bis 43 cm ([`standplatz.py`](../src/roboterarm_planning/roboterarm_planning/standplatz.py)). Der Arm hängt.
2. `arm/holen`.
3. Gerade zurück, bis der Roboter sich drehen kann. Der Arm hält still.
4. `arm/haltung`: Der Arm nimmt den Gegenstand in die Fahrhaltung. Dafür misst der Roboter die Kante noch einmal.
5. Zum Ziel fahren und **42 cm** vor die Kante, von der Mitte des Roboters aus wie immer, an jeder Fläche gleich ([`standplatz.abstellen`](../src/roboterarm_planning/roboterarm_planning/standplatz.py)). Weiter weg als beim Holen, denn der Gegenstand steht 30 cm vor der Mitte des Roboters, und der Arm muss ihn vor der Kante hochheben.
6. `arm/abstellen`. Danach hängt der Arm.
7. Gerade zurück.

**Wie genau:** 39 bis 44 cm sind recht. Näher stößt der Gegenstand vorn an, dann sagt der Arm `zu_nah`, bevor er sich bewegt. Weiter weg reicht er nicht so tief.

**Wohin:** auf Flächen von 0,60 bis 0,95 m Höhe. Ohne `ort` sucht der Arm den besten freien Platz vor sich. Wer einen Ort nennt, stellt den Roboter so hin, dass der Ort wie beim Holen 5 cm außen neben der Schulter liegt. So tief hinter der Kante geht es dann überall:

| Höhe der Fläche | hinter der Kante |
| --- | --- |
| 0,65 bis 0,70 m | 5 bis 11 cm |
| 0,75 m | 5 bis 14 cm |
| 0,80 bis 0,90 m | 8 bis 17 cm |
| 0,95 m | nur 11 cm |

Auf 0,60 m sind es nur 5 cm, darunter geht es nicht. Gerechnet mit dem Armmodell vom 01.01.2027, die Werte für 0,80 und 0,95 m gelten seit dem 02.01.2027.

**Platz neben dem Roboter:** Außen neben der Schulter braucht der Arm zum Abstellen 40 cm, das sind beim HomeMY 66 cm neben seiner Mitte. Nach hinten genügen dann 10 cm. Hat der Roboter 30 cm weit hinter die Schulter gesehen, reichen 35 cm. Gerechnet am 30.12.2026 auf vollen Flächen neben einer Wand, ohne MoveIt: So fand er in 21 von 21 und in 24 von 25 Fällen einen Platz. Mit 35 cm und nur 10 cm nach hinten waren es 18 von 23, mit 30 cm fast keine: Den Weg über die Fläche gibt es dann oft noch, aber kaum eine Haltung, aus der die Handkamera am Gegenstand vorbei hinsehen kann. Der Arm meldet dann `kein_platz`.

**Wie lange:** Ein Auftrag dauert Minuten. In der Simulation braucht Holen 2 bis 3 Minuten und Abstellen 2,5 bis 3,5, das meiste davon sieht sich der Arm um und rechnet. Wer wartet, setzt also keine kurze Frist, sondern verlässt sich auf `schritt` und `arm/auftrag`, das sich jede Sekunde meldet.

## Wie er abstellt

Hinter der Kante gilt alles als belegt, bis die Handkamera es frei gesehen hat, genau wie beim Greifen ([`flaeche.md`](flaeche.md)). Nur steht ihr jetzt der Gegenstand im Weg. Deshalb greift der Arm beim Holen am liebsten 20 Grad schräg von oben: Dann sieht die Kamera an ihm vorbei.

1. Er sieht sich mit dem Gegenstand in der Hand um, meist drei- bis viermal, höchstens zwölfmal. Hat er waagrecht gegriffen, steht ihm der Gegenstand im Weg: Dann sieht er sieben- bis vierzehnmal hin, höchstens zwanzigmal. Der Gegenstand bleibt dabei senkrecht.
2. Er wählt die Stelle, an der am wenigsten unbekannt ist: Platz für Gegenstand und Hand, und darunter muss die Platte selbst zu sehen gewesen sein. Neben einem runden Tisch ist auch alles frei.
3. Bevor sich etwas über die Fläche bewegt, sind alle Fahrten bis zum Zurückziehen der Hand geplant und geprüft.
4. Senkrecht über den Platz, gerade hinunter, loslassen, die Hand gerade zurück, vor die Fläche, hängen.

Findet er keinen Platz, bringt er den Gegenstand auf dem Weg zurück, auf dem er kam, und steht wieder in der Fahrhaltung.

## Attrappe

`ros2 run roboterarm_auftrag attrappe` nimmt dieselben Aufträge an, ohne MoveIt, Kamera und Motoren, und meldet `joint_states`, `arm/griff` und `arm/auftrag`. Jeder Auftrag gelingt, solange man ihr nichts anderes ansagt.

| | |
| --- | --- |
| Parameter `tempo` | so viel schneller als der wirkliche Arm |
| Parameter `blick_s` | so lange dauert einer der beiden Blicke, s, mit allem Rechnen. Vorgabe 40 |
| Parameter `ausgaenge` | Liste von Gründen für die ersten Aufträge, leer heißt: gelingt |
| Thema `sim/ausgang`, `std_msgs/String` | Grund für den nächsten Auftrag |
| Parameter `freigegeben`, Dienst `arm/freigeben` | wie beim wirklichen Arm |
| Parameter `haelt` | Name eines Gegenstands, den sie schon beim Start in der Fahrhaltung trägt |
