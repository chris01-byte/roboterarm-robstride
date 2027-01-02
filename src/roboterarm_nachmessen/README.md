# roboterarm_nachmessen

Nachmessen mit der Handkamera Gemini 305, Meilenstein C2 des Masterplans. Die Gemini sucht nicht. Sie bekommt gesagt, wo ungefähr ein Gegenstand steht: in Abschnitt C von Hand, ab Abschnitt D von der OAK, auf 5 cm genau. Dort misst sie nach: Tisch, Lage, Breite, Höhe und bei Schachteln die Drehung.

Stand: in der Simulation geprüft, mit künstlichen Tiefenbildern. Mit der echten Kamera ist noch nichts gemessen.

## Inhalt

| Pfad | Inhalt |
| --- | --- |
| `config/nachmessen.yaml` | Tiefenbild, Messung, Form der Testgegenstände |
| `config/blicke.txt` | Vorrat an 12600 Haltungen zum Umsehen, geschrieben von [`tools/nachmessen/blicke.py`](../../tools/nachmessen/blicke.py) |
| `roboterarm_nachmessen/messen.py` | Die Messung: Tischebene, Gegenstand abgrenzen, ihn nach seiner Oberseite und den Seiten vermessen, die zur Kamera zeigen |
| `roboterarm_nachmessen/tiefe.py` | Zeichnet künstliche Tiefenbilder: Strahlen gegen Quader, Zylinder, Becher und die eigenen Finger, auf Wunsch so verschmiert und verrauscht wie die der wirklichen Kamera. `trim` schneidet die verschmierten Ränder weg, auch aus wirklichen Bildern |
| `roboterarm_nachmessen/kuenstlich.py` | Künstliche Welt: Arm, Szene, Gegenstände, Blick der Kamera, Rauschen |
| `roboterarm_nachmessen/umsehen.py` | Sieht sich um, bis der Weg zu einem Griff bekannt ist, siehe [Umsehen](#umsehen) |
| `roboterarm_nachmessen/platz.py` | Sucht mit dem Gegenstand in der Hand einen Platz zum Abstellen, siehe [Abstellen](#abstellen) |
| `roboterarm_nachmessen/umgebung.py` | Würfelt volle Flächen und Schrankfächer für die Prüfungen: Nachbarn, Rückwand, Hängeschrank, Hochschrank, Wände und Böden eines Fachs, eine offene Tür, eine Wand oder einen Kühlschrank daneben. `ROBOTERARM_FREMDES` stellt sie in Kamera und Physik der Simulation, der Planung sagt niemand etwas davon |
| `roboterarm_nachmessen/blick.py` | Sucht eine Armstellung, aus der die Kamera auf die Stelle blickt, frei und erreichbar. Nur noch für `ablauf_nachmessen.py` und die Prüfung des Körpermodells |
| `roboterarm_nachmessen/ablauf.py` | Mit ROS: `Looker.umsehen` fährt die Blicke, holt die Bilder und plant den Griff, `Looker.platz_suchen` tut dasselbe zum Abstellen, `Looker.zurueck` bringt die leere Hand wieder nach Hause, `Looker.drive` fährt mit Abstand und sagt an, wo der Arm frei ist, `Looker.stand` mittelt Winkel und Momente des ruhenden Arms, für das Wiegen |
| `roboterarm_nachmessen/tiefe_node.py` | Tiefenkamera-Attrappe für die Simulation, Knoten `gemini_tiefe_attrappe` |
| `test/test_nachmessen.py` | 99 Prüfungen, ohne ROS und ohne Hardware |
| `test/test_karte.py`, `test/test_umsehen.py` | 109 Prüfungen der Karte und des Umsehens, ohne ROS: Was gilt als frei, und wann bleibt der Arm stehen? |
| `test/test_platz.py` | 23 Prüfungen der Suche nach einem Platz zum Abstellen, an künstlichen Bildern, ohne ROS |
| `test/test_bildzeit.py` | Ein spät angekommenes Bild aus der Fahrt zählt nicht, hier und in der Kalibrierung. Braucht ROS |
| `test/test_abstand.py` | Geplant wird mit dickerem Tisch und Gegenstand, ohne passende Bahn bleibt der Arm stehen. Braucht ROS |

## Wie gemessen wird

1. Tiefenbild in Punkte im Armrahmen umrechnen, mit dem kalibrierten Kamerasitz aus Abschnitt B.
2. Punkte auf den eigenen Fingern weglassen. Sie liegen in der unteren Bildhälfte, 5 bis 12 cm vor der Kamera.
3. Die Tischebene suchen. Auf 1 cm genau hat sie der Roboter schon gemessen, dort zählt die waagrechte Schicht mit den meisten Punkten. Zwischen anderen Dingen ist oft nur ein kleiner Rest des Tisches zu sehen. Ist er schmaler als 17 cm, gilt er als waagrecht: Frei angepasst kippte die Ebene dort zum Brett daneben. In 634 Blicken auf 50 vollgestellte Flächen lag die Höhe am Gegenstand höchstens 1,2 mm daneben, vorher bis 13 mm (26.12.2026).
4. Punkte über dem Tisch in 8 cm um die gemeldete Stelle, mit 6 cm Rand, auf einem 4-mm-Raster in Gruppen teilen. Über dem Tisch heißt: höher als 6 mm und als das 3,5-Fache des Rauschens. Aus 0,7 m sah der Arm auf der leeren Platte sonst Dinge, 1 cm hoch, und sagte in 18 von 24 Fällen `zugestellt` statt `nicht_gefunden` (02.01.2027). Ist die Stelle genauer bekannt, zählt nur, was bis 5 cm neben dieser Genauigkeit beginnt: In einem Schrankfach hielt der Arm sonst eine Tasse daneben für den verdeckten Becher (27.12.2026).
5. Die Gruppe nehmen, die der gemeldeten Stelle am nächsten kommt. Liegt eine zweite, etwa gleich große Gruppe kaum weiter weg, gibt es keine Messung, sondern „Zweifel“. Ist bei einer Dose oder Schachtel der Tisch im Umkreis von 14 cm verdeckt, misst der Blick nichts: Dann schaut der Arm an ihr vorbei, und meist steht ein Finger davor. Gemessen hätte er eine Schachtel von dort 11 mm daneben (02.01.2027).
6. Die Oberseite vermessen. Sie ist von oben ganz zu sehen, die Seiten nur von einer Seite. Damit nahe Teile nicht mehr zählen als ferne, kommt sie erst auf ein gleichmäßiges 2-mm-Raster. **Vorn ist ein Gegenstand aber dort, wo die Kamera ihn sieht, hinten nicht:** Da verwischt sie die Kante, und `trim` schneidet sie ab. Becher und Schachteln standen für den Arm deshalb bis 6 mm zu nah an der Kamera (02.01.2027). Darum zählen die Seiten, die zu ihr zeigen, jetzt mit:
   - Dose: Mitte und Fläche des Deckels, dazu die Rundung ihrer Seite.
   - Becher: Kreis durch den Rand. Wo er steht, sagt seine vordere Wand, wenn genug von ihr zu sehen ist.
   - Ist etwas Rundes darunter dicker, zählt seine dickste Stelle, gemessen an der Seite, die die Kamera sieht. Eine Flasche ist oben so schmal wie ihr Verschluss: Der Arm hielt sie für 30 statt 68 mm dick und hätte den Greifer viel zu wenig geöffnet (Frage des Besitzers, 29.12.2026). An 350 gewürfelten Blicken auf Flaschen liegt die Breite jetzt höchstens 4 mm daneben. Zwischen anderen Dingen griff er vorher keine von 10, denn ihren Bauch hielt er für etwas Fremdes, jetzt 17 von 23. Bei Dosen derselben Größe sind es 9 von 12 (gerechnet ohne MoveIt). Der Henkel einer Tasse zählt nicht mit.
   - Schachtel: Ihre vorderen Seiten sagen, wie sie gedreht ist und wo sie beginnt. Wie weit sie nach hinten reicht, sagen Oberseite und Vorderseite, je nachdem, welches Ende quer zum Blick liegt. Für das hintere Ende der Oberseite zählt auch der verwischte Rand, den `trim` abschneidet: Nur dort steht der Abstand der Kante selbst, davor gibt die Kamera den Bildpunkten den von etwas weiter vorn. Ohne ihn war jede fünfte Schachtel, flach aus 20 bis 30 cm gesehen, 5 bis 13 mm zu kurz (02.01.2027). Sind ihre Seiten nicht zu sehen, zählt wie früher das kleinste Rechteck um den Deckel.
7. Die Höhe ist der Abstand der Oberseite vom Tisch.
8. Das Ganze für drei Bilder, die nach dem Halt aufgenommen sind. Ergebnis ist der Median von Lage, Maßen und Tischhöhe.

Das Ergebnis ist ein Vorschlag für den Griff, keine Freigabe für eine Bewegung.

Über einer Küchenzeile steht die Schulter kaum höher als der Gegenstand. Dann bleiben nur flachere Blicke, 40 oder 30° abwärts, sie kommen in `blick.py` zuletzt an die Reihe. An 36 gewürfelten Stellen zwischen 0,80 und 0,95 m Höhe fand die Kamera den Gegenstand immer, nach dem zweiten Blick höchstens 1,1 mm daneben, und die Fläche auf 1,8 mm (26.12.2026).

## Umsehen

Der Arm weiß vorher nur, wo die Fläche liegt und wo ungefähr der Gegenstand steht. Was sonst dort ist, sagt ihm niemand: Vasen, Flaschen, eine Wand, ein Hängeschrank. Deshalb gilt hinter der Kante und 9 cm davor **alles als gesperrt, bis die Handkamera dort freien Raum gesehen hat** ([`karte.py`](../roboterarm_planning/roboterarm_planning/karte.py)). Kein Hindernis ist ein Sonderfall, und an jeder Fläche läuft dasselbe:

1. **Überblick.** Beim ersten Blick bleibt der ganze Arm 9 cm vor der Kante, denn weiter kennt er noch nichts. Dabei prüft er auch, ob die Fläche so hoch liegt wie gemessen. Zeigt ein Blick nur den Rand der Platte, die Vorderseite eines Bretts oder eine Stuhllehne, zählt das nicht als Fläche (`messen.table_plane`, 29.12.2026).
2. **Messen.** Den Gegenstand vermisst er nur, wenn er ganz zu sehen ist, und so genau, dass der erwartete Fehler höchstens 3 mm beträgt (`messfehler`). Halb hinter einer Vase oder den eigenen Fingern hielt er eine Dose für 5,3 statt 6,5 cm breit. Aus 42 cm und nur 17° abwärts lag sie bis 8 mm daneben, denn so flach ist die Oberseite im Bild nur noch ein schmaler Streifen (27.12.2026). Bei einer Schachtel verlangt er steilere Blicke, je näher, desto mehr: Aus 23 cm und 15° war sie bis 10 mm zu schmal (`JE_M`, 02.01.2027). Ist die Stelle auf 1,5 cm genau gemeldet, zählt ein Nachbar nicht, dessen Mitte weiter weg liegt.
   Reicht kein Blick dafür nah genug heran, sieht er sich erst weiter um: Je mehr freien Raum er kennt, desto näher kommt er.
   Unerreichbar nennt er ihn erst, wenn er auch um den erwarteten Fehler versetzt keinen Griff fände. Und steht dort aus der Nähe nichts, vergisst er, was er aus der Ferne sah.
3. **Nachsehen, wo er hin will.** Er sucht Griffe, als wäre alles Ungesehene frei. Dann sieht er dorthin, wo er für den besten hindurch müsste: heran, anheben und mit stillem Arm gerade zurück, wenn der Roboter wegfährt. Zeigt ein Blick dort nichts Neues, etwa weil doch etwas davorsteht, kommen Griffe durch diese Stelle zuletzt an die Reihe.
4. **Planen.** Ist auf diesem Weg nichts mehr unbekannt, plant MoveIt ihn, samt der freien Fahrt dorthin mit 10 mm Abstand. Geht es für keinen Griff, sieht der Arm noch einmal hin und fragt erneut, zu jedem Griff höchstens zweimal. Nach einem einzigen Blick war es sonst manchmal zu eng, auch am leeren Tisch (27.12.2026).

Findet MoveIt zu einem Blick keinen Weg, nimmt er einen anderen. Gibt es keinen anderen mehr, versucht er jeden abgelehnten noch bis zu dreimal: Neben einer offenen Tür klappt es oft erst dann.

Nach höchstens zehn Blicken ist Schluss, meist reichen zwei, oder wenn kein Blick mehr etwas Neues zeigt. Fehlen dann auf dem Weg nur noch höchstens 120 Zellen, sieht er bis zu viermal mehr hin. Dann bleibt der Arm stehen und meldet `zugestellt`, damit jemand Platz macht ([Vertrag](../../contracts/griff.md)). Läge es nur daran, dass der Roboter neben der Schulter nicht weit genug nach hinten gesehen hat, meldet er `zu_kurz_angefahren`: Dann fährt der Roboter von weiter weg noch einmal heran. Beim ersten Mal sagt er es nach zwei bis drei Blicken. Kommt der Roboter zurück und hat wieder zu wenig gesehen, sieht der Arm noch viermal hin und nimmt, was geht, oft einen waagrechten Griff (`geduldig`).

**Die Karte** hat Zellen von 5 mm. Sie ist 1 m breit, 50 cm hoch und reicht von 9 cm vor der Kante bis 42 cm dahinter, vor der Kante auch 5 cm unter die Fläche. MoveIt und die eigene Prüfung bekommen dieselbe. Was in ihr gilt:

| Fall | Regel | Warum |
| --- | --- | --- |
| Die Kamera sah durch eine Zelle hindurch | frei | Dahinter war etwas zu messen, also ist davor nichts |
| Etwas getroffen | belegt | Bleibt es auch bei Zweifel, bis ein deutlich näherer Blick anderes zeigt |
| Der Roboter selbst getroffen, bis 1 cm um seinen Körper, aus der Ferne etwas mehr | zählt nicht, und frei wird dadurch nichts | Turm und L2 ragen vor der Kante in die Karte hinein. Als fremde Dinge sperrten sie 2 cm um sich herum alles, und an zwei von zehn Plätzen musste der Arm genau dort durch (02.01.2027). Abstand zu ihm hält jede Bahn ohnehin |
| Höchstens zwölf getroffene Zellen, die ringsum an Freies grenzen | frei | Ein Krümel aus Rauschen, er müsste schweben. In den wirklichen Bildern lag neben jedem zweiten Ding einer |
| Höchstens zwölf getroffene Zellen neben Ungesehenem | gesperrt wie Ungesehenes | Aus 65 cm legte das Rauschen vier Zellen hinter einen Becher. In seinem Schatten konnte sie kein Blick mehr widerlegen, und für jeden Griff stand etwas im Weg (02.01.2027). Kommen mit dem nächsten Bild Nachbarn dazu, gelten alle zusammen als belegt |
| Getroffen aus der Ferne, wo ein viel näherer Blick hindurchging und bis 15 mm daneben etwas Bekanntes steht | bleibt frei | Das Rauschen aus der Ferne legt dessen Oberfläche davor |
| Verwischter Rand eines Dings | davor frei, dort gesperrt | Bis dorthin sah die Kamera nichts. Ob dort noch das Ding ist, weiß sie nicht |
| Durch die Mitte der Zelle ging ein Blick ins Freie, und höchstens 15 mm daneben steht etwas Bekanntes | frei | Nur dessen verwischter Rand ließ das offen. Kein anderer Blick könnte es klären |
| Die Platte, aus höchstens 33 cm gesehen | darüber frei bis 3 cm | Von weiter weg rauscht das Bild so stark, dass etwas 1 cm Hohes darauf liegen könnte |
| Kein Messwert dahinter | gesperrt | Weiter als 1 m misst die Gemini laut Hersteller nicht. Glas gibt auch keinen Wert |
| Schmale Lücken an Kanten, bis 6 mm | zählen wie das Nächste daneben | Die hat jede Stereokamera. Wie breit sie wirklich sind, zeigt A8 |
| Schatten hinter dem Gegenstand, bis 25 mm | zählt nicht | Er selbst verdeckt den Blick, und die Finger gehen neben ihm vorbei |
| Kleine ungesehene Inseln mitten im Freien | frei | Was dort wäre, müsste schweben |
| Hier müsste die Platte zu sehen sein, aber es kam kein Wert | sie ist hier zu Ende, auch weiter hinten | Dahinter liegt nur der ferne Boden. Ein Blick darüber hinweg zeigt nichts, der Arm sucht einen steileren |
| Gleich hinter der Kante ist freier Raum | auch die 9 cm davor sind auf dieser Höhe frei | Türen, Schubladen und ihre Griffe stehen nur vor dem, was sie verschließen, nie vor einer Öffnung. Was übersteht, etwa ein Pfannenstiel, sieht er auch an der Kante: 2 cm darum herum bleibt gesperrt |
| Mehr als 5 cm unter der Fläche, bis 8 cm vor der Kante | immer belegt | Dort sitzen die Griffe der Schubladen, und so tief sieht er nicht nach |

**Gesehen sein muss** der Raum, durch den der wirkliche Arm mit dem Gegenstand kommt, und 5 mm darum herum, nur genau über Eck nicht; zu Belegtem bleiben 10 mm. Die Finger, mit denen MoveIt rechnet, sind bis 12 mm größer. Wo nur sie in Ungesehenes ragen, bekommt MoveIt den Platz frei, und die eigene Prüfung wacht weiter mit der ganzen Karte. Vorher hielt dort eine einzige ungesehene Zelle den Arm am leeren Tisch auf (26.12.2026).

**Die Karte gilt nur, solange der Roboter steht** und niemand etwas verrückt. Für den nächsten Griff beginnt sie neu.

**Nach dem Griff kommt sie einmal mit.** Der Roboter fährt mit still gehaltenem Gegenstand gerade zurück. Dann misst der Arm die Kante neu, und die Karte rückt um die gefahrene Strecke weg (`Looker.tragen`). Ganz gerade fährt der Roboter nicht, deshalb gilt alles Gesperrte als 1 cm dicker, nur die Gasse nicht, durch die der Arm gerade kam. Hängt der Gegenstand noch über der Fläche oder weniger als 2 cm davor, zieht der Arm ihn zuerst gerade weiter zurück, als führe der Roboter noch ein Stück. So kommt er auch nach „Tragen“, wenn hinter dem Roboter wenig Platz ist. Hat sich der Roboter um mehr als 3° gedreht oder ist die Fläche 2 cm höher oder tiefer als vorher, gilt die Karte nicht mehr, und hinter der Kante ist wieder alles gesperrt.

**Nach Hause kommt er immer so, wie er kam.** Mit leerer Hand sucht der Arm einen Weg in die Ruhe. Steht nach dem Loslassen etwas näher als 10 mm an ihm, gibt es keinen, der den Abstand hält: In der Griffserie blieb er so dreimal über dem Tisch stehen, bis jemand half. Dann fährt er den Weg zum Gegenstand rückwärts bis dorthin, wo er zuletzt hinsah, und versucht es von da, notfalls Blick für Blick zurück (`Looker.zurueck`, 02.01.2027).

**Was sie nicht kann:**

- **Glas und Spiegelndes** sieht eine Stereokamera schlecht. Zeigt sie an einem Glas vorbei die Platte dahinter, gilt es als frei. Das muss A8 mit echten Gläsern klären; helfen kann die OAK, die sie im Farbbild erkennt.
- **Weiter als 9 cm vor der Kante** sieht er nicht selbst nach. Wie viel Platz neben dem Roboter ist, sagt ihm der Roboter, siehe [Vertrag](../../contracts/flaeche.md).
- **Bewegt sich etwas** nach dem letzten Blick, merkt er es nicht.
- **Was flacher ist als 1 cm,** etwa ein Handy, übersieht er von weiter weg. Jede Bahn bleibt so weit über der Platte. Beim Abstellen prüft er, ob der Platz eben ist (`Suche._eben`).
- **Dünnes** wie Trinkhalm oder Kabel kann die Kamera ganz verlieren, sie vergleicht kleine Bildausschnitte. Wie dünn es sein darf, zeigt A8.
- **Dicht am Gegenstand** kann er nicht trennen: Was näher als 12 mm an seiner Hülle steht, zählt als Teil von ihm, bei einer Schachtel ist das der Kreis um ihre Ecken. Alles Größere ragt darüber hinaus und bleibt gesperrt, ein Stift direkt daneben nicht.

Die Haltungen für die Blicke kommen aus einem Vorrat, denn sie jedes Mal zu berechnen dauerte bis 20 s. Der Arm nimmt daraus die, die am meisten vom Gesuchten zeigt und nicht weit weg liegt. Er zieht Blicke vor, auf deren Weg dorthin schon alles als frei bekannt ist: Von einer Flasche kennt er nur die Seite, die er sah, der Rest steht ihm sonst doch im Bild. Haltungen, in denen er sich selbst im Bild hätte, sind nicht im Vorrat. Auch der Turm und der L2 stehen manchmal davor, das rechnet er mit ein. Als umsonst gesucht gilt nur, was ein Blick hätte zeigen müssen.

Der Vorrat ist grob. In einem schmalen Fach neben einer Tür passt manchmal keine Haltung daraus. Dann verändert der Arm die besten versperrten zufällig ein wenig, bis sie frei sind, und prüft sie so genau wie alle anderen (`Umsicht._gesucht`, etwa 4 s). Am Tisch kommt er damit mit 26 statt 34 cm Platz neben der Schulter aus (28.12.2026). Lehnt MoveIt sie ab, sucht er neue.

## Abstellen

`platz.py` sucht einen freien Platz für das, was der Arm hält (`Looker.platz_suchen`, 29.12.2026). Es gilt dieselbe Regel und dieselbe Karte wie beim Umsehen. Anders ist nur, dass der Gegenstand der Kamera im Weg steht und senkrecht bleiben soll:

1. **Blicke.** In Frage kommen nur Haltungen, in denen der Gegenstand senkrecht steht und nichts anstößt. Aus 60 000 gewürfelten, neben einer Wand aus bis zu 240 000, wählt der Arm die, die an ihm vorbei am meisten von dem zeigt, was noch fehlt, und zu der er durch schon gesehenen Raum kommt.
2. **Stellen.** Bis zu zwölf vergleicht er: Wo fehlt am wenigsten? Eine Stelle ist gut, wenn dort Gegenstand und Hand Platz haben und die Platte selbst darunter zu sehen war. Neben einem runden Tisch ist auch alles frei.
3. **Der Weg dorthin** kommt aus einem Netz senkrechter Haltungen ([Wegenetz](../roboterarm_planning/README.md#senkrecht-tragen)): der durch am wenigsten Ungesehenes. Was darauf fehlt, sieht er sich mit an.
4. **Erst planen, dann fahren.** Bevor sich etwas über die Fläche bewegt, sind Absetzen und Zurückziehen der Hand geplant und so geprüft wie beim Fahren (`Looker.touches`). Dafür muss jede Zelle gesehen sein, durch die der Gegenstand hinuntergeht. Bis zum 31.12.2026 vergaß die Suche davon 5 bis 150. Meist waren sie trotzdem frei gesehen, aber in einer von drei Ketten blieb der Arm mit der Schachtel über dem Platz stehen.
5. **Zurück** geht er durch denselben gesehenen Raum, mit leerer Hand oder, ohne Platz, mit dem Gegenstand.

**Höhe der Platte.** Was als Platte zählt, richtet sich nach dem Bild selbst (`Karte.sehen(ebene=…)`). Lag die gemessene Höhe 4 mm daneben, sah das Rauschen auf der leeren Fläche aus wie Hunderte kleine Dinge, und freie Stellen fielen weg.

**Wie greifen, damit es klappt.** Zeigte der Greifer beim Greifen 20 Grad nach unten, sieht die Kamera an dem Gegenstand vorbei. Deshalb wartet `erkunden` bis zu vier Blicke lang auf einen solchen Griff. Gerechnet auf Flächen von 0,68 bis 0,92 m mit zwei bis neun anderen Dingen, der Roboter 39 bis 44 cm davor:

| Greifer beim Greifen | Platz gefunden | Blicke im Mittel |
| --- | --- | --- |
| 20 Grad nach unten | 59 von 60 | 3,8 |
| waagrecht | 18 von 20 | 5,0 |
| 40 Grad nach unten | 15 von 20, über 0,87 m Höhe meist nicht | 3,7 |

**Waagrecht gehalten** sieht die Kamera flach nach vorn. Mit der wirklichkeitsnahen Kamera und 39 oder 54 cm Platz neben der Schulter braucht der Arm dann auf einem leeren Tisch 7 bis 14 Blicke. Nach zwölf gab er in 6 von 24 Fällen auf, mit bis zu zwanzig gelingen alle 24 (01.01.2027).

Schräg gegriffen kam kein Weg näher als 15 mm an etwas heran. Eine Flasche von 21 cm geht am Tisch noch, eine von 30 cm verdeckt zu viel. Mit der wirklichkeitsnahen Kamera (nächster Abschnitt, 20 Grad) findet er in 39 von 40 Fällen einen Platz, nach 4,9 Blicken im Mittel, nie näher als 16 mm an etwas anderem und höchstens 0,2 mm neben der wahren Höhe. Drei ganze Ketten auf vollen Flächen, vom Holen bis zum Abstellen, gelangen damit auch mit Kontaktphysik, ohne etwas anzustoßen.

**Eben muss es sein.** Liegt ein Viertel des Standplatzes 5 mm höher als ein anderes, nimmt er eine andere Stelle: Halb auf einem Handy kippte der Gegenstand.

## Wie der Arm fährt

Jede freie Fahrt von `Looker.drive` lässt 10 mm Luft zu Tisch, Körper des Roboters und Gegenständen (`ABSTAND` in `ablauf.py`). Der Grund: Geprüft wird die geplante Bahn, der Arm hängt aber am Greifpunkt bis 5,5 mm darunter. Mit echtem Kontakt in MuJoCo streifte er auf 2 von 34 freien Fahrten die Tischplatte, mit 15 und 35 N (24.12.2026).

1. MoveIt plant mit einem Tisch und Gegenständen, die nach jeder Seite 10 mm dicker sind. Diese Körper gelten nur für die eine Anfrage und kommen nicht in die Szene.
2. Die eigene Prüfung misst die Abstände der Bahn nach (`too_near` in `roboterarm_planning`), auch zum Körper des Roboters.
3. Steht der Arm am Start oder am Ziel selbst näher, kann Schritt 1 nichts finden. Dann plant MoveIt ohne die dickeren Körper, und es gilt die erste Bahn, die nirgends näher kommt als Start und Ziel.
4. Findet sich keine, bleibt der Arm stehen.
5. Aus denselben Abständen weiß er, ab wo er bis zum Ende der Fahrt 1 cm Luft hat. Dort meldet ihn der Wächter als frei, und die Stromplatine darf ihm den Strom lassen, wenn der Rechner ausfällt ([Vertrag](../../contracts/frei.md)). Neben Raum, den niemand gesehen hat, genügt es, dass er nicht hineinragt.

Nur auszusortieren reichte nicht: OMPL kürzt seine Bahnen, bis sie an den Hindernissen entlangstreichen. An den zehn Plätzen der Griffserie waren auf dem Weg zum Suchblick und zurück nach Ruhe 35 von 80 Bahnen zu knapp oder ungültig. Mit dem dickeren Tisch kam keine mehr dem Tisch zu nah.

Ein Griff gilt nur als geplant, wenn auch Vorgriff, Anfahrt, Anheben und das stille Hochhalten danach den Abstand einhalten (`Looker.enough_room`). Auf diesen kurzen Strecken gleicht der Arm seinen Durchhang vorher aus (`Looker.nachstellen`, [warum](../roboterarm_planning/README.md#wo-der-arm-ist-und-wohin-der-regler-zeigt)). `drive(..., margin=0)` ist der frühere Stand.

## Genauigkeit in künstlichen Bildern

Mit `tools/nachmessen/studie.py` und der Kamera ohne verschmierte Kanten (`ideal`): je 30 Gegenstände jeder Art an zufälligen Stellen, manchmal ein Nachbar 9 bis 14 cm daneben, gemeldete Stelle mit 2,5 cm Streuung daneben, Kamera 18 bis 32 cm entfernt, 35 bis 65° abwärts. Rauschen 1 mm bei 20 cm, mit dem Quadrat des Abstands wachsend, 60 % der Bildpunkte an Kanten ohne Wert.

| Maßstabsfehler der Tiefe | Lage, Mittel (rms) | größter Fehler | Breite |
| --- | --- | --- | --- |
| 0 | 0,18 bis 0,62 mm | 2,98 mm | −0,2 bis +1,5 mm |
| +1 % | 1,5 bis 2,1 mm | 3,56 mm | +0,5 bis +2,1 mm |
| +2 % | 3,1 bis 3,8 mm | 6,23 mm | +1,1 bis +2,8 mm |
| −2 % | 3,1 bis 3,8 mm | 5,78 mm | −1,5 bis +0,2 mm |

Gerechnet am 02.01.2027. Alle 360 Fälle wurden gemessen. Der Fehler liegt fast ganz längs der Blickrichtung. Quer dazu bleibt er im Mittel unter 0,2 mm. Daraus folgt für B2: Der Maßstab der Tiefe muss auf 1 % stimmen.

## Mit der wirklichen Kamera

Am 31.12.2026 stand die Gemini zum ersten Mal über wirklichen Dingen ([`tools/kameratest`](../../tools/kameratest/README.md)). Drei Dinge waren anders als in den künstlichen Bildern:

- **Kanten verschmieren.** Ein Gegenstand reicht im Bild 2 bis 6,5 Bildpunkte (von 640) über seine Kante hinaus, links weiter als rechts, und von dort zieht sich ein Schleier zum Tisch. Das macht jede Kamera so, die kleine Ausschnitte zweier Bilder vergleicht. `tiefe.trim` lässt deshalb 3,5 Bildpunkte neben jedem Tiefensprung weg.
- **Das Rauschen hängt zusammen,** über etwa 5 Bildpunkte. Über Nachbarn zu mitteln hilft also nicht. Die Oberseite sucht `messen.py` jetzt dort, wo sich die Höhen häufen, nicht mehr dicht unter dem höchsten Punkt.
- **Blanke Deckel** sind nur teilweise zu sehen. Eine Dose oder Flasche misst der Arm darum dreifach: nach der Oberseite, nach der Rundung ihrer Seite und nach ihrem Umriss. Der mittlere Wert zählt.

Dieselben elf Aufnahmen, 1280 × 800, Kamera 40 bis 49 cm entfernt, also etwa doppelt so weit wie am Arm (Abweichung vom Zollstock in mm):

| Ding | Breite vorher | Breite jetzt |
| --- | --- | --- |
| Dose 53 mm | +19 | +4 |
| Flasche 55 mm | +11 | +5 |
| Tassen 88 und 75 mm | −2, +4 | −3, +1 |
| Schachteln 57 und 96 mm | +2, −5 | −2, +1 |
| niedrige Schachtel 95 × 107 × 61 mm, fünfmal | −82, −75, 0, 0, −27 | +2, +3, +7, +5, 0 |

Höhen stimmen auf 5 mm, vorher in acht von elf Fällen auf 1,5 mm und sonst bis 12 mm daneben. Der abgeschnittene Rand kostet bei dünnen Rändern oben etwas.

Die künstliche Kamera macht das alles nach (`tiefe` in `nachmessen.yaml`). `tiefe.ideal` ist die alte, zu gute, für Prüfungen der reinen Geometrie. Dieselbe Studie mit der wirklichkeitsnahen, 80 Gegenstände je Art, 18 bis 32 cm entfernt, gerechnet am 02.01.2027 (vorher: Stand vor dem 31.12.2026):

| Art | Lage vorher, größter Fehler | Lage jetzt | Breite vorher | Breite jetzt |
| --- | --- | --- | --- | --- |
| Dose | 6,6 mm | 1,0 bis 1,2 mm (rms), höchstens 3,3 mm | +4,1 bis +6,4 mm | −0,8 bis −0,5 mm |
| Becher | 91 mm | 1,3 mm, höchstens 3,2 mm | +5,4 bis +14,7 mm | +1,9 bis +2,1 mm |
| Schachtel | 110 mm | 1,0 bis 1,1 mm, höchstens 2,7 mm | +4,5 bis +8,0 mm | +1,3 bis +1,6 mm |

Vorher verschmolzen Nachbarn durch den Schleier zu einem Gegenstand, daher die großen Fehler. Von den 240 wurden jetzt sieben nicht gemessen (Zweifel, es standen zwei dicht beieinander), dann sieht der Arm noch einmal hin. Eine Dose zählt nicht mit: Sie steckte in der Studie halb im Greifer, und so eine Stellung fährt der Arm nie an.

Der Arm kommt am Tisch aber oft nur flacher oder weiter weg hin. Dort half am 02.01.2027, dass die Seiten mitzählen, die zur Kamera zeigen. 480 Blicke aus 20 bis 58 cm und 10 bis 40° abwärts, gerechnet sind die, aus denen er greifen würde (erwarteter Fehler höchstens 3 mm):

| Art | Lage vorher, Mittel und größter Fehler | Lage jetzt | Drehung vorher | Drehung jetzt |
| --- | --- | --- | --- | --- |
| Dose | 1,2 mm, 3,7 mm | 1,2 mm, 3,7 mm | | |
| Becher | 1,4 mm, 4,0 mm | 1,0 mm, 2,6 mm | | |
| Schachtel | 2,2 mm, 12,1 mm | 1,1 mm, 3,1 mm | auf 11°, einmal 88° daneben | auf 1,8°, höchstens 5,8° |

Von 270 Gegenständen, an den Plätzen der Griffserie so gemeldet wie dort und wie bei einem Auftrag, lag keiner mehr als 5 mm daneben.

**Umsehen.** Ohne Anpassung hielt der Arm Krümel aus Rauschen für Dinge und sah immer wieder auf dieselbe Stelle, weil ihm ein verwischter Rand den Blick verstellte. Gewürfelte Umgebungen aus `ablauf_ankunft.py`, ohne MoveIt gerechnet:

| Reihe | Griffe gefunden, von möglichen | Blicke im Mittel | am engsten |
| --- | --- | --- | --- |
| 50 eng vollgestellte Flächen | 33 von 37 | 2,8 | 18 mm |
| 40 Schrankfächer | 39 von 39 | 2,3 | 17 mm |
| 60 Fächer und Arbeitsplatten zwischen geschlossenen Türen | 58 von 59 | 2,3 | 19 mm |
| 44 Fächer und Flächen neben offenen Türen, Wänden, Kühlschränken | 36 von 38 | 2,3 | 16 mm |
| 40 runde Tische | 39 von 40 | 3,3 | 39 mm |

Das ist der Stand vom 02.01.2027. Vor den Änderungen dieses Tages waren es ebenso viele, 205 von 213, nach etwas mehr Blicken. Einen Platz zum Abstellen findet er weiter in 39 von 40 Fällen.

Mit der zu guten Kamera waren es auf den vollgestellten Flächen 34 von 37 nach 2,4 Blicken. Ohne die Anpassung fand er mit der wirklichkeitsnahen in den ersten 24 davon 10 von 15 Griffen, nach 5,6 Blicken. Wo es jetzt nicht klappt, stehen die Nachbarn meist weniger als 4 cm neben ihm. Er bleibt dann stehen und meldet `zugestellt`. Für frei hielt er je Fall höchstens 23 Zellen (3 cm³), in denen in Wahrheit etwas ist. Die nachgesehenen lagen am Fuß einer Wand oder Tasse, 4 bis 6 mm tief. Der Arm bleibt 1 cm weg.

**Breiter als 81 mm greift er nicht.** Der Greifer geht 85 mm auf. Misst der Arm mehr, ist der Gegenstand zu breit oder von Weitem mit einem Nachbarn verschmolzen. Er sieht noch einmal hin und meldet sonst `zugestellt`. Vorher prüfte das niemand.

## Prüfen

```bash
pytest src/roboterarm_nachmessen/test
```

```bash
python3 tools/nachmessen/studie.py 90 0.01 0 ideal
```

```bash
python3 tools/nachmessen/serie.py voll 1 50
```

Der ganze Ablauf mit Arm, Bahnplanung und Griff steht in `roboterarm_bringup`, siehe dort `nachmessen_sim.launch.py` und `test/ablauf_nachmessen.py`.

## Grenzen

- Nur vier Formen: Dose, Flasche, Becher, Schachtel. Andere Gegenstände brauchen eigene Regeln für die Oberseite.
- Gegenstände, die sich berühren, sind eine Gruppe. Dann gibt es keine Messung oder eine falsche Breite.
- Glänzende, durchsichtige und schwarze Gegenstände geben in der echten Kamera Löcher. Das bilden die künstlichen Bilder nicht ab.
- Ob ein Bild nach dem Halt aufgenommen ist, sagt sein Zeitstempel. Der Kameratreiber (A8) muss dafür die Aufnahmezeit in der Uhr des Rechners stempeln. Mit einem Stempel in Gerätezeit gibt es keine Messung. Vorher zählte die Ankunft: Auf einem langsamen Rechner stammte das erste Bild manchmal noch aus der Fahrt, die Tischhöhe lag bis zu 21 cm daneben, und 4 von 20 Griffen ließen sich nicht planen (23.12.2026).
- Die Werte der Kamera (Brennweite, Mitte, Rauschen) sind Annahmen bis A8.
