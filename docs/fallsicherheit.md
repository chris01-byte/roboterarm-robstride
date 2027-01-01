# Der Arm fällt nur im absoluten Notfall

Stand: 25.12.2026. Oberste Regel, Entscheidung des Besitzers vom 24.12.2026. Sie löst die vom 21.12.2026 ab, nach der der Arm bei jedem Strom- oder Busausfall fallen sollte.

> Der Arm fällt nicht wegen Aussetzern von Bus oder Ansteuerung. Er hält seine Stellung oder senkt sich langsam ab. Fallen darf er nur, wenn im Notfall der Strom weg ist.

Warum das zählt, zeigt die Simulation. So schnell trifft der Greifer unten auf, aus vier Arbeitshaltungen, leer und mit 0,85 kg:

| | Greifer | Gelenke | Dauer |
| --- | --- | --- | --- |
| Freier Fall | 3,2 bis 5,9 m/s | bis 12 rad/s | 0,6 bis 0,75 s für 90 % des Wegs |
| Vom Wächter abgesenkt | 0,18 bis 0,33 m/s | bis 0,6 rad/s | 8 bis 11 s |

## Was dafür sorgt

1. **Jeder Motor hält von selbst.** Seine Überwachung (`canTimeout`) ist aus. Hört er nichts mehr, regelt er weiter auf seinen letzten Sollwert, egal ob Kabel, Adapter, Rechner oder ein Programm ausfällt. Bis zum 24.12.2026 stand sie auf 0,2 s: Danach ließ er los.
2. **Der Wächter lässt keinen Befehl durch, der einem haltenden Motor die Kraft nimmt.** Der Treiber `robstride_ros2` schaltet bei jedem Fehler alle Motoren ab. Der Wächter `arm_waechter` fängt das ab und hält selbst weiter.
3. **Abschalten heißt absenken.** Ein gehobener Arm geht erst langsam nach unten, dann gehen die Motoren aus. Das kann der Wächter ohne Treiber und ohne Bahnplanung. Kommt der Arm vorher auf dem Tisch zur Ruhe, bleiben die Motoren an und bremsen: Fährt der Roboter weg, sinkt er langsam, statt von der Kante zu fallen.
4. **Nach einem Fehler geht es ohne Loslassen weiter.** Eine Person gibt neu frei, der Arm bleibt dabei oben. Kurze Aussetzer bis 5 s heilen ganz von selbst. Nur die laufende Fahrt bricht schon nach 0,6 s ab, damit kein Programm glaubt, der Arm sei angekommen, und etwa den Greifer öffnet.
5. **Abgestürzte Programme kommen wieder.** Wächter und Brücke starten nach einer Sekunde neu. Der Wächter sieht nach, ob die Motoren noch halten, und hält dann weiter.
6. **Bevor ein Motor zu heiß wird, geht der Arm nach unten.** Ab 75 °C warnt der Wächter, ab 90 °C senkt er ab. Die Handbücher zum RS02 nennen für seine Selbstabschaltung je nach Ausgabe 103 bis 145 °C (Suchauszüge vom 25.12.2026 aus dem [RS02-IP67-Handbuch](https://cdn.shopify.com/s/files/1/0673/6848/5000/files/ROBSTRIDE_02-IP67_User_Manual.pdf?v=1775298786), dem [RS02-Handbuch](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS02/RS02User%20Manual251112.pdf) und älteren; welche Ausgabe zu unseren Motoren gehört, ist noch zu prüfen).
7. **Bevor der Akku leer ist, geht der Arm nach unten (01.01.2027).** Die Motoren messen ihre Spannung selbst, und der Wächter fragt zweimal in der Sekunde reihum einen davon. Unter 35 V warnt er, und der Arm holt nichts Neues mehr. Unter 33 V senkt er ihn ab. Das sind die Werte für den Akku des HomeMY, der bei 27,5 V trennt; jeder Roboter nennt seine eigenen. Kürzere Einbrüche zählen nicht. Kommt die Spannung plötzlich von keinem Motor mehr, sagt der Wächter das, und der Arm holt nichts Neues mehr.
8. **Solange der Wächter absenkt, bricht jede Fahrt ab, und die Finger bleiben zu (01.01.2027).** Der Bahnregler weiß nichts davon. Weicht der Arm 7° von seiner Bahn ab, bricht er sie zwar selbst ab, doch kurz vor ihrem Ende blieb eine Lücke: In der Simulation ließ das Programm für die Aufträge beim Abstellen den Becher los, 1 s nachdem der Arm zu sinken begann. Jetzt sieht es vorher nach. Es bricht auch den ganzen Auftrag sofort ab und sagt, warum. Vorher probierte es beim Umsehen minutenlang weiter, obwohl der Arm längst unten war. Das gilt auch, wenn ein Motor zu heiß wird.
9. **Nach einer Lücke springt nichts.** Folgt ein Gelenk der Bahn nicht auf 7°, bricht der Bahnregler sie ab und hält. Die Brücke führt den Sollwert danach mit höchstens 0,8 rad/s heran.

Einstellungen: `config/motoren.yaml` (`watchdog_ticks`, `absenken`, `temperatur_c`). `joints.py` lehnt eine Einstellung ab, mit der die Motoren wieder loslassen würden.

## Jede Ursache einzeln

Geprüft mit dem echten Treiber, dem Wächter und der Motor-Attrappe, nach echter Uhr (`ablauf_halten.py`), dazu am nachgebildeten USB-Board. „Gab nach“ ist die größte Bewegung eines Gelenks.

| Ursache | Vorher | Jetzt | Gab nach |
| --- | --- | --- | --- |
| Bus fällt 0,5 s aus | fiel | hält, geht von selbst weiter | 0,0° |
| Bus fällt mitten in der Fahrt aus | fiel | bleibt stehen, die Fahrt bricht nach 0,6 s ab, und das Programm erfährt es | 0,0° |
| Bus fällt 8 s aus, mit 0,85 kg | fiel | hält, eine Person gibt neu frei | 0,0°, bei der Freigabe 2,2° |
| Buskabel löst sich mitten im Arm, vor J3 | fiel | alle halten; eine Person senkt J2 langsam ab, J3 bis J6 halten bis das Kabel wieder steckt | 0,0° |
| USB-Kabel 2 s gezogen | fiel | hält, geht von selbst weiter | 0,0° |
| USB-Kabel 8 s gezogen | fiel | hält, eine Person gibt neu frei | 0,0° |
| Brücke zum USB-Board steht 2 s, in Ruhe und in der Fahrt | fiel | hält, geht von selbst weiter | 0,0° |
| Brücke zum USB-Board stürzt ab | fiel | hält, startet neu | 0,0° |
| Bahnregler wird abgeschaltet | fiel | hält, bis er wieder läuft | 0,0° |
| Hardware wird abgeschaltet | fiel | hält, eine Person gibt neu frei | 0,0° |
| Treiber steht 2 s, Rechner überlastet | fiel | hält, geht von selbst weiter | 0,0° |
| Treiber stürzt ab | fiel | hält, Steuerung neu starten, neu freigeben | 0,0° |
| Wächter steht 2 s, in Ruhe und in der Fahrt | fiel | Motoren halten, geht von selbst weiter | 0,0° |
| Wächter stürzt ab | fiel | Motoren halten, er startet neu und hält weiter | 0,0° |
| Sollwert hinter der Grenze | fiel | hält, eine Person senkt ab | 0,0° |
| Ein Motor schaltet sich ab | alle ließen los | die anderen fünf halten | 0,1° |
| Motoren werden zu heiß | jeder fiel für sich aus | senkt sich vorher ab | langsam |
| Akku wird leer und trennt | fiel, bis 11 rad/s | warnt, senkt sich ab und ist unten, bevor der Akku trennt | langsam |
| Spannung bricht 3 s lang auf 30 V ein | hielt | hält | 0,0° |
| Eine Person schaltet ab | fiel | senkt sich ab, dann aus | langsam |
| **Motorstrom weg** | fiel | **fällt**, bis 11 rad/s | |

Dass der ganze Rechner ausfällt, steht nicht in der Tabelle: Dann entscheidet die Stromplatine. Mit der heutigen Platine von HomeMy fällt der Arm nach 0,5 s. Die nächste (A5) kann ihm den Strom lassen, wenn er frei ist. Eingeschaltet wird das erst, wenn alle sechs Bedingungen im Vertrag der Platine gezeigt sind. Der bestandene Haltetest ist eine davon, zuletzt kommt ein Versuch am ganzen Roboter. In der Simulation war er bei sieben Griffen 56 bis 70 % der Zeit frei: beim Umsehen, auf den Wegen und wenn er mit dem Gegenstand still steht, bis der Roboter wegfährt. Nicht frei ist er beim Zustellen, Greifen, Anheben und Absetzen.

„Stürzt ab“ hieß dabei zuerst: mit `kill -9` sofort beendet. Bei einem echten Fehler im Programm schreibt Linux erst dessen Speicher weg, und solange sind alle seine Leitungen noch offen. Am Antrieb des HomeMy drehten die Räder deshalb nach einem Absturz einen Moment weiter. Am Arm nachgeprüft am 26.12.2026 mit 2 s Hängen vor dem Ende (`ablauf_halten.py --abzug 2`), für Wächter, Treiber und Brücke, mit und ohne Board: Er hält genauso, 0,0°. Die Motoren halten von selbst und warten auf kein Zeichen.

Dasselbe für den Greifer (`ablauf_greifen.py`, `test_steuerung.py`, `test_gedaechtnis.py`). Fallen gelassen hat er auch vorher nichts, die Spindel hält ohne Strom. Er ließ sich nur nicht mehr öffnen:

| Ursache | Vorher | Jetzt |
| --- | --- | --- |
| USB-Kabel des Greifers 2 s gezogen | sein Programm stürzte ab oder blieb blockiert, bis es jemand neu startete | hält und macht von selbst weiter |
| USB-Kabel des Greifers länger als 5 s gezogen | ebenso | hält, eine Person gibt neu frei |
| Servo des Greifers ohne Strom, auch über einen Neustart | meldete den Gegenstand fälschlich als verloren und öffnete nicht mehr | hält und weiß noch, wo er steht. Eine Person gibt neu frei, dann kann er absetzen |
| Kabel mitten im Schließen oder Öffnen gezogen | ebenso | bleibt stehen, der Befehl lässt sich wiederholen |
| Rechner hängt 0,5 bis 5 s | steht, eine Person gibt neu frei | hält und macht von selbst weiter |

Die 2,2° bei der neuen Freigabe des Arms sind so viel, wie die Last den Arm ohnehin durchdrückt: Der Bahnregler hält ab dann die gemessene Stellung.

Gegenproben: Sechs der Ursachen gegen den Stand davor (`80cf87f`) nachgestellt, und bei jeder sackt der Arm um rund 150° durch, schon bei 0,5 s Busausfall. Bei den übrigen folgt „fiel“ aus derselben Überwachung von 0,2 s. Und von 28 absichtlich eingebauten Fehlern in Wächter, Brücke, Absenken, Einrichtprogramm und Haltetest findet jeden eine Prüfung.

## Wobei er noch fällt

| Ursache | Was man dagegen tun kann |
| --- | --- |
| **Der Strom ist weg:** Not-Halt, Netzteil, Akku, Stecker, Sicherung, Stromplatine | Kein Programm kann das verhindern. Nur ein leerer Akku kündigt sich an, dann liegt der Arm schon. Die Stromversorgung darf deshalb nur im Notfall sofort trennen, siehe unten. Steckverbinder gegen Lösen sichern, auch das USB-Kabel: Am Tisch verlor ein Rechner den Kontakt dort einmal für eine Minute. Wer auch diesen Fall ausschließen will, braucht eine Bremse an J2, die ohne Strom schließt |
| **Ein Motor schaltet sich selbst ab,** weil seine Elektronik defekt ist oder die Spannung einbricht | Nur sein Gelenk wird kraftlos, die anderen halten. Hitze fängt der Wächter vorher ab. Der Motor rechnet zusätzlich seine Wicklungstemperatur aus dem Strom mit und schaltet bei Überlast ab. Mehr als sein Dauermoment bekommt bei uns kein Motor (`limit_torque`), das gilt aber nur mit der Kühlung, mit der der Hersteller misst; A5 misst die Erwärmung am Arm. Gegen den Spannungseinbruch hilft nur eine Versorgung mit Reserve, siehe unten |
| **Zu schwere Last:** Ab 1,2 kg am Greifpunkt gibt J4 in der ungünstigsten Stellung nach, schon in der Haltung „Tragen“ (gerechnet, Massen aus dem CAD). Eine volle 1,5-Liter-Flasche ist also zu schwer | Ausgelegt ist der Arm für 0,85 kg. Er hebt jeden Gegenstand zuerst nur 3 cm, wiegt ihn dabei und stellt ihn ab 0,95 kg wieder ab ([`griff.md`](../contracts/griff.md), nur in der Simulation geprüft). Fallen kann er dabei höchstens diese 3 cm. Die gemessenen Haltemomente aus A5 zeigen die echte Grenze |

## Der Preis

- **Der Arm lässt auch nicht los, wenn er irgendwo klemmt.** Er drückt dann höchstens mit seinen Momentgrenzen, am Greifer rund 20 bis 30 N. `arm/freigeben` mit false macht ihn sofort nachgiebig. Sonst hilft der Not-Halt, und dann fällt er. Ab 90 % der erlaubten Kraft eines Motors gilt der Arm nicht mehr als frei, und fällt dann auch noch der Rechner aus, trennt die Stromplatine.
- **Nach dem Ende aller Programme hält er weiter.** Wer die Programme mit Strg+C beendet, während der Arm gehoben ist, hat einen Arm mit Kraft und ohne Steuerung. Deshalb vorher absenken: `arm/freigeben` mit false. Ist es passiert: neu starten, dann absenken.
- **Absenken kennt den Tisch nicht.** Der Wächter führt J2, J4 und J6 gerade nach null. Liegt der Arm vorher auf, wird er weich und bleibt gebremst liegen. Der gewöhnliche Weg nach unten bleibt eine geplante Fahrt in die Ruhestellung.

## Am echten Motor

Alles oben ist in der Simulation geprüft. Es steht und fällt mit einer Annahme: Der echte Motor hält ohne Bus seinen letzten Sollwert.

**Bei RS02 und RS00 stimmt sie (31.12.2026).** Jeder lag einzeln am Tisch und hielt mit höchstens 1 Nm: 60 s bei schweigendem Programm, zehn Minuten ohne USB-Kabel und bei zehn kurzen Aussetzern, danach höchstens 0,13° neben seiner Stellung. Beide blieben bei ihrer Momentgrenze. Auch das Bremsen, mit dem der Wächter den Arm absenkt, arbeitet wie angenommen ([Messung](motormessung.md#zehn-minuten-ohne-rechner-an-rs00-und-rs02)).

Das waren die Punkte, vor denen sich kein Arm bewegen sollte. Gezeigt sind sie an einzelnen Motoren, kalt und ohne Last. Wann sich der Arm zum ersten Mal bewegt, entscheidet der Besitzer; davor stehen im [Masterplan](masterplan.md) noch der Rest von A2 und A4 am echten Motor.

Noch zu zeigen, am ganzen Arm, unterstützt und beaufsichtigt. Der HomeMy braucht die Ergebnisse, bevor seine Platine den Strom bei einem Rechnerausfall anlässt:

- **Der Bus fällt mitten in einer Bewegung aus.** Der Arm bleibt stehen, wie in der Simulation.
- **Der Rechner startet neu, während der Arm oben ist.** Der Wächter übernimmt ihn ohne Ruck und senkt ihn ab.
- **Ein Arm, der auf dem Tisch aufliegt, bleibt ohne Strom dort liegen,** auch wenn er halb über die Kante hängt.
- **RS00 und RS02 halten ihre Last 10 min ohne Bus,** auch warm.
- **Die Spannung, die die Motoren melden, stimmt.** Am Tisch meldeten beide 24,9 bis 25,0 V bei eingestellten 26 V, nachgemessen hat das niemand. Einmal mit dem Multimeter an der Motorklemme vergleichen, am Netzteil und am Akku, im Stand und unter Last, und das vor dem ersten Gebrauch am Akku. Melden sie zu viel, müssen die Schwellen um so viel höher. Melden sie auch an 36 V rund 4 % zu wenig, legt sich der Arm zu früh ab: Unter Last bricht die Spannung nach der Rechnung zur Stromplatine bei 20 A um etwa 1,6 V ein, dann wäre es schon bei einem Akku so weit, der im Stand noch 36 V hat. Das ist die sichere Seite, stört aber. Dann bekommt jeder Motortyp einen Korrekturwert.

**Ohne Strom bremst der RS02 nicht,** auch nicht schnell gedreht (31.12.2026, von Hand). Im Handbuch steht es anders. J1 bis J4 sind RS02: Bei Stromausfall fällt der Arm ungebremst. Der RS00 in J5 und J6 bremst deutlich, das hilft dem Arm aber nicht.

## Forderungen an die Stromversorgung der Roboter

Gelten für HomeMy und Amadeus. Was in der Stromplatine von HomeMy dafür zu ändern ist, steht dort in `docs/decisions/2026-12-24-arm-never-falls.md`.

1. **Sofort trennen nur im Notfall:** Not-Halt, Kurzschluss, gefährliche Spannung.
2. **Fehlt das Lebenszeichen des Rechners, bleibt der Strom an, solange der Arm frei ist.** Er hält dann von selbst. Räder und Hub müssen dafür auf ihre eigene Weise anhalten. Arbeitet der Arm gerade, muss der Strom weg: Beim Greifen drückte er sonst mit 20 bis 30 N weiter, und niemand könnte ihn anhalten. Ob er frei ist, meldet der Wächter laufend auf `arm/frei` ([Vertrag](../contracts/frei.md)).
3. **Vor jedem geplanten Abschalten senkt der Roboter den Arm ab** und wartet auf die Antwort von `arm/freigeben` (bis zu 40 s, gewöhnlich 10 s). Mindestens 20 s einplanen: Aus den höchsten Stellungen dauert es in der Simulation 11,0 s.
4. **Rechtzeitig vor leerem Akku** ebenso. Der Wächter tut es auch von selbst. Seine Schwellen müssen weit genug über der Spannung liegen, bei der der Akku trennt: Er braucht bis zu 5 s, um es zu merken, und 11 s für den Weg.
5. **Die Spannung bricht unter Last nicht ein.** Sonst schalten sich Motoren mit dem Fehler „Unterspannung“ ab, und ihr Gelenk fällt. Am Labornetzteil gilt das auch für die Strombegrenzung: Greift sie, während der Arm oben ist, sinkt die Spannung.

## Der neue CAN-Adapter

Der Arm hängt nicht mehr davon ab, dass der Adapter nie ausfällt. Fällt er aus, hält der Arm. Ein besserer Adapter sorgt dafür, dass das selten passiert.

**Was er anders kann als das RobStride-Board:** Er hat einen eigenen CAN-Baustein mit Zwischenspeicher in beide Richtungen. Er empfängt also, während er sendet, und genau das kann das Board nicht ([Messung](motormessung.md)). Linux spricht ihn direkt als `can0` an und zählt Busfehler mit.

**Was dagegen spricht, sich darauf zu verlassen:** Unabhängige Messungen zum SH-C30G unter Last haben wir nicht gefunden. Für seine Firmware (candleLight) sind Fehler gemeldet, bei denen ein Adapter dieser Bauart nach einer Störung stehen bleibt, bis man ihn neu einsteckt ([#322](https://github.com/candle-usb/candleLight_fw/pull/322), [#329](https://github.com/candle-usb/candleLight_fw/issues/329), Stand 24.12.2026). Deshalb entscheidet nicht das Datenblatt, sondern diese Abnahme am Tisch, gleich nach dem Kauf und vor dem Einbau:

| Prüfung | Bestanden, wenn |
| --- | --- |
| Derselbe Paartest, an dem das Board scheiterte: je 200 Paare mit 0 bis 5 Nachrichten dazwischen | keine einzige Nachricht fehlt |
| Volle Last für zwölf Motoren, eine Stunde | höchstens eine von 100 000 Antworten fehlt, keine Lücke über 50 ms, keine Nachricht verändert |
| USB-Kabel ziehen und stecken, 20-mal | jedes Mal nach höchstens 5 s von selbst wieder da |
| CAN-Stecker ziehen und stecken, 20-mal, unter Last | jedes Mal von selbst wieder da, ohne neu einzustecken |
| Dasselbe noch einmal am Arm, während alle sechs Motoren fahren | wie oben |

Fällt er durch, geht er zurück. Deshalb nur dort kaufen, wo das mindestens 30 Tage geht. Der nächste Schritt wäre dann ein Industrie-Adapter wie der PEAK PCAN-USB mit Trennung, für ein Vielfaches des Preises. Das Prüfprogramm entsteht, sobald ein Adapter bestellt ist; die Brücke bekommt dann einen zweiten Anschluss für `can0`.
