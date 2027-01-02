# Zustände und Aktionen des Arms

Dieser Vertrag gilt für Treiber, Startdateien, Bahnplanung und die Roboter-Repos. Grundlage ist `ros2_control` mit dem Treiber `robstride_ros2`.

**Oberste Regel (Entscheidung des Besitzers vom 24.12.2026):** Der Arm fällt nicht wegen Aussetzern von Bus oder Ansteuerung. Er hält seine Stellung oder senkt sich langsam ab. Fallen darf er nur, wenn im Notfall der Strom weg ist. Ursachen, Prüfung und Grenzen: [`docs/fallsicherheit.md`](../docs/fallsicherheit.md).

## Zustände

| Zustand | Motoren | Woran zu erkennen | Der Arm |
| --- | --- | --- | --- |
| Ohne Strom | ohne Strom | keine Antwort am Bus | hängt |
| Lesen | in Reset | Lesewerkzeug läuft, `joint_states` kommt von ihm | hängt, lässt sich von Hand bewegen |
| Bereit zum Freigeben | in Reset | `arm/waechter`: `zustand` „aus“, Hardware `inactive` oder nach einem Fehler `unconfigured`, Bahnregler `inactive` | hängt oder liegt auf |
| Freigegeben | in Run, ohne Moment | `zustand` „frei“, Hardware `active`, Bahnregler `inactive` | hängt weiter, die Motoren halten noch nicht |
| Geregelt | in Run | `zustand` „geregelt“, Hardware und Bahnregler `active` | hält und fährt |
| Pause | in Run | `zustand` „pause“ | hält, bis wieder Sollwerte kommen |
| Hält | in Run | `zustand` „haelt“, der Grund steht in `grund` | hält, bis eine Person entscheidet |
| Senkt | in Run | `zustand` „senkt“ | geht langsam nach unten, danach gehen die Motoren aus. Liegt er vorher auf (`liegt_auf`) oder schweigt J2 oder J4, bleiben sie an und bremsen nur |

Nach dem Start des Wächters steht `zustand` kurz auf „unklar“, bis er weiß, ob die Motoren noch von vorher halten. Antwortet kein Motor, bleibt es dabei.

In jedem Zustand meldet der Wächter dazu, ob der Arm frei ist, also Strom behalten darf, wenn der ganze Rechner ausfällt: [`frei.md`](frei.md). Mit dem Zustand „frei“ hat das nichts zu tun.

## Übergänge

| Von | Nach | Auslöser |
| --- | --- | --- |
| Bereit zum Freigeben | Freigegeben | eine anwesende Person ruft `arm/freigeben` mit true. Waren die Motoren ohne Strom, geht das nur am frei hängenden Arm |
| Freigegeben | Geregelt | eine anwesende Person schaltet den Bahnregler ein |
| Geregelt | Pause | der Bahnregler wird abgeschaltet, oder 0,5 s lang kommen keine Sollwerte |
| Pause | Geregelt | es kommen wieder Sollwerte. Das geht ohne Person, denn kein Motor hat losgelassen |
| Geregelt, Pause | Hält | der Treiber gibt auf (Busausfall über 5 s, Sollwert außerhalb der Grenzen), ein Motor verlässt Run, der Wächter startet neu |
| Hält | Geregelt | eine anwesende Person ruft `arm/freigeben` mit true und schaltet den Bahnregler ein. Der Arm bleibt dabei oben |
| Geregelt, Pause, Hält | Senkt | `arm/freigeben` mit false, ein Motor erreicht 90 °C, oder der Akku ist fast leer |
| Senkt | Bereit zum Freigeben | der Arm hängt und ist in Ruhe |
| Senkt, der Arm liegt auf | Hält | eine anwesende Person ruft `arm/freigeben` mit true |
| Freigegeben | Bereit zum Freigeben | `arm/freigeben` mit false |
| jeder | Bereit zum Freigeben | der Motorstrom ist weg. Nur dann fällt der Arm |

Regeln dazu:

- Start, Neustart und Fehlerbehebung führen höchstens bis „Bereit zum Freigeben“ oder „Hält“. Aus der Pause geht es ohne Person weiter.
- Kein Programm aktiviert die Hardware oder den Bahnregler von selbst.
- Die Überwachung im Motor (`canTimeout`) ist aus. Ohne Bus hält er seinen letzten Sollwert. Eingestellt wird sie nur vom Wächter; den Wert des Treibers, der eine verlangt, gibt er nicht weiter und antwortet ihm selbst.
- Hält ein Motor den Arm, lässt der Wächter keinen Befehl durch, der ihm die Kraft nimmt: keinen Halt, keinen Sollwert ohne Lageregelung, keine neue Betriebsart, keinen Nullpunkt.
- Antwortet im Betrieb ein Motor 0,5 s lang nicht, bricht der Wächter alle laufenden Fahrten ab, und jede neue, bis er wieder antwortet. Der Auftrag an `follow_joint_trajectory` endet dann als abgebrochen, der Arm hält. Ein Programm macht erst weiter, etwa den Greifer öffnen, wenn seine Fahrt als gelungen gemeldet ist.
- Dasselbe gilt, solange der Wächter den Arm absenkt: Jede Fahrt bricht ab. Der Bahnregler weiß davon nichts und meldete sie sonst als gelungen.
- **Der Arm legt sich ab, bevor der Akku leer ist (01.01.2027).** Der Wächter fragt die Motoren laufend nach ihrer Spannung. Es zählt der mittlere Wert aus 10 s, ein kurzer Einbruch beim Anfahren der Räder also nicht. Unter `akku_warnung_v` warnt er, und wer den hängenden Arm freigeben will, muss erst laden. Unter `akku_ablegen_v` senkt er ihn von selbst ab. Melden die Motoren im Betrieb keine Spannung mehr, obwohl der Bus geht, steht `akku` nach etwa 12 s auf `unbekannt`: Der Arm arbeitet weiter, holt aber nichts Neues mehr.
- **Beide Schwellen nennt die Startdatei des Roboters,** denn sie gehören zu seinem Akku. Ohne sie gibt der Wächter nicht frei. An einem Netzteil stehen beide auf 0. Für den HomeMY, 36 V mit 10 Zellen in Reihe, sind es 35 und 33 V: Sein Akku trennt bei 27,5 V.
- Meldet der Wächter „senkt“, hält der Roboter an, wenn er gerade fährt. Was unter dem Arm ist, hat niemand geprüft.
- Vor jedem geplanten Abschalten des Motorstroms wird der Arm abgesenkt. Zuerst fährt der Roboter ihn geplant in die Ruhestellung; geht das nicht, genügt `arm/freigeben` mit false. Der Strom geht erst weg, wenn der Dienst geantwortet hat.
- Nach dem Ende der Programme halten die Motoren weiter. Ein gehobener Arm wird deshalb vorher abgesenkt.
- Der Arm lässt auch nicht los, wenn er irgendwo klemmt. `arm/freigeben` mit false macht ihn nachgiebig, sonst hilft der Not-Halt.
- Freigabebefehle an die Motoren lässt nur der Wächter `arm_waechter` durch, und nur während `arm/freigeben`. Er steht zwischen Treiber und Bus; ohne ihn erreicht kein Rahmen des Treibers den Bus. Eine Aktivierung am Wächter vorbei scheitert.
- Verlässt ein Motor im Betrieb Run, gibt ihn nichts von selbst wieder frei. Der Treiber versucht es zwar (seine „Run-mode recovery“ lässt sich nicht abschalten), doch der Wächter sperrt den Freigabebefehl und hält die übrigen Motoren. Nach 30 ms meldet der Treiber einen Fehler. Neu freigeben lässt sich der Arm erst, wenn er unten ist.
- Einen Sollwert hinter seinen Grenzen (Vertragsgrenze plus 3°) lehnt der Treiber ab und meldet einen Fehler.
- Vor jeder Freigabe liest der Wächter die Winkel aller Motoren. Steht ein Gelenk hinter der Grenze des Treibers oder zählt ein Motor eine ganze Umdrehung daneben, bleibt alles aus.
- Waren die Motoren seit der letzten Freigabe ohne Strom, muss der Arm bei der Freigabe frei und ruhig hängen: J2 und J4 höchstens 15° neben null (`hang_tol_deg`). Ohne Strom vergisst J2, in welcher Motorumdrehung es steht, und nur hängend lässt sich das prüfen. Liegt der Arm auf, etwa auf dem Tisch: herunternehmen, hängen lassen, den Motorstrom aus- und wieder einschalten, dann freigeben. Hatten die Motoren durchgehend Strom, darf der Arm bei der Freigabe auch aufliegen oder vom Wächter gehalten werden.
- Den Arm erreicht nur, wer auf demselben Rechner läuft. Hört ein Programm des Arms auf das Heimnetz, gibt der Wächter nicht frei, denn dann könnte es auch ein anderer Rechner. Regeln für die übrigen Programme des Roboters: [`docs/netzwerk.md`](../docs/netzwerk.md).
- Lehnt `arm/freigeben` ab, steht in `message`, woran es liegt und was zu tun ist. Das Roboter-Repo zeigt diesen Text der Person.
- Vor jeder Freigabe schreibt der Wächter jedem Motor seine Momentgrenze (`limit_torque` aus `motoren.yaml`) und liest sie zurück. Erst wenn alle sechs sie bestätigt haben, aktiviert er die Hardware; sonst bleibt alles aus. Ohne Strom vergisst ein Motor die Grenze, deshalb bei jeder Freigabe.
- Eine Geschwindigkeitsgrenze kennt der Motor in der Betriebsart des Treibers nicht. Die Geschwindigkeit begrenzen Bahnplanung und Treiber.
- Ab jeder Freigabe gibt der Wächter alle Sollwerte ohne Moment weiter, bis der Bahnregler läuft. Nach einem Fehler behält der Treiber nämlich seinen alten Sollwinkel; so bleibt der Arm im Zustand „Freigegeben“ hängen. Der Bahnregler hält beim Einschalten die gemessene Stellung, nie den letzten Sollwert.
- **`joint_states` sagt, was die Motoren messen, oder es schweigt (02.01.2027).** Solange die Hardware aktiv ist, meldet der Treiber. Sonst taugt er dafür nicht: Vor der ersten Freigabe kennt er keine Zahl, und nach dem Abschalten wiederholte er die gehobene Stellung, obwohl der Arm schon hing. Dann meldet der Wächter, zehnmal in der Sekunde, mit `arm_waechter` in `frame_id` und mit der Zeit der Messung: auch wenn der Arm aus ist, wenn jemand ihn von Hand bewegt und wenn der Treiber abgestürzt ist. Beim Wechsel fehlte in der Simulation höchstens 0,2 s lang etwas.
- Der Wächter schweigt, solange ein Motor nicht antwortet, und nach einem Stromausfall, bis der Arm frei und still hängt: Vorher kann J2 um 72° falsch zählen. Warum er schweigt, steht in `ohne_stellung`. Antworten die Motoren mitten im Betrieb nicht mehr, wiederholte der Treiber noch bis zu 5 s lang die letzte Stellung. Nach 0,5 s schaltet der Wächter deshalb dessen Melder aus, und dann schweigt `joint_states`. Kommen die Motoren vorher wieder, meldet erst der Wächter und gleich danach wieder der Treiber.
- Die Startdatei lädt den `joint_state_broadcaster` nur (`--inactive`), der Wächter schaltet ihn ein und aus. Läuft er nach `arm/freigeben` nicht, bleibt die Hardware aus.
- Nach einem abgelehnten Sollwert hinter der Grenze lässt sich die Hardware erst nach einem Neustart der Steuerung wieder freigeben; der Treiber behält den Sollwert. `arm/freigeben` meldet dann einen Fehlschlag, der Arm hält solange.
- Lesewerkzeug und Treiber laufen nie zugleich.

## Aktionen und Schnittstellen

| Schnittstelle | Art | Inhalt |
| --- | --- | --- |
| `joint_states` | Thema | Gelenkwinkel: vom Treiber, solange die Hardware aktiv ist, sonst vom Wächter, oder vom Lesewerkzeug |
| `arm_controller/joint_trajectory` | Thema | Bahn für alle sechs Gelenke |
| `arm_controller/follow_joint_trajectory` | Aktion | Bahn mit Rückmeldung, für die Bahnplanung |
| `move_action` | Aktion | MoveIt: planen, auf Wunsch gleich fahren |
| `execute_trajectory` | Aktion | MoveIt: genau eine vorher geprüfte Bahn fahren |
| `arm/freigeben` | Dienst `std_srvs/SetBool` | Schaltet zuerst den Bahnregler ab, falls er noch läuft. **true**, nur durch eine Person: noch davor nachsehen, ob der Arm aus dem Heimnetz erreichbar ist, danach Winkel lesen und prüfen, Momentgrenzen und Überwachung schreiben und bestätigen lassen, dann Hardware aktivieren, nur so kommen Freigabebefehle an die Motoren, zuletzt die Gelenkwinkel melden lassen. Hält der Wächter den Arm gerade, bleibt er dabei oben. **false**, darf auch ein Programm rufen: einen gehobenen Arm langsam absenken, dann Motoren aus. Antwortet erst danach, nach gewöhnlich 10 s, höchstens 40 s. Liegt der Arm vorher irgendwo auf, meldet er einen Fehlschlag, und die Motoren bremsen weiter: So fällt der Arm nicht, wenn der Roboter wegfährt. Geht auch ohne Treiber und `controller_manager` |
| `arm/waechter` | Thema `std_msgs/String`, JSON | Wächter: zustand (unklar, aus, frei, geregelt, pause, haelt, senkt), grund (Text für die Person), ursache (dasselbe für Programme: person, akku, hitze, strom, fehler; null: keine. Nach dem Absenken bleibt sie stehen, bis eine Person neu freigibt), ohne_kraft (Gelenke, deren Motor nicht hält, nur solange der Wächter selbst hält oder absenkt), stumm (Gelenke, deren Motor nicht antwortet, auch im geregelten Betrieb), zu_warm (Gelenk: °C ab 75), akku (gut, niedrig, leer, unbekannt; null: nicht gemessen oder am Netzteil), akku_text (dazu ein Satz für die Person, sonst null), spannung_v (an den Motoren, sonst null), ohne_stellung (warum `joint_states` gerade schweigt, sonst null), liegt_auf (beim Absenken auf einer Unterlage zur Ruhe gekommen), aufgehalten (so viele Befehle des Treibers hätten einem haltenden Motor die Kraft genommen), fenster_offen, durchgelassen, gesperrt, letzte_sperre_motor, ohne_moment_bis_regler (seit der Freigabe, bis der Bahnregler läuft), ohne_moment (so viele Sollwerte gingen ohne Moment weiter), momentgrenzen (bei der letzten Freigabe bestätigt, Nm am Motor), alter_ms (größtes Alter eines Rahmens bei Ankunft, letzte 1 bis 2 s) |
| `arm/spannung` | Thema `std_msgs/Float32` | Spannung an den Motoren in V, der mittlere Wert der letzten 10 s, etwa einmal in der Sekunde. Antwortet kein Motor, kommt nichts. Nicht geeicht: einmal mit dem Multimeter vergleichen |
| `arm/griff` | Thema `std_msgs/String`, JSON | Wie der letzte Griff ausging, mit einem Satz für die Person, zum Beispiel „zu schwer“: [`griff.md`](griff.md) |
| `controller_manager/set_hardware_component_state` | Dienst | Aktivieren hierüber scheitert am Wächter. Deaktivieren schaltet nur den Treiber ab, den Arm hält dann der Wächter. Zum Abschalten `arm/freigeben` benutzen. |
| `controller_manager/switch_controller` | Dienst | Bahnregler ein- und ausschalten |
| `arm_can/treiber` | Thema | CAN-Nachrichten vom Treiber zum Wächter |
| `to_can_bus`, `from_can_bus` | Thema | CAN-Nachrichten vom Wächter zum Bus oder zur Attrappe, und zurück zum Treiber; der Wächter liest nur während einer Freigabe mit und solange er selbst hält oder absenkt. Auf `to_can_bus` schreibt im Betrieb nur der Wächter, auf `from_can_bus` nur, was am Bus hängt, und der Wächter seine Antwort auf die Frage nach der Überwachung. Sieht `usb_bruecke` noch ein anderes Programm schreiben, geht nichts mehr zu den Motoren |
| `arm/usb_bruecke` | Thema `std_msgs/String`, JSON | Nur mit dem RobStride-USB-Board: verbunden, nur_lesen, einwand (warum gerade nichts zu den Motoren geht), gesendet, empfangen, verworfen, ersetzt (wartende Sollwerte durch neuere), ohne_antwort, gebremst (Sollwerte, die nach einer Lücke zu weit weg waren), antwort_ms (Senden bis Antwort, letzte Sekunde), alter_ms (größtes Alter eines Rahmens an der Brücke, letzte 0,5 s) |

Regel für die Bahnplanung: Eine Bahn wird erst geplant, dann geprüft und dann genau so gefahren. Ein Plan ist keine Freigabe.

## Greifer

Der Greifer hat einen eigenen Servo (DYNAMIXEL XL330-M077-T) am TTL-Bus und einen eigenen Knoten `greifer`. Die Spindel Tr8x2 hemmt selbst: Ohne Moment hält der Greifer, was er hat, auch bei Stromausfall (bestätigt vom Besitzer am 25.12.2026). Gerechnet gilt das ab einem Reibwert von 0,09, die Auslegung nimmt 0,10 bis 0,15 an. Sehr glattes Fett, etwa mit PTFE, kann darunter liegen und gehört nicht auf die Spindel.

Treiber, Griffprüfung und Kraftschätzung kommen aus `homemy_gripper` (Entscheidung des Besitzers vom 20.12.2026, übernommen aus dem HomeMy-Repo, siehe `src/homemy_gripper/HERKUNFT.md`). Dessen Vertrag im HomeMy-Repo, `contracts/hardware/gripper-force-feedback.md`, gilt mit Entscheidungslogik, Kraftmodell und den Inbetriebnahmestufen G0 bis G5. Hier stehen Zustände und ROS-Schnittstellen.

| Zustand | Servo | Woran zu erkennen | Der Greifer |
| --- | --- | --- | --- |
| Aus oder nicht erreichbar | ohne Strom, oder das USB-Kabel ist ab | `verbunden` false | hält, was er hat |
| Nicht freigegeben | Moment aus | `greifer/status`: `freigegeben` false | hält, was er hat |
| Freigegeben, ohne Referenz | Moment an, Stromgrenze im Servo | `freigegeben` true, `referenziert` false | steht, fährt nur zur Referenz |
| Bereit | Moment an | `freigegeben` und `referenziert` true, `zustand` idle oder empty | fährt und greift auf Auftrag |
| Hält | Moment an, Haltestrom | `gegriffen` und `haelt` true, `zustand` grasped | hält mit der Kraft des Griffs |
| Verloren | Moment an | `verloren` true, `haelt` false, `zustand` lost | hat beim Halten weiter geschlossen |
| Fehler | Moment aus oder an | `fehler` nicht leer, `zustand` error | steht und hält |

| Von | Nach | Auslöser |
| --- | --- | --- |
| Nicht freigegeben | Freigegeben | eine anwesende Person ruft `greifer/freigeben` mit true |
| Freigegeben | Bereit | eine anwesende Person startet `greifer/referenzfahrt` |
| Bereit, Hält | Nicht freigegeben | `greifer/freigeben` mit false |
| jeder | Nicht erreichbar | USB-Kabel, Adapter oder die 5 V des Servos fallen aus |
| Nicht erreichbar | der Zustand davor | höchstens 5 s weg und der Servo hatte die ganze Zeit Strom: Es geht von selbst weiter |
| Nicht erreichbar | Nicht freigegeben | länger als 5 s weg. Eine anwesende Person gibt neu frei, die Referenz gilt noch |
| Nicht erreichbar | Nicht freigegeben | der Servo war ohne Strom und steht noch, wo er stand. Eine anwesende Person gibt neu frei, die Referenz gilt weiter |
| Nicht erreichbar | Nicht freigegeben, ohne Referenz | der Servo war ohne Strom und steht anders als gemerkt, oder der Strom fiel mitten in einer Fahrt aus: Freigabe und Referenzfahrt durch eine Person |
| jeder | Fehler | Hardwarefehler, Überhitzung, es klemmt |
| Fehler | Nicht freigegeben | eine anwesende Person gibt neu frei |
| Hält | Verloren | der Greifer schließt beim Halten um mehr als 3 mm weiter |

Regeln:

- Der Start schaltet das Moment ab. Kein Programm gibt den Greifer von selbst frei.
- **Nach einem Stromausfall oder Neustart weiß der Greifer noch, wo er steht (25.12.2026).** Der Servo vergisst dabei die Zahl seiner Umdrehungen, aber die Spindel bewegt sich ohne Strom nicht. Der Knoten merkt sich die Stellung in jeder Ruhelage, im Speicher und in einer Datei. Passt der Winkel innerhalb einer Umdrehung auf 40 Pulse, gilt die Referenz weiter, und ein gehaltener Gegenstand lässt sich absetzen, ohne dass der Greifer vorher ganz öffnet. Freigeben muss ihn in jedem Fall eine Person.
- Die Referenzfahrt kommt beim ersten Mal, wenn die Stellung nicht mehr passt, wenn der Strom mitten in einer Fahrt ausfiel und nach einem Fehler. Ob der Servo neu gestartet hat, erkennt der Knoten am Bus-Watchdog in dessen RAM, der dann wieder 0 ist.
- Wer die Spindel im stromlosen Zustand von Hand dreht, macht danach die Referenzfahrt. Bleibt sie zufällig im selben Winkel stehen (2 von 100 Stellungen), merkt es der Knoten nicht.
- Nach der Referenzfahrt prüft eine Person, dass der Greifer weit offen steht. Eine falsche Richtung kann die Software nicht erkennen.
- Die Schließrichtung (`servo.richtung`) bestimmt eine Person in G2.
- Die Stromgrenze steht im Servo selbst, Vorgabe 1,0 A. Der Knoten gibt höchstens 28 N je Finger weiter. Nach dem Modell von `homemy_gripper` gehören dazu 836 mA; die Kraft gilt erst nach der Eichung in G4 als gemessen.
- Greifen heißt: schließen, bis der Gegenstand die Finger stoppt. Stehen die Pads bei 1,5 mm oder enger, war nichts da (`empty`). Bleiben sie vorher stehen und liegt der Strom bei mindestens 60 % des Sollstroms, ist gegriffen. Bleiben sie ohne Last stehen, klemmt etwas (`error`).
- Nach dem Griff sinkt der Strom auf 0,15 A, die Spindel hält die Kraft.
- Schweigt der Rechner länger als 0,5 s, hält der Bus-Watchdog den Servo an. Der Knoten liest mit 5 Hz und hält ihn so wach.
- **Ein Aussetzer der Verbindung lässt nichts fallen (25.12.2026).** Die Spindel hält, und der Knoten sucht den Servo jede halbe Sekunde neu. War er höchstens 5 s weg (`servo.weiter_s`), macht er dort weiter, wo er war. Kein Programm schaltet dafür ein Moment ein, es war nie aus. Dasselbe gilt, wenn der Rechner so lange hing.
- Reißt die Verbindung mitten in einer Fahrt ab, endet die Aktion abgebrochen, und der Greifer bleibt stehen. Ob er etwas hält, ist dann offen (`haelt` null). Der nächste Befehl gilt wieder, ohne neue Freigabe. Ob es derselbe sein darf, sagt `wiederholen` in `greifer/status`: Dann fiel er nur wegen des Aussetzers aus, auch wenn er den Servo gar nicht erreichte. Das Programm für die Aufträge öffnet in dem Fall noch einmal und greift neu, höchstens dreimal. Vorher rief es eine Person (31.12.2026).
- Ist `verbunden` false, sind `freigegeben` und `haelt` null. Ohne Freigabe ist `haelt` ebenfalls null: Nur mit Moment drückt er zu und merkt, wenn nichts mehr dazwischen ist. Alles andere ist der letzte bekannte Stand. Ein Programm wartet dann mit dem Absetzen, bis `verbunden` wieder true ist.
- Ein „Aus“ während des Aussetzers gilt, sobald der Servo wieder da ist.
- Mit zwei Armen gehört in `greifer.yaml` der feste Name des Adapters unter `/dev/serial/by-id`. Mit einem Namen wie `/dev/ttyACM0` könnte nach dem Stecken der Greifer des anderen Arms antworten. Der Knoten macht dann nie von selbst weiter und verlangt Freigabe und Referenzfahrt.
- Ab 65 °C oder bei einem Hardwarefehler schaltet der Treiber das Moment ab.
- Schließt der Greifer beim Halten um mehr als 3 mm weiter, meldet er `verloren`. Ein Halt des Arms folgt aus dem Ablauf, nicht aus dem Greifer.

| Schnittstelle | Art | Inhalt |
| --- | --- | --- |
| `greifer/freigeben` | Dienst `std_srvs/SetBool` | Moment ein oder aus. Nur durch eine Person. |
| `greifer/referenzfahrt` | Dienst `std_srvs/Trigger` | gegen den Anschlag AUF fahren |
| `greifer/greifen` | Aktion `control_msgs/GripperCommand` | enger als jetzt mit `max_effort` > 0: greifen mit `max_effort` N je Finger, `position` ist die erwartete Breite. Sonst: auf `position` öffnen. Ergebnis: Öffnung, geschätzte Kraft je Finger, `stalled` = gegriffen, `reached_goal` = Ziel erreicht oder leer geschlossen. Ohne Griff endet sie abgebrochen. |
| `greifer/zustand` | Thema `sensor_msgs/JointState` | `greifer_oeffnung` in m, Kraft je Finger in N |
| `greifer/status` | Thema `std_msgs/String`, JSON | verbunden, freigegeben, referenziert, zustand (unreferenced, idle, empty, grasped, lost, error), gegriffen, haelt, verloren, fehler, wiederholen (der letzte Befehl fiel nur wegen eines Aussetzers aus und gilt noch einmal), kraft_n, kraft_geeicht, strom_ma, temperatur_c, aussetzer (wie oft die Verbindung seit dem Start abriss; steigt die Zahl, ist ein Kabel oder Stecker locker) |

Noch nicht festgelegt ist der Not-Halt, der den Motorstrom trennt. Er gehört zur Stromversorgung des Roboters. Für den Arm wirkt er wie ein Stromausfall: Die Motoren gehen aus, der Arm fällt in die Hängestellung, und erst eine Person gibt neu frei. Das ist in der Simulation geprüft. Alles andere als ein Notfall trennt den Strom nicht sofort, sondern erst nach dem Absenken; die Forderungen dazu stehen in [`docs/fallsicherheit.md`](../docs/fallsicherheit.md).
