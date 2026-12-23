# Zustände und Aktionen des Arms

Dieser Vertrag gilt für Treiber, Startdateien, Bahnplanung und die Roboter-Repos. Grundlage ist `ros2_control` mit dem Treiber `robstride_ros2`.

## Zustände

| Zustand | Motoren | Woran zu erkennen | Der Arm |
| --- | --- | --- | --- |
| Aus | ohne Strom | keine Antwort am Bus | hängt |
| Lesen | in Reset | Lesewerkzeug läuft, `joint_states` kommt von ihm | hängt, lässt sich von Hand bewegen |
| Bereit zum Freigeben | in Reset | Hardware `inactive`, Bahnregler `inactive` | hängt |
| Freigegeben | in Run, ohne Moment | Hardware `active`, Bahnregler `inactive` | hängt weiter, die Motoren halten noch nicht |
| Geregelt | in Run | Hardware `active`, Bahnregler `active` | hält und fährt |
| Fehler | in Reset | Hardware `unconfigured` nach einem Fehler | sackt in die Hängestellung |

## Übergänge

| Von | Nach | Auslöser |
| --- | --- | --- |
| Bereit zum Freigeben, Fehler | Freigegeben | eine anwesende Person ruft `arm/freigeben` mit true. Waren die Motoren ohne Strom, geht das nur am frei hängenden Arm |
| Freigegeben | Geregelt | eine anwesende Person schaltet den Bahnregler ein |
| Geregelt, Freigegeben | Fehler | Busausfall, Stromausfall, Motorfehler, ein Motor verlässt Run, Sollwert außerhalb der Grenzen |
| Geregelt, Freigegeben | Bereit zum Freigeben | `arm/freigeben` mit false: erst der Bahnregler, dann die Hardware |

Regeln dazu:

- Start, Neustart und Fehlerbehebung führen höchstens bis „Bereit zum Freigeben“.
- Kein Programm aktiviert die Hardware oder den Bahnregler von selbst.
- Ohne Sollwerte gehen die Motoren nach 0,2 s von selbst in Reset.
- Ohne Moment fällt der Arm in seine neutrale Lage, die Hängestellung: bei Strom- oder Busausfall, bei jedem Halt und beim Not-Halt. Das ist gewollt; der Arm hat keine Bremse und keine Dämpfung.
- Freigabebefehle an die Motoren lässt nur der Wächter `arm_waechter` durch, und nur während `arm/freigeben`. Er steht zwischen Treiber und Bus; ohne ihn erreicht kein Rahmen des Treibers den Bus. Eine Aktivierung am Wächter vorbei scheitert.
- Verlässt ein Motor im Betrieb Run, gibt ihn nichts von selbst wieder frei. Der Treiber versucht es zwar (seine „Run-mode recovery“ lässt sich nicht abschalten), doch der Wächter sperrt den Freigabebefehl und hält alle Motoren an. Nach 30 ms meldet der Treiber einen Fehler. Erst eine Person gibt neu frei.
- Einen Sollwert hinter seinen Grenzen (Vertragsgrenze plus 3°) lehnt der Treiber ab und meldet einen Fehler.
- Vor jeder Freigabe liest der Wächter die Winkel aller Motoren. Steht ein Gelenk hinter der Grenze des Treibers oder zählt ein Motor eine ganze Umdrehung daneben, bleibt alles aus.
- Waren die Motoren seit der letzten Freigabe ohne Strom, muss der Arm bei der Freigabe frei und ruhig hängen: J2 und J4 höchstens 15° neben null (`hang_tol_deg`). Ohne Strom vergisst J2, in welcher Motorumdrehung es steht, und nur hängend lässt sich das prüfen. Liegt der Arm auf, etwa auf dem Tisch: herunternehmen, hängen lassen, den Motorstrom aus- und wieder einschalten, dann freigeben. Hatten die Motoren durchgehend Strom, darf der Arm bei der Freigabe auch aufliegen.
- Den Arm erreicht nur, wer auf demselben Rechner läuft. Hört ein Programm des Arms auf das Heimnetz, gibt der Wächter nicht frei, denn dann könnte es auch ein anderer Rechner. Regeln für die übrigen Programme des Roboters: [`docs/netzwerk.md`](../docs/netzwerk.md).
- Lehnt `arm/freigeben` ab, steht in `message`, woran es liegt und was zu tun ist. Das Roboter-Repo zeigt diesen Text der Person.
- Vor jeder Freigabe schreibt der Wächter jedem Motor seine Momentgrenze (`limit_torque` aus `motoren.yaml`) und liest sie zurück. Erst wenn alle sechs sie bestätigt haben, aktiviert er die Hardware; sonst bleibt alles aus. Ohne Strom vergisst ein Motor die Grenze, deshalb bei jeder Freigabe.
- Eine Geschwindigkeitsgrenze kennt der Motor in der Betriebsart des Treibers nicht. Die Geschwindigkeit begrenzen Bahnplanung und Treiber.
- Ab jeder Freigabe gibt der Wächter alle Sollwerte ohne Moment weiter, bis der Bahnregler läuft. Nach einem Fehler behält der Treiber nämlich seinen alten Sollwinkel; so bleibt der Arm im Zustand „Freigegeben“ hängen. Der Bahnregler hält beim Einschalten die gemessene Stellung, nie den letzten Sollwert.
- Im Zustand „Fehler“ schweigt `joint_states`: Der `controller_manager` schaltet mit dem Bahnregler auch den `joint_state_broadcaster` ab. `arm/freigeben` schaltet ihn wieder ein. Gelingt das nicht, bleibt der Arm aus, denn TF und Bahnplanung sähen sonst die Stellung von vor dem Fehler.
- Nach einem abgelehnten Sollwert hinter der Grenze lässt sich die Hardware erst nach einem Neustart der Steuerung wieder freigeben; der Treiber behält den Sollwert. `arm/freigeben` meldet dann einen Fehlschlag.
- Lesewerkzeug und Treiber laufen nie zugleich.

## Aktionen und Schnittstellen

| Schnittstelle | Art | Inhalt |
| --- | --- | --- |
| `joint_states` | Thema | Gelenkwinkel, vom Treiber oder vom Lesewerkzeug |
| `arm_controller/joint_trajectory` | Thema | Bahn für alle sechs Gelenke |
| `arm_controller/follow_joint_trajectory` | Aktion | Bahn mit Rückmeldung, für die Bahnplanung |
| `move_action` | Aktion | MoveIt: planen, auf Wunsch gleich fahren |
| `execute_trajectory` | Aktion | MoveIt: genau eine vorher geprüfte Bahn fahren |
| `arm/freigeben` | Dienst `std_srvs/SetBool` | Schaltet zuerst den Bahnregler ab, falls er noch läuft. true: noch davor nachsehen, ob der Arm aus dem Heimnetz erreichbar ist, danach Winkel lesen und prüfen, Momentgrenzen schreiben und bestätigen lassen, dann Hardware aktivieren, nur so kommen Freigabebefehle an die Motoren, zuletzt die Gelenkwinkel melden lassen. false: Hardware deaktivieren. Nur durch eine Person. |
| `arm/waechter` | Thema `std_msgs/String`, JSON | Wächter: fenster_offen, durchgelassen, gesperrt, letzte_sperre_motor, ohne_moment_bis_regler (seit der Freigabe, bis der Bahnregler läuft), ohne_moment (so viele Sollwerte gingen ohne Moment weiter), momentgrenzen (bei der letzten Freigabe bestätigt, Nm am Motor), alter_ms (größtes Alter eines Rahmens bei Ankunft, letzte 1 bis 2 s) |
| `controller_manager/set_hardware_component_state` | Dienst | Hardware deaktivieren. Aktivieren hierüber scheitert am Wächter. |
| `controller_manager/switch_controller` | Dienst | Bahnregler ein- und ausschalten |
| `arm_can/treiber` | Thema | CAN-Nachrichten vom Treiber zum Wächter |
| `to_can_bus`, `from_can_bus` | Thema | CAN-Nachrichten vom Wächter zum Bus oder zur Attrappe, und zurück zum Treiber; der Wächter liest nur während einer Freigabe mit. Auf `to_can_bus` schreibt im Betrieb nur der Wächter, auf `from_can_bus` nur, was am Bus hängt. Sieht `usb_bruecke` noch ein anderes Programm schreiben, geht nichts mehr zu den Motoren |
| `arm/usb_bruecke` | Thema `std_msgs/String`, JSON | Nur mit dem RobStride-USB-Board: verbunden, nur_lesen, einwand (warum gerade nichts zu den Motoren geht), gesendet, empfangen, verworfen, unbeantwortet (Sollwerte ohne Rückmeldung bis zum nächsten), antwort_ms (Sollwert bis Rückmeldung, letzte Sekunde), alter_ms (größtes Alter eines Rahmens am Board, letzte 0,5 s) |

Regel für die Bahnplanung: Eine Bahn wird erst geplant, dann geprüft und dann genau so gefahren. Ein Plan ist keine Freigabe.

## Greifer

Der Greifer hat einen eigenen Servo (DYNAMIXEL XL330-M077-T) am TTL-Bus und einen eigenen Knoten `greifer`. Die Spindel Tr8x2 hemmt selbst: Ohne Moment hält der Greifer, was er hat.

Treiber, Griffprüfung und Kraftschätzung kommen aus `homemy_gripper` (Entscheidung des Besitzers vom 20.12.2026, übernommen aus dem HomeMy-Repo, siehe `src/homemy_gripper/HERKUNFT.md`). Dessen Vertrag im HomeMy-Repo, `contracts/hardware/gripper-force-feedback.md`, gilt mit Entscheidungslogik, Kraftmodell und den Inbetriebnahmestufen G0 bis G5. Hier stehen Zustände und ROS-Schnittstellen.

| Zustand | Servo | Woran zu erkennen | Der Greifer |
| --- | --- | --- | --- |
| Aus | ohne Strom | keine Antwort am Bus | hält, was er hat |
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
| jeder | Fehler | Busausfall, Watchdog des Servos, Hardwarefehler |
| Fehler | Nicht freigegeben | eine anwesende Person gibt neu frei |
| Hält | Verloren | der Greifer schließt beim Halten um mehr als 3 mm weiter |

Regeln:

- Der Start schaltet das Moment ab. Kein Programm gibt den Greifer von selbst frei.
- Nach jedem Einschalten des Servos kommt die Referenzfahrt. Der Servo vergisst beim Abschalten seine Umdrehungen. Der Knoten erkennt das am Bus-Watchdog im RAM des Servos, der dann wieder 0 ist. Nur dann verlangt eine neue Freigabe eine neue Referenzfahrt; sonst gilt die alte, und ein gehaltener Gegenstand bleibt im Greifer.
- Nach der Referenzfahrt prüft eine Person, dass der Greifer weit offen steht. Eine falsche Richtung kann die Software nicht erkennen.
- Die Schließrichtung (`servo.richtung`) bestimmt eine Person in G2.
- Die Stromgrenze steht im Servo selbst, Vorgabe 1,0 A. Der Knoten gibt höchstens 28 N je Finger weiter. Nach dem Modell von `homemy_gripper` gehören dazu 836 mA; die Kraft gilt erst nach der Eichung in G4 als gemessen.
- Greifen heißt: schließen, bis der Gegenstand die Finger stoppt. Stehen die Pads bei 1,5 mm oder enger, war nichts da (`empty`). Bleiben sie vorher stehen und liegt der Strom bei mindestens 60 % des Sollstroms, ist gegriffen. Bleiben sie ohne Last stehen, klemmt etwas (`error`).
- Nach dem Griff sinkt der Strom auf 0,15 A, die Spindel hält die Kraft.
- Schweigt der Rechner länger als 0,5 s, hält der Bus-Watchdog den Servo an. Der Knoten liest mit 5 Hz und hält ihn so wach.
- Ab 65 °C oder bei einem Hardwarefehler schaltet der Treiber das Moment ab.
- Schließt der Greifer beim Halten um mehr als 3 mm weiter, meldet er `verloren`. Ein Halt des Arms folgt aus dem Ablauf, nicht aus dem Greifer.

| Schnittstelle | Art | Inhalt |
| --- | --- | --- |
| `greifer/freigeben` | Dienst `std_srvs/SetBool` | Moment ein oder aus. Nur durch eine Person. |
| `greifer/referenzfahrt` | Dienst `std_srvs/Trigger` | gegen den Anschlag AUF fahren |
| `greifer/greifen` | Aktion `control_msgs/GripperCommand` | enger als jetzt mit `max_effort` > 0: greifen mit `max_effort` N je Finger, `position` ist die erwartete Breite. Sonst: auf `position` öffnen. Ergebnis: Öffnung, geschätzte Kraft je Finger, `stalled` = gegriffen, `reached_goal` = Ziel erreicht oder leer geschlossen. Ohne Griff endet sie abgebrochen. |
| `greifer/zustand` | Thema `sensor_msgs/JointState` | `greifer_oeffnung` in m, Kraft je Finger in N |
| `greifer/status` | Thema `std_msgs/String`, JSON | verbunden, freigegeben, referenziert, zustand (unreferenced, idle, empty, grasped, lost, error), gegriffen, haelt, verloren, fehler, kraft_n, kraft_geeicht, strom_ma, temperatur_c |

Noch nicht festgelegt ist der Not-Halt, der den Motorstrom trennt. Er gehört zur Stromversorgung des Roboters. Für den Arm wirkt er wie ein Stromausfall: Die Motoren gehen aus, der Arm sackt in die Hängestellung, und erst eine Person gibt neu frei. Das ist in der Simulation geprüft.
