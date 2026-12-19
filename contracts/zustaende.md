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
| Bereit zum Freigeben | Freigegeben | eine anwesende Person aktiviert die Hardware |
| Freigegeben | Geregelt | eine anwesende Person schaltet den Bahnregler ein |
| Geregelt, Freigegeben | Fehler | Busausfall, Stromausfall, Motorfehler, Sollwert außerhalb der Grenzen |
| Geregelt, Freigegeben | Bereit zum Freigeben | Hardware deaktivieren |
| Fehler | Bereit zum Freigeben | eine anwesende Person richtet die Hardware neu ein |

Regeln dazu:

- Start, Neustart und Fehlerbehebung führen höchstens bis „Bereit zum Freigeben“.
- Kein Programm aktiviert die Hardware oder den Bahnregler von selbst.
- Ohne Sollwerte gehen die Motoren nach 0,2 s von selbst in Reset.
- Lesewerkzeug und Treiber laufen nie zugleich.

## Aktionen und Schnittstellen

| Schnittstelle | Art | Inhalt |
| --- | --- | --- |
| `joint_states` | Thema | Gelenkwinkel, vom Treiber oder vom Lesewerkzeug |
| `arm_controller/joint_trajectory` | Thema | Bahn für alle sechs Gelenke |
| `arm_controller/follow_joint_trajectory` | Aktion | Bahn mit Rückmeldung, für die Bahnplanung |
| `move_action` | Aktion | MoveIt: planen, auf Wunsch gleich fahren |
| `execute_trajectory` | Aktion | MoveIt: genau eine vorher geprüfte Bahn fahren |
| `controller_manager/set_hardware_component_state` | Dienst | Hardware aktivieren und deaktivieren |
| `controller_manager/switch_controller` | Dienst | Bahnregler ein- und ausschalten |
| `to_can_bus`, `from_can_bus` | Thema | CAN-Nachrichten zwischen Treiber und Bus oder Attrappe |

Regel für die Bahnplanung: Eine Bahn wird erst geplant, dann geprüft und dann genau so gefahren. Ein Plan ist keine Freigabe.

## Greifer

Der Greifer hat einen eigenen Servo (DYNAMIXEL XL330-M077-T) am TTL-Bus und einen eigenen Knoten `greifer`. Die Spindel Tr8x2 hemmt selbst: Ohne Moment hält der Greifer, was er hat.

| Zustand | Servo | Woran zu erkennen | Der Greifer |
| --- | --- | --- | --- |
| Aus | ohne Strom | keine Antwort am Bus | hält, was er hat |
| Nicht freigegeben | Moment aus | `greifer/status`: `freigegeben` false | hält, was er hat |
| Freigegeben, ohne Referenz | Moment an, Stromgrenze im Servo | `freigegeben` true, `referenziert` false | steht, fährt nur zur Referenz |
| Bereit | Moment an | `freigegeben` und `referenziert` true | fährt und greift auf Auftrag |
| Hält | Moment an, Haltestrom | `gegriffen` und `haelt` true | hält mit der Kraft des Griffs |
| Fehler | Moment aus oder Watchdog ausgelöst | `fehler` nicht leer, `freigegeben` false | steht und hält |

| Von | Nach | Auslöser |
| --- | --- | --- |
| Nicht freigegeben | Freigegeben | eine anwesende Person ruft `greifer/freigeben` mit true |
| Freigegeben | Bereit | eine anwesende Person startet `greifer/referenzfahrt` |
| Bereit, Hält | Nicht freigegeben | `greifer/freigeben` mit false |
| jeder | Fehler | Busausfall, Watchdog des Servos, Hardwarefehler |
| Fehler | Nicht freigegeben | eine anwesende Person gibt neu frei |

Regeln:

- Der Start schaltet das Moment ab. Kein Programm gibt den Greifer von selbst frei.
- Nach jedem Einschalten des Servos kommt die Referenzfahrt. Der Servo vergisst beim Abschalten seine Umdrehungen.
- Die Stromgrenze steht im Servo selbst, Vorgabe 1,0 A, also 27 bis 30 N je Finger. Mehr gibt der Treiber nicht frei.
- Schweigt der Treiber länger als 0,5 s, hält der Bus-Watchdog den Servo an.
- Schließt der Greifer beim Halten um mehr als 3 mm weiter, meldet er `verloren`. Ein Halt des Arms folgt aus dem Ablauf, nicht aus dem Greifer.

| Schnittstelle | Art | Inhalt |
| --- | --- | --- |
| `greifer/freigeben` | Dienst `std_srvs/SetBool` | Moment ein oder aus. Nur durch eine Person. |
| `greifer/referenzfahrt` | Dienst `std_srvs/Trigger` | gegen den Anschlag AUF fahren |
| `greifer/greifen` | Aktion `control_msgs/GripperCommand` | weiter als jetzt: dorthin fahren. Enger mit `max_effort` > 0: greifen, `position` ist die erwartete Breite. Ergebnis: Öffnung, Kraft je Finger, `stalled` = gegriffen. Ohne Griff endet sie abgebrochen. |
| `greifer/zustand` | Thema `sensor_msgs/JointState` | `greifer_oeffnung` in m, Kraft je Finger in N |
| `greifer/status` | Thema `std_msgs/String`, JSON | freigegeben, referenziert, gegriffen, haelt, verloren, fehler |

Noch nicht festgelegt ist der Not-Halt. Er folgt mit A4.
