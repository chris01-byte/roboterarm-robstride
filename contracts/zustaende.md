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
| `controller_manager/set_hardware_component_state` | Dienst | Hardware aktivieren und deaktivieren |
| `controller_manager/switch_controller` | Dienst | Bahnregler ein- und ausschalten |
| `to_can_bus`, `from_can_bus` | Thema | CAN-Nachrichten zwischen Treiber und Bus oder Attrappe |

Noch nicht festgelegt sind der Not-Halt, die Aktionen des Greifers und die Schnittstelle zur Bahnplanung. Sie folgen mit A4, A7 und A9.
