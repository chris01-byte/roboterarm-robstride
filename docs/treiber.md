# Treiber für die RobStride-Motoren

Stand: 24.12.2026

## Entscheidung

Der Arm nutzt den freien Treiber `robstride_ros2` und bekommt keinen eigenen. Selbst geschrieben sind nur die Attrappe, das Lesewerkzeug und die Einstellung für den Arm.

| | |
| --- | --- |
| Quelle | https://github.com/s2015-turtle/robstride_ros2 |
| Fassung | 0.3.0 vom 4.11.2026, Commit `037be9f` |
| Lizenz | MIT |
| Einbindung | als fertiges Paket `ros-<distro>-robstride-ros2-control`, kein Code davon liegt in diesem Repo |
| ROS 2 | laut Projekt Humble, Jazzy, Kilted, Lyrical und Rolling |

## Warum

- Er ist ein Baustein für `ros2_control`, das auch die Bahnplanung braucht.
- Er spricht nicht direkt mit dem Bus, sondern über die Themen `to_can_bus` und `from_can_bus`. Deshalb lässt sich an derselben Stelle die Attrappe oder der echte Bus anschließen.
- Er ist laut seiner Beschreibung und seinen eigenen Tests sorgfältig abgesichert: Er prüft Einstellungen beim Start nach, lehnt Sollwerte außerhalb der Grenzen ab statt sie zu kappen, stellt die Überwachung im Motor ein und sendet beim Abschalten mehrfach Halt. Die letzten beiden Dinge ließen einen gehobenen Arm fallen, deshalb fängt der Wächter sie ab (siehe unten).
- Er kennt eine Übersetzung je Gelenk. Das braucht J2 mit dem 5:1-Getriebe.

## Geprüft

In der Simulation unter ROS 2 Jazzy, mit der Attrappe aus `roboterarm_sim`:

- Der Treiber aktiviert alle sechs Motoren und fährt eine Bahn.
- Bei inaktiver Hardware sendet er nichts an die Motoren.
- Bei Busausfall meldet er nach 5 s einen Fehler und gibt danach nicht von selbst wieder frei. Der Arm hält solange und danach.
- Mit dem Wächter (A4, siehe unten) kommt nach einem kurzen Aussetzer kein Motor mehr von selbst in Run, und eine Aktivierung am Wächter vorbei scheitert.
- Einen Sollwert hinter seiner Grenze lehnt er ab und meldet einen Fehler.
- Vor jeder Freigabe bekommt jeder Motor seine Momentgrenze; nach einer Freigabe bleibt der Arm ohne Moment, bis der Bahnregler läuft (A4, siehe unten).

Der Treiber selbst ist am echten Motor noch nicht gelaufen. Was über die Motoren schon gemessen ist: [Messung](motormessung.md).

## Halten statt fallen (A4)

Seit dem 24.12.2026 gilt: Kein Aussetzer lässt den Arm fallen. Regel, alle Ursachen und was am echten Motor noch zu zeigen ist, stehen in [`fallsicherheit.md`](fallsicherheit.md). Hier steht, was dafür am Treiber zu umgehen war.

| Der Treiber | Der Wächter |
| --- | --- |
| verlangt eine Überwachung im Motor (`can_timeout_ticks` über null), schreibt sie beim Aktivieren und liest sie zurück | gibt das nicht weiter und antwortet dem Treiber selbst, was der hören will. Im Motor steht sie auf 0, das schreibt und prüft der Wächter vor jeder Freigabe |
| schickt bei jedem Fehler und beim Beenden dreimal einen Sollwert ohne Lageregelung und Halt an alle (`disable_all`) | lässt beides nicht durch, solange ein Motor hält, und hält selbst: 100-mal je Sekunde den letzten Sollwert jedes Motors |
| schickt ohne Bahnregler dauernd Sollwerte ohne Lageregelung | hält, bis der Bahnregler wieder läuft |
| gibt beim Aktivieren alle Motoren neu frei | lässt den Freigabebefehl nicht zu einem Motor, der schon hält; der verlöre kurz seinen Sollwert. Die Rückmeldung „in Betrieb“, auf die der Treiber wartet, kommt von den Sollwerten des Wächters |
| gibt nach 0,5 s ohne Rückmeldung auf | `feedback_timeout_ms` steht auf 5000, dann heilen kurze Aussetzer von selbst. Damit bis dahin kein Programm eine Fahrt für gelungen hält, bricht der Wächter alle Fahrten ab, sobald ein Motor 0,5 s lang nicht antwortet |

Meldet der Treiber dabei „Motor stop was not confirmed on CAN“, ist das richtig so: Der Wächter hat das Abschalten verhindert.

- **Der Bahnregler** bricht eine Bahn ab, wenn ein Gelenk ihr nicht auf 0,12 rad folgt (`controllers.yaml`), und hält die gemessene Stellung. Ohne das liefe er während eines Aussetzers weiter, und der Arm spränge danach hinterher.
- **Nach einem Neustart** liest der Wächter die Momentgrenzen. Steht in einem Motor noch seine, hatte der seit der letzten Freigabe Strom. Dann schreibt er sie noch einmal, denn nur auf einen Schreibbefehl antwortet ein Motor mit seiner Betriebsart. Hält einer, übernimmt der Wächter ihn dort, wo er steht; den Sollwert rechnet er aus Winkel und Moment zurück.
- **Absenken** (`absenken.py`): J2, J4 und J6 fahren gemeinsam in etwa 7 s nach null, die anderen halten. Danach bremsen alle nur noch, die Bremse wird schwächer, und erst wenn der Arm auch fast ohne sie ruht, gehen die Motoren aus. Folgt ein Gelenk 0,3 s lang nicht, liegt der Arm auf, und es geht gleich mit der Bremse weiter. Ruht er dann, ohne zu hängen (J2 und J4 mehr als `hang_tol_deg` neben null), bleiben die Motoren an und bremsen mit voller Kraft.
- **Rückfallweg:** der Commit davor, `80cf87f`. Dann gilt wieder: Ohne Sollwerte lassen die Motoren nach 0,2 s los.

Die Rechenlast im Betrieb bleibt gleich: Rückmeldungen liest der Wächter nur mit, solange er selbst hält oder absenkt. Die Temperatur bekommt er einmal je Sekunde vom Treiber über `/diagnostics`.

## Wächter gegen das selbstständige Wiederfreigeben (A4)

Verlässt ein Motor im Betrieb Run, gibt der Treiber ihn von selbst wieder frei. Das lässt sich nicht abschalten. Im Quelltext von 0.3.0 (`robstride_driver/include/robstride_driver/joint_data.hpp`, `RecoveryState::update`) schickt er den ersten Freigabebefehl sofort, noch bevor er die Zeitgrenze `run_mode_recovery_timeout_ms` prüft. Deren kleinster Wert ist 1 ms. Ist der Motor im nächsten Takt wieder in Run, gilt das als gelungen.

Deshalb steht der Wächter `arm_waechter` (`src/roboterarm_robstride`) zwischen Treiber und Bus:

| | |
| --- | --- |
| Weg der Rahmen | Treiber auf `arm_can/treiber` (sein `can_tx_topic`), Wächter auf `to_can_bus` |
| Wann ein Freigabebefehl durchgeht | nur während `arm/freigeben` mit true, den eine Person auslöst; höchstens 15 s |
| Sonst | gesperrt. Hält der Arm, hält er mit den übrigen Motoren weiter. Hängt er, bekommen alle sechs Motoren Halt |
| Treiber | `run_mode_recovery_timeout_ms` und `run_mode_recovery_retry_interval_ms` 30: nach 30 ms gibt er auf und meldet einen Fehler |
| Rechenzeit | Die Weiterleitung läuft in einem eigenen Thread mit Echtzeit-Vorrang 50 (SCHED_FIFO), wie `ros2_control_node`. Dafür braucht der Prozess das Recht dazu (CAP_SYS_NICE oder `rtprio` in `limits.conf`); ohne es läuft er weiter und warnt |
| Fällt der Wächter aus | erreicht kein Rahmen den Bus, die Motoren halten ihren letzten Sollwert. Der Treiber meldet nach 1 s einen Fehler (`transmit_failure_timeout_ms`). Der Wächter startet nach 1 s neu und hält weiter |

Geprüft in der Simulation (`ablauf_sim.py`):

- Aktivierung am Wächter vorbei: scheitert, 18 Freigabebefehle gesperrt, kein Motor in Run.
- Kurzer Stromausfall 0,3 s im Betrieb: Die Motoren gehen aus, der Arm fällt. Der Wächter sperrt 6 Freigabebefehle, der Treiber meldet einen Fehler, alle Motoren bleiben in Reset.
- Gegenprobe ohne Wächter, 20.12.2026: Nach kurzen Aussetzern gab der Treiber alle Motoren von selbst wieder frei (12-mal „recovered to Run mode“), und der Arm fuhr aus der Hängestellung zurück in seine Haltung.
- Alter der Sollwerte beim Wächter bei 600 Rahmen je Sekunde: in `ablauf_sim` Median 1,8 bis 2,7 ms, höchstens 27 ms; in der schweren Greifsimulation meist 4 bis 7 ms, höchstens 45 ms.
- Sollwert hinter der Grenze (J1 nach +20°, Grenze des Treibers +13°): J1 kam auf 13,0°, der Treiber lehnte ab und meldete einen Fehler, der Arm hielt dort, niemand gab von selbst frei.

Was die Greifsimulation am 20.12.2026 gezeigt hat, als die Motoren noch ihre Überwachung hatten: Mit dem Wächter fiel dort zweimal ein einzelner Motor über seine Überwachung aus Run, und alles hielt an. Eine Mitschrift zeigte, dass die Rahmen beim Wächter höchstens 18 ms alt ankamen, bei der Motor-Attrappe aber bis 343 ms. Die Attrappe, ein Python-Knoten, hatte unter Last die Rahmen liegen lassen, während ihre Physik weiterlief. Steht dagegen die ganze Attrappe still, steht auch ihre Simulationszeit, und keine Überwachung schlägt an; so kamen in einem späteren Lauf Rahmen bis 275 ms alt an, ohne dass ein Motor ausfiel. Ohne Wächter hätte der Treiber diese Motoren still wieder freigegeben; ob das in früheren Läufen geschah, ist nicht mehr nachzuprüfen. Die Attrappe holt die Rahmen jetzt in einem eigenen Knoten mit eigenem Thread ab. Ein echter Motor hat diesen Fehler nicht, seine Überwachung läuft auf eigener Hardware.

Besser wäre eine Einstellung im Treiber, die das Wiederfreigeben abschaltet. Darum könnte man das Projekt bitten; bis dahin bleibt der Wächter.

## Grenzen für Moment und Geschwindigkeit im Motor (A4)

Der Treiber fährt die Motoren in der Betriebsart „Operation Control“ (MIT, `run_mode` 0): In jedem Rahmen stehen Sollwinkel, Solldrehzahl, Moment und Reglerwerte. Beim Aktivieren schreibt er nur `run_mode` und die Überwachungszeit `canTimeout` (die fängt der Wächter ab), keine Grenze.

| | |
| --- | --- |
| Moment | `limit_torque` (0x700B) begrenzt das Moment des Motors in jeder Betriebsart. Ab Werk steht es auf dem Spitzenmoment, 17 Nm beim RS02 und 14 Nm beim RS00. Bei `arm/freigeben` schreibt der Wächter jedem Motor seinen Wert aus `motoren.yaml` und liest ihn zurück. Erst wenn alle sechs ihn bestätigt haben, aktiviert er die Hardware. Geschriebene Werte sind laut Handbuch flüchtig, deshalb bei jeder Freigabe. Der Wächter schreibt mit der Nummer des Treibers (253), damit die Motoren ihre Antworten weiter an den Treiber richten, und nur vor dem Aktivieren, also nie in einen Auftrag des Treibers hinein. |
| Geschwindigkeit | Im Motor nicht möglich: `limit_spd` (0x7017) gilt nur, wenn der Motor selbst die Lage regelt (CSP), nicht in der Betriebsart des Treibers. Die Geschwindigkeit begrenzen die Bahnplanung (0,5 rad/s) und die Grenzen des Treibers für Sollwerte; die Momentgrenze begrenzt, wie schnell ein Gelenk beschleunigen kann. |

Die Momentgrenzen (Nm am Motor; an J2 wirkt wegen 5:1 das Fünffache am Gelenk):

| Gelenk | Braucht mit 0,85 kg am Greifpunkt | Grenze | Ab Werk |
| --- | --- | --- | --- |
| J1 | 1,8: 5° Neigung des Roboters, Beschleunigung, Reibung | 3,0 | 17 |
| J2 | 2,7, am Gelenk 13,7 | 4,0, am Gelenk 20 | 17 |
| J3 | 5,1 | 6,0 | 17 |
| J4 | 5,1 | 6,0 | 17 |
| J5 | 2,1 | 3,0 | 14 |
| J6 | 2,1 | 3,0 | 14 |

„Braucht“ ist das größte Haltemoment über alle Stellungen innerhalb der Grenzen, dazu Beschleunigen mit 1 rad/s² und Reibung, gerechnet mit dem Modell der Attrappe. Die Grenze ist das 1,5-Fache, auf 0,5 Nm aufgerundet, höchstens das Dauermoment (6 Nm RS02, 3,6 Nm RS00). J3 und J4 stehen damit am Dauermoment und haben in ihrer ungünstigsten Stellung nur das 1,18-Fache. Seit dem 01.01.2027 kommen die Massen aus dem CAD, der Arm ist schwerer als geschätzt. Die Grenzen sind noch die vom 21.12.2026: J2, J5 und J6 haben jetzt das 1,45-Fache, nach der Regel kämen 4,5, 3,5 und 3,5 Nm heraus. Die Haltemomente misst A5 am Arm nach, danach werden die Grenzen neu festgelegt.

Geprüft an der Attrappe ohne ROS (`roboterarm_sim/test/test_sim.py`):

- Jeder Motor bestätigt seine Grenze; nach einem Stromausfall steht wieder der Wert ab Werk.
- 0,85 kg in den ungünstigsten Stellungen für J2, J3 und J4: höchstens 2,5° Abweichung, kein Motor an seiner Grenze.
- 3 kg in „Bereit“: J4 bräuchte 10,7 Nm und J6 5,6 Nm. Mit den Grenzen geben beide nach, kein Motor gibt mehr als seine Grenze. Ab Werk hielte der Arm die Last, J4 aber mit 17 Nm, fast dem Dreifachen seines Dauermoments.

In der Simulation mit ROS (`ablauf_sim.py`): Vor der ersten Freigabe stehen in den Motoren die Werte ab Werk, danach in allen sechs die Werte aus `motoren.yaml`. Mit 0,85 kg in „Bereit“ halten J2 7,4 Nm und J4 4,1 Nm am Gelenk, weit unter ihren Grenzen. Mit 3 kg gibt J4 nach, und kein Motor gab mehr als seine Grenze: J2 17 von 20 Nm, J4 6 von 6 Nm, J6 3 von 3 Nm am Gelenk.

Am echten RS02 gezeigt (25.12.2026): `limit_torque` lässt sich schreiben und lesen, und ohne Strom vergisst der Motor ihn. Noch zu prüfen: dass er die Grenze einhält (`tools/haltetest`) und nach einem Schreibbefehl weiter dem Treiber antwortet.

### Verworfen: Drehzahl im Wächter überwachen

Ausprobiert am 21.12.2026: Der Wächter las die Rückmeldungen der Motoren mit und hielt alle an, sobald ein Gelenk zweimal hintereinander schneller als 1 rad/s drehte. Zwei Gründe dagegen, beide aus der Simulation:

- 600 Rückmeldungen je Sekunde zusätzlich in Python bremsten die Weiterleitung der Sollwerte, im selben Prozess wie in einem eigenen. Die Sollwerte kamen bis 150 ms alt an, statt höchstens 28 ms. Solche Lücken lassen den Arm rucken: An der Attrappe ergibt eine Lücke von 100 ms 0,85 rad/s, eine von 150 ms 1,4 rad/s. So hielt die Überwachung mitten in normalen Fahrten an.
- Ein Halt ließ den Arm damals fallen, samt dem, was er hält, mit bis zu 10 rad/s. Seit dem 24.12.2026 hielte ihn der Wächter stattdessen fest. Eine Fehlauslösung wäre damit nur noch lästig; der erste Grund bleibt.

Eine Drehzahlüberwachung braucht deshalb einen Weg ohne Python im Takt der Sollwerte und eine Schwelle, die kurzes Rucken nicht auslöst. Zu entscheiden mit A5.

## Alter Sollwinkel nach einem Fehler (A4)

Beim Prüfen der Grenzen zeigte die Simulation einen Fehler im Zusammenspiel von Treiber und `controller_manager`: Nach einem Busaussetzer oder Stromausfall fuhr der Arm bei der nächsten Freigabe sofort aus der Hängestellung zurück in seine letzte Haltung, mit dem Moment bis zur Grenze. J4 erreichte nach 28 ms 3,4 rad/s. Vor A4 geschah das mit 17 Nm, unbemerkt.

| | |
| --- | --- |
| Ursache im `controller_manager` | Fällt die Hardware aus, schaltet er den Bahnregler ab. Den Wechsel der Betriebsart kann er dem Treiber dann nicht mehr melden, weil dessen Schnittstellen schon weg sind („Not acceptable command interfaces combination“, „Error while attempting mode switch when deactivating controllers in read cycle“). |
| Ursache im Treiber 0.3.0 | Er führt die Lageschnittstelle deshalb weiter als belegt und behält den alten Sollwinkel. `start()` setzt beides beim nächsten Aktivieren nicht zurück und schickt sofort den alten Sollwinkel. |
| Ursache im Bahnregler | `set_last_command_interface_value_as_state_on_activation` steht ab Werk auf true: Beim Einschalten hielte er den letzten Sollwert statt der gemessenen Stellung. |

Abhilfe in diesem Repo, beide Teile nötig:

- Der Bahnregler hält beim Einschalten die gemessene Stellung (`controllers.yaml`, Parameter auf false).
- Ab jeder Freigabe gibt der Wächter alle Sollwerte ohne Moment weiter, bis der Bahnregler läuft: Lageverstärkung und Vorsteuerung 0, die Dämpfung bleibt, der Motor bleibt in Run. Ob der Bahnregler läuft, fragt er beim `controller_manager` nach; danach gehen die Sollwerte wieder ungelesen durch. So hängt der Arm im Zustand „Freigegeben“, wie es der Vertrag verlangt.

Geprüft an der Attrappe ohne ROS: ohne Wächter fährt der Arm nach einem Stromausfall mehr als 30° zum alten Sollwinkel, mit Wächter bewegt er sich weniger als 2° und hält danach die gemessene Stellung.

Dieselbe Gefahr bestand nach einem gewöhnlichen Abschalten: `arm/freigeben` mit false schaltete nur die Hardware ab, der Bahnregler lief mit seinem letzten Sollwert weiter und hätte ihn nach der nächsten Freigabe sofort angefahren. Jetzt schaltet `arm/freigeben` immer zuerst den Bahnregler ab.

Ein Fall bleibt: Lehnt der Treiber einen Sollwert hinter seiner Grenze ab, behält er auch diesen. Beim nächsten Aktivieren lehnt er ihn im ersten Takt wieder ab und meldet einen Fehler. Dann lässt sich der Arm erst nach einem Neustart der Steuerung (`ros2_control_node`) wieder freigeben. Das ist sicher, weil nichts fährt. `arm/freigeben` prüft deshalb 0,3 s nach dem Aktivieren, ob die Hardware noch aktiv ist, und meldet sonst einen Fehlschlag.

Ein Fehler im Wächter selbst fiel dabei auch auf, er stammte aus A4: Meldete `arm/freigeben` nach einer erfolgreichen Freigabe zum ersten Mal einen Fehlschlag, brach der ganze Wächter ab. rclpy erlaubt nicht, dass dieselbe Programmzeile einmal als Info und einmal als Fehler loggt. Ohne Wächter erreichte dann kein Rahmen mehr den Bus, sicher, aber ohne Antwort. Behoben.

Besser wäre, der Treiber verwürfe beim Aktivieren alte Sollwerte. Darum könnte man das Projekt bitten, zusammen mit dem Abschalten der Wiederfreigabe.

## Stumme Gelenkwinkel nach einem Fehler (A4)

Gefunden am 22.12.2026 bei Absturzversuchen in der Simulation, vorhanden seit A4: Nach jedem Hardwarefehler und neuer Freigabe liefen Motoren und Bahnregler wieder, aber `joint_states` blieb stumm. Der `controller_manager` schaltet nach einem Hardwarefehler alle Regler ab, die Werte der Hardware benutzen, also auch den `joint_state_broadcaster`, und niemand schaltete ihn wieder ein. TF, RViz und MoveIt sahen weiter die Stellung von vor dem Fehler, obwohl der Arm inzwischen hing.

Abhilfe: `arm/freigeben` schaltet ihn nach dem Aktivieren wieder ein und prüft, dass er läuft. Sonst schaltet es die Hardware wieder ab und meldet einen Fehlschlag. `ablauf_sim.py` prüft nach jeder neuen Freigabe, dass frische Winkel kommen und mit der Attrappe übereinstimmen; gegen den alten Wächter schlägt das zweimal fehl.

Seit dem 02.01.2027 meldet in dieser Zeit der Wächter, siehe unten.

## Falsche Gelenkwinkel bei ausgeschaltetem Arm (02.01.2027)

Gefunden auf eine Frage der L2-Sitzung von HomeMY. Gemessen in der Simulation mit dem echten Treiber:

| Lage | `joint_states` vorher | jetzt |
| --- | --- | --- |
| eingeschaltet, noch nie freigegeben | 100-mal in der Sekunde keine Zahl (NaN) | die gemessenen Winkel |
| gehobener Arm, eine Person schaltet ab | 100-mal in der Sekunde die gehobene Stellung mit der Uhrzeit von jetzt, bis zu 88° daneben | die gemessenen Winkel, auch beim Absenken |
| der Wächter legt den Arm ab, wegen Akku oder Hitze | nichts mehr: Der Treiber sah seine Motoren ausgehen und meldete einen Fehler | die gemessenen Winkel, und der Treiber ist ordentlich abgemeldet |
| der Treiber stürzt ab | nichts mehr | die gemessenen Winkel |
| mitten im Betrieb fällt nur dem Arm der Strom aus, zum Beispiel seine Sicherung | bis zu 5 s lang die gehobene Stellung, während er fällt | nach 0,5 s nichts mehr |

Ist die Hardware nicht aktiv, liest der Treiber die Rückmeldungen nicht mehr und gibt nur wieder, was er zuletzt hatte. Ein Roboter, der sich danach richtet, blendet den Arm an der falschen Stelle aus. Ganz ohne Meldung bleibt HomeMY stehen, auch auf dem Weg zur Ladestation.

Abhilfe: Der Wächter liest dann selbst (`mechPos`, zehnmal in der Sekunde) und meldet, was er vor einer Freigabe auch glauben würde (`stellung.py`). Der `joint_state_broadcaster` läuft nur noch mit aktiver Hardware und solange die Motoren antworten. Ohne Strom fragt der Wächter fast nichts mehr, denn auf dem Bus bestätigt dann niemand. `ablauf_halten.py` vergleicht bei jeder Ursache, was `joint_states` sagt, mit der wahren Stellung. Gegen den alten Wächter schlägt das fehl.

## Winkel nach dem Einschalten (A4)

Ohne Strom vergisst ein Motor laut Handbuch seine Umdrehungen. Nach dem Einschalten kennt er nur den Winkel innerhalb einer Umdrehung und zählt von dort weiter: ab Werk von 0 bis 360° (`zero_sta` 0), umgestellt von −180 bis 180° (`zero_sta` 1).

- **Direkte Gelenke:** Eine Umdrehung daneben liegt hinter ihren Grenzen und fällt auf.
- **J2 mit 5:1:** Eine Motorumdrehung sind 72° am Gelenk, mitten im erlaubten Bereich.

Befund in der Simulation, 23.12.2026, ohne Prüfung:

| Zählung | Was geschah |
| --- | --- |
| Ab Werk | Der Arm hing bei J2 −1,5° und meldete 70,5°. Die Freigabe gelang. Auf der Fahrt nach „Bereit“ drückte J2 die ganze Zeit mit vollen 20 Nm rückwärts gegen den Anschlag, der Unterarm fuhr trotzdem nach vorn hoch, und kein Fehler wurde gemeldet. So kam der Arm nach 15 von 180 Stürzen aus zufälligen Stellungen mit J1 knapp über null zur Ruhe. Sonst stand auch ein direktes Gelenk unter null, dann hält der Treiber an, oder J2 stand darüber. |
| Umgestellt | Fällt der Strom kurz aus, während J2 über 36° steht, meldet der hängende Arm danach etwa −72°. Bei den Kamerablicken am Tisch steht J2 auf 65 bis 99°. |

Abhilfe:

1. **Prüfung im Wächter:** Vor jeder Freigabe liest er Winkel (`mechPos`) und Momentgrenze jedes Motors (`winkel_einwand` in `waechter.py`). Steht im Motor noch die Grenze der letzten Freigabe, hatte er seitdem Strom, und seine Umdrehungen stimmen. Sonst muss der Arm frei hängen: J2 und J4 höchstens 15° neben null und in Ruhe. In der Simulation hält die Reibung ihn bis 8° daneben fest. Die Antwort nennt Gelenk, Grund und Abhilfe.
2. **Nullpunkt von J5 bei 90°:** So verlässt kein direktes Gelenk −180 bis 180° ([`contracts/gelenke.md`](../contracts/gelenke.md)). Nebenbei fällt eine Zählung ab Werk sofort auf: In der Ruhestellung meldet J5 dann 360° statt 0°. `joints.py` lehnt eine Einstellung ab, mit der ein Winkel mehrdeutig bliebe.
3. **`zero_sta` auf 1 und speichern**, in jedem Motor einmal beim Einrichten, mit [`tools/einrichten`](../tools/einrichten/README.md). Am ersten RS02 gemacht am 25.12.2026, die Zählung bleibt ohne Strom erhalten.

Geprüft: Bei 6000 zufälligen Stellungen, in denen der Strom wiederkam und der Arm danach hing, ging kein falscher Winkel durch. `ablauf_sim.py` lässt den Strom bei gehobenem Arm 0,15 s ausfallen und prüft Ablehnung und Abhilfe.

Bekannte Lücke: Liegt der gestreckte Arm bei J2 66 bis 87° auf und kommt der Strom dort wieder, meldet J2 etwa 0°, und das sieht wie Hängen aus. Mit gebeugtem Ellenbogen fällt es auf. Schließen könnte das der Umdrehungszähler 0x701D des RS02: Er kannte bei den Messungen am 24. und 25.12.2026 auch ganze Umdrehungen ohne Strom, sechsmal von sechs ([Messung](motormessung.md)). Vor einer Verwendung ist er noch gezielt zu prüfen.

Am echten Motor zu prüfen:

- **A2, erledigt am 24.12.2026:** Beide Motortypen zählen ab Werk von 0 bis 360°, zählen in Reset weiter, solange sie Strom haben, und vergessen ohne Strom ganze Umdrehungen ([Messung](motormessung.md)).
- **Beim Einrichten:** dass die Momentgrenze ohne Strom verloren geht. Darauf beruht die Erkennung des Stromausfalls. `tools/einrichten` prüft das bei jedem Motor, beim ersten RS02 war es so (25.12.2026). Der Speicherbefehl (Typ 22) sichert womöglich alle Werte, auch die Momentgrenze; deshalb speichert das Programm nicht, solange die Werte von Wächter oder Treiber im Motor stehen.
- **A5:** wie weit neben null die Reibung den stromlosen Arm wirklich festhält.

## Offene Punkte für A4 und A5

| Punkt | Bedeutung |
| --- | --- |
| Alter Sollwinkel nach einem Fehler | Gelöst in der Simulation mit Bahnregler-Einstellung und Wächter, siehe oben. Am echten Arm zu prüfen in A5. |
| Drehzahl | Im Motor nicht möglich, im Wächter in Python verworfen, siehe oben. Zu entscheiden mit A5. |
| Selbstständiges Wiederfreigeben | Gelöst in der Simulation mit dem Wächter, siehe oben. Am echten Arm zu prüfen in A4, Stufe ohne Bewegung. |
| Wächter in Python | Sein Verzug reicht in der Simulation. Ob er am Roboter unter Last reicht, zeigt A5; sonst in C++ neu schreiben. |
| Keine Winkel ohne Freigabe | Bei inaktiver Hardware liefert der Treiber keine Winkel. Dafür gibt es das Lesewerkzeug. |
| Kein Ausgleich der Schwerkraft | Der Treiber gibt bei Lageregelung nur Sollwinkel und Reglerwerte vor. Unter Last bleibt eine Abweichung, in der Simulation 1,7° mit 0,85 kg. |
| Brücke zum Bus | Für das RobStride-Board gibt es `usb_bruecke` ([`roboterarm_robstride`](../src/roboterarm_robstride/README.md)), geprüft am nachgebildeten Board. Das echte Board empfängt nichts, während es antwortet; die Brücke schickt deshalb höchstens zwei Nachrichten am Stück und wartet auf die Antworten ([Messung](motormessung.md)). Am echten Board gingen so noch 4 von 12 000 Fragen verloren (25.12.2026). Der Mac war für den Takt in gut 1 % der Fälle zu langsam; am Rechner des Arms ist es noch zu messen. |
| Abschaltgrenzen | Der Treiber schaltet ab, wenn ein Sollwert außerhalb liegt. Seine Grenzen liegen deshalb 3° hinter den Grenzen im Vertrag, sonst könnte schon die Ruhestellung von J2 bei 0° das Einschalten verhindern. Das ist überlegt, nicht erprobt. |
| Humble | Auf dem Jetson noch nicht gebaut. |
| Rechenzeit | Der Bahnregler läuft mit 100 Hz. Hängt er, steht der Arm solange und ruckt danach höchstens kurz. Am Roboter braucht `ros2_control_node` deshalb Vorrang beim Rechnen und genug freie Kerne. |
