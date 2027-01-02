# roboterarm_bringup

Startdateien und Reglereinstellung für den Arm, zuerst in der Simulation.

## Der Arm in der Simulation

```bash
ros2 launch roboterarm_bringup sim.launch.py rviz:=true
```

Das startet die Motor-Attrappe, den Wächter `arm_waechter`, den Treiber `robstride_ros2` und die Regler. Die Attrappe gibt dabei die Uhr vor (Gleichtakt, siehe `roboterarm_sim`), alle Knoten außer Wächter und Greifer laufen in Simulationszeit. Mit `gleichtakt:=false` läuft alles nach der Wanduhr wie früher; das gilt für alle Startdateien hier.

Die Programme sind nur auf dem eigenen Rechner erreichbar, kein anderer im Heimnetz kann den Arm sehen oder freigeben. Untereinander reden sie über UDP statt über gemeinsamen Speicher, damit ein abgestürztes Programm die anderen nicht mitreißt. Grund, Rückweg und was für andere Programme am Roboter gilt: [`docs/netzwerk.md`](../../docs/netzwerk.md).

Beim Start wird nichts freigegeben. Die beiden Schritte dazu löst eine Person aus. Die Hardware gibt nur der Wächter frei; der direkte Weg über den controller_manager scheitert an ihm (A4):

```bash
ros2 service call /arm/freigeben std_srvs/srv/SetBool "{data: true}"
```

```bash
ros2 control switch_controllers --activate arm_controller
```

Nach dem ersten Befehl hat jeder Motor seine Momentgrenze bestätigt und ist in Run, hält aber noch nicht. Nach dem zweiten hält der Bahnregler die aktuelle Stellung und nimmt Bahnen an.

Zum Aufhören zuerst den Arm absenken, dann die Programme beenden:

```bash
ros2 service call /arm/freigeben std_srvs/srv/SetBool "{data: false}"
```

Der Wächter führt den Arm langsam nach unten und schaltet die Motoren erst dort ab. Wer stattdessen gleich Strg+C drückt, hat einen gehobenen Arm, der ohne Steuerung weiter hält: Kein Ende und kein Absturz eines Programms lässt ihn fallen. Regel, Ursachen und Preis: [`docs/fallsicherheit.md`](../../docs/fallsicherheit.md).

## Bahnplanung in der Simulation

```bash
ros2 launch roboterarm_bringup planung_sim.launch.py rviz:=true
```

Das startet zusätzlich MoveIt und lädt die Prüfszene aus `roboterarm_planning`: Rumpf, Tisch und Boden. Planen geht sofort, Ausführen erst nach den beiden Freigabeschritten oben.

## Kalibrierung in der Simulation

```bash
ros2 launch roboterarm_bringup kalibrierung_sim.launch.py
```

Wie die Bahnplanung, dazu eine Kamera-Attrappe und das Wandbrett statt des Tischs. Die Motor-Attrappe hat eingebaute Nullpunktfehler, die Kamera-Attrappe einen verschobenen Kamerasitz. Beide sind Startargumente.

## Nachmessen in der Simulation

```bash
ros2 launch roboterarm_bringup nachmessen_sim.launch.py
```

Wie die Bahnplanung, dazu eine Tiefenkamera-Attrappe. Sie zeichnet aus der wahren Armstellung Tiefenbilder mit Tisch, Rumpf, den eigenen Fingern und den Gegenständen, die auf dem Thema `sim/gegenstaende` gemeldet sind.

Was sonst noch dort steht, etwa Vasen oder ein Hängeschrank, nennt `ROBOTERARM_FREMDES`. Kamera-Attrappe und MuJoCo stellen es auf, die Bahnplanung erfährt davon nichts: Der Arm muss es selbst sehen. Die Zeilen dafür gibt `ablauf_ankunft.py --wo` aus, siehe unten.

## Greifen in der Simulation

```bash
ros2 launch roboterarm_bringup greifen_sim.launch.py
```

Wie das Nachmessen, dazu die Greifer-Attrappe und der Greifer-Treiber. Die Attrappe ist ein XL330 an einem Pseudo-Terminal, der Treiber öffnet es wie den echten USB-Adapter. Gegenstände setzt man über `sim/gegenstaende_setzen`. Die Attrappe meldet auf `sim/gegenstaende`, wo sie wirklich stehen, und gibt die Masse eines gehaltenen Gegenstands an die Motor-Attrappe weiter.

Mit `physik:=mujoco` rechnet MuJoCo Arm, Greifer, Tisch, Körper und Gegenstände in einem Modell mit echtem Kontakt, mit `ansicht:=true` dazu in einem Fenster. Treiber, Wächter, Bahnplanung und Kamera-Attrappe bleiben gleich. Vorgabe bleibt die Attrappe. Einzelheiten: [`roboterarm_mujoco`](../roboterarm_mujoco/README.md).

Der Greifer startet ohne Moment. Freigabe und Referenzfahrt sind Schritte einer Person:

```bash
ros2 service call greifer/freigeben std_srvs/srv/SetBool "{data: true}"
```

```bash
ros2 service call greifer/referenzfahrt std_srvs/srv/Trigger
```

## Aufträge in der Simulation

```bash
ros2 launch roboterarm_bringup auftrag_sim.launch.py physik:=mujoco
```

Wie `greifen_sim.launch.py`, dazu das Programm, das Aufträge annimmt: `arm/holen`, `arm/abstellen`, `arm/haltung` ([Vertrag](../../contracts/auftrag.md)). In einem zweiten Fenster spielt `ablauf_auftrag.py` den Roboter: Es holt einen Gegenstand, fährt zurück, lässt den Arm in die Fahrhaltung gehen, fährt an eine Fläche anderer Höhe und stellt ihn dort ab. Der Roboter fährt in der Simulation nicht, stattdessen fährt die Fläche.

```bash
python3 src/roboterarm_bringup/test/ablauf_auftrag.py --arten dose,becher --hoehen 0.80,0.72
```

In beiden Fenstern vorher das Körpermodell des Roboters setzen, `export ROBOTERARM_KOERPER=…/hardware/arm-body-model/homemy.yaml` aus dem HomeMy-Repo. Mit dem Beispielmodell dieses Repos holt der Arm den Gegenstand, findet aber keinen Weg in die Fahrhaltung: Die Glocke steht im Weg (01.01.2027).

`--abbruch tragen:2.5` nimmt den Auftrag stattdessen 2,5 s nach dem Beginn eines Schritts zurück und prüft, dass der Arm anhält, behält, was er hat, und danach wieder herausfindet.

## Nur lesen

```bash
ros2 launch roboterarm_bringup lesen.launch.py rviz:=true
```

Zeigt die Gelenkwinkel, ohne einen Motor freizugeben. Mit `sim:=false` liest die Brücke `usb_bruecke` die echten Motoren über das RobStride-USB-Board und lässt nur Leseanfragen durch. Das Board findet sie selbst, sonst hilft `geraet:=/dev/ttyUSB0`. Mehr dazu in [`roboterarm_robstride`](../roboterarm_robstride/README.md), Abschnitt „Die Brücke zum USB-Board“.

Mit `board:=true` laufen Lesen und Simulation (`sim.launch.py` und alles darüber) über dieselbe Brücke und ein nachgebildetes Board.

## Ablaufprüfungen

Diese Skripte prüfen das Zusammenspiel in der laufenden Simulation. Sie stehen in `test/` und beschreiben oben, wie sie gestartet werden. Im Gleichtakt warten sie in Simulationszeit; eine Fahrt von 8 s dauert dann in der Simulation 8 s, wie ausgelastet der Rechner auch ist.

| Skript | Prüft |
| --- | --- |
| `ablauf_sim.py` | Start ohne Freigabe und ohne gemeinsamen Speicher, Freigabe am Wächter vorbei scheitert, ebenso solange ein Programm des Arms aus dem Heimnetz erreichbar ist, Freigabe über den Wächter mit bestätigten Momentgrenzen, Fahrt nach „Bereit“, 0,85 kg Last unter den Momentgrenzen, kurzer Busaussetzer im Betrieb (der Arm hält, es geht von selbst weiter), kurzer Stromausfall im Betrieb (A4: keine Wiederfreigabe; die neue Freigabe lässt den Arm hängen statt zum alten Sollwinkel zu springen, und die Gelenkwinkel werden wieder gemeldet), langer Busausfall (der Arm hält, auch während eine Person neu freigibt), Stromausfall bei gehobenem Arm (A4: J2 zählt danach in der falschen Motorumdrehung, der Wächter verweigert die Freigabe, bis der Strom am hängenden Arm neu eingeschaltet ist), zu schwere Last (3 kg: J4 gibt an seiner Momentgrenze nach) und danach Absenken, Sollwert hinter der Grenze (der Arm hält), danach keine neue Freigabe bis zum Neustart der Steuerung; Verzug durch den Wächter. Mit `board:=true` dasselbe über das nachgebildete USB-Board, dazu das im Betrieb gezogene USB-Kabel |
| `ablauf_halten.py` | Oberste Regel: löst bei gehobenem Arm jede Ausfallursache einzeln aus und misst, wie weit und wie schnell er nachgibt und ob `joint_states` dabei die wahre Stellung sagt. Bus, Bahnregler, Hardware, eingefrorene und abgeschossene Programme, ein ausgefallener Motor, Hitze, leerer Akku, Abschalten, Stromausfall; mit `board:=true` dazu USB-Kabel und Brücke. Startet mit `sim.launch.py gleichtakt:=false`, dauert 8, mit Board 10 Minuten. Einzelne Ursachen gehen als Argumente |
| `ablauf_lesen.py` | Das Lesewerkzeug zeigt die Winkel, die Motoren bekommen nur Lesefragen |
| `ablauf_kalibrierung.py` | 24 Lagen am Wandbrett anfahren und aufnehmen, rechnen, eingebaute Fehler wiederfinden, Kalibrierdatei schreiben, Fingerspitze vor vier Brettecken. Startet mit `kalibrierung_sim.launch.py`, dauert etwa 8 Minuten. |
| `ablauf_nachmessen.py` | An 8 Stellen, jede aus Ruhe: Gegenstand 1 bis 5 cm neben der gemeldeten Stelle, Suchblick anfahren, messen, näher heranfahren, noch einmal messen, Griff planen, Vorgriff anfahren, nachstellen, Greifpunkt gegen die wahre Lage, zurück nach Ruhe. Startet mit `nachmessen_sim.launch.py`, dauert etwa 7 Minuten. |
| `ablauf_greifen.py` | C5: eine Dose an einem Platz, zehnmal von Ruhe aus umsehen und nachmessen, zustellen, mit 20 N je Finger schließen, 30 mm heben, wiegen, tragen, absetzen, loslassen, Ruhe. Danach vier Fehlerfälle: Dose vor dem Schließen weg, Dose rutscht nach dem Anheben heraus, Schachtel zu schwer (1,2 kg; eine glatte Dose halten die Silikonbacken nur bis etwa 1 kg, sie rutscht vor dem Wiegen heraus), und beim Tragen fallen das USB-Kabel des Greifers (2 s, dann 7 s) und danach sein Strom aus; der Griff muss trotzdem gelingen. Mit `--faelle usb` läuft nur dieser. Jedes Ergebnis muss auf `arm/griff` stehen. Mit `--runden 1` läuft nur ein Griff vor den Fehlerfällen. Jede Meldung `arm/frei` rechnet das Skript mit den wahren Winkeln nach: Frei darf der Arm nur sein, wenn er samt Gegenstand nirgends näher als 3 mm an etwas ist, und beim Zustellen, Greifen, Anheben und Absetzen nie. Startet mit `greifen_sim.launch.py`, dauert etwa 15 Minuten. |
| `ablauf_serie.py` | C6: zuerst die Fehlerfälle nichts da, nicht erreichbar, verloren und zu schwer (1,2 und 4 kg), dazu 0,80 kg, die der Arm noch heben darf, auch wenn USB-Kabel und Strom des Greifers ausfallen, dann Dose, Becher und Schachtel an zehn Plätzen, je dreimal, die Schachtel zufällig gedreht, zuletzt Not-Halt mitten im Anheben. `arm/frei` wird nachgerechnet wie bei `ablauf_greifen.py`. Startet mit `greifen_sim.launch.py physik:=mujoco`, dauert knapp zweieinhalb Stunden. Mit `--runden`, `--plaetze`, `--arten` und `--ohne-fehlerfaelle` läuft ein Teil. |
| `ablauf_planung.py` | Ruhe nach Bereit und zurück, „Kamera vorn“ mit erst J4, dann J5, Griffkarte an 30 Stellen, Ablehnungen, ein ganzer Griff mit Absetzen und Rückkehr nach Ruhe. Startet mit `planung_sim.launch.py`, dauert etwa 6 Minuten. |
| `ablauf_ankunft.py` | D2 und D3: Der Arm greift an Flächen, deren Höhe er vorher nicht kennt. Er fragt sie beim Roboter ab, und das Skript antwortet wie der L2 des HomeMy, mit dessen Messfehlern. `--reihe tische`: 40 Ankünfte aus der Fahrsimulation. `--reihe flaechen`: 60 gewürfelte Flächen von 0,55 bis 0,94 m, vom Couchtisch bis zur Küchenzeile. `--reihe voll` (D2a): 50 davon, eng vollgestellt mit Vasen, Flaschen, Tellern und Paketen, oft mit Rückwand, Hängeschrank oder einem Hochschrank daneben; davon sagt dem Arm niemand etwas. `--reihe fach` (D2b): 40 Schrankfächer und Regale, der Boden 0,55 bis 1,05 m hoch, mit Wänden, einem Boden darüber und bis zu drei anderen Dingen; auch das muss er selbst sehen. `--reihe neben` (D2c): 24 Fächer mit offener Tür und 20 Flächen neben einer Wand oder einem Kühlschrank; wie viel Platz daneben ist, meldet das Skript wie der L2, 0,3 bis 2,3 cm zu wenig, nach hinten 0,5 m weit, in jedem dritten Fall nach zu kurzer Anfahrt nur 0,21 bis 0,26 m. `--reihe fronten` (D2d): 40 Fächer zwischen geschlossenen Türen und Schubladen mit Griffen, die bis 9 cm vor die Kante ragen, neben jedem zweiten steht seine eigene Tür offen, und 20 Arbeitsplatten über Schubladen, manchmal mit einem Pfannenstiel über der Kante; auch das muss der Arm selbst sehen. `--reihe runde` (D2e): 40 runde Tische von 61 bis 149 cm Durchmesser, an 25 davon Stühle; gemeldet wird die Gerade, die den Tisch vorn berührt, und der Roboter kommt bis 25 oder 40 Grad neben der Richtung zur Tischmitte an. `--reihe fehler`: Der Roboter misst nichts, im Fahren, schief oder 3 cm falsch, oder er sagt nichts über den Platz neben sich, und der Arm muss stehen bleiben. Der Gegenstand steht bis 9 cm neben der gemeldeten Stelle, und jede gerade Platte endet 60 cm hinter der Kante, frei stehend. Tische und Regalböden sind 2,5 cm dick, darunter ist nichts; unter Arbeitsplatten und jedem zweiten Fach ist alles zu. Je Ankunft alles aus Ruhe geplant und geprüft, bis der Arm nach dem Wegfahren in „Tragen“ steht, einmal 0,68 m und einmal 0,60 m vor der Kante. Dazu der Abstand jeder Bahn zu allem, was wirklich dort steht, auch wenn der Roboter beim Zurückfahren 5 mm zur Seite abkommt. Startet mit `planung_sim.launch.py`, dauert etwa 1 Minute je Ankunft. Mit `--fahren` fährt und greift der Arm auch, und jede Meldung `arm/frei` wird gegen alles nachgerechnet, was wirklich dort steht, dann mit `greifen_sim.launch.py` und einem Start je Ankunft; Fläche und Fremdes stellt `eval "$(python3 ablauf_ankunft.py --reihe voll --wo 7)"` vorher in beiden Fenstern auf. |
| `ablauf_auftrag.py` | D5: der Arm nimmt Aufträge an. Holen, zurückfahren, Fahrhaltung, an einer Fläche anderer Höhe abstellen, mitgemessen wird, wie schief der Gegenstand steht und ob etwas anstößt. `--abbruch`, `--stoerungen` und `--neustart` prüfen, was geschieht, wenn der Roboter den Auftrag zurücknimmt, zu nah steht, kein Platz ist oder das Programm des Arms ausfällt. Bei `--wackelkontakt` ist das USB-Kabel des Greifers mitten im Zugreifen und im Loslassen 0,4 s ab. Bei `--senkt hitze:absetzen:0.5` legt der Wächter den Arm in diesem Schritt von selbst ab, weil ein Motor zu heiß wird, mit `akku` wegen der Spannung: Dabei bleiben die Finger zu. Startet mit `auftrag_sim.launch.py` |

Ergebnis vom 19.12.2026 unter ROS 2 Jazzy mit `robstride_ros2` 0.3.0, MoveIt 2.12 und `dynamixel_sdk` 4.1.0: alle sechs ohne Fehler.

Am 21.12.2026 im Gleichtakt, auf einem Rechner mit 4 Kernen: alle sechs ohne Fehler, Greifen 10 von 10. Vier davon liefen dabei in zwei Simulationen nebeneinander, das Greifen zuletzt noch neben `colcon test`.
- **Dauer:** `ablauf_sim.py` und `ablauf_planung.py` allein 2 und 4 min; nebeneinander `ablauf_kalibrierung.py` 5, `ablauf_nachmessen.py` 8, `ablauf_greifen.py` 17 und `ablauf_lesen.py` unter 1 min.
- **Mit `board:=true` einen Ablauf allein laufen lassen.** Neben einem zweiten Ablauf antworteten die nachgebildeten Motoren zu spät, und das Board zerstörte 39 statt der erlaubten 5 Nachrichten; allein waren es 3 (25.12.2026).
- **Vorher:** Ohne Gleichtakt schaffte derselbe Rechner beim Greifen am selben Tag nur 8 von 10, weil die Sollwerte unter Last zu spät kamen.
- **Greifen im Gleichtakt:** Lage nach dem Nachmessen im Mittel 0,23 mm daneben, die Dose nach dem Absetzen höchstens 1,15 mm vom Platz davor.

Am 24.12.2026 `ablauf_serie.py` mit `physik:=mujoco`: 90 von 90 Griffen, auf den Fahrten stößt der Arm nirgends an, und jeder Fehlerfall endet im Halt. Einzelheiten: [`docs/mujoco_bericht.md`](../../docs/mujoco_bericht.md), Abschnitt C6.

Seit dem 26.12.2026 sieht sich der Arm vor jedem Griff um. Mit diesem Ablauf bestanden in MuJoCo alle Fehlerfälle der Serie, der Not-Halt, ein Griff am tiefsten Platz und sieben vollgestellte Umgebungen aus `ablauf_ankunft.py --reihe voll`, am 27.12.2026 auch drei Schrankfächer aus `--reihe fach`, ohne einen Stoß. Die 90 Griffe der Serie sind damit am 01.01.2027 wiederholt, mit der Bodenkorrektur der Karte: 74 gelingen, verlangt sind 81. Der Griff selbst hielt jedes Mal, es scheitert am Umsehen ([`docs/mujoco_bericht.md`](../../docs/mujoco_bericht.md), „Massen aus dem CAD und Silikonbacken“). Ihre zwei tiefsten Plätze liegen jetzt 29 statt 33 cm hinter der Kante, weiter hinten sieht die Handkamera auf diesem Tisch nicht genug.

| Messwert aus `ablauf_sim.py` | Wert |
| --- | --- |
| Größte Abweichung in „Bereit“ | 0,6° |
| Größte Geschwindigkeit bei 8 s Fahrzeit | 0,37 rad/s |
| Haltemoment in „Bereit“, J2 und J4 | 4,8 Nm und 1,5 Nm |
| Größte Abweichung mit 0,85 kg | 1,7° |
| Haltemoment mit 0,85 kg, J2, J4, J6 | 7,4 Nm, 4,1 Nm, 1,8 Nm |
| Busausfall | nach 0,5 s hält der Wächter selbst, nach 5 s gibt der Treiber auf |
| Alter der Sollwerte bei der Attrappe, durch den Wächter, 20.12.2026 | Median 1,8 ms, 99 % unter 12,5 ms, höchstens 27 ms |
| Im Gleichtakt, 21.12.2026, zwei Läufe: Antwort des Treibers je Takt in Wanduhr | Median 2,6 und 3,0 ms, 99 % unter 5 ms, 0 von 2800 und 1 von 2900 Takten ohne alle Sollwerte, 1,0-fache Echtzeit |
| Längste Lücke zwischen zwei Sollwerten für einen Motor in Run | 15 und 113 ms Wanduhr; der Wächter hält nach 500 ms selbst |
| Gesperrte Freigabebefehle: am Wächter vorbei, Stromausfall | 18, 6 |

| Messwert aus `ablauf_planung.py` | Wert |
| --- | --- |
| Ruhe nach Bereit | Pilz lehnt ab, weil der Unterarm den Tisch träfe. OMPL findet einen Weg. |
| Greifbare Stellen | 21 bis 22 von 30 je nach Lauf, siehe Griffkarte in `roboterarm_planning` |
| Ganzer Griff | Vorgriff, Anfahrt, Anheben, Absetzen, Zurückziehen, Ruhe: alle Bahnen geprüft und gefahren |
| Abweichung am Ende jeder Bahn | höchstens 0,6° |
| Geschwindigkeit beim Fahren | Sollwert höchstens 0,41 rad/s, wahre Geschwindigkeit über 0,2 s gemittelt höchstens 0,39 rad/s im Gleichtakt (ohne Gleichtakt 0,47 rad/s) |
| Einzelne Spitzen | im Gleichtakt keine, höchstens 0,39 rad/s. Ohne Gleichtakt bis 0,59 rad/s: Sie kamen vom ungleichmäßigen Takt nach der Wanduhr. |

| Messwert aus `ablauf_kalibrierung.py` | Wert |
| --- | --- |
| Aufnahme | 24 von 24 Lagen, je 35 Ecken in 8 Bildern, etwa 170 s |
| Restfehler der Ausgleichsrechnung | 0,17 px |
| Nullpunkte J2, J3, J4, J5 | eingebaut 0,6°, −0,4°, 0,5°, −0,5°; gefunden 0,604°, −0,395°, 0,501°, −0,490° |
| Kamerasitz | auf 0,10 mm und 0,03° wiedergefunden |
| Fingerspitze vor vier Brettecken, ohne Kalibrierung | 9 bis 11 mm daneben |
| Fingerspitze vor vier Brettecken, mit Kalibrierung | 3 bis 4,5 mm, nach einmal Nachstellen 0,2 bis 1,4 mm, in zwei Läufen |
| Modellfehler gegenüber dem Brett | 0,7 bis 0,8 mm, fast alles vom nicht eingemessenen Nullpunkt von J6 (0,2°) |

| Messwert aus `ablauf_nachmessen.py` | Wert |
| --- | --- |
| Plätze bis zum Vorgriff | 8 von 8: drei Dosen, drei Becher, zwei Schachteln, gemeldet 1,4 bis 4,7 cm daneben |
| Suchblick und näherer Blick | an allen 8 Plätzen gefunden und angefahren |
| Lage nach der zweiten Messung | im Mittel 0,41 mm, höchstens 0,81 mm daneben |
| Breite | Dose und Becher 65,0 bis 65,6 mm bei 65 mm; Schachtel 38,0 und 40,1 mm bei 40 mm |
| Greifpunkt vor dem Gegenstand, quer | nach einmal Nachstellen im Mittel 0,81 mm, höchstens 1,25 mm |
| Greifpunkt vor dem Gegenstand, längs | höchstens 0,61 mm |

| Messwert aus `ablauf_greifen.py` | Wert |
| --- | --- |
| Griffe | 10 von 10, eine Dose an einem Platz, gemeldet 1,1 bis 3,0 cm daneben |
| Lage nach dem Nachmessen | im Mittel 0,22 mm, höchstens 0,29 mm daneben |
| Dose quer zur Mitte der Backen vor dem Schließen | im Mittel 0,27 mm, höchstens 0,45 mm |
| Beim Schließen | 63,7 mm bei 65 mm Dose, 20,0 N je Finger bei 20 N Vorgabe; die Dose wandert 0,7 mm zur Mitte |
| Nach dem Anheben um 30 mm | Dose 25,1 bis 25,3 mm über dem Tisch, der Arm hängt mit 0,4 kg Last durch |
| Tragen | in der Haltung „Tragen am Tisch“, Dose aufrecht, hält; die eigene Prüfung führt die Dose mit |
| Nach dem Absetzen | Dose 0,66 bis 0,80 mm vom Platz davor, steht |
| Fehlerfall Dose weg | „nichts gegriffen“ erkannt, Greifer bei 55 mm, gerade zurück, Ruhe |
| Fehlerfall Dose rutscht heraus | „verloren“ erkannt, Halt, gerade zurück, Ruhe |

Die Tiefenbilder der Attrappe sind ohne Maßstabsfehler. Mit 1 % Maßstabsfehler wäre die Lage bis 2,6 mm daneben, siehe `roboterarm_nachmessen`.

Die Werte gelten für die Attrappe. Sie sagen nichts über den echten Arm.

## Der Treiber

Der Arm nutzt den freien Treiber `robstride_ros2`. Einzelheiten und offene Punkte stehen in [`docs/treiber.md`](../../docs/treiber.md).

```bash
sudo apt install ros-$ROS_DISTRO-robstride-ros2-control
```

## Bekannte Grenzen

- Unter ROS 2 Humble (Jetson) ist nichts davon gebaut oder gestartet.
- RViz ist hier nicht gestartet worden, es gab keinen Bildschirm.
- Bei inaktiver Hardware liefert der Treiber keine Winkel. Zum Ansehen ohne Freigabe dient das Lesewerkzeug.
- Der Regler gleicht die Schwerkraft nicht aus. Unter Last bleibt deshalb eine Abweichung.
- Die Reglerwerte sind nur an der Attrappe erprobt.
