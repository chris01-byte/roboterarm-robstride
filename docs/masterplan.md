# Masterplan Arm und Greifen

Abzug vom 16.12.2026.

Der Arm lernt das Greifen in vier Abschnitten mit 29 Meilensteinen: Fundament, Kalibrieren mit der Gemini, Greifen im Stand und die ganze Kette von der OAK bis zum Griff. Der kürzeste Weg zum ersten Griff führt über Abschnitt A, B1 bis B5 und C1 bis C5.

## Ziele und Leitgedanke

Der Plan hat zwei Ziele:

1. **Kalibrieren:** Der Arm wird mit der Handkamera Gemini 305 eingemessen.
2. **Greifen:** Der Arm greift Gegenstände, die die OAK-D-S2 vorher erkannt hat, nachdem sich der Roboter davor aufgestellt hat.

Der Plan folgt sechs Grundsätzen:

- **Die OAK findet, die Gemini greift.** Die OAK erkennt die Gegenstände und meldet ihre Lage auf 5 cm. Die Gemini misst dort nach und führt den Griff. Die OAK sieht eine 0,75 m hohe Tischplatte erst 0,79 m hinter der Tischkante. Der Arm greift bis etwa 0,25 m hinter der Kante.
- **Genauigkeit:** Gemini zu Greifer 3 mm, OAK zu Arm 10 mm.
- **Erst sehen, dann bewegen, dann greifen.** Jeder Meilenstein läuft in bis zu drei Stufen: gerechnet, ohne Bewegung, beaufsichtigt.
- **Bewegung nur mit Freigabe.** Kein Motor wird ohne die ausdrückliche Freigabe einer anwesenden Person freigegeben.
- **Ein Arm, zwei Roboter.** Amadeus und HomeMy bekommen denselben Arm. Der Arm-Code liegt in einem eigenen Repo.
- **Erst der rechte Arm.** Der linke wiederholt danach A2 bis B8.

Die drei Stufen bedeuten:

| Stufe | Bedeutung |
| --- | --- |
| Gerechnet | Rechnung, Simulation oder künstliche Daten, keine Hardware |
| Ohne Bewegung | echte Hardware eingeschaltet, kein Motor freigegeben |
| Beaufsichtigt | begrenzte Bewegung, von einer anwesenden Person freigegeben |

## Entscheidungen

Seit dem 16.12.2026 steht fest:

| Thema | Entscheidung |
| --- | --- |
| Reihenfolge | Erst Greifen im Stand nur mit der Gemini, danach OAK und Fahrt |
| Erste Gegenstände | Dose, Becher und Schachtel bis 65 mm Breite auf einem 0,75 m hohen Tisch |
| Tiefe für den Griff | Kommt in beiden Robotern von der Gemini |
| Fokus der OAK | Die Farbkamera wird auf einen festen Wert gestellt |
| Ort des Codes | Eigenes Arm-Repo, das beide Roboter einbinden |
| Antrieb des Arms | J2 mit 5:1-Getriebe, J3 ohne Getriebe |
| Adapter für den Greifer | Waveshare Bus Servo Adapter (A), Artikel 25514, einer je Arm. Entscheidung vom 22.12.2026, vorher war der U2D2 geplant |
| Nutzlast | 0,85 kg dauerhaft am Greifpunkt, zusätzlich zu Greifer und Kamera |

Empfohlen, aber noch nicht bestätigt:

| Thema | Empfehlung |
| --- | --- |
| Bahnplanung | MoveIt 2 mit dem Pilz-Planer, OMPL nur als Ausweg |
| CAN am fertigen Roboter | Ein galvanisch getrennter SocketCAN-Adapter nach CANable-Art, in beiden Robotern derselbe: DSD TECH SH-C30G, etwa 26 €. Er muss am Tisch dieselbe Prüfung bestehen, an der das USB-Board scheiterte ([Abnahme](fallsicherheit.md)). Am Tisch und für die ersten Versuche am Arm reicht das RobStride-USB-Board mit der Brücke `usb_bruecke` (Entscheidung des Besitzers vom 23.12.2026) |
| Fertiger Motortreiber | Den freien Treiber robstride_ros2 prüfen, bevor ein eigener entsteht |

Die Entscheidung zur Tiefe ändert eine frühere Festlegung. Im HomeMy-Repo steht seit dem 31.08.2026, dass die Tiefe für den Griff von der OAK kommt. Dieser Text ist noch nicht angepasst.

## Bestand

Für beide Ziele gibt es Vorarbeit, aber noch keinen Treiber und keinen Motor-Test.

Vorhanden:

- **Arm-Bericht, Nachträge 6 bis 14:** Gelenkgrenzen, feste Haltungen (Ruhe, Fahr, Trage, Bereit), Suchblicke der Gemini, Kalibrieraufbau mit Wandbrett und 24 Lagen, Nonius für J2, Anschlag für J3.
- **Greifer:** fertig konstruiert. Die Unterlagen liegen im HomeMy-Repo im Branch `claude/robotergreifer` unter `hardware/gripper/85mm-xl330`.
- **Roboter_ws (Amadeus):** der Ablauf „Holen und Ablegen“ als Verhaltensbaum, die OAK-Erkennung mit 3D-Lage, die Navigation und ein ungetestetes Kalibrierpaket für eine fest montierte Kamera.
- **Fremde Bausteine:** ein freier ROS-2-Treiber für RobStride-Motoren, noch ungeprüft.

Es fehlt:

- Motor-Tests. Bisher wurde kein Motor am Bus gelesen.
- Treiber für Greifer und Gemini und ein geprüfter Treiber für die Motoren.
- Das Modell des echten Arms und die Bahnplanung.
- Die Berechnung von Standplatz und Griff und die Feinerkennung mit der Gemini.
- Echte Arm-Dienste. Im Verhaltensbaum sind sie bisher Attrappen.

Der Greifer in Zahlen:

| Merkmal | Wert |
| --- | --- |
| Antrieb | DYNAMIXEL XL330-M077-T, 5 V mit mindestens 2 A |
| Bus | TTL, über den Waveshare Bus Servo Adapter (A) |
| Öffnung | 0 bis 85 mm, die Finger bleiben parallel |
| Spindel | Tr8×2, hält ohne Strom, 6,33 Umdrehungen für den vollen Hub |
| Greifkraft | 27 bis 30 N je Finger bei 1,0 A |
| Zeit für den vollen Hub | 5 bis 8 s |
| Referenz | Fahrt gegen den Anschlag AUF mit 200 bis 300 mA |
| Fingerspitzen | wandern beim Öffnen um 10,5 mm |
| Masse | etwa 0,27 kg, geschätzt |

## Aufteilung der Repos

Der Arm hat ein eigenes Repo. Amadeus und HomeMy binden es in einer festen Version ein, so wie Roboter_ws heute LiDAR und SLAM einbindet.

| Gemeinsames Arm-Repo | Je Roboter-Repo |
| --- | --- |
| Treiber für RobStride-Motoren und Greifer | Anbaulage des Arms am Roboter |
| Armmodell mit Greifer und Gemini | Körpermodell des Roboters für die Kollision |
| Bahnplanung | Feste Haltungen, Suchblicke und Hub |
| Werkzeuge für die Kalibrierung | Lage der OAK |
| Sehen und Greifen mit der Gemini | Not-Halt und Stromversorgung |
| Schnittstellen und Tests | Ablauf im Verhaltensbaum |

Zwei Regeln gelten für alle drei Repos:

- Kalibrierdaten eines einzelnen Roboters bleiben auf dem Roboter.
- Kamerabilder, Karten, Wohnungsdaten und Zugangsdaten kommen in kein Repo.

Gelenkgrenzen, Haltungen und Suchblicke aus dem Arm-Bericht gelten bisher nur für den Körper des HomeMy. Für den Amadeus müssen sie neu gerechnet werden.

## Abschnitt A: Fundament

Abschnitt A macht den Arm zu einem Gerät, das seine Stellung sicher meldet und sich nur mit Freigabe bewegt. Beide Ziele bauen darauf auf.

| Nr. | Meilenstein | Fertig, wenn | Stufe | Stand |
| --- | --- | --- | --- | --- |
| A1 | **Arm-Repo, Schnittstellen und Testgerüst.** Repo anlegen, Regeln und Verträge festschreiben: Gelenknamen, Nullstellung, Grenzen, Zustände, Aktionen. Eine CAN-Attrappe für Tests. | Alle Tests laufen ohne Hardware. Kein Test öffnet einen echten Bus. | Gerechnet | Fertig |
| A2 | **Motoren nur lesen.** Erst ein Motor am Tisch, dann alle sechs: Rohwerte beider Encoder, Verhalten nach Aus- und Einschalten, Nonius an J2, dazu die Last von sechs Motoren am USB-Board, nur mit Leseanfragen. Programm: `tools/tischtest`, für den ganzen Arm danach die Brücke `usb_bruecke`. RS02 und RS00 einzeln gelesen am 24.12.2026, Winkel und Verhalten in Ordnung; der RS02 ist seit dem 25.12.2026 als J2 eingerichtet, der RS00 seit dem 31.12.2026 als J6 ([Messung](motormessung.md)). Der Encoder vor dem Getriebe ist nicht lesbar, der Nonius an J2 soll deshalb über 0x701D gehen. | Alle sechs Winkel stimmen nach Aus- und Einschalten. Der Nonius an J2 ist an 20 Stellungen richtig. | Ohne Bewegung | In Arbeit |
| A3 | **Armmodell.** Achsen, Grenzen, Greifpunkt, Kameralage und Kollisionskörper aus der STEP-Datei. Je Roboter kommen Anbaulage und Körper dazu. | Der von Hand bewegte Arm deckt sich am Bildschirm mit dem echten. | Ohne Bewegung | In Arbeit |
| A4 | **Sicherheitskette.** Der Arm fällt nur ohne Strom, bei jedem anderen Fehler hält er oder senkt sich ab. Not-Halt, der den Motorstrom trennt. Freigabe, Momenten- und Geschwindigkeitsgrenzen im Motor, Softgrenzen. | Alle Fehlertests sind bestanden, erst mit der Attrappe, dann am Motor (`tools/haltetest`) und am Arm. | Gerechnet, dann ohne Bewegung | In Arbeit |
| A5 | **Einzelachsen.** Jede Achse einzeln mit kleiner Momentengrenze bewegen. Richtung, Regelart und Grenzen festhalten. J3 hat seinen Anschlag. | Sechs Achsprotokolle liegen vor. Die Haltemomente passen zu Nachtrag 14. | Beaufsichtigt | Offen |
| A6 | **Feste Haltungen.** Fahrten zwischen Ruhe, Fahr, Trage, Bereit, Tragen am Tisch und Suchblick in der geprüften Reihenfolge. | 20 Runden ohne Fehler. Die Motortemperaturen bleiben im Rahmen. | Beaufsichtigt | Offen |
| A7 | **Greifer.** Treiber `homemy_gripper` aus dem HomeMy-Repo: Referenzfahrt, Öffnungsweite, Kraftgrenze über den Strom, Erkennung gegriffen, leer und verloren. Inbetriebnahme in den Stufen G0 bis G5. | Öffnungsweite auf 1 mm. Die Greifkraft ist begrenzt und gemessen. | Ohne Bewegung, dann beaufsichtigt | In Arbeit |
| A8 | **Gemini.** Treiber, Voreinstellung „Close Range“ für den Nahbereich, Kabel durch den Arm. | 30 Minuten Dauerlauf mit bewegtem Kabel. Die Tiefe misst ab 50 mm. | Ohne Bewegung | Offen |
| A9 | **Bahnplanung.** Kollisionsmodell von Arm, Roboter und Tisch. Ziele im Raum anfahren. | Ziele werden kollisionsfrei angefahren oder abgelehnt. | Gerechnet, dann beaufsichtigt | In Arbeit |

Für A3 sind die Gelenkgrenzen seit dem 21.12.2026 am CAD nachgeprüft, seit dem 01.01.2027 an der Fassung, die gebaut wird. Benachbarte Glieder prüft keine Bahnplanung gegeneinander, dort schützen allein die Grenzen. Bei J4 und J6 hätte die Grenze des Treibers eine Berührung zugelassen; beide sind jetzt enger. Am gebauten Arm folgen das Nachmessen der Drehbereiche und der Vergleich von Bild und Arm. Ergebnis: `contracts/gelenke.md`.

Für A4 steht seit dem 20.12.2026 die Softwareseite der Sicherheitskette in der Simulation. Freigabebefehle an die Motoren lässt nur der Wächter `arm_waechter` durch, und nur während einer Freigabe durch eine Person. Seit dem 24.12.2026 gilt als oberste Regel, dass der Arm bei keinem Aussetzer fällt: Er hält oder senkt sich langsam ab, und fallen darf er nur ohne Strom. In der Simulation gilt das bei allen 18 ausgelösten Ursachen (`docs/fallsicherheit.md`). Ein kurzer Stromausfall endet im Halt, ohne dass ein Motor von selbst wieder in Run kommt. Ohne Wächter gab der Treiber die Motoren nach denselben Aussetzern von selbst wieder frei. Seit dem 21.12.2026 schreibt der Wächter vor jeder Freigabe jedem Motor seine Momentgrenze und gibt erst frei, wenn alle sie bestätigt haben. Eine Geschwindigkeitsgrenze kennt der Motor in der Betriebsart des Treibers nicht. Dabei zeigte sich, dass der Treiber nach einem Fehler seinen alten Sollwinkel behält und der Arm bei der nächsten Freigabe dorthin sprang. Jetzt bekommen die Sollwerte ab jeder Freigabe kein Moment, bis der Bahnregler läuft, und der hält beim Einschalten die gemessene Stellung. Ohne Strom fällt der Arm in seine Hängestellung; er hat keine Bremse und keine Dämpfung. Seit dem 23.12.2026 gibt der Wächter nur frei, wenn die gemeldeten Winkel glaubwürdig sind: Nach einem Stromausfall muss der Arm dafür frei hängen, weil J2 dann seine Motorumdrehung nicht kennt. Seit demselben Tag reden die Arm-Programme über UDP statt über gemeinsamen Speicher, weil sonst ein abgestürztes Programm die Motorkette anhalten konnte, und nur noch auf dem eigenen Rechner, weil sonst jeder Rechner im Heimnetz den Arm freigeben konnte (`docs/netzwerk.md`). Seit dem 27.12.2026 meldet der Wächter laufend, ob der Arm frei steht oder gerade arbeitet (`contracts/frei.md`), damit die Stromplatine bei einem Rechnerausfall richtig entscheidet. Am 31.12.2026 hielten ein echter RS02 und ein echter RS00 einzeln am Tisch zehn Minuten lang ohne Bus ihre Stellung und blieben bei ihrer Momentgrenze. Offen sind dasselbe mit Last und der Not-Halt der Stromversorgung. Befund und Prüfung: `docs/treiber.md`. Nummer, Zählung und Nullpunkt bekommt jeder Motor vorher mit `tools/einrichten`, ohne Freigabe; Nummer und Zählung sind am RS02 geprüft, der Nullpunkt nur an der Attrappe.

Für A7 ist seit dem 20.12.2026 `homemy_gripper` aus dem HomeMy-Repo der Treiber, angebunden in `src/roboterarm_greifer` und an der Attrappe des Servos geprüft. Seit dem 25.12.2026 übersteht er dort auch ein gezogenes USB-Kabel und einen Stromausfall, ohne loszulassen und ohne neue Referenzfahrt. Der echte Servo ist noch nicht gelesen. A7 und A9 können neben Abschnitt B laufen. Die Kalibrierung braucht weder Greifer noch Bahnplanung, nur feste, vorab geprüfte Lagen.

Für A9 kommt der Körper des Roboters seit dem 21.12.2026 aus dem Roboter-Repo, als Körpermodell im Format 1 ([`contracts/koerpermodell.md`](../contracts/koerpermodell.md)). Das HomeMy-Modell besteht die Prüfung mit `koerper_pruefen` ohne Berührung, auch mit offenem Greifer. Am knappsten ist die Ruhe selbst mit 10 mm zur Glocke. Der Hub darf in Ruhe höchstens 5 cm sinken, in „Kamera vorn“ höchstens 15 cm.

Das Testgerüst aus A1 läuft seit dem 21.12.2026 im Gleichtakt: Die Motor-Attrappe gibt die Uhr vor, alle Knoten und Ablaufprüfungen laufen in Simulationszeit, bis auf Wächter und Greifer. Auf einem ausgelasteten Rechner läuft die Simulation langsamer, aber nicht mehr falsch.

## Abschnitt B: Kalibrieren mit der Gemini

Abschnitt B misst ein, wo die Gemini am Greifer sitzt und wo die Gelenke ihre Nullpunkte haben. Das Ziel sind 3 mm zwischen Kamera und Greifpunkt.

| Nr. | Meilenstein | Fertig, wenn | Stufe | Stand |
| --- | --- | --- | --- | --- |
| B1 | **Nullpunkte mechanisch.** Jedes Gelenk mit Neigungsmesser oder Absteckbohrung ausrichten, J5 bei 90°, und mit `tools/einrichten` auf null setzen. Die Werte kommen in die Kalibrierdatei. | 0,2° je Gelenk, dreimal wiederholt. | Ohne Bewegung | Offen |
| B2 | **Kamera und Brett prüfen.** Ein Brett mit Schachbrett-Marken (ChArUco, 200 × 150 mm) steif aufziehen und das Feldmaß nachmessen. Die Werkswerte der Gemini prüfen. | Brettecken auf 1 Bildpunkt, Tiefe auf 2 %. | Ohne Bewegung | Offen |
| B3 | **Rechenweg am Schreibtisch.** Programm für Aufnahme und Ausgleichsrechnung. Es bestimmt gemeinsam die Lage der Kamera am Greifer, die Lage des Bretts und die Nullpunkte von J2 bis J5. Dazu die 24 Lagen mit geprüften Wegen. | Die Rechnung findet eingebaute Fehler in künstlichen Daten wieder. | Gerechnet | Fertig |
| B4 | **24 Lagen aufnehmen.** Der Roboter steht vor dem Wandbrett, Wand 0,60 m vor der Schulter, Brettmitte 1,00 m über dem Boden. Jede Lage aus derselben Richtung anfahren, 2 s stillstehen, 8 Bilder mitteln. | 24 gültige Aufnahmen. | Beaufsichtigt | Offen |
| B5 | **Ausgleichsrechnung und Abnahme.** Rechnen und das Ergebnis in die Kalibrierdatei schreiben. Die alte Datei bleibt als Rückfall. | Restfehler höchstens 1,5 Bildpunkte. Eine Brettecke wird auf 3 mm getroffen. | Gerechnet, dann beaufsichtigt | Offen |
| B6 | **OAK zum Arm.** Den Fokus der OAK auf den Wert der Werkskalibrierung festlegen. Die OAK nimmt dasselbe Brett auf, 20 Bilder gemittelt. | Eine Marke am Greifer liegt in 5 Stellungen auf 10 mm richtig. | Ohne Bewegung, dann beaufsichtigt | Offen |
| B7 | **Hubachse.** Je 6 Lagen bei 120 und 250 mm Hub. Nur für Roboter mit Hub. | Die Brettlage stimmt aus drei Hubhöhen auf 3 mm überein. | Beaufsichtigt | Offen |
| B8 | **Schnelltest vor der Arbeit.** Eine Prüfmarke am Roboter aus drei Lagen ansehen. Dazu die Liste der Auslöser für eine neue Einmessung. | Die Marke liegt auf 3 mm richtig. Sonst wird nicht gegriffen. | Beaufsichtigt | Offen |

Mit 24 Lagen sind am Wandbrett gerechnet 0,64 mm quer zur Greifrichtung zu erwarten, 95 % unter 1,25 mm. In der Simulation sind B3 bis B5 durchgelaufen, siehe `src/roboterarm_kalibrierung`. Die Brettlage 0,60 m vor der Schulter und 1,00 m hoch ersetzt die frühere Angabe von 1,13 m. J6 lässt sich am Wandbrett nicht einmessen und braucht B1. B6 und B7 werden erst für Abschnitt D gebraucht, B8 gehört vor die Serie in C6.

## Abschnitt C: Greifen im Stand

In Abschnitt C greift der Arm Gegenstände vom Tisch, während der Roboter von Hand an die Tischkante gestellt ist. OAK und Fahrt sind noch nicht beteiligt.

| Nr. | Meilenstein | Fertig, wenn | Stufe | Stand |
| --- | --- | --- | --- | --- |
| C1 | **Aufgabe festlegen.** Drei Gegenstände, Tisch 0,75 m, Griffrichtung und Fehlerbudget. Die Gegenstände stehen fest: Dose, Becher und Schachtel bis 65 mm Breite. | Griffrichtung und Fehlerbudget sind im Masterplan eingetragen. | Gerechnet | In Arbeit |
| C2 | **Nachmessen.** Die Gemini sucht nicht, sie misst an einer gemeldeten Stelle nach: in Abschnitt C von Hand gemeldet, ab Abschnitt D von der OAK auf 5 cm. Dort Tischebene finden, den Gegenstand von Tisch und Nachbarn abgrenzen, Lage, Breite und Höhe bestimmen. Erst mit künstlichen Tiefenbildern, dann mit der Kamera auf einem Stativ. | Die Lage der Gegenstände stimmt auf 5 mm. | Gerechnet, dann ohne Bewegung | In Arbeit |
| C3 | **Griff berechnen.** Regeln je Gegenstand: Öffnungsweite, Vorposition, Zustellrichtung. Prüfung auf Erreichbarkeit und Kollision. Das Wandern der Fingerspitzen ist eingerechnet. | In der Simulation besteht kein Vorschlag mit Kollision die Prüfung. | Gerechnet | Offen |
| C4 | **Hinsehen, annähern, neu messen.** Aus dem Suchblick auf 15 bis 25 cm heranfahren, neu messen, Vorposition anfahren. Noch ohne Zugreifen. | Der Greifpunkt steht an 20 Plätzen auf 3 mm vor dem Gegenstand. | Beaufsichtigt | Offen |
| C5 | **Erster Griff.** Gerade zustellen, mit Kraftgrenze schließen, 30 mm anheben, wiegen, prüfen, in die Haltung „Tragen am Tisch“ fahren. | 10 von 10 Griffen mit einem Gegenstand an einem Platz. | Beaufsichtigt | Offen |
| C6 | **Serie und Fehlerfälle.** Drei Gegenstände an zehn Plätzen, je dreimal. Dazu die Fehlerfälle: nichts gefunden, nicht erreichbar, Gegenstand verloren, Not-Halt mitten im Griff. | 90 Griffe mit mindestens 90 % Erfolg. Jeder Fehler endet im Halt. | Beaufsichtigt | Offen |

In der Simulation sind C2 und C4 durchgelaufen, siehe `src/roboterarm_nachmessen`. An 8 von 8 Plätzen fand der Arm von einer 1,4 bis 4,7 cm danebenliegenden Meldung aus den Gegenstand, maß ihn auf höchstens 0,81 mm genau und stand am Ende mit dem Greifpunkt höchstens 1,25 mm quer neben dem Vorgriff. Dafür muss der Maßstab der Gemini-Tiefe auf 1 % stimmen, das gehört zu B2. Als Nächstes folgt C2 ohne Bewegung: die Gemini auf einem Stativ über echten Gegenständen, mit [`tools/kameratest`](../tools/kameratest/README.md). Der Test zeigt auch, wie gut sie glatte, einfarbige Flächen sieht: Sie hat kein eigenes Licht und braucht ein Muster.

Auch C5 ist in der Simulation durchgelaufen, mit dem Greifer-Treiber an einer Attrappe des Servos: 10 von 10 Griffen an einem Platz, 20 N je Finger, die Dose stand nach dem Absetzen höchstens 0,8 mm vom alten Platz. Erkannt wurden auch „nichts gegriffen“ und „verloren“. Am Tisch trägt der Arm in der eigenen Haltung „Tragen am Tisch“, entschieden am 20.12.2026. Nach „Tragen“ wechselt er erst, wenn der Roboter zurückgefahren ist. Die Regeln stehen in `contracts/gelenke.md`.

Auch C6 ist in der Simulation durchgelaufen, mit echtem Kontakt aus MuJoCo (24.12.2026): 90 von 90 Griffen mit Dose, Becher und Schachtel an zehn Plätzen, und jeder Fehler endete im Halt, auch der Not-Halt mitten im Anheben. Dafür lassen alle freien Fahrten jetzt 10 mm Luft, der Greifpunkt liegt 6 cm über dem Tisch, und die Schachtel ist in jeder Drehung greifbar. Einzelheiten: [`docs/mujoco_bericht.md`](mujoco_bericht.md), Abschnitt C6. Seit dem Umsehen vom 26.12.2026 gelingen nur noch 74 von 90 (01.01.2027), der Griff selbst hielt dabei jedes Mal. Am echten Arm bleibt C6 offen.

Seit dem 25.12.2026 wiegt der Arm beim Anheben: Was über 0,85 kg liegt, stellt er nach 3 cm wieder ab, und auf `arm/griff` steht für die App, warum ([`contracts/griff.md`](../contracts/griff.md)). In der Simulation liegt die Messung höchstens 0,03 kg daneben. Dabei zeigten sich zwei Fehler, die erst mit schwerer Last auftreten: MoveIt verweigerte mit 1,2 kg im Greifer jede Fahrt, auch das Abstellen, und mit 0,8 kg hing der Gegenstand 16 mm tiefer als geplant. Beides ist behoben.

Ein Vorschlag aus Erkennung oder Griffberechnung ist nie eine Bewegungsfreigabe. Jede Bewegung gibt eine anwesende Person frei.

Die Greifer-Attrappe hält Gegenstände nach einer festen Regel. Ob ein Griff beim Anheben und Tragen wirklich hält, rutscht oder kippt, zeigt sie nicht. Dafür kommt MuJoCo als zweite, freiwillige Physik dazu (`physik:=mujoco`), hinter der unveränderten Kette aus Treiber, Wächter und CAN-Protokoll. Die Attrappe bleibt Vorgabe. Auftrag, Stufen und Abnahme: [`docs/mujoco_konzept.md`](mujoco_konzept.md). Seit dem 22.12.2026 rechnen Arm, Greifer, Tisch und Gegenstände so in einem Modell, und `ablauf_greifen.py` schafft mit echtem Kontakt 20 von 20 Griffen (M3). Nach der Auswertung (M4) halten 20 N je Finger Dose, Becher und Schachtel in jedem gerechneten Fall mindestens mit 2,7-facher Reserve. Was in G2 bis G5 am echten Greifer zu messen ist, steht dort. Ergebnisse: [`docs/mujoco_bericht.md`](mujoco_bericht.md).

## Abschnitt D: Von der OAK bis zum Griff

Abschnitt D verbindet die Erkennung der OAK, die Fahrt zum Tisch und den Griff zu einem Ablauf. Er braucht eine fahrende Basis mit Navigation.

| Nr. | Meilenstein | Fertig, wenn | Stufe | Stand |
| --- | --- | --- | --- | --- |
| D1 | **OAK merkt sich Gegenstand und Tisch.** Die Lage kommt aus der ganzen Fläche des Gegenstands statt aus einem Bildpunkt. Mehrere gleiche Gegenstände bleiben getrennt. Die Lage gilt zum Roboter, nicht zur Karte. Dazu Tischkante und Tischhöhe. | Lage auf 5 cm. Gleiche Gegenstände sind unterscheidbar. | Gerechnet, dann ohne Bewegung | Offen |
| D2 | **Standplatz an jeder Fläche.** Der Arm greift von Tisch, Küchenzeile, Kommode und Schrankfach mit demselben Verfahren (Wunsch des Besitzers vom 26.12.2026). Der Roboter misst Kante, Drehung und Höhe, der Arm plant damit ([Vertrag](../contracts/flaeche.md)). Aus Höhe und Lage des Gegenstands folgt, wie weit davor der Roboter steht: 28 cm am Tisch, 40 bis 43 cm an der Küchenzeile ([Tabelle](../src/roboterarm_planning/README.md#der-standplatz)). | Ein zu weit entfernter Gegenstand wird abgelehnt, bevor der Roboter anfährt. Der Arm plant nur mit der gemessenen Fläche. | Gerechnet | In Arbeit |
| D2a | **Hindernisse sehen.** Alles, was die Handkamera sieht, wird zum Hindernis: Vase, Hängeschrank, Wände und Böden eines Fachs. Was sie nicht gesehen hat, gilt als belegt. Die Bahnplanung sucht den Weg darum herum ([so geht es](../src/roboterarm_nachmessen/README.md#umsehen)). | In 50 gewürfelten Umgebungen mit fremden Gegenständen berührt keine Bahn etwas. | Gerechnet | Fertig |
| D2b | **Schrankfach.** Von vorn hineinsehen, gerade hinein und heraus, dann fährt der Roboter zurück. Der Boden liegt zwischen 0,55 und 1,05 m hoch. | 19 von 20 Griffen aus dem Fach, ohne Wände oder Böden zu berühren. | Gerechnet | Fertig |
| D2c | **Platz neben dem Roboter.** Der Roboter misst, was neben ihm vor der Kante steht: eine offene Schranktür, eine Wand, ein vorstehender Kühlschrank. Der Arm schwenkt nur so weit aus, wie Platz ist. | Mit einer offenen Tür links oder rechts berührt keine Bahn etwas. | Gerechnet | Arm fertig, der L2 des HomeMy meldet den Platz auf seinem Zweig |
| D2d | **Was vor der Kante vorsteht.** Geschlossene Nachbartüren, Griffe von Schubladen, ein Pfannenstiel über der Kante. Der Arm hält die letzten 9 cm vor der Kante für belegt, bis die Handkamera sie frei gesehen hat, wie den Raum dahinter. | Zwischen geschlossenen Türen mit Griffen berührt keine Bahn etwas. | Gerechnet | Fertig |
| D2e | **Runde Tische.** Der Roboter meldet eine Gerade, die den Tisch vorn berührt, der Arm plant wie an jeder Kante. | An Tischen von 60 bis 150 cm Durchmesser, auch mit Stühlen daneben, gelingen 95 % der möglichen Griffe, und keine Bahn berührt etwas. | Gerechnet | Arm fertig, die Anfahrt des HomeMy ist in seinem `main` |
| D3 | **Anfahren, hinsehen, zurück.** Der Roboter fährt allein an den Tisch. HomeMy hält 0,50 m davor nur, um neu zu messen. Der Arm hängt, bis der Roboter steht, und fährt erst dort in den ersten Suchblick. Zurück geht es gerade, mit dem Gegenstand in „Tragen am Tisch“ oder, wo dort kein Platz ist, still über der Fläche, bis 0,68 m vor der Kante, ohne Platz hinter dem Roboter bis 0,60 m. Dort misst der Arm die Kante neu und geht erst dann nach „Tragen“. Der Arm bewegt sich nur bei stehendem Roboter. | In 19 von 20 Anfahrten liegt der Gegenstand im Bild der Gemini. | Beaufsichtigt | Offen |
| D4 | **Wiederfinden.** Die Gemini ordnet den gemerkten Gegenstand ihrem eigenen Bild zu. | Der richtige Gegenstand wird zugeordnet. Bei Zweifel wird nicht gegriffen. | Beaufsichtigt | Offen |
| D5 | **Ganze Kette.** Fahren, suchen, greifen, tragen und abstellen laufen im Programm des Roboters mit echten Diensten statt Attrappen. Der Arm nimmt dafür Aufträge an ([Vertrag](../contracts/auftrag.md)). | Drei Läufe hintereinander ohne Eingriff. | Beaufsichtigt | Arm fertig (Simulation), das Programm des Roboters folgt |
| D6 | **Abnahme.** 30 Läufe an drei Tischplätzen. | Mindestens 80 % Erfolg, keine Kollision. | Beaufsichtigt | Offen |

Am Amadeus sind Navigation und OAK-Erkennung schon vorhanden. Am HomeMy sind Fahrbasis und Navigation noch nicht in Betrieb. Tischkante und Tischhöhe misst am HomeMy ein Unitree L2 vorn am Turm beim Heranfahren, auf unter 1 cm (Simulation), und meldet beides auf `l2/table_edge`. Die OAK sieht die Kante am Standplatz nicht. Am Amadeus ist das noch offen.

Der Griff nach der Tischanfahrt ist gerechnet (25.12.2026): 40 zufällige Ankünfte des HomeMy aus seiner Fahrsimulation, Tische von 0,72, 0,75 und 0,78 m, je Ankunft Dose, Becher und Schachtel, alles aus der hängenden Ruhe. Bis der Roboter steht, liegt der Gegenstand bis 9 cm neben der gemeldeten Stelle: 7 cm von der OAK, der Rest ist falsch gezählte Fahrstrecke. Trotzdem lag er bei allen 40 Ankünften im Bild der Gemini, und alle 120 Griffe ließen sich bis „Tragen am Tisch“ planen. Auf dem Weg zum Suchblick blieb der Arm mindestens 7 cm vom Gegenstand weg. Drei der schwierigsten ist er mit echtem Kontakt auch gefahren, ohne anzustoßen. Ablauf: `ablauf_ankunft.py`. Seit dem 26.12.2026 übernimmt der Arm die gemessene Fläche, statt einen Tisch aus einer Datei anzunehmen (D2).

Was außer dem Gegenstand noch auf der Fläche steht, sieht er selbst (D2a, 26.12.2026). In 50 eng vollgestellten Umgebungen kam in fünf Durchgängen keine Bahn näher als 11 mm an etwas Fremdes heran, auch nicht nach dem Zurückfahren auf dem Weg nach „Tragen“. Ohne die Karte aus der Handkamera hätte er in 32 davon etwas berührt. Von den 38 Griffen, die es dort gibt, fand er 34 bis 35; sonst blieb er stehen und meldete `zugestellt`. Sieben ist er mit echtem Kontakt gefahren, ohne anzustoßen. Offen bleiben Glas (A8) und wie viel Platz neben dem Roboter ist (D2c). Seit dem 31.12.2026 rechnet die Simulation mit einer Kamera, die so verwischt und rauscht wie die wirkliche: Auf denselben Flächen findet er 32 von 37 Griffen, nach 2,8 statt 2,4 Blicken ([Zahlen](../src/roboterarm_nachmessen/README.md#mit-der-wirklichen-kamera)).

Aus einem Schrankfach oder Regal greift er mit demselben Verfahren (D2b, 27.12.2026). In 40 gewürfelten Fächern, 33 bis 80 cm breit und innen 26 bis 42 cm hoch, darin bis zu drei andere Dinge, gibt es 38 Griffe, und in drei Durchgängen gelangen jedes Mal alle 38. Keine Bahn kam näher als 7 mm an Wände, Böden oder Dinge. Der Roboter steht dabei so weit davor wie vor einem Tisch derselben Höhe. Drei Fächer ist er mit echtem Kontakt gefahren, ohne anzustoßen. Eine offene Tür daneben ist D2c.

Steht neben dem Arm eine offene Schranktür, eine Wand oder ein Kühlschrank, plant er mit dem Platz, den der Roboter misst (D2c, 27.12.2026). In 44 solchen Fällen berührte keine Bahn etwas. Hat der Roboter beim Heranfahren weit genug nach hinten gesehen, gelangen 22 von 23 möglichen Griffen, neben offenen Türen alle 15. Nach zu kurzer Anfahrt lehnt der Arm die meisten ab, und unter 25 cm Platz neben der Schulter bleibt er stehen. Drei davon ist er mit echtem Kontakt gefahren, ohne anzustoßen.

Geschlossene Nachbartüren, Schubladen und ihre Griffe ragen bis 9 cm vor die Kante. Diesen Streifen sieht der Arm seit dem 28.12.2026 selbst an, bevor er hindurchgreift (D2d). In 40 Fächern zwischen geschlossenen Türen und an 20 Arbeitsplatten über Schubladen berührte keine Bahn etwas, und 57 von 59 möglichen Griffen gelangen. Der Stand davor hätte in 10 von 20 dieser Fälle etwas berührt. Drei ist er mit echtem Kontakt gefahren, ohne anzustoßen. Der Preis: im Schnitt 2,4 statt 2,0 Blicke je Griff, und an der Arbeitsplatte braucht er neben einer Wand oder einem Kühlschrank 30 statt 28 cm Platz neben der Schulter. An hohen, frei stehenden Platten sieht die Kamera hinter dem Streifen nur den fernen Boden, und so weit misst sie laut Hersteller nicht. Ob sie es doch tut, zeigt A8.

Für die ganze Kette nimmt der Arm seit dem 29.12.2026 drei Aufträge an: holen, abstellen, Haltung zum Fahren. Dabei bleibt der Gegenstand senkrecht. Zum Abstellen sieht der Arm mit dem Gegenstand in der Hand nach, wo Platz ist. In der Simulation mit Kontaktphysik lief die Kette achtmal durch, auf vier leeren und vier vollgestellten Flächen von 0,70 bis 0,90 m, ohne etwas anzustoßen und ohne dass der Gegenstand mehr als 2 Grad kippte.

An einem runden Tisch gibt es keine gerade Kante. Der Arm braucht auch keine: Es genügt eine Gerade, hinter der der ganze Tisch liegt (D2e, Wunsch des Besitzers vom 29.12.2026). An 40 gewürfelten runden Tischen von 61 bis 149 cm Durchmesser, an 25 davon mit Stühlen, gelangen alle 40 Griffe, und keine Bahn kam näher als 21 mm an Tisch oder Stuhl. Der Roboter darf dabei schräg ankommen, bis 40 Grad neben der Richtung zur Tischmitte, auf der Außenseite des Arms bis 25 Grad. Weiter außen als 30 Grad gelingen nur noch 18 von 29: Dort sieht die Handkamera ein Stück Luft neben dem Tisch nicht. Sechs Griffe ist der Arm mit echtem Kontakt gefahren, ohne anzustoßen. Einmal fand er nach dem Absetzen keinen Weg zurück in die Ruhe und blieb stehen, beim zweiten Mal gelang es. Der HomeMy fährt selbst heran, seit dem 31.12.2026 in seinem `main`.

## Reihenfolge

Der erste Griff braucht weder OAK noch Fahrt.

```mermaid
flowchart LR
    A["A Fundament<br/>A1 bis A6, A8"] --> B["B Kalibrieren<br/>B1 bis B5"]
    B -->|"Abnahme B5: auf 3 mm"| C["C Greifen im Stand<br/>C1 bis C5"]
    A --> N["A7 Greifer<br/>A9 Bahnplanung"] --> C
    C -->|"Erster Griff: 10 von 10"| D["D OAK bis Griff<br/>D1 bis D6"]
    B --> M["B6 bis B8<br/>OAK, Hub, Schnelltest"] --> D
    D -->|"30 Läufe"| K(["Ganze Kette"])
```

Der kürzeste Weg zum ersten Griff führt durch Abschnitt A, die Meilensteine B1 bis B5 und C1 bis C5. A7 und A9 laufen neben der Kalibrierung. B6 bis B8 und Abschnitt D folgen danach und brauchen OAK, Hub und eine fahrende Basis.

Der Haltetest ist an beiden Motorarten bestanden (31.12.2026). Der nächste Schritt ist der Rest von A2: die übrigen Motoren einzeln einrichten, den Lasttest am Rechner des Arms wiederholen und alle sechs am Arm lesen.

## Voraussetzungen und Regeln

Vier Dinge müssen außerhalb dieses Plans vorhanden sein:

| Voraussetzung | Gebraucht für |
| --- | --- |
| Strom und Not-Halt für den Arm. Die Stromverteilung des HomeMy ist noch nicht gebaut. Bis dahin reicht ein Labornetzteil mit Strombegrenzung und ein Not-Aus in der Zuleitung. | ab A2 |
| Rechner mit ROS 2: Jetson mit Humble im Amadeus, Linux-PC im HomeMy. Humble läuft im Mai 2027 aus. | ab A1 |
| Adapter: für die Motoren das vorhandene RobStride-USB-Board, am fertigen Roboter ein galvanisch getrennter SocketCAN-Adapter. Für den Greifer der Waveshare Bus Servo Adapter (A). | A2 und A7 |
| Hub, OAK am Roboter, Fahrbasis und Navigation. | B7, B6 und Abschnitt D |

Für jeden Meilenstein gelten fünf Regeln:

- Keine Bewegung ohne ausdrückliche Freigabe einer anwesenden Person. Einschalten, Neustart und Fehlerbehebung geben nie von selbst frei.
- Erst gerechnet, dann ohne Bewegung, dann begrenzt und beaufsichtigt.
- Zugangsdaten, Wohnungsdaten, Kamerabilder, Karten und Aufzeichnungen kommen in kein Repo.
- Änderungen an Sicherheit, Sensoren und Kalibrierung laufen einzeln und haben einen Rückfallweg.
- Fällt der Strom aus, fallen J2, J4 und J6 in die Hängestellung. Der Bereich unter dem Arm bleibt bei Tests frei.

## Offene Punkte

- [x] Arm-Repo anlegen und benennen.
- [ ] Festlegen, welcher Roboter den Arm zuerst bekommt, und klären, ob er am Amadeus so sitzt wie am HomeMy.
- [ ] ROS-Version des HomeMy-PCs nennen und ob er eine NVIDIA-Grafikkarte hat.
- [ ] Empfehlungen zu Bahnplanung und CAN-Adapter bestätigen oder ändern.
- [ ] Den freien Treiber robstride_ros2 prüfen: Liest er beide Encoder, setzt er Grenzen, was tut er bei Busausfall?
- [x] Zeigen, dass der echte RS02 ohne Bus hält (`tools/haltetest`, 25.12.2026).
- [x] Dasselbe am RS00, und an beiden, dass sie ihre Momentgrenze einhalten (31.12.2026, einzeln, ohne Last).
- [ ] Stromversorgung beider Roboter: den Arm nur im Notfall sofort stromlos machen (`docs/fallsicherheit.md`).
- [x] Der Arm legt sich ab, bevor der Akku leer ist (01.01.2027, in der Simulation).
- [x] Der Arm meldet seine wahre Stellung auch, wenn er ausgeschaltet ist (02.01.2027, in der Simulation).
- [ ] Die Spannung, die die Motoren melden, mit dem Multimeter vergleichen. Danach stehen die Schwellen für jeden Roboter in seiner Startdatei.
- [x] Beim Anheben zuerst das Gewicht prüfen (25.12.2026, in der Simulation). Eine zu schwere Last drückt J4 durch.
- [ ] Das Wiegen am echten Arm eichen: Reibung je Gelenk messen und mit 0,5 und 1,0 kg vergleichen, vor dem ersten Griff (C5).
- [ ] Die Festlegung vom 31.08.2026 im HomeMy-Repo anpassen: Tiefe für den Griff von der Gemini.
- [ ] Servo-Maße des Greifers am echten Servo nachmessen, wie es die README des Greifers verlangt.
- [ ] Aus dem Arm-Bericht: Anschlag für J3 bauen, Schultern 20 mm nach außen setzen, Arm mit der Küchenwaage nachmessen.
- [ ] Lizenz dieses Repos festlegen.

## Quellen

- Arm-Bericht (Konstruktionsprüfung mit den Nachträgen 6 bis 14), liegt nicht in diesem Repo
- Greifer: [HomeMy, Branch claude/robotergreifer](https://github.com/chris01-byte/HomeMy/tree/claude/robotergreifer/hardware/gripper)
- Bestehender Ablauf und Kalibrierkonzept: [Roboter_ws](https://github.com/chris01-byte/Roboter_ws)
- RobStride zum eigenen USB-CAN-Modul unter Ubuntu: [robstride_ros_sample](https://github.com/RobStride/robstride_ros_sample)
- Freier Motortreiber: [robstride_ros2](https://github.com/s2015-turtle/robstride_ros2)
- Bahnplanung: [MoveIt 2](https://github.com/moveit/moveit2)
- Fester Fokus der OAK: [Luxonis-Beispiel rgb_depth_aligned.py](https://github.com/luxonis/depthai-python/blob/main/examples/StereoDepth/rgb_depth_aligned.py) und [Parameter im ROS-Treiber](https://github.com/luxonis/depthai-ros/blob/humble/depthai_ros_driver/src/param_handlers/sensor_param_handler.cpp)
- Laufzeit der ROS-Versionen: [ROS 2 Releases](https://docs.ros.org/en/rolling/Releases.html)
