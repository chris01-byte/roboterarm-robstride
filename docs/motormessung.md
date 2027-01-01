# Messung an den echten Motoren

Gemessen am 24.12.2026 an einem RS02 und einem RS00, einzeln am Tisch mit dem [Tischtest](../tools/tischtest/README.md): nur Leseanfragen, gedreht von Hand mit Winkelscheibe und Zeiger. RobStride-USB-Board an einem MacBook Pro, Netzteil 26 V und 0,5 A.

## Ergebnis

| Frage | RS02 | RS00 | Folge für den Arm |
| --- | --- | --- | --- |
| Stimmt der Winkel mit Strom? | höchstens 1,4° neben dem Zeiger | 1,5° | in Ordnung, der Zeiger war von Hand gestellt |
| Kennt er ihn nach fünfmal Aus und Ein? | höchstens 1,7° daneben | 0,8° | Der Arm braucht nach dem Einschalten keine Referenzfahrt |
| Zählt er mit Strom ganze Umdrehungen? | ja, über vier | ja, über vier | wie angenommen |
| Vergisst `mechPos` sie ohne Strom? | ja | ja | wie angenommen, darauf beruht die Prüfung im Wächter ([`treiber.md`](treiber.md)) |
| Wie zählt er nach dem Einschalten? | 0 bis 360° (`zero_sta` 0) | 0 bis 360° | auf −180 bis 180° umstellen, mit [`tools/einrichten`](../tools/einrichten/README.md) |
| Welche Richtung zählt plus? | im Uhrzeigersinn, von vorn auf den Abtrieb | ebenso | `direction` je Gelenk misst das Einrichten am Arm |
| Momentgrenze ab Werk | 17,0 Nm | 14,0 Nm | wie angenommen |
| Halt bei Funkstille ab Werk | aus | aus | schreibt der Treiber beim Einschalten |
| CAN-Nummer ab Werk | 127 | 127 | Nie beide zusammen an einen Bus, bevor sie eigene Nummern haben |
| Antwortzeit einer Frage, meist / höchstens | 1,4 / 7,9 ms | 1,3 / 6,9 ms | gemessen am Mac |
| Lesbare Werte | 33 | 30 | alle ab 0x7005. Aus 0x2000 und 0x3000 gibt keiner etwas heraus, auch nicht den Encoder vor dem Getriebe |

Im Stillstand streute der Winkel höchstens um 0,02°.

## Halten ohne Bus, am RS02

Gemessen am 25.12.2026 mit dem [Haltetest](../tools/haltetest/README.md): Ein RS02 bekam zum ersten Mal Kraft, höchstens 1 Nm, und nur den Befehl, stehen zu bleiben. Einzeln am Tisch, ohne Last und ohne das Getriebe von J2, 24,6 V, 22 °C.

| Frage | Ergebnis | Folge für den Arm |
| --- | --- | --- |
| Hält er seine Stellung? | ja, 2,2° von Hand ausgelenkt, federt zurück | |
| **Hält er ohne Bus?** | **ja: 70 s lang USB-Kabel ab, danach 0,02° daneben und noch in Betrieb** | Darauf beruht, dass der Arm bei keinem Aussetzer fällt ([`fallsicherheit.md`](fallsicherheit.md)). Seit dem 31.12.2026 gilt es auch für den RS00 und für zehn Minuten, siehe unten |
| Bremst er auf Befehl nur noch? | ja, Dämpfung 0,31 statt 0,30 Nm s/rad | So senkt der Wächter den Arm ab |
| Geht er auf Befehl aus? | ja, von ihm bestätigt | |
| Nimmt er eine Momentgrenze an? | ja, 1 Nm geschrieben und zurückgelesen | |
| Hält er sie auch ein? | hier noch offen: Bei 2,2° drückte er rechnerisch erst mit 0,8 Nm | ja, gemessen am 31.12.2026, siehe unten |
| Bremst er ohne Strom, schnell gedreht? | unklar, von Hand kaum zu spüren | nein, siehe unten |

Dass er sich ohne Kabel genauso wehrt, sagt die Hand. Stellung und Betriebsart hat das Programm unabhängig davon gelesen, bevor es ihm etwas Neues schickte.

## Zehn Minuten ohne Rechner, an RS00 und RS02

Gemessen vom Besitzer am 31.12.2026 mit `tools/haltetest --lang`: jeder Motor einzeln am Tisch, ohne Hebel und Gewicht, höchstens 1 Nm, 26 V eingestellt. Beide hielten in jedem Fall und wehrten sich danach an der Hand genauso wie vorher.

| Frage | RS00 | RS02 | Folge für den Arm |
| --- | --- | --- | --- |
| **Programm schweigt 60 s** | 0,07° daneben | 0,02° | So ist es, wenn der Treiber abstürzt |
| **USB-Kabel 10 Minuten ab** | 0,11° daneben, 1 °C wärmer | 0,00°, 2 °C wärmer | Auch nach zehn Minuten greift im Motor keine Zeitgrenze |
| **Zehn Aussetzer von 6 bis 19 s** | höchstens 0,13° | 0,00° | Auch viele Aussetzer nacheinander lösen nichts |
| **Hält er die Momentgrenze von 1 Nm ein?** | 0,94 Nm, ohne Grenze wären es 3,4 | 1,03 Nm, ohne Grenze 3,6 | So fest drückt ein klemmender Arm höchstens. Gemessen hat der Motor selbst |
| Bremst er auf Befehl nur noch? | ja, 0,30 Nm s/rad | ja, 0,30 Nm s/rad | So senkt der Wächter den Arm ab |
| **Bremst er ohne Strom, schnell gedreht?** | deutlich zu spüren | **nein** | J1 bis J4 sind RS02: Bei Stromausfall bremst dort nichts |

Nicht gezeigt: mit Last, warm, mit mehreren Motoren an einem Bus. Wo der Motor während der zehn Minuten stand, weiß niemand, gelesen wurde er danach.

Dabei fiel auf:

- Ein erster Lauf am RS00 endete nach dem achten Aussetzer: Der Rechner sah das USB-Board 64 s lang nicht, obwohl der Stecker steckte, vermutlich ein schlechter Kontakt. Bis dahin hatte der Motor jedes Mal gehalten. Am Roboter gehört der USB-Stecker gesichert.
- Der RS00 meldete beim ersten Einrichten „Überstrom“, ohne Freigabe und ohne sichtbaren Strom am Netzteil. Nach einer Pause ohne Strom war die Meldung weg und kam nicht wieder. Ursache offen.
- Die Motoren meldeten 24,91 bis 24,98 V, eingestellt waren 26 V. Mit einem Multimeter verglichen ist das nicht.

## Einrichten, am RS02

Am 25.12.2026 wurde derselbe RS02 mit [`tools/einrichten`](../tools/einrichten/README.md) zu J2. Nummer 2 und die Zählung von −180 bis 180° (`zero_sta` 1) sind nach Aus- und Einschalten geblieben, die Probe mit der Momentgrenze war danach wie verlangt vergessen, es galt wieder der Werkswert 17 Nm. Der RS00 ist seit dem 31.12.2026 **J6** des rechten Arms, mit Nummer 6 und derselben Zählung.

- Der erste Lauf meldete einen Fehler bei der Zählung, weil der Abtrieb zwischen Aus und Ein von Hand gedreht worden war (−43,8° vorher, −149,9° nachher). Die Wiederholung ohne Drehen bestand.
- Der Wert 0x7016 (`loc_ref`) steht nach dem Einschalten auf dem Winkel, in dem der Motor gerade steht. Er ist also keine Einstellung; das Programm vergleicht ihn nicht mehr.

## Das USB-Board empfängt nichts, während es antwortet

Solange das RobStride-USB-Board eine Antwort an den Rechner weitergibt, geht verloren, was gerade vom Rechner kommt. Eine Antwort dauert dort 17 Bytes, das sind 0,18 ms.

Gemessen am RS02 mit je 200 Paaren von Fragen. Zwischen den beiden lagen null bis fünf Nachrichten an Nummern ohne Motor, alles lückenlos hintereinander:

| Nachrichten dazwischen | Abstand | beide beantwortet | nur die erste | nur die zweite |
| --- | --- | --- | --- | --- |
| 0 | 0,18 ms | 200 | 0 | 0 |
| 1 | 0,37 ms | 0 | 100 | 100 |
| 2 | 0,55 ms | 0 | 200 | 0 |
| 3 bis 5 | ab 0,74 ms | 200 | 0 | 0 |

So entsteht das Muster:

1. Rund 0,5 ms nach Beginn der ersten Frage ist ihre Antwort am Board. Was bis dahin ganz durch ist, kommt an, ebenso, was erst nach dem Weitergeben der Antwort beginnt. Was dazwischen kommt, ist weg.
2. Liegt **eine** Nachricht dazwischen, trifft es das Ende der zweiten Frage. Das Board wartet auf den Rest und nimmt sich ihn vom Anfang des nächsten Paars. Dort fehlt dann die erste Frage. Deshalb wechselt es genau 100 zu 100.
3. Liegen **zwei** dazwischen, verliert es Bytes zweier Nachrichten, zusammen so viele wie eine ganze. Danach ist es wieder im Takt.

Ein Modell, das die Leitung Byte für Byte nachrechnet, trifft alle sechs Reihen genau, auch das Abwechseln. Ein Motor, der nicht hinterherkommt, erklärt sie nicht: Dann ginge zuerst verloren, was am dichtesten folgt. Mit einem anderen Board und unter Linux ist es nicht nachgemessen.

**Folgen ohne Gegenmittel, gerechnet:** Der Treiber schickt alle 10 ms sechs Sollwerte auf einmal. Mindestens drei der sechs Motoren bekämen keinen gültigen. Mit der damals eingestellten Überwachung hätten sie sich nach 0,2 s abgeschaltet, und der Arm wäre gefallen; seit dem 24.12.2026 hielten sie stattdessen ihren letzten Sollwert. Dazu kann das Board aus den Resten zweier Sollwerte einen falschen zusammensetzen, in manchen Varianten des Modells in jedem Takt.

**Gegenmittel in `usb_bruecke`:** höchstens zwei Nachrichten am Stück, dann auf beide Antworten warten. Zwei sind immer ganz am Board, bevor die erste Antwort dort sein kann, denn dazwischen liegen Frage und Antwort auf dem CAN-Bus. Das nachgebildete Board verliert genau wie das echte; über die Brücke kommt daran alles an, mit dem echten Treiber.

**Am echten Board, 25.12.2026,** mit einem RS02 am Mac, 20 s lang alle 10 ms sechs Fragen über die Brücke (`tools/tischtest rs02 --last`):

| | gemessen | erlaubt |
| --- | --- | --- |
| Fragen ohne Antwort | 4 von 12 000 (0,03 %) | 0,1 % |
| Längste Pause ohne Antwort | 26 ms | 50 ms |
| Sechs Fragen samt Antworten, meist | 5,1 ms | 10 ms |
| in 99 % der Fälle unter | **11,0 ms** | 10 ms |
| höchstens | 26,7 ms | |

Das Gegenmittel wirkt: Ohne die Brücke ging bei zwei Fragen im Abstand von 0,37 oder 0,55 ms auch an diesem Tag jedes Mal eine verloren. Nur der Mac ist für den Takt zeitweise zu langsam. Gefährlich ist das nicht, ein Motor hält bis zum nächsten Sollwert den letzten. Ob der Rechner am Arm schnell genug ist, muss dort gemessen werden.

**Wofür das Board reicht:** Lesen und Einrichten einzelner Motoren sind nicht betroffen, dort wartet jedes Programm auf die Antwort. Für einen Arm passen drei Paare meist in die 10 ms, siehe oben. Für zwei Arme an einem Board reicht die Zeit nicht. Ein richtiger CAN-Adapter hat das Problem nicht ([`roboterarm_robstride`](../src/roboterarm_robstride/README.md), Abschnitt „Der Adapter für den fertigen Roboter“).

Zwei frühere Lasttests führten in die Irre. Der erste stellte einem Motor alle sechs Fragen auf einmal; davon blieb gut die Hälfte ohne Antwort, was nach einem langsamen Motor aussah. Der zweite schickte fünf der sechs an leere Nummern und meldete „bestanden“, weil niemand merkte, dass gerade diese verloren gingen. Der heutige läuft über die echte Brücke, und jede Nachricht braucht eine Antwort.

## Der Umdrehungszähler 0x701D

Der RS02 kennt nach dem Einschalten auch ganze Umdrehungen am Abtrieb. `mechPos` vergisst sie, der Wert 0x701D nicht. Als ganze Zahl mit Vorzeichen (16 Bit) zählt er die Umdrehungen des Motors vor dem Getriebe:

    0x701D = abrunden(Winkel · Übersetzung / 360° + v)

`v` ist eine feste Zahl je Motor, sie ergibt sich aus einem Wertepaar mit Strom: beim RS02 zwischen 0,146 und 0,195, beim RS00 zwischen 0,618 und 0,837. Damit passt die Formel bei beiden zu allen zehn Stellungen mit Strom. Nach dem Drehen ohne Strom ergibt sie:

| Ohne Strom gedreht | RS02, aus `mechPos` und 0x701D | wahr nach Zeiger | RS00 | wahr nach Zeiger |
| --- | --- | --- | --- | --- |
| 0° | −42,7° | −43,4° | 60,6° | 60,0° |
| 90° | −134,4° | −133,4° | −29,6° | −30,0° |
| 270° | −313,0° | −313,4° | **149,8°** | −210,0° |
| 360° | −404,0° | −403,4° | **59,8°** | −300,0° |
| 720° | −763,7° | −763,4° | **60,1°** | −660,0° |

Beim RS02 stimmen alle fünf auf ein Grad. Nach mehreren Stunden ohne Strom am selben Abend stand derselbe Wert noch richtig. Am nächsten Morgen, 106° weiter gedreht und noch einmal aus- und eingeschaltet, stand er auf −19: genau das ergibt die Formel für −149,9° und die zwei ganzen Umdrehungen vom Vorabend. Ohne Gedächtnis stünde dort −4. Beim RS00 fehlen ganze Umdrehungen.

Die wahrscheinliche Erklärung ist das Getriebe, also derselbe Nonius, der für J2 geplant war: Bei 7,75:1 steht der Motor nach jeder Umdrehung des Abtriebs um eine Vierteldrehung anders, erst nach vier Umdrehungen wiederholt sich das. Bei 10:1 steht er jedes Mal gleich.

**Für J2 heißt das:** Eine Umdrehung am Abtrieb sind dort 72° am Gelenk, der ganze Weg sind gut anderthalb. Mit 0x701D könnte der Wächter nach einem Stromausfall die wahre Stellung kennen, auch wenn der Arm irgendwo aufliegt. Vorher gezielt zu prüfen: die andere Drehrichtung, mehr als vier Umdrehungen, wo der Zähler umspringt, und was er nach dem Setzen des Nullpunkts macht.
