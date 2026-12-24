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

**Gegenmittel in `usb_bruecke`:** höchstens zwei Nachrichten am Stück, dann auf beide Antworten warten. Zwei sind immer ganz am Board, bevor die erste Antwort dort sein kann, denn dazwischen liegen Frage und Antwort auf dem CAN-Bus. Das nachgebildete Board verliert genau wie das echte; über die Brücke kommt daran alles an, mit dem echten Treiber. Am echten Board ist die Brücke noch nicht gelaufen, das prüft `tools/tischtest --last`.

**Wofür das Board reicht:** Lesen und Einrichten einzelner Motoren sind nicht betroffen, dort wartet jedes Programm auf die Antwort. Für einen Arm sollten drei Paare in 10 ms passen; eine Frage samt Antwort dauerte am Mac meist 1,35 ms. Für zwei Arme an einem Board reicht die Zeit nicht. Ein richtiger CAN-Adapter hat das Problem nicht ([`roboterarm_robstride`](../src/roboterarm_robstride/README.md), Abschnitt „Der Adapter für den fertigen Roboter“).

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

Beim RS02 stimmen alle fünf auf ein Grad. Nach mehreren Stunden ohne Strom am selben Abend stand derselbe Wert noch richtig. Beim RS00 fehlen ganze Umdrehungen.

Die wahrscheinliche Erklärung ist das Getriebe, also derselbe Nonius, der für J2 geplant war: Bei 7,75:1 steht der Motor nach jeder Umdrehung des Abtriebs um eine Vierteldrehung anders, erst nach vier Umdrehungen wiederholt sich das. Bei 10:1 steht er jedes Mal gleich.

**Für J2 heißt das:** Eine Umdrehung am Abtrieb sind dort 72° am Gelenk, der ganze Weg sind gut anderthalb. Mit 0x701D könnte der Wächter nach einem Stromausfall die wahre Stellung kennen, auch wenn der Arm irgendwo aufliegt. Vorher gezielt zu prüfen: die andere Drehrichtung, mehr als vier Umdrehungen, wo der Zähler umspringt, und was er nach dem Setzen des Nullpunkts macht.
