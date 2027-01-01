# Frei: Darf der Arm Strom behalten, wenn der Rechner ausfällt?

Dieser Vertrag gilt für den Wächter, für jedes Programm, das den Arm fährt, und für die Roboter-Repos.

Fällt der Rechner aus, halten die Motoren von selbst ihren letzten Sollwert, solange sie Strom haben ([`fallsicherheit.md`](../docs/fallsicherheit.md)). Für einen Arm, der in der Luft steht, ist das genau richtig, ohne Strom fiele er. Drückt er aber gerade gegen etwas, drückte er mit bis zu 20 bis 30 N am Greifer weiter, und niemand könnte ihn mehr anhalten. Die Stromplatine des Roboters muss das in dem Moment wissen, in dem der Rechner verstummt. Deshalb sagt es der Arm vorher, laufend.

## Themen

| Thema | Typ | Von | Inhalt |
| --- | --- | --- | --- |
| `arm/frei` | `std_msgs/Bool` | Wächter `arm_waechter` | wahr: Der Arm ist frei, die Motoren dürfen ohne Rechner weiter halten. Zehnmal in der Sekunde und sofort bei jedem Wechsel |
| `arm/freier_weg` | `std_msgs/String`, JSON, gehalten | das Programm, das den Arm fährt | `weg`: die Sollwinkel entlang der nächsten Fahrt, je Punkt sechs Werte in rad, J1 bis J6. `frei_ab`: ab welchem Punkt rundherum Luft ist, 0: überall. Ein leerer Weg heißt: Der Arm arbeitet |

Warum er gerade nicht frei ist, steht als Satz in `nicht_frei` von `arm/waechter`.

## Wann ist er frei?

| Zustand ([`zustaende.md`](zustaende.md)) | Frei? |
| --- | --- |
| Bereit zum Freigeben | ja, sobald alle sechs Motoren bestätigt haben, dass sie aus sind. Ohne Kraft kann er nicht drücken |
| Freigegeben, noch ohne Moment | ja |
| Geregelt, gleich nach der Freigabe | ja, wenn er hängt, bis zur ersten Bewegung |
| Geregelt, Pause, Hält | nur auf dem angesagten Weg, ab `frei_ab`. Und nur, solange jeder Motor in Run ist und keiner mit mehr als 90 % seiner erlaubten Kraft drückt |
| Senkt, oder er liegt auf | nein. Niemand hat geprüft, was darunter ist |
| Unklar, kurz nach dem Start des Wächters | nein |

Der Wächter vergleicht hundertmal in der Sekunde die Sollwerte mit dem Weg. Weichen sie an einem Gelenk mehr als 1° ab, gilt der Weg nicht mehr, auch wenn sie später zurückkommen: Der Arm könnte inzwischen etwas gegriffen haben. Vergisst ein Programm das Abmelden oder stürzt es ab, wird die Meldung also von selbst falsch, nie von selbst wahr. Hinter dem Arm verbraucht sich der Weg, und am Ziel gilt nur noch das Ziel. Dort bleibt er frei, auch wenn der Roboter fährt.

## Regeln für jedes Programm, das den Arm fährt

1. **Vor jeder Fahrt sagt es den Weg an.** Frei ist er dort, wo der Arm 1 cm Luft zu allem hat, was er kennt, samt dem, was er trägt. Was niemand gesehen hat, darf er nicht berühren.
2. **Beim Zustellen, Greifen, Anheben und Absetzen arbeitet der Arm,** dann ist der Weg leer. Bewegen darf es ihn erst, wenn `arm/frei` falsch ist.
   Die Stromplatine des HomeMY weiß davon nach höchstens 0,2 s. So lange kommt der Arm auf geraden Wegen höchstens 4 mm weit (`max_trans_acc` 0,20 m/s²), weniger als sein Zentimeter Luft. Wer ihn schneller zustellen lässt oder weniger Luft verlangt, rechnet das neu oder wartet 0,2 s.
3. **Angesagt werden die Sollwerte,** also wohin die Motoren zeigen. Der Arm selbst hängt mit Last etwas darunter.
4. Wer nichts ansagt, dessen Arm ist nicht frei. Das ist nie gefährlich, der Arm verliert nur im Fall der Fälle den Strom.

`Planer.execute`, `drive_back` und `trim` ([`roboterarm_planning`](../src/roboterarm_planning/README.md)) halten 2 und 3 von selbst ein. `Looker.drive` ([`roboterarm_nachmessen`](../src/roboterarm_nachmessen/README.md)) prüft die Luft und sagt sie an. Nach dem Anheben und Wiegen meldet `Looker.frei_hier` den Arm wieder frei, sofern dort Luft ist.

## Regeln für den Roboter

- Kommt `arm/frei` 0,5 s lang nicht, gilt der Arm als nicht frei.
- Hat der Roboter zwei Arme an einem Schalter, müssen beide frei sein. Ein hängender Arm ist es auch mit eingeschalteten Motoren.
- Am HomeMY hört `pmu_bridge` zu (Parameter `arms_free_topics`). Was die Platine daraus macht, steht dort in `contracts/hardware/pmu-arms-hold.md`. Der [Haltetest](../tools/haltetest/README.md) ist an RS00 und RS02 bestanden (31.12.2026). Ausgeschaltet bleibt die Funktion trotzdem, bis alle sechs Bedingungen dort gezeigt sind, zuletzt am ganzen Roboter.

## Was die Meldung nicht weiß

- **Ein Hindernis, das niemand kennt.** Dazu gehört Glas. Stößt der Arm dagegen, endet „frei“ erst, wenn ein Motor mit 90 % drückt. Bei J2 ist das schon nach 0,3° so weit, bei J1 nach 1°, bei den anderen nach 2 bis 3°.
- **Jemand, der sich gegen den stehenden Arm lehnt.** Auch das fällt erst ab 90 % auf. Fällt genau dann der Rechner aus, hält der Arm dagegen.
- **Bewegt sich der Roboter gegen ein Hindernis,** während der Arm frei steht, weiß der Arm es nicht. Dafür sind Navigation und Bewegungssperre da.
