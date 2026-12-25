# MuJoCo für den Arm: Auftrag und Konzept

Stand: 21.12.2026, geschrieben auf `main` mit Commit 2446c72.

Dieses Dokument ist der Auftrag für einen KI-Agenten, der auf dem Linux-PC (Ubuntu 24.04, ROS 2 Jazzy) MuJoCo in Betrieb nimmt und den Arm damit simuliert. Es sagt, worum es geht, was zu tun ist, was nicht angefasst wird und woran die Arbeit gemessen wird. Lies es ganz, bevor du anfängst.

## Kurzfassung

- **Was:** MuJoCo kommt als zweite Physik in die Simulation des Arms. Zuerst der Arm allein, danach Greifer, Tisch und Gegenstände mit echter Kontaktphysik.
- **Warum:** Die heutige Attrappe rechnet jedes Gelenk für sich und greift nach festen Regeln. Ob ein Griff hält, rutscht oder kippt, kann sie nicht zeigen. MuJoCo kann das.
- **Wie:** Treiber, Wächter und CAN-Protokoll bleiben unverändert im Spiel. MuJoCo ersetzt nur, was hinter den simulierten Motoren passiert: Bewegung, Kontakt und Gegenstände.
- **Wahl:** Startargument `physik:=mujoco`. Ohne das Argument läuft alles wie heute mit der Attrappe.
- **Stufen und Aufwand:**
  - M0 Einrichten und Rauchtest: ½ Tag
  - M1 Arm: 3 bis 4 Tage
  - M2 Greifer und Gegenstände: 3 bis 5 Tage
  - M3 Einbindung in die Abläufe: 2 bis 3 Tage
  - M4 Auswertung: 1 bis 2 Tage
- **Nie:** echte Hardware. Kein Motor, kein Greifer-Servo, kein CAN-Adapter, kein USB-Adapter.

Schon geprüft, am 21.12.2026 auf einem Rechner mit 4 Kernen:

- MuJoCo 4.2.0 lädt das Arm-URDF nach zwei Anpassungen in 0,1 s.
- Die Haltemomente stimmen in 5 Stellungen auf unter 0,0001 Nm mit der Attrappe überein.
- 3 s Physik in Schritten zu 1 ms brauchen 0,04 s Rechenzeit.
- Das läuft unter Python 3.12 mit numpy 1.26.4 genauso wie mit numpy 2.

Das Skript dazu steht in Anhang A.

## 1. Sicherheit zuerst

Diese Regeln gehen allem anderen vor. Kannst du eine nicht einhalten, hörst du auf und fragst die Person.

1. **Keine echte Hardware.** Du sprichst keinen Motor, keinen Greifer-Servo, keinen CAN-Adapter und keinen USB-Adapter an.
   - Du startest nur `sim.launch.py` und die Startdateien mit `_sim` im Namen.
   - `lesen.launch.py` nur mit `sim:=true`, der Vorgabe.
2. **Strom und Adapter weg.**
   - Das Labornetzteil des Arms bleibt aus, solange du arbeitest.
   - Der CAN-Adapter und der USB-Adapter des Greifers stecken nicht am Rechner.
   - Prüfe das nur lesend:

     ```bash
     ip -brief link show type can
     ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
     ```

     Steckt etwas, sag es der Person und warte, bis es abgezogen ist.
3. **Eigene ROS-Domäne.** In jedem Terminal, bevor du etwas startest:

   ```bash
   export ROS_DOMAIN_ID=77
   export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
   ```

   Grund: Die Motor-Attrappe und eine spätere echte Brücke zum Bus nutzen dieselben Themen `to_can_bus` und `from_can_bus`. In derselben Domäne könnten Sollwerte aus der Simulation einen echten Motor erreichen.
4. **Vor jedem Start** zeigt `ros2 node list` keine fremden Knoten.
5. **Freigaben nur in der Simulation.** `arm/freigeben` und die Freigabe des Greifers gibst du nur an den Attrappen, von Hand oder über die Ablaufskripte. Sie gelten wie die Freigabe einer anwesenden Person, und nur deshalb, weil keine Hardware dran ist.
6. **Sicherheitsteile nicht ändern.** Das sind:
   - der Wächter in `src/roboterarm_robstride`
   - die Grenzen in `motoren.yaml`
   - die Verträge in `contracts/`
   - die Regler in `controllers.yaml`

   Findest du dort einen Fehler, beschreibst du ihn und fragst.

## 2. Worum es geht

### Der Arm

- **Gelenke und Motoren:** sechs Gelenke mit RobStride-Motoren. J1 bis J4 haben RS02, J5 und J6 RS00. J2 hat zusätzlich ein Getriebe 5:1.
- **Greifer:** 85 mm mit DYNAMIXEL XL330-M077-T. Der Servo treibt eine selbsthemmende Spindel Tr8×2 und ein Parallelgestänge.
- **Handkamera:** Orbbec Gemini 305.
- **Einsatz:** Beide Roboter, HomeMy und Amadeus, tragen denselben Arm.
- **Keine Bremse:** Der Arm hat keine Bremse und keine Dämpfung. Ohne Strom fällt er in die Hängestellung. Nur dann, siehe [`fallsicherheit.md`](fallsicherheit.md).

### Die Simulation heute

Die Kette für den Arm:

```text
MoveIt → arm_controller (Bahnregler) → ros2_control_node mit robstride_ros2 (MIT-Betrieb)
       → Thema arm_can/treiber → Wächter arm_waechter → Thema to_can_bus
       → Motor-Attrappe roboterarm_attrappe → Thema from_can_bus → Treiber
```

Weitere Teile:

- **Greifer:** Der Treiberknoten `greifer` (`homemy_gripper`) spricht über ein Pseudo-Terminal (`/tmp/roboterarm_greifer_attrappe`) mit dem Knoten `greifer_attrappe`. Der liest die Lage der Hand aus `sim/joint_states`.
- **Kameras:**
  - `gemini_attrappe` zeichnet das Wandbrett für die Kalibrierung.
  - `tiefe_attrappe` rechnet Tiefenbilder für das Nachmessen.
  - Beide lesen `sim/joint_states`, die Tiefe zusätzlich `sim/gegenstaende`.

**Die Motor-Attrappe (`FakeMotor`)** spricht das RobStride-Protokoll Rahmen für Rahmen:

- Betriebsarten und Fehlerbits.
- Ein Watchdog von 0,2 s (seit dem 24.12.2026 aus, siehe [`fallsicherheit.md`](fallsicherheit.md)).
- Die Momentgrenze `limit_torque` (0x700B).
- Das MIT-Gesetz `Moment = kp·(p_soll − p) + kd·(v_soll − v) + t_ff`, begrenzt auf die Momentgrenze.

**Das Armmodell der Attrappe (`FakeArm`)** rechnet jedes Gelenk für sich: Trägheit mal Beschleunigung gleich Motormoment plus Schwerkraftmoment minus Reibung.

- Die Massen sind Punktmassen aus `sim.yaml`.
- Die Anschläge liegen 5° hinter den Vertragsgrenzen.
- Kopplung zwischen den Gelenken fehlt.

**Die Greifer-Attrappe** hat drei Teile:

- `Servo` bildet die Steuertabelle des XL330 nach.
- `Greifer` bildet Spindel, Gestänge, Stromgrenze und Strommessung an der Versorgung nach.
- `Welt` hält die Gegenstände nach festen Regeln:
  - Ein Finger schiebt den Gegenstand zur Mitte.
  - Geklemmt geht er starr mit, solange `2·μ·F ≥ m·g` gilt, sonst fällt er.
  - Kippen, Drehen im Griff und echtes Rutschen gibt es nicht.

**Was sie schafft:** In `ablauf_greifen.py` mehrmals 10 von 10 Griffen. Am 19.12.2026 liefen alle sechs Ablaufprüfungen ohne Fehler.

**Was sie nicht zeigen kann:**

- ob ein Griff beim Anheben und Tragen wirklich hält
- Rutschen und Drehen im Griff
- Kippen beim Anschieben
- Stöße des Arms an Tisch und Körper
- den gekoppelten Fall ohne Strom. Im Rauchtest dreht sich J1 beim Fallen der anderen Gelenke mit, bis 4,3 rad/s. In der Attrappe bleibt J1 stehen.

### Warum MuJoCo

- MuJoCo rechnet Kontakt und Reibung schnell und genau.
- Gelenkreibung, Rotorträgheit und Anschläge sind eingebaut.
- Es läuft auf dem Prozessor ohne Grafikkarte, lädt URDF und hat Python-Anbindungen.

Isaac Sim wurde geprüft und vorerst verworfen. Es braucht eine RTX-Grafikkarte, und seine ros2_control-Anbindung ginge an unserem Treiber und Wächter vorbei.

## 3. Ziel und Abgrenzung

Ziele:

- **Z1:** Der Arm läuft in MuJoCo hinter der unveränderten CAN-Kette. Treiber, Wächter, Regler, MoveIt und die Ablaufskripte merken nur an der Physik einen Unterschied.
- **Z2:** Finger, Tisch und Gegenstände sind in MuJoCo, mit Reibung und Kontakt. Der Greifer-Treiber sieht denselben Servo am Pseudo-Terminal wie heute.
- **Z3:** Die Ablaufprüfungen bestehen mit `physik:=mujoco`, mindestens `ablauf_sim.py` und `ablauf_greifen.py`. Ein Bericht hält fest, was anders ist.
- **Z4:** Eine kurze Studie zu Greifkraft, Rutschgrenze und Empfindlichkeit gegen Reibwert und Masse.

Nicht dein Auftrag:

- Reinforcement Learning, Isaac oder eine Grafikkarte als Pflicht.
- Kamerabilder aus MuJoCo. Die Kamera-Attrappen bleiben, wie sie sind, und bekommen nur die wahren Lagen.
- Der zweite Arm, der Hub und die Fahrbasis.
- Änderungen an Treiber, Wächter, Verträgen, Grenzen, Reglern oder der MoveIt-Konfiguration.
- Die Attrappe ablösen. Sie bleibt Standard und bleibt erhalten. MuJoCo kommt dazu.

## 4. Bestand: was du lesen musst

Reihenfolge:

1. `AGENTS.md` und `CURRENT_STATE.md`: Regeln und Stand.
2. `docs/masterplan.md`: nur die Meilensteine A4, A7 und A9 und Abschnitt C.
3. `contracts/gelenke.md` und `contracts/zustaende.md`.
4. Dieses Dokument.

| Datei | Inhalt | Für dich |
| --- | --- | --- |
| `src/roboterarm_sim/roboterarm_sim/arm.py` | `FakeArm`, `Chain` | die Schnittstelle, die dein MuJoCo-Arm erfüllt |
| `src/roboterarm_sim/roboterarm_sim/motor.py` | `FakeMotor` | MIT-Gesetz, Betriebsarten, Watchdog, Momentgrenze. Bleibt, wie es ist. |
| `src/roboterarm_sim/roboterarm_sim/fake_bus_node.py` | Knoten `roboterarm_attrappe` | Themen und Dienste unter `sim/`, Physiktakt |
| `src/roboterarm_sim/config/sim.yaml` | Massen, Schwerpunkte, Reibung, Rotorträgheit, Anschläge, `physics_rate: 1000` | einzige Quelle dieser Werte |
| `src/roboterarm_sim/test/test_sim.py` | 33 Prüfungen der Attrappe | Vorlage für Prüfungen mit beiden Physiken |
| `src/roboterarm_robstride/config/motoren.yaml` | CAN-Kennungen, Motormodell, Übersetzung, Richtung, Grenzen, kp und kd, Momentgrenzen | nur lesen |
| `src/roboterarm_robstride/roboterarm_robstride/joints.py` | Umrechnung zwischen Motor und Gelenk | `joint_effort`, `motor_position` |
| `src/roboterarm_description/urdf/roboterarm.urdf.xacro` | Armmodell | Glieder, Achsen, Kollisionskörper, Greifpunkt |
| `src/roboterarm_description/meshes/visual/*.stl` | Netze, zusammen 75 000 Dreiecke | nur zum Ansehen |
| `src/roboterarm_greifer/roboterarm_greifer/attrappe.py` | `Servo`, `Greifer`, `Welt`, `Attrappe` | Servo und Spindel bleiben. `Welt` ersetzt du in M2. |
| `src/roboterarm_greifer/roboterarm_greifer/attrappe_node.py` | Knoten `greifer_attrappe` | Themen `sim/gegenstaende*`, `sim/greifer`, `sim/nutzlast` |
| `src/roboterarm_greifer/roboterarm_greifer/kinematik.py` | Gestänge, Öffnung, Kraft je Strom | Fingerlage aus dem Spindelweg |
| `src/roboterarm_greifer/config/greifer.yaml` | Greiferwerte und Annahmen der Attrappe: Steifigkeit 30 N/mm, μ 0,6, Massen | einzige Quelle |
| `src/roboterarm_planning/config/pruefszene.yaml` | Tisch und Maße der Gegenstände | Tisch und Gegenstände für MuJoCo |
| `src/roboterarm_planning/roboterarm_planning/szene.py` | Kollisionsszene der Planung im Rahmen `arm_base_link` | Boden, Tisch und Körper als Quader |
| `src/roboterarm_bringup/launch/` | `sim.launch.py` und die `*_sim.launch.py` | hier kommt `physik` dazu |
| `src/roboterarm_bringup/test/ablauf_*.py` | Ablaufprüfungen | Abnahme in M1 und M3 |
| HomeMy-Repo, `hardware/gripper/85mm-xl330/` | CAD des Greifers als STEP, Skripte | Maße von Pads und Fingern, nur lesen |

### Die Schnittstelle von `FakeArm`

Dein MuJoCo-Arm bietet genau das, was `FakeArm` bietet. Am einfachsten erbt er von `FakeArm` und ersetzt nur `__init__` (Modell bauen) und `step`.

- **Bau:** `FakeArm(config, urdf_xml, sim, start=None)` und `FakeArm.from_files(...)`.
- **Zustand:**
  - `joints` und `motors`: Liste der `FakeMotor`.
  - `q` und `qd`: numpy, Gelenkseite, rad und rad/s.
  - `payload`: kg am Greifpunkt.
  - `zero_error`, `bus_connected`, `time`, `stops`.
- **Methoden:**
  - `handle(frame)` gibt eine Liste von Rahmen zurück.
  - `step(dt)` gibt eine Liste von Rahmen zurück.
  - `set_power(on)`, `set_fault(joint_name, bits)`, `counts()`, `modes()`.
  - `gravity_and_inertia()` ist für deine Prüfungen nützlich.

So läuft `FakeArm.step(dt)`. Die Schritte 1, 2, 5 und 6 übernimmst du unverändert:

1. `time += dt`, dann `motor.tick(time)` je Motor (Watchdog).
2. `motor.torque = motor.drive_torque()`. Das Gelenkmoment ist `joint.joint_effort(motor.torque)`.
3. Bewegung integrieren. *Das macht künftig MuJoCo.*
4. An den Anschlägen festhalten. *Künftig die Gelenkbereiche in MuJoCo.*
5. `_sync_motors()` setzt Motorwinkel und Motordrehzahl aus `q`, `qd` und `zero_error`.
6. Rahmen zurückgeben, nur wenn `bus_connected` gilt.

### Themen und Dienste unter `sim/`

Sie bleiben in Namen und Format gleich, auch mit MuJoCo.

| Name | Art | Von | Inhalt |
| --- | --- | --- | --- |
| `sim/joint_states` | Thema, 20 Hz | Motor-Attrappe | wahre Gelenkwinkel, -drehzahlen, -momente |
| `sim/zustand` | Thema, gehalten, 2 Hz | Motor-Attrappe | JSON: Strom, Bus, Betriebsart, Momentgrenze, Zähler, Alter der Rahmen |
| `sim/strom` | Dienst `SetBool` | Motor-Attrappe | Motorstrom ein oder aus |
| `sim/bus` | Dienst `SetBool` | Motor-Attrappe | Bus verbunden oder getrennt |
| `sim/nutzlast` | Thema `Float64` | Greifer-Attrappe → Motor-Attrappe | Masse am Greifpunkt |
| `sim/gegenstaende_setzen` | Thema, JSON | Prüfskript | `[Art, Name, x, y, Drehung]` je Gegenstand, auf Wunsch dahinter Unterkante (null: auf dem Tisch) und Masse in kg |
| `sim/gegenstaende` | Thema, gehalten, JSON | Greifer-Attrappe | `[Art, Name, x, y, Drehung, Unterkante]` je Gegenstand |
| `sim/greifer` | Thema, JSON | Greifer-Attrappe | Wahrheit für Prüfungen |
| `sim/greifer/verlieren` | Dienst `Trigger` | Greifer-Attrappe | der gehaltene Gegenstand rutscht heraus |

## 5. Zielbild

### Ein eigenes Paket

Neu ist das Paket `src/roboterarm_mujoco` (ament_python). Es hängt von `roboterarm_sim`, `roboterarm_robstride` und `roboterarm_greifer` ab, nie umgekehrt. Damit bleibt `roboterarm_sim` frei von MuJoCo.

Alles baut weiter auch auf dem Jetson mit ROS 2 Humble und Python 3.10. Dort lässt sich MuJoCo 4.2 nicht installieren, es braucht Python 3.11 oder neuer.

Vorgeschlagene Module:

- **`modell.py`** baut das MJCF zur Laufzeit. Quellen:
  - `robot_description` (URDF aus xacro)
  - `sim.yaml`
  - ab M2 `greifer.yaml` mit `kinematik.py`, `pruefszene.yaml` und die Quader aus `szene.py`

  Ergebnis ist ein `MjModel`. Im Repo liegt keine erzeugte Datei.
- **`arm.py`:** `MujocoArm(FakeArm)`, gleiche Schnittstelle, `step` über MuJoCo.
- **`greifer.py`** (M2): Fingerantrieb und Fingerkraft zwischen der Spindel des `Greifer` und MuJoCo, dazu Gegenstände setzen, melden und verlieren.
- **`welt_node.py`** (M3): ein Knoten mit einem MuJoCo-Modell für Arm, Finger, Tisch und Gegenstände. Er bedient die CAN-Themen wie die Motor-Attrappe und das Pseudo-Terminal wie die Greifer-Attrappe. Zwei Prozesse können sich kein MuJoCo-Modell teilen, deshalb ein Knoten.
- **`config/mujoco.yaml`:** nur neue Werte, zum Beispiel:
  - Trägheitstensoren
  - Kontaktwerte
  - Padmaße
  - Fingermassen
  - Reibwert am Tisch

  Jeder Wert trägt den Vermerk „gemessen“ oder „Annahme“.

### Wahl der Physik

- **Startargument:** `physik` mit `attrappe` (Vorgabe) oder `mujoco`, in `sim.launch.py`. Die `*_sim.launch.py` reichen es durch: `greifen_sim` → `nachmessen_sim` → `planung_sim` → `sim`, und `kalibrierung_sim` → `sim`.
- **M1:** In `fake_bus_node.py` kommt nur ein kleiner Haken dazu:
  - Die Armklasse wird ein Klassenattribut `ARM = FakeArm`. Das `__init__` baut `self.ARM(...)` statt `FakeArm(...)`.
  - `main()` nimmt die Knotenklasse als Argument.
  - `roboterarm_mujoco` bringt `class MujocoBusNode(FakeBusNode): ARM = MujocoArm` und ein eigenes Programm, zum Beispiel `attrappe_mujoco`.
  - Die Startdatei wählt je nach `physik` das Programm.
- **Kein stiller Rückfall:** Mit `physik:=mujoco` und fehlendem MuJoCo bricht der Knoten mit klarer Meldung ab. Er fällt nie still auf die Attrappe zurück.

### Eine Quelle je Wert

- **Das MIT-Gesetz bleibt in `FakeMotor.drive_torque()`.** MuJoCo bekommt nur das fertige Gelenkmoment, über einen `motor`-Steller mit Übersetzung 1 oder über `qfrc_applied`. Ein eigenes Regelgesetz in MuJoCo gibt es nicht. Momentgrenze, Betriebsarten, Watchdog und MIT-Gesetz sind genau das, was die Treiberkette prüft. Doppelt geschrieben würden sie auseinanderlaufen.
- **Feste Werte liest du aus der Quelle:**
  - Massen und Reibung aus `sim.yaml`
  - Grenzen aus `motoren.yaml` über `joints.load`
  - Greiferwerte aus `greifer.yaml`
  - Geometrie aus dem URDF

  Abschreiben ist verboten.

### Bild im Betrieb mit MuJoCo (nach M3)

```mermaid
flowchart LR
  T[Treiber robstride_ros2] -->|arm_can/treiber| W[Wächter]
  W -->|to_can_bus| N
  N -->|from_can_bus| T
  G[Greifer-Treiber homemy_gripper] <-->|Pseudo-Terminal| N
  subgraph N[welt_node]
    M[6 × FakeMotor] --> P[MuJoCo: Arm, Finger, Tisch, Gegenstände]
    S[Servo + Spindel aus attrappe.py] --> P
  end
  N -->|sim/joint_states, sim/gegenstaende| K[Kamera-Attrappen]
```

## 6. Stufen

### M0: Einrichten und Rauchtest (½ Tag)

Rechner prüfen:

```bash
lsb_release -ds
```

```bash
python3 --version
```

```bash
source /opt/ros/jazzy/setup.bash && echo $ROS_DISTRO
```

```bash
python3 -c "import numpy; print(numpy.__version__)"
```

Erwartet: Ubuntu 24.04, Python 3.12, `jazzy`, numpy 1.26.x.

Die Pakete des Arms müssen bauen. Ihre Abhängigkeiten stehen in den `package.xml`. Hole sie mit rosdep, im Wurzelverzeichnis des Workspace:

```bash
rosdep install --from-paths src --ignore-src -y
```

Fehlt der Treiber danach, installierst du ihn von Hand, wie in `src/roboterarm_bringup/README.md`:

```bash
sudo apt install ros-$ROS_DISTRO-robstride-ros2-control
```

MuJoCo installieren, in einer virtuellen Umgebung, die auch ROS sieht:

```bash
python3 -m venv --system-site-packages ~/venvs/mujoco
```

```bash
source ~/venvs/mujoco/bin/activate && pip install "mujoco==4.2.0" "numpy<2"
```

```bash
python3 -c "import mujoco, numpy; print(mujoco.__version__, numpy.__version__)"
```

Erwartet: `4.2.0 1.26.4`.

- **numpy bleibt bei 1.26.** cv_bridge und OpenCV aus apt sind gegen numpy 1 gebaut und brechen mit numpy 2.
- **Bauen aus der Umgebung heraus**, damit die Programme die Umgebung nutzen:

  ```bash
  python3 -m colcon build --symlink-install
  ```

  Prüfe danach die erste Zeile eines Programms. Sie muss auf `~/venvs/mujoco/bin/python3` zeigen, zum Beispiel:

  ```bash
  head -1 install/roboterarm_sim/lib/roboterarm_sim/attrappe
  ```
- **Klappt das nicht**, nimm diesen Ausweg und halte ihn im Bericht fest:

  ```bash
  export PYTHONPATH=$HOME/venvs/mujoco/lib/python3.12/site-packages:$PYTHONPATH
  ```

Dann den Rauchtest aus Anhang A laufen lassen.

**Fertig, wenn:**

- Der Rauchtest zeigt in allen Stellungen `Abw. max 0.0000 Nm`.
- Der Echtzeitfaktor deines Rechners steht im Bericht.

### M1: Arm in MuJoCo hinter der CAN-Attrappe (3 bis 4 Tage)

Aufgaben:

1. **Paket anlegen:** `roboterarm_mujoco`. Die `package.xml` nennt `roboterarm_sim`, `roboterarm_robstride` und `roboterarm_greifer`. MuJoCo hat keinen rosdep-Schlüssel, die README des Pakets nennt die Installation mit pip.
2. **`modell.py`: URDF zu MJCF.**
   - **Netzpfade:** `package://roboterarm_description/meshes/visual/x.stl` zeigt auf das Share-Verzeichnis (`ament_index_python`). MuJoCo kennt `package://` nicht.
   - **Netze nur zum Ansehen** (`contype="0" conaffinity="0"`). Kontakt rechnen nur die Quader und Zylinder aus dem URDF. 75 000 Dreiecke taugen nicht für Kontakt.
   - **Massen:** Masse und Schwerpunkt je Glied aus `sim.yaml`.
     - Der Trägheitstensor ist eine Annahme, zum Beispiel aus den Kollisionskörpern mit gleichmäßiger Dichte, skaliert auf die Masse. Er gehört nach `mujoco.yaml`.
     - Die Attrappe kennt nur Punktmassen.
     - Das URDF hat keine Massen. Ohne sie bricht MuJoCo mit „mass and inertia of moving bodies must be larger than mjMINVAL“ ab.
   - **Gelenke:**
     - `armature = rotor_inertia · i²`
     - `damping = viscous · i²`
     - `frictionloss = coulomb · i`, bei einem Zusatzgetriebe plus `gearbox_coulomb`
     - `range` = Vertragsgrenze ± `hard_stop_margin_deg`

     Dabei ist `i` die Übersetzung aus `motoren.yaml`.
   - **Optionen:**
     - `timestep = 1 / physics_rate` (1 ms)
     - `integrator = implicitfast`
     - Schwerkraft aus `sim.yaml`
   - **Fester Rahmen:** `fusestatic="false"`, damit `arm_grasp_point`, `arm_finger_tip` und `arm_camera_nominal` als Körper erhalten bleiben.
   - **Eigenkontakte:**
     - `arm_base_link` hängt fest an der Welt. MuJoCo filtert dann seinen Kontakt mit `arm_link1` nicht, und das Paar berührt sich in jeder Stellung (Rauchtest). Es braucht ein `<exclude>`.
     - Prüfe alle anderen Paare über viele zufällige Stellungen innerhalb der Grenzen. Begründe jeden Ausschluss im Code.
   - **Lage:** Die Welt von MuJoCo ist der Rahmen `arm_base_link`, wie in `szene.py`. Der Fuß von J1 liegt im Ursprung.
3. **`arm.py`: `MujocoArm(FakeArm)`.**
   - `step(dt)` folgt den sechs Schritten aus Abschnitt 4. Schritt 3 heißt: Gelenkmomente setzen, `mj_step`, dann `q` und `qd` lesen.
   - Ist `dt` größer als der Zeitschritt, rechnest du mehrere Teilschritte.
   - Die Nutzlast `payload` wirkt als Masse am Greifpunkt, etwa als Körper mit änderbarer Masse oder als Kraft. Prüfung: Haltemomente mit 0,85 kg gleich denen der Attrappe.
   - **Strom aus, Fehler oder Bus getrennt:** Die Motoren geben kein Moment ab, und der Arm fällt gekoppelt.
4. **Haken in `fake_bus_node.py` und Programm `attrappe_mujoco`** wie in Abschnitt 5. Sonst nichts an diesem Knoten.
5. **Startdateien:** Argument `physik` wie in Abschnitt 5.
6. **Prüfungen** in `src/roboterarm_mujoco/test/`. Jede beginnt mit `pytest.importorskip('mujoco')`, damit der Jetson grün bleibt.
   - **T1 Kinematik:** Die Lagen der Glieder aus MuJoCo (`xpos`, `xmat`) gleichen `Chain.frames` der Attrappe in 20 zufälligen Stellungen auf 1e-6 m.
   - **T2 Haltemomente:** `qfrc_bias` bei `qvel = 0` ist gleich minus `gravity_and_inertia()[0]`, auf 1e-3 Nm, in 20 Stellungen, ohne und mit 0,85 kg Nutzlast.
   - **T3 Attrappen-Prüfungen mit beiden Physiken:**
     - `test_sim.py` läuft mit einer Physik-Auswahl als Fixture.
     - Prüfungen, die auf entkoppelten Gelenken beruhen, bekommen für MuJoCo eine Prüfung der Eigenschaft, etwa „liegt nach 3 s still innerhalb der Anschläge“. Liste sie im Bericht.
     - An den Prüfungen der Attrappe änderst du nichts.
   - **T4 Ruhe und Fall:**
     - Mit Freigabe in „Bereit“ 10 s halten: höchstens 0,5° Abweichung, kein Schwingen (Effektivwert der Drehzahl unter 0,01 rad/s).
     - Ohne Strom: innerhalb von 5 s in Ruhe innerhalb der Anschläge. Die höchste Drehzahl je Gelenk steht im Bericht.
   - **T5 Ablauf:** `ablauf_sim.py` besteht ganz mit `physik:=mujoco`. Vergleiche die Messwerte mit der Tabelle in `src/roboterarm_bringup/README.md`.

**Fertig, wenn** T1 bis T5 bestehen und ohne `physik` alles wie vorher grün ist.

### M2: Greifer, Tisch und Gegenstände (3 bis 5 Tage)

Ziel: Greifen mit echtem Kontakt.

**Szene:**

- Boden, Tisch und Körper des Roboters als feste Quader, genommen aus `roboterarm_planning.szene.load()`. Dann stimmen Planung und Physik überein.
- Auf `main` ist das noch die Prüfszene. Nach A9 kommt dort das Körpermodell des Roboters heraus, in derselben Form.

**Gegenstände:**

| Gegenstand | Form | Maße | Masse |
| --- | --- | --- | --- |
| Dose | Zylinder | Ø 65 mm, Höhe 115 mm | 0,40 kg |
| Becher | Zylinder | Ø 65 mm, Höhe 95 mm | 0,25 kg |
| Schachtel | Quader | 60 × 40 × 100 mm | 0,20 kg |

Jeder Gegenstand hat ein freies Gelenk. Maße aus `pruefszene.yaml`, Massen aus `greifer.yaml`.

**Finger:**

- Zwei Fingerkörper an `arm_link6`. Die Backenachse ist y des Rahmens `arm_grasp_point`, die Anfahrrichtung z.
- Jeder Finger gleitet auf einem Schiebegelenk quer.
- **Bogen:** Die Fingerspitzen heben sich beim Öffnen auf einem Bogen, über den ganzen Weg um 10,5 mm. `kinematik.pad_shift(s)` gibt die Lage der Padmitte.
  - Bilde das nach: ein zweites Schiebegelenk in z, über ein Polynom an das Quergelenk gekoppelt (MuJoCo `equality joint` mit `polycoef`).
  - Oder lass es weg und halte den Fehler im Bericht fest. Bei 65 mm Öffnung sind es 3,5 mm.
- **Pads:** 36 mm lang (`PAD_Z0` bis `PAD_Z1`). Die Breite kommt aus dem CAD.

**Antrieb:**

- Die Spindel hemmt selbst. Ein Gegenstand kann die Finger nicht aufdrücken.
- Je Finger ein Positionssteller (`position`):
  - Ziel ist die Fingerlage aus dem Spindelweg `Greifer.s()`.
  - Die Steifigkeit ist `steifigkeit_n_mm` aus `greifer.yaml` (30 N/mm = 30 000 N/m), mit Dämpfung gegen Schwingen.
  - Die Fingerkraft ist dann die Kraft des Stellers.
- Beide Finger fahren dasselbe Ziel, aber jeder für sich nachgiebig. So schiebt zuerst ein Finger einen Gegenstand, der nicht mittig steht, wie am echten Greifer.
- **Ersatzmasse:** Die Fingergelenke brauchen eine Armatur als Ersatzmasse des Antriebs. Sonst wird die steife Feder bei 1 ms instabil. Ziel: Eigenfrequenz mal Zeitschritt unter 0,5.

**Servo und Spindel bleiben in Python:**

- Das sind `Servo` (Pseudo-Terminal, Steuertabelle) und `Greifer.step()` (Geschwindigkeit, Stromgrenze, Strom an der Versorgung).
- Ersetzt wird nur die Quelle der Kraft: `finger_force(s)` nimmt die Kraft aus MuJoCo. Für einen gedachten Weg `s` rechnest du sie über die Steifigkeit hoch.
- Vorschlag: `MujocoGreifer(Greifer)` überschreibt `finger_force` und `need`. `contact_width` braucht es dann nicht mehr.

**Reibung und Kontakt:**

- **Reibwerte:**
  - Pad gegen Gegenstand: `reibwert` aus `greifer.yaml`, 0,6.
  - Gegenstand gegen Tisch: Annahme 0,4, neu in `mujoco.yaml`.
- **Vorrang:** MuJoCo nimmt bei zwei Körpern den größeren Reibwert. Der Vorgabewert eines Körpers ist 1,0. Setze die Reibung der Pads deshalb mit `priority` oder mit `<pair>` fest, sonst greifen die Pads mit 1,0 statt 0,6.
- **Kontaktart:**
  - `condim="4"` an den Pads, damit sich Gegenstände im Griff nicht um die Kontaktnormale drehen. Die Drehreibung ist eine Annahme, etwa 0,005 m.
  - `cone="elliptic"` und `impratio="10"` gegen schleichendes Rutschen.
  - `noslip_iterations` nur, wenn das Schleichen bleibt. Halte fest, was du nimmst.
- **Härte:** Kontakte eher hart (`solref` zwischen 0,002 und 0,01 s). Die Nachgiebigkeit sitzt schon im Fingersteller, doppelt wäre sie zu weich. Die Zeitkonstante bleibt mindestens doppelt so groß wie der Zeitschritt.
- **Zeitschritt:** Braucht der Kontakt 0,5 ms, rechnest du zwei Teilschritte je Schritt des Busses.

**Prüfungen ohne ROS:**

- **T6 Halten:** Dose mit 20 N je Finger, 30 mm angehoben, 10 s gehalten: unter 1 mm Rutschen, unter 2° Drehung.
- **T7 Rutschgrenze:**
  - Mindestkraft je Finger nach Regel: `m·g / (2·μ)`, für die Dose 3,27 N.
  - Mit dem 1,5-fachen hält sie, mit dem 0,5-fachen rutscht sie.
  - Die gefundene Grenze steht im Bericht. 20 % Abweichung von der Regel sind in Ordnung.
- **T8 Schieben:** Die Dose steht 15 mm neben der Mitte. Ein Finger schiebt sie beim Schließen zur Mitte, sie kippt nicht.
- **T9 Leer:** Ohne Gegenstand schließen die Finger bis zum Anschlag der Pads (`S_MIN_MECH`). Der Treiber meldet „leer“ (Öffnung höchstens 1,5 mm).
- **T10 Gleich:** Zwei Läufe mit gleichem Start enden auf 1e-9 gleich.
- **T11 Strom:** Der Strom, den der Servo bei 20 N meldet, liegt auf 10 % bei dem der Regel-Attrappe.

### M3: Einbindung in Startdateien und Abläufe (2 bis 3 Tage)

**`welt_node.py`:**

- Ein Knoten mit einem MuJoCo-Modell für Arm, Finger, Tisch und Gegenstände.
- Er bedient die CAN-Themen wie die Motor-Attrappe und das Pseudo-Terminal wie die Greifer-Attrappe.
- Er gibt dieselben Themen unter `sim/` heraus.
- Code von `FakeBusNode` und `GreiferAttrappeNode` nimmst du über Vererbung oder Import, nicht als Kopie.

**Themen und Dienste mit MuJoCo:**

- **Lage des Greifpunkts:** kommt aus derselben Physik, nicht über `sim/joint_states`.
- **`sim/nutzlast`:** gilt mit MuJoCo nicht. Der Gegenstand hängt wirklich an den Fingern und darf nicht doppelt zählen.
- **`sim/gegenstaende`:**
  - Das Format bleibt `[Art, Name, x, y, Drehung, Unterkante]`. Die Tiefen-Attrappe liest es so.
  - Kippt ein Gegenstand, kann das Format das nicht ausdrücken. Gib die volle Lage zusätzlich auf einem neuen Thema `sim/gegenstaende_lage` heraus.
- **`sim/greifer/verlieren`:** Der Gegenstand rutscht wirklich heraus, zum Beispiel weil die Padreibung für 0,2 s auf null geht. Der Greifer-Treiber muss „verloren“ selbst erkennen.

**Startdateien:**

- Mit `physik:=mujoco` startet `welt_node` statt `attrappe` und `greifer_attrappe`, am Pfad aus `greifer_geraet`.
- **Ansicht, freiwillig:** `ansicht:=true` öffnet den passiven Viewer (`mujoco.viewer.launch_passive`). Das geht nur mit Bildschirm, nie in Prüfungen.

**Abnahme:**

- **T12:** `ablauf_sim.py` besteht mit `physik:=mujoco`.
- **T13:** `ablauf_greifen.py` schafft 10 von 10 Griffen und beide Fehlerfälle mit `physik:=mujoco`. Die Regel-Attrappe schafft 10 von 10.
- **T14:** `ablauf_planung.py` und `ablauf_nachmessen.py` bestehen mit `physik:=mujoco`.
- **T15 Echtzeit:**
  - Mit Arm, Greifer, Tisch und drei Gegenständen rechnet die Physik allein auf deinem Rechner mindestens dreimal so schnell wie die Echtzeit, also unter 3,3 ms je Reglertakt.
  - Sonst hängt der Gleichtakt an der Physik, und die ganze Simulation läuft langsamer als Echtzeit.
- **T16 Vorgabe:** Alle Ablaufprüfungen ohne `physik` bestehen wie vorher.

### M4: Auswertung (1 bis 2 Tage)

Bericht in `docs/mujoco_bericht.md`:

- **Greifkraft:** Für Dose, Becher und Schachtel die kleinste Kraft je Finger, die hält, beim Anheben und beim Tragen wie in `ablauf_greifen.py`, verglichen mit der Regel `2·μ·F ≥ m·g`.
- **Empfindlichkeit:**
  - Reibwert 0,4, 0,6 und 0,8
  - Masse ±30 %
  - Steifigkeit 15, 30 und 60 N/mm

  Hält die Vorgabe von 20 N je Finger alles mit Reserve?
- **Unterschiede zur Attrappe:** Wo liegt sie falsch, beim Fallen, bei der Kopplung, beim Schieben?
- **Empfehlungen:** Welche Werte, jeweils mit „Annahme“ oder „gemessen“? Was am echten Greifer in den Stufen G2 bis G5 gemessen werden soll.
- Offene Probleme.

## 7. Abnahme auf einen Blick

| Nr. | Stufe | Prüfung | Grenze |
| --- | --- | --- | --- |
| T1 | M1 | Lage der Glieder gleich der Attrappe | 1e-6 m |
| T2 | M1 | Haltemomente gleich der Attrappe, mit und ohne 0,85 kg | 1e-3 Nm |
| T3 | M1 | `test_sim.py` mit beiden Physiken | alle bestanden, Abweichungen begründet |
| T4 | M1 | Halten in „Bereit“ und Fall ohne Strom | 0,5°, kein Schwingen, Ruhe nach 5 s |
| T5 | M1 | `ablauf_sim.py` mit MuJoCo | alle Schritte bestanden |
| T6 | M2 | Dose mit 20 N halten | unter 1 mm, unter 2° |
| T7 | M2 | Rutschgrenze | Regel ±20 % |
| T8 | M2 | Schieben zur Mitte | kein Kippen |
| T9 | M2 | Leer schließen | Treiber meldet leer |
| T10 | M2 | Gleiche Läufe | 1e-9 |
| T11 | M2 | Strom bei 20 N | ±10 % zur Regel-Attrappe |
| T12 | M3 | `ablauf_sim.py` mit `welt_node` | bestanden |
| T13 | M3 | `ablauf_greifen.py` | 10 von 10, beide Fehlerfälle |
| T14 | M3 | `ablauf_planung.py`, `ablauf_nachmessen.py` | bestanden |
| T15 | M3 | Echtzeitfaktor ganze Szene | mindestens 3 |
| T16 | M3 | alles ohne `physik` | wie vorher |

## 8. Regeln für die Arbeit

**Zweige und Commits:**

- Je Stufe ein Zweig von `main`: `mujoco/m1-arm`, `mujoco/m2-greifer`, `mujoco/m3-ablaeufe`.
- Kein Push nach `main`. Ein Zweig kommt erst nach Zustimmung der Person nach `main`, als Vorspulen ohne Zusammenführungscommit.
- Commit-Nachrichten auf Deutsch mit der Stufe, zum Beispiel „MuJoCo M1: Arm hinter der CAN-Attrappe“. Ein Thema je Commit.

**Vor jedem Commit:**

- `colcon build`, `colcon test` und `colcon test-result --verbose` ohne Fehler.
- In M1 und M3 zusätzlich die betroffenen Ablaufprüfungen.

**Beim Laufen:**

- Während einer Ablaufprüfung läuft nichts Rechenlastiges daneben. Die Simulation hängt an der Uhr. Last daneben erzeugt Fehlschläge, die nichts mit deiner Änderung zu tun haben.
- Lösche alte Ausgabedateien vor jedem Lauf, damit kein alter Bericht als neuer gilt.

**Was ins Repo kommt:**

- Dokumentation und Kommentare auf Deutsch, in einfachen Sätzen, wie im übrigen Repo.
- Keine erzeugten Dateien: kein MJCF, keine Protokolle, keine Videos, keine ROS-Bags. Bilder nur klein und nur, wenn sie etwas erklären.
- Keine neue Pflicht-Abhängigkeit für den Weg ohne MuJoCo. `import mujoco` steht nur in `roboterarm_mujoco`, und kein Modul des Standardwegs lädt es.
- Was der Standardweg lädt, bleibt Python 3.10. Kein `typing.Self`, kein `tomllib`.

**Fragen, bevor du änderst:**

- Verträge
- Werte in `motoren.yaml`, `sim.yaml`, `greifer.yaml`. Neue Schlüssel sind erlaubt, alte Werte bleiben.
- Code von Treiber und Wächter
- die Taktschleifen der Attrappen

**Wenn etwas nicht geht:**

- Halt an, beschreib es und schlag etwas vor.
- Kein Umweg, der eine Prüfung schwächt.
- Eine Prüfung wird nie übersprungen, abgeschaltet oder gelockert, um grün zu werden.

## 9. Abstimmung mit dem Gleichtakt

Seit dem 21.12.2026 läuft die Simulation im Gleichtakt (`roboterarm_sim/takt.py`, Startargument `gleichtakt`, Vorgabe an). So läuft er:
- Die Motor-Attrappe gibt die Uhr vor (`/clock`).
- Je Reglertakt rechnet sie zehn Schritte zu 1 ms mit `arm.step(dt)`.
- Danach wartet sie, bis jeder Motor in Run seinen nächsten Sollwert hat.
- Alle Knoten laufen mit `use_sim_time`. Ausnahmen sind der Wächter, der Greifer-Treiber und die Greifer-Attrappe, sie laufen nach der Wanduhr. Einzelheiten stehen in `src/roboterarm_sim/README.md`.

Für dich heißt das:

- **M1 passt ohne Änderung:** `MujocoArm` passt in die Gleichtakt-Schleife. Sie ruft nur `step(dt)` und liest `motors`, `q` und `qd`.
- **Keine eigene Uhr:** Deine Physik steckt in Klassen mit `step(dt)`. Nichts darin schläft oder liest die Wanduhr.
- **`fake_bus_node.py`:** Dort kommt nur der Haken aus Abschnitt 5 dazu. Gleichtakt-Schleife, Taktgeber und Fäden fasst du nicht an.
- **`welt_node` (M3):**
  - Der Greifer kommt in denselben Takt. Die Servo-Attrappe am Pseudo-Terminal antwortet weiter sofort. Nur ihre Mechanik (`Greifer.step`) rechnet dann im Takt der Attrappe statt im eigenen Faden nach der Wanduhr.
  - Der Greifer-Treiber bleibt bei der Wanduhr. Läuft die Simulation langsamer als Echtzeit, schließt er im Verhältnis schneller. Halte im Bericht fest, ob das die Abläufe stört.
- **Prüfskripte:** Sie warten über `roboterarm_sim.uhr` in Simulationszeit. Neue Skripte machen es genauso.
- **Startargumente:** `physik` gehört dir. `gleichtakt` gibt es schon.

## 10. Fallstricke

Gefunden im Rauchtest oder sicher zu erwarten:

1. **`package://`:** MuJoCo kennt keine `package://`-Pfade. Ersetzen.
2. **Fehlende Massen:** Das URDF hat keine Massen, MuJoCo bricht ab. Massen aus `sim.yaml` ergänzen.
3. **Fuß an der Welt:** `arm_base_link` hängt fest an der Welt. Sein Kontakt mit `arm_link1` wird nicht gefiltert, ein `<exclude>` muss her.
4. **Feste Gelenke:** Ohne `fusestatic="false"` verschmilzt MuJoCo die festen Rahmen, und ihre Namen sind weg.
5. **Weiche Anschläge:** Gelenkbereiche sind in MuJoCo weich (`solref`, `solimp`). Unter Last geht ein Gelenk etwas über den Anschlag. Prüfe das gegen die 5°.
6. **Kopplung beim Fall:** Ohne Strom fällt der Arm anders als in der Attrappe. Im Rauchtest aus J1 −60°, J2 60°, J3 60°, J4 60°, J5 90°, J6 0°, nach 3 s:

   | | J1 | J2 | J3 | J4 | J5 | J6 |
   | --- | --- | --- | --- | --- | --- | --- |
   | MuJoCo, Endlage | −58,9° | −3,3° | 64,4° | 3,7° | 91,4° | −7,6° |
   | MuJoCo, höchste Drehzahl | 4,3 rad/s | 3,6 rad/s | 4,9 rad/s | 8,5 rad/s | 1,1 rad/s | 2,3 rad/s |
   | Attrappe, Endlage | −60,0° | −5,0° | 153,1° | −8,4° | 96,3° | 11,3° |
   | Attrappe, höchste Drehzahl | 0 rad/s | 3,0 rad/s | 8,1 rad/s | 4,4 rad/s | 1,0 rad/s | 4,1 rad/s |

   Prüfungen zum Fall prüfen deshalb Eigenschaften, nicht die Zahlen der Attrappe.
7. **Übersetzung von J2:** Bei 5:1 ist das Gelenkmoment das Motormoment mal 5, die Armatur das Rotormoment mal 25. Mit falscher Potenz ist J2 25-mal zu leicht oder zu schwer.
8. **Richtung und Nullpunktfehler:** nur über `joints.py` und `_sync_motors()`. Nie Motorwinkel in MuJoCo setzen.
9. **numpy 2** bricht ROS-Pakete aus apt (cv_bridge, OpenCV). Bei numpy 1.26 bleiben.
10. **MuJoCo 4.2** braucht Python 3.11 oder neuer. Auf dem Jetson (Humble, 3.10) geht es nicht. Das Paket muss dort trotzdem bauen.
11. **Viewer:** Er braucht einen Bildschirm. Prüfungen laufen immer ohne Bild.
12. **Ein Modell, ein Prozess:** Arm und Gegenstände gehören in einen Prozess (M3).
13. **Gegenstände kippen:** Die Regel-Welt schiebt Gegenstände nur. MuJoCo lässt sie kippen, und Tiefen-Attrappe und Abläufe nehmen stehende Gegenstände an. Kippen meldest du als Befund. Du versteckst es nicht.
14. **Takt:**
    - Im Gleichtakt wartet die Physik auf die Sollwerte. Ist MuJoCo langsamer als Echtzeit, läuft alles gemeinsam langsamer statt falsch.
    - Miss den Echtzeitfaktor trotzdem früh (`sim/zustand`, `takt.echtzeit`). Unter etwa 0,3 werden die Abläufe zäh.
15. **MIT-Gesetz außerhalb von MuJoCo:** Es wird explizit gerechnet und ist bei 1 ms mit kp und kd aus `motoren.yaml` stabil. Bei 500 Hz wurde J5 in der Attrappe instabil. Den Zeitschritt nicht vergrößern.
16. **Reibwerte mischen:** MuJoCo nimmt den größeren der beiden Reibwerte, der Vorgabewert ist 1,0. Siehe M2.
17. **Version:** MuJoCo 4.2.0 erschien am 16.12.2026. Klemmt etwas, die Vorgängerin 4.1.0 vom 01.12.2026 probieren. Die gewählte Fassung steht in der README des Pakets.

## 11. Annahmen, die später gemessen werden

Diese Werte sind nicht gemessen. Ergebnisse, die von ihnen abhängen, sagen das.

- **Gliedmassen:** Gewogen sind nur die Summen ab J1 (2,50 kg), ab J2 (2,07 kg) und ab J3 (1,57 kg). Die Aufteilung und die Schwerpunkte sind geschätzt.
- **Trägheitstensoren:** keine gemessen.
- **Motorreibung und Rotorträgheit:** geschätzt.
- **Greifer:** Padsteifigkeit 30 N/mm, Reibwert 0,6, Massen der Gegenstände. Alles Annahmen.

Neues in `mujoco.yaml` bekommt den Vermerk „Annahme“, bis es gemessen ist.

## 12. Was du berichtest

Nach jeder Stufe ein Abschnitt in `docs/mujoco_bericht.md`:

- was gemacht ist
- Ergebnisse der Prüfungen mit Zahlen
- Abweichungen von diesem Konzept mit Grund
- offene Punkte
- am Ende die Frage an die Person, ob der Zweig nach `main` darf

**Rückfallweg:** `physik:=attrappe` bleibt die Vorgabe. Ohne `roboterarm_mujoco` läuft alles wie heute. Der Haken in `fake_bus_node.py` ändert am Verhalten der Attrappe nichts.

## Anhang A: Rauchtest

Lädt das Arm-URDF in MuJoCo und vergleicht Haltemomente und Fall mit der Attrappe. Es braucht nur `mujoco`, `numpy` und `pyyaml` und liest die Quellen des Repos direkt.

Vorbereitung, `REPO` ist dein Checkout dieses Repos:

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

```bash
xacro $(ros2 pkg prefix roboterarm_description)/share/roboterarm_description/urdf/roboterarm.urdf.xacro > /tmp/arm.urdf
```

```bash
python3 rauchtest.py "$REPO" /tmp/arm.urdf
```

`rauchtest.py`:

```python
"""Rauchtest: Arm-URDF in MuJoCo laden, Haltemomente mit der Attrappe vergleichen, Fall ohne Strom."""
import math, sys, time
import xml.etree.ElementTree as ET
import numpy as np, yaml, mujoco

REPO = sys.argv[1] + '/src'
sys.path[:0] = [f'{REPO}/roboterarm_robstride', f'{REPO}/roboterarm_sim']
from roboterarm_robstride import joints as J
from roboterarm_sim.arm import FakeArm

urdf = open(sys.argv[2]).read()
sim = yaml.safe_load(open(f'{REPO}/roboterarm_sim/config/sim.yaml'))
cfg = J.load(f'{REPO}/roboterarm_robstride/config/motoren.yaml')

root = ET.fromstring(urdf)
for m in root.iter('mesh'):                                   # package:// kennt MuJoCo nicht
    m.set('filename', m.get('filename').split('/')[-1])
for link in root.findall('link'):                             # das URDF hat keine Massen
    spec = sim['links'].get(link.get('name'))
    if not spec:
        continue
    inert = ET.SubElement(link, 'inertial')
    ET.SubElement(inert, 'origin', xyz=' '.join(map(str, spec['com'])), rpy='0 0 0')
    ET.SubElement(inert, 'mass', value=str(spec['mass']))
    ET.SubElement(inert, 'inertia', ixx='1e-4', iyy='1e-4', izz='1e-4', ixy='0', ixz='0', iyz='0')
mj = ET.SubElement(root, 'mujoco')
ET.SubElement(mj, 'compiler', meshdir=f'{REPO}/roboterarm_description/meshes/visual',
              discardvisual='false', fusestatic='false')
t0 = time.time()
model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
print(f'geladen in {time.time()-t0:.2f} s: {model.nbody} Körper, {model.njnt} Gelenke, {model.ngeom} Geometrien, '
      f'{model.nmesh} Netze, {model.nmeshface} Dreiecke')
names = [j.name for j in cfg.joints]
jid = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in names]
qadr = [int(model.jnt_qposadr[k]) for k in jid]
dadr = [int(model.jnt_dofadr[k]) for k in jid]
margin = math.radians(sim['hard_stop_margin_deg'])
for j, k, d in zip(cfg.joints, jid, dadr):
    spec, r = sim['motors'][j.model], j.gear_ratio
    model.dof_armature[d] = spec['rotor_inertia'] * r * r
    model.dof_damping[d] = spec['viscous'] * r * r
    model.dof_frictionloss[d] = spec['coulomb'] * r + (sim['gearbox_coulomb'] if r != 1.0 else 0.0)
    model.jnt_range[k] = (j.lower - margin, j.upper + margin)
model.opt.timestep = 0.001
model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
model.opt.gravity[:] = (0, 0, -sim['gravity'])
data = mujoco.MjData(model)


def setq(q):
    data.qpos[:] = 0
    data.qvel[:] = 0
    for a, v in zip(qadr, q):
        data.qpos[a] = v


rng = np.random.default_rng(0)
lo = np.array([j.lower for j in cfg.joints])
hi = np.array([j.upper for j in cfg.joints])
poses = {'null': np.zeros(6), 'bereit_aehnlich': np.radians([-60, 60, 60, 60, 90, 0])}
for i in range(3):
    poses[f'zufall{i}'] = rng.uniform(lo, hi)
for name, q in poses.items():
    setq(q)
    mujoco.mj_forward(model, data)
    bias = np.array([data.qfrc_bias[d] for d in dadr])
    g, _ = FakeArm(cfg, urdf, sim, start=q).gravity_and_inertia()
    pairs = sorted({tuple(sorted((mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[c.geom1]),
                                 mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[c.geom2]))))
                    for c in data.contact[:data.ncon]})
    print(f'{name:16s} Haltemoment MuJoCo {np.round(bias, 3)}  Attrappe {np.round(-np.array(g), 3)}  '
          f'Abw. max {np.max(np.abs(bias + np.array(g))):.4f} Nm  Eigenkontakte {pairs}')

model.geom_contype[:] = 0                                     # Fall ohne Kontakte
model.geom_conaffinity[:] = 0
q0 = poses['bereit_aehnlich']
setq(q0)
vmax = np.zeros(6)
t0 = time.time()
for _ in range(3000):
    mujoco.mj_step(model, data)
    vmax = np.maximum(vmax, np.abs([data.qvel[d] for d in dadr]))
wall = time.time() - t0
qm = np.array([data.qpos[a] for a in qadr])
fake = FakeArm(cfg, urdf, sim, start=q0)
vf = np.zeros(6)
for _ in range(3000):
    fake.step(0.001)
    vf = np.maximum(vf, np.abs(fake.qd))
print('Fall 3 s, Endlage Grad  MuJoCo  ', np.round(np.degrees(qm), 1), ' max rad/s', np.round(vmax, 2))
print('Fall 3 s, Endlage Grad  Attrappe', np.round(np.degrees(fake.q), 1), ' max rad/s', np.round(vf, 2))
print(f'3000 Schritte à 1 ms in {wall:.3f} s Rechenzeit, Echtzeitfaktor {3.0/wall:.0f}')
```

Ausgabe am 21.12.2026 auf einem Rechner mit 4 Kernen, Python 3.12, numpy 1.26.4, MuJoCo 4.2.0, gekürzt:

```text
geladen in 0.10 s: 11 Körper, 6 Gelenke, 26 Geometrien, 7 Netze, 74998 Dreiecke
null             ... Abw. max 0.0000 Nm  Eigenkontakte [('arm_base_link', 'arm_link1')]
bereit_aehnlich  Haltemoment MuJoCo [ 0.     5.023 -1.08   1.069  0.017  0.193] ... Abw. max 0.0000 Nm
zufall0          ... Abw. max 0.0000 Nm
zufall1          ... Abw. max 0.0000 Nm
zufall2          ... Abw. max 0.0000 Nm
Fall 3 s, Endlage Grad  MuJoCo   [-58.9  -3.3  64.4   3.7  91.4  -7.6]  max rad/s [4.3  3.64 4.89 8.45 1.09 2.26]
Fall 3 s, Endlage Grad  Attrappe [-60.   -5.  153.1  -8.4  96.3  11.3]  max rad/s [0.   3.02 8.06 4.44 0.99 4.1 ]
3000 Schritte à 1 ms in 0.045 s Rechenzeit, Echtzeitfaktor 66
```

Der Rauchtest setzt die Trägheit jedes Glieds auf 1e-4 kg·m². Für die Haltemomente spielt das keine Rolle, für den Fall schon. In M1 kommen die Tensoren aus `mujoco.yaml`.

## Anhang B: Befehle

Bauen und prüfen:

```bash
python3 -m colcon build --symlink-install
```

```bash
colcon test && colcon test-result --verbose
```

Ablaufprüfungen. Jede braucht ihre Startdatei in einem zweiten Terminal. Wie sie startet, steht oben im Skript:

| Skript | Startdatei | Dauer |
| --- | --- | --- |
| `ablauf_sim.py` | `sim.launch.py` | wenige Minuten |
| `ablauf_planung.py` | `planung_sim.launch.py` | etwa 6 Minuten |
| `ablauf_nachmessen.py` | `nachmessen_sim.launch.py` | etwa 7 Minuten |
| `ablauf_kalibrierung.py` | `kalibrierung_sim.launch.py` | etwa 8 Minuten |
| `ablauf_greifen.py` | `greifen_sim.launch.py` | etwa 15 Minuten |

Mit MuJoCo, ab M1:

```bash
ros2 launch roboterarm_bringup sim.launch.py physik:=mujoco
```
