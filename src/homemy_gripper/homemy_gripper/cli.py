"""Kommandozeile fuer den Greifer (deutsch).

``sim`` laeuft ohne Hardware. Alle Befehle, die den Servo bewegen, verlangen eine
anwesende Person und die Bestaetigung mit ``ja`` (HomeMy-Sicherheitsregel 1).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Callable, List, Optional

from .backend import DynamixelBackend, DynamixelError, describe_hardware_error
from .calibrate import DEFAULT_CURRENTS_MA, GRAMS_TO_NEWTON, run_calibration
from .force_model import Calibration, ForceEstimator, model_force_per_finger
from .gripper import Gripper, GripperConfig, GripperError, GripState, GripStatus
from .sim import SimClock, SimServo, SimWorld

DEFAULT_CALIBRATION = Path.home() / ".config" / "homemy" / "greifer_kalibrierung.json"
JOG_PULSES = 1024           # 1/4 Umdrehung = 0,5 mm Mutterweg, ca. 3 mm Oeffnung
JOG_CURRENT_MA = 150

STATE_DE = {
    GripState.UNREFERENCED: "nicht referenziert",
    GripState.IDLE: "bereit",
    GripState.EMPTY: "LEER",
    GripState.GRASPED: "GEGRIFFEN",
    GripState.LOST: "VERLOREN",
    GripState.ERROR: "FEHLER",
}


def format_status(st: GripStatus) -> str:
    parts = [f"Zustand: {STATE_DE[st.state]}"]
    if st.opening_mm is not None:
        parts.append(f"Oeffnung {st.opening_mm:.1f} mm")
    if st.force_n is not None:
        tag = "kalibriert" if st.force_calibrated else "unkalibriert, ca. +-25 %"
        parts.append(f"Kraft je Finger ca. {st.force_n:.1f} N ({tag})")
    parts.append(f"Strom {st.current_ma:.0f} mA (Ziel {st.goal_current_ma:.0f} mA)")
    parts.append(f"{st.temperature_c} C")
    text = " | ".join(parts)
    return f"{text}\n  Hinweis: {st.detail}" if st.detail else text


def _confirm(input_fn: Callable[[str], str], print_fn: Callable[[str], None]) -> bool:
    print_fn("ACHTUNG: Der Greifer bewegt sich gleich. Eine Person muss am Greifer sein,")
    print_fn("der Greifbereich muss frei sein, Finger weg von den Backen.")
    return input_fn("Weiter? Tippe 'ja': ").strip().lower() == "ja"


def _estimator(path: Optional[Path], print_fn: Callable[[str], None]) -> ForceEstimator:
    if path and path.is_file():
        print_fn(f"Kalibrierung geladen: {path}")
        return ForceEstimator(calibration=Calibration.load(path))
    print_fn("Keine Kalibrierung gefunden: Kraft ist ein Modellwert (ca. +-25 %).")
    return ForceEstimator()


# --- Simulation ---------------------------------------------------------------------
def cmd_sim(args: argparse.Namespace, print_fn: Callable[[str], None]) -> int:
    clock = SimClock()
    world = SimWorld(object_width_mm=args.objekt)
    servo = SimServo(clock, world)
    gripper = Gripper(servo, GripperConfig(close_sign=-1), clock=clock)
    print_fn("Simulation (ohne Hardware)")
    gripper.start()
    print_fn("Referenzfahrt:   " + format_status(gripper.reference()))
    st = gripper.grasp(force_n=args.kraft)
    print_fn(f"Greifen {args.kraft:g} N: " + format_status(st))
    if st.state == GripState.GRASPED:
        print_fn(f"  (simulierte Waage: {servo.true_force():.1f} N je Finger)")
    world.object_width_mm = None
    for _ in range(300):
        clock.sleep(0.01)
    print_fn("Objekt entfernt: " + format_status(gripper.monitor()))
    print_fn("Oeffnen:         " + format_status(gripper.open()))
    print_fn("Leer greifen:    " + format_status(gripper.grasp(force_n=args.kraft)))
    return 0


# --- Hardware -----------------------------------------------------------------------
def _hardware(args: argparse.Namespace, print_fn) -> DynamixelBackend:
    print_fn(f"Verbinde mit ID {args.id} an {args.port} ({args.baud} Baud)")
    return DynamixelBackend(args.port, args.id, args.baud)


def cmd_status(args, input_fn, print_fn) -> int:
    servo = _hardware(args, print_fn)
    try:
        st = servo.read_state()
    finally:
        servo.close()
    print_fn(f"Position {st.position} | Strom {st.current_ma:.0f} mA | {st.voltage_v:.1f} V | "
             f"{st.temperature_c} C | Fehler: {describe_hardware_error(st.hardware_error)}")
    return 0


def cmd_richtung(args, input_fn, print_fn) -> int:
    print_fn("Richtungstest: kleiner Ruck um 1/4 Umdrehung mit 150 mA, danach zurueck.")
    print_fn("Der Greifer sollte weder ganz zu noch ganz auf stehen.")
    if not _confirm(input_fn, print_fn):
        return 1
    servo = _hardware(args, print_fn)
    try:
        servo.configure(args.max_strom)
        servo.set_profile_velocity(20.0)
        start = servo.read_state().position
        servo.set_goal_position(start)
        servo.set_goal_current(JOG_CURRENT_MA)
        servo.set_torque(True)
        servo.set_goal_position(start + JOG_PULSES)
        input_fn("Beobachte die Finger und druecke Enter, wenn sie stehen: ")
        answer = input_fn("Haben sie geschlossen (s), geoeffnet (o) oder nichts (n)? ").strip().lower()
        servo.set_goal_position(start)
        input_fn("Zurueck auf Start. Enter, wenn sie stehen: ")
    finally:
        _safe_torque_off(servo)
        servo.close()
    if answer.startswith("s"):
        print_fn("Ergebnis: --richtung +1")
    elif answer.startswith("o"):
        print_fn("Ergebnis: --richtung -1")
    else:
        print_fn("Keine Bewegung erkannt: Versorgung (5 V, 2 A), ID und Baudrate pruefen.")
        return 1
    return 0


def _with_gripper(args, input_fn, print_fn, action) -> int:
    if args.richtung is None:
        print_fn("Fehlt: --richtung +1 oder -1. Erst den Befehl 'richtung' ausfuehren.")
        return 2
    if not _confirm(input_fn, print_fn):
        return 1
    estimator = _estimator(args.kalibrierung, print_fn)
    servo = _hardware(args, print_fn)
    config = GripperConfig(close_sign=args.richtung, max_current_ma=args.max_strom)
    gripper = Gripper(servo, config, estimator)
    try:
        gripper.start()
        st = gripper.reference()
        print_fn("Referenzfahrt: " + format_status(st))
        if st.state == GripState.ERROR:
            return 1
        answer = input_fn("Steht der Greifer jetzt ganz offen (ca. 85 mm)? Tippe 'ja': ")
        if answer.strip().lower() != "ja":
            print_fn("Dann stimmt --richtung nicht oder der Anschlag wurde verwechselt. "
                     "Abbruch; 'richtung' erneut ausfuehren.")
            return 1
        return action(gripper)
    except KeyboardInterrupt:
        print_fn("\nAbgebrochen.")
        return 130
    except (GripperError, DynamixelError, ValueError) as error:
        print_fn(f"Fehler: {error}")
        return 1
    finally:
        _safe_torque_off(servo)
        servo.close()
        print_fn("Drehmoment aus (die Spindel ist selbsthemmend und haelt).")


def _safe_torque_off(servo) -> None:
    try:
        servo.set_torque(False)
    except Exception:  # noqa: BLE001 - shutdown must not raise
        pass


def cmd_referenz(args, input_fn, print_fn) -> int:
    return _with_gripper(args, input_fn, print_fn, lambda gripper: 0)


def cmd_greifen(args, input_fn, print_fn) -> int:
    def action(gripper: Gripper) -> int:
        input_fn("Objekt zwischen die Finger bringen, Enter zum Greifen: ")
        st = gripper.grasp(force_n=args.kraft, current_ma=args.strom)
        print_fn("Greifen: " + format_status(st))
        if st.state == GripState.GRASPED:
            print_fn(f"Halte {args.halten:g} s und ueberwache ...")
            steps = max(1, int(args.halten / 0.2))
            for _ in range(steps):
                gripper.clock.sleep(0.2)
                mon = gripper.monitor()
                if mon.state != GripState.GRASPED:
                    print_fn("Ueberwachung: " + format_status(mon))
                    break
        input_fn("Enter zum Oeffnen: ")
        print_fn("Oeffnen: " + format_status(gripper.open()))
        return 0
    return _with_gripper(args, input_fn, print_fn, action)


def cmd_kalibrieren(args, input_fn, print_fn) -> int:
    currents = [c for c in DEFAULT_CURRENTS_MA if c <= args.max_strom]

    def read(current: float, status: GripStatus) -> float:
        grams = float(input_fn(f"  {current:.0f} mA: Anzeige der Waage in Gramm: ").replace(",", "."))
        return grams * GRAMS_TO_NEWTON

    def action(gripper: Gripper) -> int:
        print_fn("Kuechenwaage (bis 5 kg) zwischen die Pads halten und tarieren.")
        input_fn("Enter, wenn die Waage zwischen den Pads liegt: ")
        cal = run_calibration(gripper, currents, read, note="Kuechenwaage zwischen den Pads")
        cal.save(args.kalibrierung)
        print_fn(f"Gespeichert: {args.kalibrierung}")
        print_fn("Strom mA | gemessen N | Modell N")
        for current, force in cal.points:
            model = model_force_per_finger(current, cal.finger_travel, gripper.estimator.drive)
            print_fn(f"{current:8.0f} | {force:10.1f} | {model:8.1f}")
        print_fn("Oeffnen: " + format_status(gripper.open()))
        return 0
    return _with_gripper(args, input_fn, print_fn, action)


def cmd_neustart(args, input_fn, print_fn) -> int:
    servo = _hardware(args, print_fn)
    try:
        servo.reboot()
    finally:
        servo.close()
    print_fn("Servo neu gestartet (Fehler quittiert, Drehmoment aus). Danach neu referenzieren.")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="homemy_gripper", description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)
    sim = sub.add_parser("sim", help="Ablauf in der Simulation, ohne Hardware")
    sim.add_argument("--kraft", type=float, default=10.0, help="Kraft je Finger in N")
    sim.add_argument("--objekt", type=float, default=40.0, help="Objektbreite in mm")
    for name, help_text in (("status", "Servo lesen, keine Bewegung"),
                            ("richtung", "Schliessrichtung bestimmen"),
                            ("referenz", "Referenzfahrt zum Anschlag AUF"),
                            ("greifen", "Referenz, greifen, halten, oeffnen"),
                            ("kalibrieren", "Kraft mit Kuechenwaage kalibrieren"),
                            ("neustart", "Servo neu starten (Fehler quittieren)")):
        p = sub.add_parser(name, help=help_text)
        p.add_argument("--port", required=True, help="z. B. /dev/ttyUSB0 oder /dev/cu.usbserial-...")
        p.add_argument("--id", type=int, default=1)
        p.add_argument("--baud", type=int, default=57600)
        p.add_argument("--richtung", type=int, choices=(-1, 1))
        p.add_argument("--max-strom", type=int, default=1000, help="Obergrenze in mA (max. 1470)")
        p.add_argument("--kalibrierung", type=Path, default=DEFAULT_CALIBRATION)
        if name == "greifen":
            group = p.add_mutually_exclusive_group(required=True)
            group.add_argument("--kraft", type=float, help="Kraft je Finger in N")
            group.add_argument("--strom", type=float, help="Zielstrom in mA")
            p.add_argument("--halten", type=float, default=10.0, help="Haltezeit in s")
    return parser


def main(argv: Optional[List[str]] = None, input_fn: Callable[[str], str] = input,
         print_fn: Callable[[str], None] = print) -> int:
    args = build_parser().parse_args(argv)
    if args.cmd == "sim":
        return cmd_sim(args, print_fn)
    if not 0 < args.max_strom <= 1470:
        print_fn("--max-strom muss zwischen 1 und 1470 mA liegen.")
        return 2
    command = {"status": cmd_status, "richtung": cmd_richtung, "referenz": cmd_referenz,
               "greifen": cmd_greifen, "kalibrieren": cmd_kalibrieren, "neustart": cmd_neustart}
    try:
        return command[args.cmd](args, input_fn, print_fn)
    except DynamixelError as error:
        print_fn(f"Verbindungsfehler: {error}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
