"""Die Programme für physik:=mujoco.

  attrappe_mujoco   die Motor-Attrappe, dahinter der Arm in MuJoCo (bus_node.py)
  welt_mujoco       Motor- und Greifer-Attrappe, dahinter Arm, Greifer, Tisch und Gegenstände (welt_node.py)

Fehlt MuJoCo, brechen sie mit klarer Meldung ab. Sie fallen nie still auf die Attrappe zurück: Wer
physik:=mujoco startet, soll sich auf die Kontaktphysik verlassen können.
"""
import os
import signal
import sys

MELDUNG = ('physik:=mujoco, aber MuJoCo lässt sich nicht laden ({}). Die Attrappe startet nicht als Ersatz. '
           'Installation: README von roboterarm_mujoco. Ohne MuJoCo: physik:=attrappe.')


def _braucht_mujoco():
    try:
        import mujoco  # noqa: F401
    except ImportError as fehler:
        sys.exit(MELDUNG.format(fehler))


def _erstes_strg_c(_signal, _rahmen):
    """Das erste Strg+C hält den Knoten an. Die Startdatei schickt es zweimal, das zweite soll das Aufräumen nicht stören."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    raise KeyboardInterrupt


def _starte(starten):
    """Dreht den Knoten, bis er angehalten wird, und beendet danach den Prozess, ohne den Interpreter abzubauen.

    FakeBusNode.main() dreht den Busknoten in einem Daemon-Faden. Baut Python am Ende ab, bricht rclpy damit oft ab
    („terminate called“, Exit -6 oder -11), auch bei der Attrappe ohne MuJoCo. Aufgeräumt ist da schon alles. Ein
    Fehler im Knoten kommt hier nicht vorbei, er endet wie gewohnt mit Meldung.
    """
    signal.signal(signal.SIGINT, _erstes_strg_c)
    starten()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)


def main():
    _braucht_mujoco()
    from .bus_node import main as starten
    _starte(starten)


def welt():
    _braucht_mujoco()
    from .welt_node import main as starten
    _starte(starten)


if __name__ == '__main__':
    main()
