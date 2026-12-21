"""Programm attrappe_mujoco: die Motor-Attrappe mit MuJoCo, für physik:=mujoco.

Fehlt MuJoCo, bricht es mit klarer Meldung ab. Es fällt nie still auf die Attrappe zurück: Wer
physik:=mujoco startet, soll sich auf die Kontaktphysik verlassen können.
"""
import sys

MELDUNG = ('physik:=mujoco, aber MuJoCo lässt sich nicht laden ({}). Die Attrappe startet nicht als Ersatz. '
           'Installation: README von roboterarm_mujoco. Ohne MuJoCo: physik:=attrappe.')


def main():
    try:
        import mujoco  # noqa: F401
    except ImportError as fehler:
        sys.exit(MELDUNG.format(fehler))
    from .bus_node import main as starten
    starten()


if __name__ == '__main__':
    main()
