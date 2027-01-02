#!/usr/bin/env bash
# Startet die Greifsimulation mit Kontaktphysik, lässt ablauf_serie.py darin laufen und beendet sie wieder.
#
#   tools/griffserie/lauf.sh ergebnis.json [Argumente von ablauf_serie.py]
#
# Vorher: source install/setup.bash. Alles hier ist gerechnet, kein Motor ist beteiligt.
set -uo pipefail

hier="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ergebnis="$1"
shift
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1

setsid ros2 launch roboterarm_bringup greifen_sim.launch.py physik:=mujoco > "${ergebnis%.json}.log" 2>&1 &
simulation=$!
beenden() {
  kill -INT -- "-$simulation" 2> /dev/null
  sleep 5
  kill -KILL -- "-$simulation" 2> /dev/null
}
trap beenden EXIT
sleep 6
python3 -u "$hier/../../src/roboterarm_bringup/test/ablauf_serie.py" "$ergebnis" "$@"
