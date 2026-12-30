#!/usr/bin/env bash
# Startet den Kameratest. Beim ersten Mal legt es in diesem Ordner eine eigene Python-Umgebung an und lädt das Programmpaket
# der Kamera, etwa 100 MB. Am Rechner selbst ändert es nichts.
set -euo pipefail
hier="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
umgebung="$hier/.venv"
if ! python3 -c 'import sys; sys.exit(not (3, 9) <= sys.version_info[:2] <= (3, 14))' 2> /dev/null; then
  echo "Es fehlt Python 3.9 bis 3.14. Auf dem Mac bietet macOS es beim ersten Aufruf von python3 zur Installation an." >&2
  exit 1
fi
[[ -x "$umgebung/bin/python" ]] || python3 -m venv "$umgebung"
echo "Ich prüfe die Programmpakete, beim ersten Mal dauert das eine Minute ..."
if ! "$umgebung/bin/python" -m pip install -q --disable-pip-version-check -r "$hier/requirements.txt"; then
  echo "Das Programmpaket der Kamera lässt sich hier nicht installieren. Schick mir bitte die Meldung oben und diese Zeile:" >&2
  "$umgebung/bin/python" -c 'import platform, sys; print("Python", sys.version.split()[0], "auf", platform.platform())' >&2
  exit 1
fi
cd "$umgebung"                  # das Programmpaket schreibt seinen Ordner Log dorthin, wo es startet
echo "macOS und Linux geben die Kamera nur mit deinem Passwort frei. Beim Tippen siehst du es nicht."
exec sudo -E env PYTHONDONTWRITEBYTECODE=1 "$umgebung/bin/python" "$hier" "$@"
