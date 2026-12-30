"""Livebild im Browser: Damit richtet die Person die Kamera aus und stellt die Dinge an die richtige Stelle.

Nur dieser Rechner kommt an das Bild, und gespeichert wird es nicht.
"""
import json
import os
import struct
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT = 8305
URTEIL_S = 0.4                  # so oft wird die Tiefe ausgewertet
ENDE_S = 15.0                   # so lange darf die Kamera zum Anhalten brauchen

SEITE = '''<!doctype html><html lang="de"><meta charset="utf-8"><title>Kameratest: Livebild</title>
<style>
body { margin: 0; height: 100vh; display: flex; flex-direction: column; background: #14181d; color: #f3f5f7; font: 20px/1.4 system-ui, sans-serif; }
#text { padding: 14px 20px; min-height: 28px; font-weight: 600; background: #b45309; }
#text.gut { background: #15803d; }
#rahmen { flex: 1; min-height: 0; display: flex; align-items: center; justify-content: center; }
#innen { position: relative; height: 100%; aspect-ratio: 848 / 530; max-width: 100%; }
#innen img, #innen svg { position: absolute; inset: 0; width: 100%; height: 100%; object-fit: contain; }
#unten { padding: 10px 20px; color: #b8c0c8; font-size: 17px; }
</style>
<div id="text">Das Bild kommt gleich ...</div>
<div id="rahmen"><div id="innen"><img id="bild" alt="">
<svg viewBox="-424 -265 848 530"><g fill="none" stroke="#000" stroke-width="6" opacity="0.45"><circle r="44"/><path d="M-90 0H-14M14 0H90M0 -90V-14M0 14V90"/></g>
<g fill="none" stroke="#ffd60a" stroke-width="3"><circle r="44"/><path d="M-90 0H-14M14 0H90M0 -90V-14M0 14V90"/></g></svg></div></div>
<div id="unten">Beim Kreuz stehen gleich die Dinge. Passt alles, drück im Terminal Enter.</div>
<script>
const text = document.getElementById('text'), bild = document.getElementById('bild');
let zuletzt = -1;
async function weiter() {
  let pause = 60;
  try {
    const stand = await (await fetch('/stand')).json();
    text.textContent = stand.text || 'Das Bild kommt gleich ...';
    text.className = stand.gut ? 'gut' : '';
    if (stand.nummer !== zuletzt) {
      const neu = new Image();
      neu.src = '/bild?' + stand.nummer;
      await neu.decode();
      bild.src = neu.src;
      zuletzt = stand.nummer;
    } else pause = 200;
  } catch (e) { pause = 500; }
  setTimeout(weiter, pause);
}
weiter();
</script></html>'''


def bmp(bgr):
    """Ein Farbbild (h, w, 3) als BMP. Das zeigt jeder Browser, und es braucht kein weiteres Programmpaket."""
    h, w = bgr.shape[:2]
    luecke = b'\0' * (-3 * w % 4)
    daten = b''.join(zeile.tobytes() + luecke for zeile in bgr[::-1])                    # die unterste Zeile steht vorn
    return struct.pack('<2sIHHI', b'BM', 54 + len(daten), 0, 0, 54) + struct.pack('<IiiHHIIiiII', 40, w, h, 1, 24, 0, len(daten), 2835, 2835, 0, 0) + daten


def im_browser(adresse):
    """Öffnet die Seite für die Person, auch wenn dieses Programm mit sudo läuft. Klappt es nicht, steht die Adresse im Terminal."""
    befehl = ['open' if sys.platform == 'darwin' else 'xdg-open', adresse]
    wer = os.environ.get('SUDO_USER')
    try:
        subprocess.Popen(['sudo', '-E', '-u', wer, *befehl] if wer else befehl, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except OSError:
        pass


class Livebild:
    """with livebild: ... zeigt so lange, was die Kamera sieht. Danach ist die Kamera wieder frei, die Seite bleibt offen."""

    def __init__(self, quelle):
        """quelle(): liefert (Linse, Tiefenbild oder None, Farbbild (Art, Bytes) oder None) immer neu."""
        self.quelle, self.server = quelle, None
        self.urteil = lambda linse, tiefe: ('', False)          # Text für die Person, und ob es passt
        self.bild, self.nummer, self.text, self.gut, self.fehler = None, 0, '', False, None

    @property
    def adresse(self):
        return f'http://127.0.0.1:{self.server.server_address[1]}/'

    def __enter__(self):
        if self.server is None:
            self._server_starten()
            im_browser(self.adresse)
        self.text, self.gut, self.fehler, self._halt = '', False, None, threading.Event()
        self._faden = threading.Thread(target=self._laufen, daemon=True)
        self._faden.start()
        return self

    def __exit__(self, *_):
        self._halt.set()
        self._faden.join(ENDE_S)
        self.text, self.gut = 'Ich messe. Weiter geht es im Terminal.', True

    def _laufen(self):
        naechstes = 0.0
        try:
            strom = self.quelle()
            try:
                for linse, tiefe, farbe in strom:
                    if self._halt.is_set():
                        return
                    if farbe is not None:
                        self.bild, self.nummer = farbe, self.nummer + 1
                    if tiefe is not None and time.monotonic() > naechstes:
                        self.text, self.gut = self.urteil(linse, tiefe)
                        naechstes = time.monotonic() + URTEIL_S
            finally:
                strom.close()
        except Exception as e:                                  # ohne Livebild geht der Test auch
            self.fehler, self.text, self.gut = e, f'Das Livebild geht gerade nicht ({e}).', False

    def _server_starten(self):
        live = self

        class Antwort(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.headers.get('Host') != live.adresse[7:-1]:                      # keine fremde Seite soll hier mitlesen
                    return self.send_error(403)
                pfad = self.path.split('?')[0]
                if pfad == '/':
                    return self._senden('text/html; charset=utf-8', SEITE.encode())
                if pfad == '/stand':
                    return self._senden('application/json', json.dumps({'nummer': live.nummer, 'text': live.text, 'gut': live.gut}).encode())
                if pfad == '/bild' and live.bild is not None:
                    return self._senden(*live.bild)
                return self.send_error(404)

            def _senden(self, art, daten):
                self.send_response(200)
                self.send_header('Content-Type', art)
                self.send_header('Content-Length', str(len(daten)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                try:
                    self.wfile.write(daten)
                except OSError:
                    pass                                        # das Fenster ist schon zu

            def log_message(self, *_):
                pass
        try:
            self.server = ThreadingHTTPServer(('127.0.0.1', PORT), Antwort)
        except OSError:                                         # belegt
            self.server = ThreadingHTTPServer(('127.0.0.1', 0), Antwort)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
