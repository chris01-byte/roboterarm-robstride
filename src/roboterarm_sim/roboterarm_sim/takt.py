"""Gleichtakt: wann die Attrappe die Simulationszeit um einen Reglertakt weiterschiebt. Ohne ROS.

Im Gleichtakt gibt die Motor-Attrappe die Uhr vor (/clock). Sie rechnet einen Reglertakt,
gibt die neue Zeit heraus und wartet dann, bis jeder Motor in Run seinen nächsten Sollwert
bekommen hat. Erst dann rechnet sie den nächsten Takt. Ist der Rechner überlastet, läuft
so alles gemeinsam langsamer, statt dass Sollwerte zu spät kommen.

Zwei Grenzen:
- Schneller als echtzeit_max mal die Wanduhr läuft die Simulation nie. Die Greifer-Attrappe
  und der Greifer-Treiber laufen nach der Wanduhr und sollen mitkommen.
- Länger als warte_max_s Wanduhr wartet sie nicht. Schweigt der Treiber, läuft die Zeit
  weiter, und die Motoren halten wie echte ihren letzten Sollwert.

Der Treiber misst seine Fristen nach der Wanduhr: Nach 5 s ohne Antwort eines Motors gibt er auf
(feedback_timeout_ms). Der Wächter hält nach 0,5 s ohne Sollwerte selbst. luecke_ms zeigt, wie nah
die Kette dem kommt.
"""
import threading
import time
from collections import deque


class Takt:
    def __init__(self, takt_s=0.01, echtzeit_max=1.0, warte_max_s=0.1, uhr=time.monotonic):
        if takt_s <= 0 or echtzeit_max <= 0 or warte_max_s <= 0:
            raise ValueError('takt_s, echtzeit_max und warte_max_s müssen positiv sein')
        self.takt_s = float(takt_s)
        self.echtzeit_max = float(echtzeit_max)
        self.warte_max_s = float(warte_max_s)
        self.uhr = uhr
        self._cond = threading.Condition()
        self._erwartet = frozenset()
        self._bekommen = set()
        self._tick_wand = None
        self._naechster = None
        self._zuletzt = {}                      # je Motor in Run: Wanduhr seines letzten Sollwerts
        self.luecke_ms = 0.0                    # längste Wanduhr zwischen zwei Sollwerten für einen Motor in Run
        self.latenz_ms = deque(maxlen=500)      # Wanduhr vom Takt bis zum letzten erwarteten Sollwert
        self.unvollstaendig = 0                 # Takte, in denen nicht alle Sollwerte kamen
        self.takte = 0

    def tick(self, laufend):
        """Eine neue Zeit ist heraus. laufend: Motoren in Run, die je einen Sollwert erwarten."""
        with self._cond:
            self._erwartet = frozenset(laufend)
            self._bekommen = set()
            self._zuletzt = {m: t for m, t in self._zuletzt.items() if m in self._erwartet}
            self._tick_wand = self.uhr()
            self.takte += 1

    def sollwert(self, motor):
        """Ein Sollwert für diesen Motor kam an, ob der Bus ihn weitergibt oder nicht."""
        with self._cond:
            jetzt = self.uhr()
            if motor in self._erwartet:
                self.luecke_ms = max(self.luecke_ms, (jetzt - self._zuletzt.get(motor, jetzt)) * 1000.0)
                self._zuletzt[motor] = jetzt
            self._bekommen.add(motor)
            if self._erwartet <= self._bekommen:
                self._cond.notify_all()

    def warten(self):
        """Bis alle erwarteten Sollwerte da sind, höchstens warte_max_s. True, wenn vollständig."""
        with self._cond:
            if not self._erwartet:
                return True
            fertig = self._cond.wait_for(lambda: self._erwartet <= self._bekommen, timeout=self.warte_max_s)
            if fertig:
                self.latenz_ms.append((self.uhr() - self._tick_wand) * 1000.0)
            else:
                self.unvollstaendig += 1
            return fertig

    def bremse(self):
        """Sekunden, die die Schleife vor dem nächsten Takt schlafen soll.

        Zwei Takte liegen mindestens takt_s / echtzeit_max Wanduhr auseinander. War die Schleife zu
        langsam, holt sie nicht auf: Die Simulation rennt nie hinterher, sie bleibt einfach zurück.
        """
        jetzt = self.uhr()
        if self._naechster is None:
            self._naechster = jetzt
        rest = self._naechster - jetzt
        self._naechster = max(self._naechster, jetzt) + self.takt_s / self.echtzeit_max
        return max(0.0, rest)

    def statistik(self):
        d = sorted(self.latenz_ms)
        out = {'takte': self.takte, 'unvollstaendig': self.unvollstaendig, 'luecke_ms': round(self.luecke_ms, 1)}
        if d:
            out['latenz_ms'] = {'median': round(d[len(d) // 2], 2), 'p99': round(d[int(0.99 * (len(d) - 1))], 2),
                                'max': round(d[-1], 2)}
        return out
