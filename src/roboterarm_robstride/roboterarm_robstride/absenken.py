"""Den gehobenen Arm langsam nach unten führen, ohne Treiber und ohne Bahnplanung. Ohne ROS.

Das ist der Rückfallweg, wenn eine Person abschaltet oder ein Motor zu heiß wird. Der gewöhnliche Weg nach unten ist eine
geplante Fahrt in die Ruhestellung, denn nur die Planung kennt Tisch und Körper des Roboters.

  Führen      Die Gelenke, an denen die Schwerkraft zieht (absenken in motoren.yaml: J2, J4, J6), fahren gemeinsam und
              langsam nach null. J1, J3 und J5 halten, so bleibt der Arm in seiner Ebene. Mehr als seine Momentgrenze
              gibt kein Motor.
  Ausblenden  Unten, oder sobald der Arm aufliegt oder ein Motor nicht mehr folgt: Kein Motor hält mehr eine Lage, alle
              bremsen nur noch. Die Bremse wird schwächer, solange sich fast nichts bewegt. Erst wenn der Arm auch fast
              ohne sie ruht und wirklich hängt, ist er fertig, und nichts ruckt, wenn die Motoren ausgehen.
  Aufliegen   Ruht er, ohne zu hängen, liegt er irgendwo auf, etwa auf dem Tisch. Dann gehen die Motoren nicht aus, sonst
              fiele er, sobald der Roboter wegfährt. Sie bremsen mit voller Kraft weiter: Verschwindet die Unterlage, sinkt
              er langsam, bis er hängt.

Reißt der Bus dabei ab, hält jeder Motor von selbst seinen letzten Sollwert, oder er bremst weiter. Die Fahrt wartet
dann, bis wieder jemand antwortet.
"""
import math
from collections import deque

from . import protocol as p

BREMSE = 5.0            # Dämpfung beim Ausblenden, Nm s/rad am Motor eines direkten Gelenks, das meiste, was er kann
SCHWACH = 0.06          # auf diesen Teil sinkt die Bremse, dann darf der Motor ausgehen
AUSBLENDEN = 0.5        # Zeitkonstante dafür, s
LANGSAM = 0.25          # bis zu dieser Drehzahl am Gelenk wird die Bremse schwächer, rad/s
RUHE, RUHE_S = 0.05, 0.5    # so langsam und so lange muss jedes Gelenk am Ende sein, rad/s und s
BLOCKIERT_S = 0.3       # so lange darf ein Gelenk der Fahrt nicht folgen, s
FRISCH = 0.25           # so alt darf eine Rückmeldung höchstens sein, s
ANLAUF = 0.3            # nach einer Wartezeit geht die Fahrt so sanft wieder los, s
STOCKT = 0.03           # stockt der Rechner länger, steht die Fahrt, statt danach zu springen, s
WEITER = 0.06           # und so alt, damit die Fahrt weitergeht, s. Sonst liefe sie dem Arm davon, wenn der Bus ausfällt
FENSTER = 0.2           # über diese Zeit wird die Drehzahl aus den Winkeln bestimmt, s


class Absenken:
    def __init__(self, joints, soll, lage, drehzahl):
        """soll: {Motor: letzter Sollwert als Rahmen}. lage: {Motor: (Zeit, Feedback)}. drehzahl: höchstens, rad/s."""
        self.joints = {j.can_id: j for j in joints}
        self.start = {}                         # {Motor: (Winkel am Motor, kp, kd, Moment)}
        for m, rahmen in soll.items():
            s, j = p.decode_motion(rahmen, self.joints[m].profile), self.joints[m]
            winkel, spiel = s.position, self._spiel(j, s.kp)
            if m in lage:                       # folgt er schon jetzt nicht, dann ab da, wo er ist
                ist = lage[m][1].position
                winkel = min(max(winkel, ist - spiel), ist + spiel)
            self.start[m] = (winkel, s.kp, s.kd, s.torque)
        self.ziel = {m: self.joints[m].motor_position(0.0) if self.joints[m].sinks else self.start[m][0]
                     for m in self.start}
        weg = max((abs(self.ziel[m] - self.start[m][0]) / self.joints[m].gear_ratio for m in self.start), default=0.0)
        self.dauer = 1.5 * weg / drehzahl       # sanfter Anlauf und Auslauf, in der Mitte die volle Drehzahl
        self.t = 0.0                            # Fahrzeit. Sie steht, solange niemand antwortet,
        self.schwung = 1.0                      # und läuft danach von 0 bis 1 wieder an
        self.bremse = None                      # None: führen. Sonst der Teil der vollen Bremse
        self.warum_weich = None
        self.liegt_auf = False                  # er ruht, hängt aber nicht
        self.fertig = False
        self.wartet = 0.0                       # so lange antwortet schon kein haltender Motor, s
        self._zuletzt = None
        self._folgt_nicht = {}                  # {Motor: seit wann}
        self._ruhig_seit = None
        self._verlauf = {m: deque() for m in self.joints}   # (Zeit, Winkel am Gelenk)

    @property
    def fuehrt(self):
        return self.bremse is None

    @staticmethod
    def _spiel(joint, kp):
        """So weit weicht ein Motor höchstens ab, bevor er an seiner Momentgrenze steht, mit etwas Luft. rad am Motor."""
        return 1.5 * joint.limit_torque / kp if kp > 0.0 else math.inf

    def drehzahl(self, m, jetzt):
        """Drehzahl des Gelenks aus seinen Winkeln, rad/s. None, wenn er schweigt oder es noch zu früh ist."""
        verlauf = self._verlauf[m]
        if len(verlauf) < 2 or jetzt - verlauf[-1][0] > FRISCH or verlauf[-1][0] - verlauf[0][0] < 0.5 * FENSTER:
            return None
        return (verlauf[-1][1] - verlauf[0][1]) / (verlauf[-1][0] - verlauf[0][0])

    def schritt(self, jetzt, lage):
        """Die nächsten Rahmen für alle Motoren. lage: {Motor: (Zeit, Feedback)}, was sie zuletzt meldeten."""
        dt = min(jetzt - self._zuletzt, STOCKT) if self._zuletzt is not None else 0.0
        self._zuletzt = jetzt
        frisch = {m: fb for m, (t, fb) in lage.items() if jetzt - t <= FRISCH}
        for m, fb in frisch.items():
            verlauf, zeit = self._verlauf[m], lage[m][0]
            if not verlauf or zeit > verlauf[-1][0]:
                verlauf.append((zeit, self.joints[m].joint_position(fb.position)))
            while len(verlauf) > 2 and verlauf[-1][0] - verlauf[1][0] >= FENSTER:
                verlauf.popleft()
        haltend = {m: fb for m, fb in frisch.items() if fb.mode == p.MODE_RUN and m in self.start}
        self.wartet = 0.0 if haltend else self.wartet + dt
        if haltend and jetzt - max(lage[m][0] for m in haltend) <= WEITER:      # sonst kommt auch nichts an: warten
            if self.fuehrt:
                self._fuehren(jetzt, dt, haltend)
            else:
                self._ausblenden(jetzt, dt, haltend)
        elif haltend or not frisch:
            self.schwung = 0.0
            self._folgt_nicht.clear()
        elif len(frisch) == len(self.joints):   # alle sind schon aus
            self.fertig = True
        return self._rahmen()

    def _fuehren(self, jetzt, dt, haltend):
        self.schwung = min(1.0, self.schwung + dt / ANLAUF)
        self.t += dt * self.schwung
        soll = self._soll()
        for m, fb in haltend.items():
            if self.joints[m].sinks and abs(soll[m][0] - fb.position) > self._spiel(self.joints[m], self.start[m][1]):
                if jetzt - self._folgt_nicht.setdefault(m, jetzt) >= BLOCKIERT_S:
                    self.bremse = 1.0
                    self.warum_weich = f'{self.joints[m].name} folgt nicht, der Arm liegt vermutlich auf'
            else:
                self._folgt_nicht.pop(m, None)
        if self.fuehrt and self.t >= self.dauer:
            self.bremse, self.warum_weich = 1.0, 'unten'

    def _ausblenden(self, jetzt, dt, haltend):
        tempo = [self.drehzahl(m, jetzt) for m in haltend]
        if None in tempo:
            return
        schnellste = max(abs(v) for v in tempo)
        if self.liegt_auf:
            if schnellste < RUHE and not self._haengt(jetzt):
                return
            self.liegt_auf = False              # die Unterlage ist weg
        if schnellste < LANGSAM:
            self.bremse = max(SCHWACH, self.bremse * math.exp(-dt / AUSBLENDEN))
        if schnellste >= RUHE or self.bremse > SCHWACH:
            self._ruhig_seit = None
        elif self._ruhig_seit is None:
            self._ruhig_seit = jetzt
        elif jetzt - self._ruhig_seit >= RUHE_S:
            if self._haengt(jetzt):
                self.fertig = True
            else:
                self.liegt_auf, self.bremse, self._ruhig_seit = True, 1.0, None

    def _haengt(self, jetzt):
        """Steht jedes Gelenk, das die Schwerkraft auf null zieht, auch dort? Wer schweigt, hängt nicht sicher."""
        for m, j in self.joints.items():
            verlauf = self._verlauf[m]
            if j.hang_tol is not None and (not verlauf or jetzt - verlauf[-1][0] > FRISCH or
                                           abs(verlauf[-1][1]) > j.hang_tol):
                return False
        return True

    def _soll(self):
        """{Motor: (Winkel, Drehzahl)} am Motor zur Fahrzeit."""
        x = min(1.0, self.t / self.dauer) if self.dauer > 0.0 else 1.0
        anteil = x * x * (3.0 - 2.0 * x)
        tempo = self.schwung * 6.0 * x * (1.0 - x) / self.dauer if self.dauer > 0.0 else 0.0
        return {m: (a + (self.ziel[m] - a) * anteil, (self.ziel[m] - a) * tempo)
                for m, (a, *_rest) in self.start.items()}

    def _rahmen(self):
        if self.fuehrt:
            return [p.make_motion(m, self.joints[m].profile, winkel, tempo, self.start[m][3], self.start[m][1],
                                  self.start[m][2]) for m, (winkel, tempo) in self._soll().items()]
        return [p.make_motion(m, self.joints[m].profile, 0.0, 0.0, 0.0, 0.0,
                              self.bremse * BREMSE / self.joints[m].gear_ratio) for m in self.start]
