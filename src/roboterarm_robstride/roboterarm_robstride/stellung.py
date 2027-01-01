"""Wo steht der Arm, solange der Treiber es nicht sagt? (A4). Ohne ROS.

joint_states sagt, was die Motoren messen, oder es schweigt. Ist die Hardware aktiv, meldet der Treiber. Sonst hilft er nicht: Vor
der ersten Freigabe kennt er keine Zahl, und nach dem Abschalten wiederholt er die Stellung von davor, mit der Uhrzeit von jetzt.
Der Roboter rechnete dann mit einem gehobenen Arm, der längst hängt. In dieser Zeit liest der Wächter die Winkel selbst.

Ohne Strom vergessen die Motoren ihre Umdrehungen. Was sie danach sagen, gilt erst nach derselben Prüfung wie vor einer Freigabe
(waechter.winkel_einwand). Dann zählen sie richtig mit, auch wenn jemand den Arm von Hand bewegt, bis einer wieder so lange
schweigt, dass sein Strom weg gewesen sein kann.
"""
import time

FRISCH = 0.25       # s: Älter darf kein Winkel sein
PAUSE = 0.35        # s: Schweigt ein Motor so lange, kann sein Strom weg gewesen sein
RUHE = 0.5          # s zwischen den beiden Blicken, mit denen er sieht, ob der Arm still hängt


class Stellung:
    def __init__(self, joints, einwand, ohne_strom, uhr=time.monotonic):
        """joints: die Gelenke aus motoren.yaml. einwand, ohne_strom: die Prüfungen vor einer Freigabe (waechter.py)."""
        self.joints, self.uhr = joints, uhr
        self._einwand, self._ohne_strom = einwand, ohne_strom
        self.winkel = {}                        # {Motor: (Zeit, rad am Gelenk)}
        self.glaubwuerdig, self.warum = False, None
        self._davor = None                      # (Zeit, {Motor: rad}): der erste der beiden Blicke

    def messung(self, motor, q, zeit=None):
        """Ein Motor meldet seinen Winkel, rad am Gelenk."""
        zeit = self.uhr() if zeit is None else zeit
        davor = self.winkel.get(motor)
        if davor is not None and zeit <= davor[0]:
            return
        if davor is None or zeit - davor[0] > PAUSE:
            self.glaubwuerdig, self.warum, self._davor = False, None, None
        self.winkel[motor] = zeit, q

    def fehlen(self, alter=FRISCH):
        """Motoren, deren Winkel älter ist."""
        seit = self.uhr() - alter
        return [j.can_id for j in self.joints if self.winkel.get(j.can_id, (float('-inf'),))[0] < seit]

    def freigegeben(self):
        """Eine Person hat gerade freigegeben, und der Wächter hat die Winkel dafür geprüft."""
        self.glaubwuerdig, self.warum = True, None

    def pruefen(self, grenzen):
        """Stimmen die Winkel? grenzen: {Motor: Nm}, eben aus jedem Motor gelesen. Waren die Motoren ohne Strom, muss der Arm dafür frei
        und still hängen, das braucht zwei Blicke."""
        if self.fehlen():
            return
        now, q = self.uhr(), {m: w for m, (_, w) in self.winkel.items()}
        stromlos = self._ohne_strom(self.joints, grenzen)
        davor = None
        if stromlos:
            if self._davor is None or now - self._davor[0] > 4 * RUHE:
                self._davor = now, q
            if now - self._davor[0] < RUHE:
                return
            davor, self._davor = self._davor[1], (now, q)
        self.warum = self._einwand(self.joints, q, stromlos, davor)
        self.glaubwuerdig = self.warum is None

    def jetzt(self):
        """(Zeit, [rad je Gelenk]), die Zeit des ältesten. None: Ein Winkel fehlt, ist zu alt oder nicht glaubwürdig."""
        if not self.glaubwuerdig or self.fehlen():
            return None
        return min(t for t, _ in self.winkel.values()), [self.winkel[j.can_id][1] for j in self.joints]

    def schweigt(self):
        """Warum er die Stellung gerade nicht sagen kann, als Text für die Person. None: Er kann."""
        fehlen = self.fehlen()
        if len(fehlen) == len(self.joints):
            return 'Kein Motor antwortet. Der Arm hat keinen Strom, oder Kabel und Adapter haben keinen Kontakt.'
        if fehlen:
            return f'{", ".join(j.name for j in self.joints if j.can_id in fehlen)} antwortet nicht.'
        if not self.glaubwuerdig:
            return self.warum or 'Der Wächter prüft noch, ob die Winkel stimmen.'
        return None
