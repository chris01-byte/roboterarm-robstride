"""Den Arm erreicht nur, wer auf demselben Rechner läuft (docs/netzwerk.md). Ohne ROS.

Von Haus aus hören ROS-Programme auf jeder Netzwerkkarte. Jeder Rechner im Heimnetz mit ROS 2 in derselben Domäne
könnte dann den Arm freigeben und fahren. Dagegen bekommt Fast DDS ein Profil: Es hört nur auf 127.0.0.1 und benutzt
keinen gemeinsamen Speicher. Der Wächter sieht vor jeder Freigabe nach, ob das für alle Programme des Arms gilt.

    python3 -m roboterarm_robstride.netz        zeigt die Zeilen für die Umgebung des Roboter-PCs
"""
import os
import re
import sys
from ipaddress import ip_address
from pathlib import Path

SCHALTER = 'ROBOTERARM_HEIMNETZ'            # 'offen': wie früher aus dem Heimnetz erreichbar, nur für die Simulation
PROFILE = ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE')           # Fast DDS 2 und 3
# Pakete, über deren Programme sich der Arm bewegen lässt
ARM = re.compile(r'/(roboterarm_\w+|homemy_gripper|controller_manager|moveit_ros_move_group|ros2_socketcan)/')


def profil():
    """config/nur_dieser_rechner.xml neben den Quellen oder im installierten Paket."""
    hier = Path(__file__).resolve().parents[1] / 'config' / 'nur_dieser_rechner.xml'
    if hier.exists():
        return hier
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('roboterarm_robstride')) / 'config' / 'nur_dieser_rechner.xml'


def offen():
    return os.environ.get(SCHALTER) == 'offen'


def _zu():
    # LOCALHOST, egal auf welchem der beiden Wege, hebelt das Profil aus und bringt den gemeinsamen Speicher zurück.
    return {**dict.fromkeys(PROFILE, str(profil())), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET',
            'ROS_LOCALHOST_ONLY': None}


def umgebung():
    """Umgebungsvariablen für jedes Programm des Arms. None: entfernen, leere Werte melden Fast DDS und ROS als Fehler."""
    if offen():
        return {**dict.fromkeys(PROFILE), 'FASTDDS_BUILTIN_TRANSPORTS':
                os.environ.get('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4?sockets_size=4MB')}
    return _zu()


def startumgebung(simulation=False):
    """Für Startdateien: gilt für alles, was danach startet. Der Schalter öffnet nur eine Simulation.

    Mit echten Motoren wäre sonst auch der Bus offen, und ein fremder Rechner käme am Wächter vorbei.
    """
    from launch.actions import SetEnvironmentVariable, UnsetEnvironmentVariable
    werte = umgebung() if simulation else {**_zu(), SCHALTER: 'zu'}
    return [UnsetEnvironmentVariable(name) if wert is None else SetEnvironmentVariable(name, wert)
            for name, wert in werte.items()]


def nur_dieser_rechner():
    """Für Programme, die jemand von Hand startet. Vor rclpy.init() aufrufen."""
    for name, wert in umgebung().items():
        if wert is None:
            os.environ.pop(name, None)
        else:
            os.environ[name] = wert


# ---- Was der Wächter vor der Freigabe prüft ----------------------------------------------------------------------

def _offene_sockets(domaene, proc):
    """{Inode: Benutzer} der UDP-Sockets dieser ROS-Domäne, die auch andere Rechner erreichen."""
    erster, sockets = 7400 + 250 * domaene, {}              # so verteilt der DDS-Standard die Ports
    for tabelle in ('udp', 'udp6'):
        datei = proc / 'net' / tabelle
        if tabelle == 'udp6' and not datei.exists():        # Rechner ohne IPv6
            continue
        for zeile in datei.read_text().splitlines()[1:]:
            feld = zeile.split()
            adresse, port = feld[1].split(':')
            ip = ip_address(b''.join(int(adresse[i:i + 8], 16).to_bytes(4, sys.byteorder)
                                     for i in range(0, len(adresse), 8)))
            # Auf einer Gruppenadresse kommt nur die Suche an. Antworten gehen vom Profil aus nie ins Netz.
            if erster <= int(port, 16) < erster + 250 and not (ip.is_loopback or ip.is_multicast):
                sockets[feld[9]] = int(feld[7])
    return sockets


def _inodes(ordner):
    gefunden = set()
    for fd in (ordner / 'fd').iterdir():
        try:
            gefunden.update(re.findall(r'^socket:\[(\d+)\]$', os.readlink(fd)))
        except FileNotFoundError:                           # inzwischen geschlossen
            pass
    return gefunden


def erreichbare(domaene, proc=Path('/proc')):
    """Programme des Arms, die ein anderer Rechner erreichen könnte: ['move_group (Prozess 4711)', ...].

    OSError, wenn sich das auf diesem Rechner nicht feststellen lässt.
    """
    sockets = _offene_sockets(domaene, proc)
    gefunden = []
    for ordner in proc.glob('[0-9]*') if sockets else ():
        try:
            befehl = (ordner / 'cmdline').read_bytes().decode(errors='replace').split('\0')
            programm = next((teil for teil in befehl if ARM.search(teil)), None)
            if programm is None:
                continue
            try:
                eigene = _inodes(ordner)
            except PermissionError:                         # anderer Benutzer: jeder offene Socket könnte seiner sein
                eigene = {i for i, benutzer in sockets.items() if benutzer == ordner.stat().st_uid}
        except (FileNotFoundError, ProcessLookupError):     # inzwischen beendet
            continue
        if eigene & set(sockets):
            gefunden.append(f'{Path(programm).name} (Prozess {ordner.name})')
    return sorted(gefunden)


def laufen(programm, domaene, proc=Path('/proc')):
    """Wie oft läuft dieses Programm aus roboterarm_robstride auf diesem Rechner in dieser ROS-Domäne?

    Im Zweifel zählt eins mehr: wessen Domäne sich nicht lesen lässt, und jedes Programm, dem jemand diese Datei übergibt.
    """
    muster, anzahl = re.compile(rf'roboterarm_robstride[/.](.*[/.])?{programm}(_node)?(\.py)?$'), 0
    for ordner in proc.glob('[0-9]*'):
        try:
            if not any(muster.search(teil) for teil in
                       (ordner / 'cmdline').read_bytes().decode(errors='replace').split('\0')):
                continue
            werte = (ordner / 'environ').read_bytes().decode(errors='replace').split('\0')
            andere = next((w.partition('=')[2] for w in werte if w.startswith('ROS_DOMAIN_ID=')), '') or '0'
            anzahl += andere == str(domaene)
        except PermissionError:
            anzahl += 1
        except (FileNotFoundError, ProcessLookupError):     # inzwischen beendet
            continue
    return anzahl


if __name__ == '__main__':
    for name_, wert_ in umgebung().items():
        print(f'unset {name_}' if wert_ is None else f"export {name_}='{wert_}'")
