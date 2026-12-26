"""Prüft die Sperre zum Heimnetz: das Profil, die Umgebung und die Suche nach erreichbaren Programmen."""
import os
import socket
import subprocess
import sys
import textwrap
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from roboterarm_robstride import netz

NAMEN = (*netz.PROFILE, 'FASTDDS_BUILTIN_TRANSPORTS', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_LOCALHOST_ONLY')
DOMAENE = 7
PORT = 7400 + 250 * DOMAENE


@pytest.fixture(autouse=True)
def saubere_umgebung(monkeypatch):
    for name in (netz.SCHALTER, *NAMEN):
        monkeypatch.setenv(name, '')                        # merkt sich den Zustand für danach
        monkeypatch.delenv(name)


def test_the_profile_listens_only_on_this_computer_and_uses_no_shared_memory():
    wurzel = ET.parse(netz.profil()).getroot()
    ns = {'d': wurzel.tag[1:].split('}')[0]}
    transporte = {t.find('d:transport_id', ns).text: t for t in wurzel.iterfind('.//d:transport_descriptor', ns)}
    teilnehmer, = wurzel.iterfind('.//d:participant', ns)
    assert teilnehmer.get('is_default_profile') == 'true'
    assert teilnehmer.find('.//d:useBuiltinTransports', ns).text == 'false'
    benutzt = [t.text for t in teilnehmer.iterfind('.//d:userTransports/d:transport_id', ns)]
    assert benutzt == list(transporte) and len(benutzt) == 1
    transport = transporte[benutzt[0]]
    assert transport.find('d:type', ns).text == 'UDPv4'
    assert [a.text for a in transport.iterfind('.//d:interfaceWhiteList/d:address', ns)] == ['127.0.0.1']
    assert {int(transport.find(f'd:{p}BufferSize', ns).text) for p in ('send', 'receive')} == {4 * 1024 * 1024}


def test_after_a_restart_the_programs_find_each_other_within_a_second():
    """So oft meldet sich jedes Programm. Mit den 3 s von Fast DDS dauerte es nach fast jedem zweiten Neustart über 1,2 s."""
    wurzel = ET.parse(netz.profil()).getroot()
    ns = {'d': wurzel.tag[1:].split('}')[0]}
    takt, = wurzel.iterfind('.//d:participant/d:rtps/d:builtin/d:discovery_config/d:leaseAnnouncement', ns)
    sekunden, nano = (int(teil.text) for teil in takt)
    assert 0.5 <= sekunden + nano * 1e-9 <= 1.0


def test_the_environment_beats_settings_that_would_undo_the_profile(monkeypatch):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv(netz.PROFILE[0], '/fremd.xml')
    netz.nur_dieser_rechner()
    assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SUBNET' and 'ROS_LOCALHOST_ONLY' not in os.environ
    assert {os.environ[name] for name in netz.PROFILE} == {str(netz.profil())} and Path(netz.profil()).is_file()


@pytest.mark.parametrize('vorher, nachher', [(None, 'UDPv4?sockets_size=4MB'), ('DEFAULT', 'DEFAULT')])
def test_the_way_back_opens_the_arm_as_before(monkeypatch, vorher, nachher):
    netz.nur_dieser_rechner()                               # die Shell hatte die Einstellung schon
    monkeypatch.setenv(netz.SCHALTER, 'offen')
    if vorher:
        monkeypatch.setenv('FASTDDS_BUILTIN_TRANSPORTS', vorher)
    assert netz.offen()
    netz.nur_dieser_rechner()
    assert os.environ['FASTDDS_BUILTIN_TRANSPORTS'] == nachher and not set(netz.PROFILE) & set(os.environ)


@pytest.mark.parametrize('schalter', ['', 'offen'])
def test_the_lines_for_the_shell_do_the_same(schalter):
    """eval "$(python3 -m roboterarm_robstride.netz)" stellt eine Shell genauso ein wie der Aufruf im Programm."""
    vorher = {**os.environ, netz.SCHALTER: schalter, 'ROS_LOCALHOST_ONLY': '1', netz.PROFILE[0]: '/fremd.xml',
              'PYTHONPATH': str(Path(netz.__file__).parents[1])}
    zeigen = f'"{sys.executable}" -c "import os; print(sorted((k, os.environ.get(k)) for k in {NAMEN}))"'
    shell = subprocess.run(['bash', '-c', f'eval "$("{sys.executable}" -m roboterarm_robstride.netz)"; {zeigen}'],
                           env=vorher, capture_output=True, text=True)
    programm = subprocess.run([sys.executable, '-c', 'import os; from roboterarm_robstride import netz; '
                               f'netz.nur_dieser_rechner(); print(sorted((k, os.environ.get(k)) for k in {NAMEN}))'],
                              env=vorher, capture_output=True, text=True)
    assert shell.stdout == programm.stdout != '', shell.stderr + programm.stderr


@pytest.mark.parametrize('wert', ['', 'zu', 'Offen', '1'])
def test_only_the_exact_word_opens_it(monkeypatch, wert):
    monkeypatch.setenv(netz.SCHALTER, wert)
    assert not netz.offen()


# ---- erreichbare(): mit nachgebildetem /proc ------------------------------------------------------------------------

def adresse(ip, port):
    """So steht sie in /proc/net/udp und udp6: je vier Bytes in der Reihenfolge des Rechners."""
    art = socket.AF_INET6 if ':' in ip else socket.AF_INET
    roh = socket.inet_pton(art, ip)
    return ''.join(f'{int.from_bytes(roh[i:i + 4], sys.byteorder):08X}' for i in range(0, len(roh), 4)) + f':{port:04X}'


@pytest.fixture
def proc(tmp_path):
    """proc(sockets, programme): sockets [(IP, Port, Inode)], programme {PID: (Befehl, [Inodes])}."""
    def bau(sockets, programme):
        netzwerk = tmp_path / 'net'
        netzwerk.mkdir()
        for tabelle in ('udp', 'udp6'):
            zeilen = [f' {i}: {adresse(ip, port)} {adresse("::" if ":" in ip else "0.0.0.0", 0)} 07 0:0 00:0 0 '
                      f'{os.getuid()} 0 {inode} 2 0 0' for i, (ip, port, inode) in enumerate(sockets)
                      if (':' in ip) == (tabelle == 'udp6')]
            (netzwerk / tabelle).write_text('\n'.join(['  sl  local_address ...', *zeilen]) + '\n')
        for pid, (befehl, inodes) in programme.items():
            (tmp_path / str(pid) / 'fd').mkdir(parents=True)
            (tmp_path / str(pid) / 'cmdline').write_bytes('\0'.join(befehl).encode() + b'\0')
            for nr, inode in enumerate(inodes):
                (tmp_path / str(pid) / 'fd' / str(nr)).symlink_to(f'socket:[{inode}]')
            (tmp_path / str(pid) / 'fd' / '99').symlink_to('/dev/null')
        return tmp_path
    return bau


MOVE_GROUP = ['/opt/ros/jazzy/lib/moveit_ros_move_group/move_group', '--ros-args']
WAECHTER = ['/usr/bin/python3', '/ws/install/roboterarm_robstride/lib/roboterarm_robstride/waechter']


@pytest.mark.parametrize('ip, port, offen', [
    ('0.0.0.0', PORT, True), ('192.168.1.20', PORT + 11, True), ('::', PORT + 10, True), ('0.0.0.0', PORT + 249, True),
    ('127.0.0.1', PORT + 10, False), ('::1', PORT + 10, False), ('239.255.0.1', PORT, False),
    ('0.0.0.0', PORT - 1, False), ('0.0.0.0', PORT + 250, False), ('0.0.0.0', 5353, False)])
def test_which_sockets_count_as_reachable(proc, ip, port, offen):
    ordner = proc([(ip, port, 11)], {4711: (MOVE_GROUP, [10, 11])})
    assert netz.erreichbare(DOMAENE, ordner) == (['move_group (Prozess 4711)'] if offen else [])


def test_only_programs_that_move_the_arm_count(proc):
    ordner = proc([('0.0.0.0', PORT, i) for i in (1, 2, 3, 4, 5)] + [('127.0.0.1', PORT + 10, 6)], {
        10: (WAECHTER, [1]), 11: (['/opt/ros/jazzy/lib/controller_manager/ros2_control_node'], [2]),
        12: (['/opt/ros/jazzy/lib/rviz2/rviz2'], [3]), 13: (['python3', '/home/x/kamera.py'], [4]),
        14: (['bash', '/ws/roboterarm_robstride/x.sh'], []), 15: (MOVE_GROUP, [6])})
    assert netz.erreichbare(DOMAENE, ordner) == ['ros2_control_node (Prozess 11)', 'waechter (Prozess 10)']


def test_a_program_of_another_user_is_not_overlooked(proc, monkeypatch):
    """Seine Sockets sind nicht zu sehen. Hat sein Benutzer einen offenen, zählt das."""
    ordner = proc([('0.0.0.0', PORT, 1)], {10: (WAECHTER, [7])})
    assert netz.erreichbare(DOMAENE, ordner) == []

    def verboten(_):
        raise PermissionError
    monkeypatch.setattr(netz, '_inodes', verboten)
    assert netz.erreichbare(DOMAENE, ordner) == ['waechter (Prozess 10)']


@pytest.mark.parametrize('befehl, umgebung, zaehlt', [
    (['/usr/bin/python3', '/ws/install/roboterarm_robstride/lib/roboterarm_robstride/waechter', '--ros-args'],
     'ROS_DOMAIN_ID=7', True),
    (['python3', '-m', 'roboterarm_robstride.waechter_node'], 'ROS_DOMAIN_ID=7', True),
    (['python3', '-m', 'roboterarm_robstride.waechter_node'], 'ROS_DOMAIN_ID=8', False),    # eine andere Simulation
    (['python3', '-m', 'roboterarm_robstride.waechter_node'], 'HOME=/x', False),            # Domäne 0
    (['ros2', 'run', 'roboterarm_robstride', 'waechter'], 'ROS_DOMAIN_ID=7', False),        # startet ihn nur
    (['/ws/install/roboterarm_robstride/lib/roboterarm_robstride/usb_bruecke'], 'ROS_DOMAIN_ID=7', False),
    (['python3', '-m', 'roboterarm_robstride.mein_waechter'], 'ROS_DOMAIN_ID=7', False),
])
def test_how_many_guards_run_here(tmp_path, befehl, umgebung, zaehlt):
    for pid in (10, 11):
        (tmp_path / str(pid)).mkdir()
        (tmp_path / str(pid) / 'cmdline').write_bytes('\0'.join(befehl).encode() + b'\0')
        (tmp_path / str(pid) / 'environ').write_bytes(f'PATH=/bin\0{umgebung}\0'.encode())
    (tmp_path / '12').mkdir()                               # gerade beendet
    assert netz.laufen('waechter', DOMAENE, tmp_path) == (2 if zaehlt else 0)


def test_a_guard_of_another_user_counts_too(tmp_path, monkeypatch):
    (tmp_path / '10').mkdir()
    (tmp_path / '10' / 'cmdline').write_bytes(b'python3\0-m\0roboterarm_robstride.waechter_node\0')
    (tmp_path / '10' / 'environ').write_bytes(b'')
    lesen = Path.read_bytes

    def verboten(self):
        if self.name == 'environ':
            raise PermissionError(self)
        return lesen(self)
    monkeypatch.setattr(Path, 'read_bytes', verboten)
    assert netz.laufen('waechter', DOMAENE, tmp_path) == 1


def test_without_the_kernel_table_it_does_not_claim_to_be_safe(tmp_path):
    with pytest.raises(OSError):
        netz.erreichbare(DOMAENE, tmp_path)


# ---- erreichbare(): mit echten Programmen ----------------------------------------------------------------------------

def starte(code, **umgebung):
    """Ein Programm, das wie eines des Arms heißt. Meldet mit einer Zeile, dass es läuft."""
    return subprocess.Popen([sys.executable, '-c', textwrap.dedent(code), '/roboterarm_pruefung/probe'],
                            stdout=subprocess.PIPE, text=True,
                            env={k: v for k, v in {**os.environ, **umgebung}.items() if v is not None})


@pytest.mark.skipif(not Path('/proc/net/udp').exists(), reason='nur unter Linux')
@pytest.mark.parametrize('ip, offen', [('0.0.0.0', True), ('127.0.0.1', False)])
def test_a_real_socket_is_found(ip, offen):
    domaene = next(d for d in range(60, 100) if not netz._offene_sockets(d, Path('/proc')))
    probe = starte(f"""
        import socket, time
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(('{ip}', {7400 + 250 * domaene + 10}))
        print('da', flush=True); time.sleep(30)""")
    try:
        assert probe.stdout.readline() == 'da\n'
        assert netz.erreichbare(domaene) == ([f'probe (Prozess {probe.pid})'] if offen else [])
    finally:
        probe.kill()
        probe.wait()


KNOTEN = """
    import sys, time, rclpy
    from rclpy.node import Node
    rclpy.init(); knoten = Node('probe'); print('da', flush=True); time.sleep(30)"""


@pytest.mark.parametrize('von_aussen', [{}, {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}, {'ROS_LOCALHOST_ONLY': '1'}])
def test_the_installed_ros_obeys_the_profile(von_aussen):
    """Nimmt das Fast DDS dieses Rechners das Profil wirklich an, auch gegen die Umgebung? Braucht ROS."""
    pytest.importorskip('rclpy')
    domaene = 60 + os.getpid() % 30
    offen = starte(KNOTEN, ROS_DOMAIN_ID=str(domaene))
    zu = starte(KNOTEN, **{**von_aussen, **netz.umgebung(), 'ROS_DOMAIN_ID': str(domaene)})
    try:
        assert offen.stdout.readline() == zu.stdout.readline() == 'da\n'
        time.sleep(0.5)
        assert netz.erreichbare(domaene) == [f'probe (Prozess {offen.pid})']
        speicher = Path(f'/proc/{zu.pid}/maps').read_text()
        assert '/fastrtps_' not in speicher and '/fastdds_' not in speicher, 'kein gemeinsamer Speicher'
    finally:
        for programm in (offen, zu):
            programm.kill()
            programm.wait()
