"""Loopback MAVLink 2 peer. No PX4 installation, Internet or Python packages required."""
import contextlib
import csv
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import time

binary = Path(sys.argv[1]).resolve()


def actuator(stamp, controls=None, flags=1):
    # HIL_ACTUATOR_CONTROLS, common.xml message 93, CRC_EXTRA 47.
    values = controls or (0., 0., 0., 0.)
    payload = struct.pack('<QQ16fB', stamp, flags, *values, *([0.] * 12), 128 if controls else 0)
    body = bytes([81, 0, 0, 1, 1, 1, 93, 0, 0]) + payload
    crc = 0xffff
    for byte in body + bytes([47]):
        v = (crc ^ byte) & 255
        v ^= (v << 4) & 255
        crc = (crc >> 8) ^ (v << 8) ^ (v << 3) ^ (v >> 4)
    return b'\xfd' + body + struct.pack('<H', crc)


def sensor(sock, first=False):
    messages = []
    while True:
        header = sock.recv(10, socket.MSG_WAITALL)
        assert len(header) == 10 and header[0] == 253, header
        data = sock.recv(header[1]+2, socket.MSG_WAITALL)
        messages.append(int.from_bytes(header[7:], 'little'))
        if messages[-1] == 107:
            if first:
                assert messages == [0, 113, 115, 107], messages
            return struct.unpack_from('<Q', data)[0]


@contextlib.contextmanager
def simulation(root, seconds, speed):
    root.mkdir()
    with socket.socket() as test:
        test.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        for port in range(4814, 4750, -1):
            try:
                test.bind(('127.0.0.1', port))
                break
            except OSError:
                continue
        else:
            raise RuntimeError('No free SITL test port')
    command = [binary, '--px4', '--instance', str(port-4560), '--seconds', str(seconds),
               '--speed', str(speed), '--csv', 'state.csv', '--view-file', 'pose']
    with (root/'log').open('w') as log, subprocess.Popen(command, cwd=root, stdout=log, stderr=log) as proc:
        try:
            deadline = time.monotonic() + 5
            while 'LISTENING' not in (root/'log').read_text():
                assert proc.poll() is None and time.monotonic() < deadline, (root/'log').read_text()
                time.sleep(.01)
            yield proc, lambda: socket.create_connection(('127.0.0.1', port), 8)
        finally:
            if proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=2)


with tempfile.TemporaryDirectory() as tmp:
    work = Path(tmp)
    ground = work/'ground'
    with simulation(ground, .24, 1) as (proc, connect):
        with connect() as sock:
            sock.sendall(actuator(sensor(sock, True)))
            stamp = sensor(sock)
            sock.sendall(actuator(stamp)[:17])
        saved = (ground/'pose').read_bytes()
        with connect() as sock:
            fresh = sensor(sock, True)
            assert fresh > stamp
            sock.sendall(actuator(fresh))
            blocked = sensor(sock)
            assert struct.unpack_from('<q', (ground/'pose').read_bytes(), 8)[0] == 8000
            # Old or future control frames must not advance the aircraft. Let the peer go silent.
            sock.sendall(actuator(stamp) + actuator(blocked + 4000))
            assert not sock.recv(1), 'actuator timeout did not close the old connection'
        with connect() as sock:
            assert struct.unpack_from('<q', saved, 8)[0] == 4000
            assert struct.unpack_from('<q', (ground/'pose').read_bytes(), 8)[0] == 8000
            start = time.monotonic()
            for step in range(58):
                sock.sendall(actuator(sensor(sock, step == 0)))
            assert proc.wait(timeout=5) == 0
            assert time.monotonic()-start >= .18, 'wall-clock catch-up after pause'
        with (ground/'state.csv').open() as source:
            assert [int(r['time_us']) for r in csv.DictReader(source)] == list(range(0, 240001, 4000))
        assert (ground/'log').read_text().count('PX4 LOCKSTEP') == 3

    # Drive a takeoff, reconnect a disarmed peer, then restore armed controls.
    subprocess.run([binary, '--demo', '--speed', '0', '--seconds', '5', '--csv', work/'commands.csv'],
                   check=True, stdout=subprocess.DEVNULL)
    air = work/'air'
    with simulation(air, 5.004, 0) as (proc, connect):
        with connect() as sock, (work/'commands.csv').open() as f:
            rows = csv.DictReader(f)
            next(rows)
            for r in rows:
                cmd = tuple(float(r[k]) for k in ('aileron', 'elevator', 'rudder', 'throttle'))
                sock.sendall(actuator(sensor(sock), cmd))
            sensor(sock)
        before = (air/'pose').read_bytes()
        assert struct.unpack_from('<d', before, 120)[0] > 4
        with connect() as sock:
            for _ in range(4):
                sock.sendall(actuator(sensor(sock)))
            stamp = sensor(sock)
            assert before == (air/'pose').read_bytes()
            sock.sendall(actuator(stamp, cmd))
            assert proc.wait(timeout=5) == 0
        assert 'PX4 HOLD airborne' in (air/'log').read_text()
        assert struct.unpack_from('<q', (air/'pose').read_bytes(), 8)[0] == 5004000

    with simulation(work/'interrupt', 0, 0) as (proc, connect):
        with connect() as sock:
            sensor(sock)
        time.sleep(.1)
        proc.terminate()
        assert proc.wait(timeout=2) == 0
    with simulation(work/'invalid', 0, 0) as (proc, connect):
        with connect() as sock:
            sock.sendall(actuator(sensor(sock), flags=0))
            assert proc.wait(timeout=2) != 0
        assert 'lockstep required' in (work/'invalid/log').read_text()
    print('PASS TCP reset, actuator timeout, clock continuity, airborne hold/resume and cancellation')
