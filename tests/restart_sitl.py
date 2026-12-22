"""Drop only the PX4 child of this test session and verify an uninterrupted simulation."""
import csv
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time

root = Path(__file__).resolve().parents[1]


def exercise(folder, airborne):
    log, path = folder / 'runner.log', folder / 'flight.csv'
    flags = ['--takeoff', '--speed', '3', '--seconds', '75'] if airborne else ['--seconds', '5']
    cmd = [sys.executable, root / 'tools/run.py', '--px4', '--headless', '--instance', '173',
           '--csv', path, *flags]
    with log.open('w') as stream, subprocess.Popen(cmd, stdout=stream, stderr=subprocess.STDOUT) as child:
        deadline = time.monotonic() + 80

        def wait_for(token):
            while time.monotonic() < deadline:
                text = log.read_text()
                if token in text:
                    return text
                if child.poll() is not None:
                    break
                time.sleep(.04)
            raise RuntimeError(f'Missing {token}\n{log.read_text()[-1500:]}')

        try:
            text = wait_for('SIM t=36.' if airborne else 'SIM t=1.')
            pid = int(re.search(r'PX4 SITL pid=(\d+)', text)[1])
            # Only signal a direct child in this fresh local process tree.
            children = Path(f'/proc/{child.pid}/task/{child.pid}/children').read_text().split()
            if str(pid) not in children or Path(f'/proc/{pid}/exe').resolve().name != 'px4':
                raise RuntimeError('Cannot identify the owned SITL child')
            os.kill(pid, signal.SIGKILL)
            text = wait_for('PX4 CONNECTED session=2')
            assert text.count('Session ') == 1 and text.count('PX4 SITL pid=') == 2, text
            if airborne:
                text = wait_for('PX4 HOLD airborne')
                time.sleep(.5)
                assert child.poll() is None and 'SIM t=' not in log.read_text().split('PX4 DISCONNECTED')[1]
                print('PASS airborne state held after SITL restart without re-arming')
            else:
                assert child.wait(timeout=30) == 0, log.read_text()
                assert log.read_text().count('PX4 LOCKSTEP') == 2
                with path.open() as source:
                    rows = list(csv.DictReader(source))
                assert [int(r['time_us']) for r in rows] == list(range(0, 5_000_001, 4000))
                assert all(r['armed'] == '0' for r in rows)
                print('PASS automatic SITL restart on ground and continuous CSV')
        finally:
            if child.poll() is None:
                child.terminate()
                child.wait(timeout=25)


if __name__ == '__main__':
    for in_flight in (False, True):
        with tempfile.TemporaryDirectory() as tmp:
            exercise(Path(tmp), in_flight)
