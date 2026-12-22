"""Exercise the CLI, shared frame format, reader contention and headless repeatability."""
import csv
import fcntl
import math
from pathlib import Path
import struct
import subprocess as sp
import sys
import tempfile
import time

binary = sys.argv[1]
frame = struct.Struct("=Qq14d")
assert frame.size == 128
with tempfile.TemporaryDirectory() as tmp:
    here = Path(tmp)
    headless, visible, pose = [here / name for name in ('headless.csv', 'view.csv', 'pose.shm')]
    base = [binary, '--demo', '--hz', '1000', '--seconds', '8']
    sp.run([*base, '--csv', headless, '--speed', '0'], check=True, timeout=10)
    with sp.Popen([*base, '--csv', visible, '--speed', '8', '--view-file', pose]) as process:
        try:
            deadline = time.monotonic() + 5
            while not pose.exists() or pose.stat().st_size != frame.size:
                assert time.monotonic() < deadline and process.poll() is None
                time.sleep(.005)
            with pose.open('rb', buffering=0) as f:
                # A stalled reader must not change the trajectory or advance the pose.
                fcntl.flock(f, fcntl.LOCK_SH)
                first = f.read()
                time.sleep(.05)
                f.seek(0)
                assert first == f.read()
                fcntl.flock(f, fcntl.LOCK_UN)
            assert process.wait(timeout=5) == 0
        finally:
            if process.poll() is None:
                process.kill()
    assert headless.read_bytes() == visible.read_bytes()
    signature, stamp, n, e, d, *rest = frame.unpack(pose.read_bytes())
    assert signature == 0x58564F5655450002 and stamp == 8000000
    assert n > 80 and d < -15 and abs(sum(q*q for q in rest[:4])-1) < 1e-9
    with headless.open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 2001
    assert abs(float(rows[-1]['agl_m']) - rest[-1]) < 1e-10
    for i, row in enumerate(rows):
        assert int(row['time_us']) == 4000*i and all(math.isfinite(float(x)) for x in row.values())
    for bad in (['--hz', '10'], ['--speed', 'nan'], ['--seconds', '-1'], ['--demo', '--px4'],
                ['--wind', '0', '1'], ['--instance', '256'], ['--view-file', pose], ['--csv', headless]):
        assert sp.run([binary, *bad], timeout=2).returncode != 0, bad
