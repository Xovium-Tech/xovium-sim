"""Opt-in loopback integration test. No external tile servers or SDKs."""
from collections import Counter
import http.server
import json
from pathlib import Path
import struct
import subprocess as sp
import sys
import tempfile
import threading
import time
import zlib

BINARY = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / 'build/xovium-sim'
Z = 20
MID = 2 ** (Z-1)
START = f'/dem/{Z}/{MID}/{MID}.png'


def chunk(tag, data):
    return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag+data))


TILE = (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>2I5B', 256, 256, 8, 2, 0, 0, 0))
        + chunk(b'IDAT', zlib.compress((b'\x00'+b'\x80\x64\x80'*256)*256)) + chunk(b'IEND', b''))
counts = Counter()
lock = threading.Lock()
release = threading.Event()
stalled = threading.Event()


class Tiles(http.server.BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def do_GET(self):
        with lock:
            counts[self.path] += 1
            attempt = counts[self.path]
        if self.path.startswith('/stall/'):
            stalled.set()
            release.wait(7)
        if self.path.startswith('/void/'):
            self.send_error(404)
            return
        if self.path == START and attempt == 1:
            self.send_error(503)
            return
        # A 200 response with a broken body must not enter the cache.
        payload = b'not an elevation tile' if self.path == START and attempt == 2 else TILE
        self.send_response(200)
        self.send_header('Content-Length', str(len(payload)))
        self.end_headers()
        try:
            self.wfile.write(payload)
        except (BrokenPipeError, ConnectionResetError):
            pass


with tempfile.TemporaryDirectory() as tmp, http.server.ThreadingHTTPServer(('127.0.0.1', 0), Tiles) as server:
    threading.Thread(target=server.serve_forever, daemon=True).start()
    root = Path(tmp)
    base = f'http://127.0.0.1:{server.server_port}'
    # Start near the middle of a tile. A spawn exactly on the seam immediately
    # cancels the first, obsolete speculative row before it can enter the cache.
    cfg = dict(schema=1, origin=dict(latitude=-.00017, longitude=.00017, altitude=100), cache="shared",
               zoom=Z, radius=1, imagery_extension="png", imagery_zoom=Z+1,
               elevation_url=base+'/dem/{z}/{x}/{y}.png', imagery_url=base+'/img/{z}/{x}/{y}.png')
    config = root/'terrain.json'
    cache = root/'cache'
    command = [BINARY, '--terrain', config, '--terrain-cache', cache, '--demo', '--speed', '5', '--seconds', '8']

    def fly(name, *args, ok=True):
        config.write_text(json.dumps(cfg))
        run = sp.run([*command, '--csv', root/name, *args], cwd=root,
                     text=True, capture_output=True, timeout=15)
        assert (run.returncode == 0) == ok, (run.stdout, run.stderr)
        return run

    try:
        fly('cold.csv')
        assert counts[START] == 3, counts
        assert all(path.startswith('/dem/') for path in counts)
        assert any(int(Path(path).stem) <= MID-4 for path in counts)
        assert not (cache/'imagery').exists()
        assert next((cache/'elevation').glob(f'*/{Z}/{MID}/{MID}.png')).read_bytes() == TILE
        fly('visible.csv', '--view-file', 'pose')
        assert (root/'visible.csv').read_bytes() == (root/'cold.csv').read_bytes()
        assert any(path.startswith(f'/img/{Z}/') for path in counts)
        assert any(path.startswith(f'/img/{Z+1}/') for path in counts)
        index = (root/'pose.terrain/index').read_text().splitlines()
        assert len(index) == 10
        packet = (root/'pose.terrain'/(index[1]+'.xvt')).read_bytes()
        assert struct.unpack_from('=I', packet, 12) == (2,)
        before = counts.copy()
        fly('repeat.csv', '--view-file', 'repeat')
        assert before == counts, counts - before
        # Delaying all imagery must not delay the flight clock or shutdown indefinitely.
        cfg['imagery_url'] = base+'/stall/{z}/{x}/{y}.png'
        start = time.monotonic()
        fly('slow.csv', '--view-file', 'slow')
        assert stalled.is_set() and time.monotonic() - start < 5
        assert (root/'slow.csv').read_bytes() == (root/'cold.csv').read_bytes()
        release.set()
        # A bad elevation source stops before any aircraft state is published.
        cfg['elevation_url'] = base+'/void/{z}/{x}/{y}.png'
        bad = fly('bad.csv', ok=False)
        assert 'required elevation tile unavailable' in bad.stderr and not (root/'bad.csv').exists()
        assert not (root/'shared').exists() and not list(cache.rglob('*.part.*'))
        print('PASS HTTP retries, validation, DEM-only, recentering, refinement, cache hits, slow imagery and missing DEM')
    finally:
        release.set()
        server.shutdown()
