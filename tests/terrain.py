"""End-to-end flight over local and streamed Terrarium tiles, no external services."""
import csv
import json
from pathlib import Path
import struct
import subprocess as sp
import sys
import tempfile
import zlib

binary = sys.argv[1]
zoom = 20
mid = 1 << (zoom-1)


def chunk(tag, data):
    return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag+data))


def fill_cache(root, cliff=False):
    for y in range(-7, 4):
        pixels = bytearray()
        for row in range(256):
            sample = y*256 + row
            # 1 metre per XYZ tile, or a sudden 10 m cliff 2 m ahead.
            delta = (2560 if sample < -14 else 0) if cliff else -sample
            pixels += b'\x00' + ((32768+60)*256 + delta).to_bytes(3, 'big')*256
        image = (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>2I5B', 256, 256, 8, 2, 0, 0, 0))
                 + chunk(b'IDAT', zlib.compress(pixels)) + chunk(b'IEND', b''))
        for x in range(-4, 5):
            out = root/'cache'/'elevation'/'terrarium'/str(zoom)/str(mid+x)/f'{mid+y}.png'
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_bytes(image)


def inspect_tile(path, row):
    data = path.read_bytes()
    sig, x, y, images = struct.unpack_from('=IiiI', data)
    assert sig == 0x58565401 and images == 0 and path.stem == f'{x}_{y}'
    assert y <= mid-3, "view did not recenter on the moving aircraft"
    north = struct.unpack_from('=257d', data, 16)
    east = struct.unpack_from('=257d', data, 16+257*8)
    heights = struct.unpack_from('=66049f', data, 16+514*8)
    n, e = float(row['n']), float(row['e'])
    i = next(i for i in range(256) if north[i] >= n >= north[i+1])
    j = next(j for j in range(256) if east[j] <= e <= east[j+1])
    u = (e-east[j])/(east[j+1]-east[j])
    v = (n-north[i])/(north[i+1]-north[i])
    a = i*257+j
    h1, h2, h3, h4 = (heights[k] for k in (a, a+1, a+257, a+258))
    rendered = ((1-u-v)*h1 + u*h2 + v*h3 if u+v <= 1 else
                (1-v)*h2 + (1-u)*h3 + (u+v-1)*h4)
    assert abs(rendered - (float(row['ground_msl_m'])-400)) < 1e-5


with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    config, visible, headless, pose = [root/name for name in ('terrain.json', 'visual.csv', 'sim.csv', 'pose')]
    config.write_text(json.dumps(dict(schema=1, origin=dict(latitude=0, longitude=0, altitude=400),
                                      cache='cache', zoom=zoom, radius=1)))
    command = [binary, '--demo', '--speed', '0', '--seconds', '8', '--terrain', config]
    failed = sp.run(command, capture_output=True, timeout=5)
    assert failed.returncode == 1 and b'missing or unreadable elevation' in failed.stderr
    fill_cache(root)
    files = {f: f.stat().st_mtime_ns for f in (root/'cache').rglob('*')}
    sp.run([*command, '--csv', headless], check=True, timeout=8)
    assert set(root.iterdir()) == {headless, config, root/'cache'}
    sp.run([*command, '--csv', visible, '--view-file', pose], check=True, timeout=8)
    assert headless.read_bytes() == visible.read_bytes()
    assert files == {f: f.stat().st_mtime_ns for f in (root/'cache').rglob('*')}
    with headless.open() as f:
        rows = list(csv.DictReader(f))
    assert rows[0]['wheels_on_ground'] == '3' and rows[-1]['wheels_on_ground'] == '0'
    assert float(rows[0]['ground_msl_m']) == 400
    assert float(rows[-1]['ground_msl_m']) > 402 and float(rows[-1]['agl_m']) > 10
    for r in rows:
        assert abs(float(r['altitude_msl_m']) - float(r['ground_msl_m']) - float(r['agl_m'])) < 1e-9
    tiles = root/'pose.terrain'
    version, center, *others = (tiles/'index').read_text().splitlines()
    assert version == 'XVT1' and len(others) == 8
    assert {p.stem for p in tiles.glob('*.xvt')} == {center, *others}
    inspect_tile(tiles/(center+'.xvt'), rows[-1])

    # A local XYZ source exercises the same downloader and atomic cache writes
    # as a remote service, including prefetch over multiple tile boundaries.
    streaming = json.loads(config.read_text())
    source = (root/'cache'/'elevation'/'terrarium').as_uri()+'/{z}/{x}/{y}.png'
    streaming.update(cache='read-only', elevation_url=source, imagery_url=source,
                     imagery_extension='png', imagery_zoom=zoom)
    live = root/'live.json'
    live.write_text(json.dumps(streaming))
    cache = root/'downloads'
    auto = [*command[:-1], live, '--terrain-cache', cache]
    cold = sp.run([*auto, '--terrain-offline'], capture_output=True, timeout=5)
    assert cold.returncode == 1 and not cache.exists()
    sp.run([*auto, '--csv', root/'auto.csv'], check=True, timeout=10)
    assert (root/'auto.csv').read_bytes() == headless.read_bytes()
    assert not (cache/'imagery').exists() and not (root/'read-only').exists()
    dem = list((cache/'elevation').rglob('*.png'))
    assert any(int(f.stem) <= mid-4 for f in dem), "no new elevation beyond startup window"
    initial = next(f for f in dem if f.stem == str(mid) and f.parent.name == str(mid))
    initial.write_bytes(b'broken PNG')
    sp.run([*auto, '--view-file', root/'stream', '--csv', root/'stream.csv'], check=True, timeout=10)
    assert (root/'stream.csv').read_bytes() == headless.read_bytes()
    assert initial.read_bytes().startswith(b'\x89PNG')
    assert any(int(f.stem) <= mid-4 for f in (cache/'imagery').rglob('*.png'))
    packet = root/'stream.terrain'/(center+'.xvt')
    assert struct.unpack_from('=I', packet.read_bytes(), 12) == (1,)
    assert not list(cache.rglob('*.part.*'))
    assert files == {f: f.stat().st_mtime_ns for f in (root/'cache').rglob('*')}
    # Reopen the private cache after disconnecting the provider.
    (root/'cache').rename(root/'disconnected')
    sp.run([*auto, '--terrain-offline', '--csv', root/'offline.csv'], check=True, timeout=5)
    assert (root/'offline.csv').read_bytes() == headless.read_bytes()
    (root/'disconnected').rename(root/'cache')
    # The configured source directory must never become the download target.
    denied = sp.run([*auto[:-1], root/'read-only'/'nested'], capture_output=True, timeout=5)
    assert denied.returncode == 1 and not (root/'read-only').exists()

    fill_cache(root, cliff=True)
    failed = sp.run(command, capture_output=True, timeout=8)
    assert failed.returncode == 1 and b'airframe hit terrain' in failed.stderr, failed
