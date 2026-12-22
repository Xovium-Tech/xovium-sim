"""Opt-in tests against an installed PX4 v1.16 SITL and/or Unreal 5.6 on Linux."""
import argparse
import csv
import hashlib
import json
import signal
from pathlib import Path
import re
import subprocess as sp
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def flight(output, *flags):
    command = [sys.executable, ROOT / "tools/run.py", *flags, "--csv", output]
    with sp.Popen(command, text=True, stdout=sp.PIPE, cwd=ROOT) as proc:
        try:
            stdout, _ = proc.communicate(timeout=360)
        except (KeyboardInterrupt, sp.TimeoutExpired):
            proc.send_signal(signal.SIGTERM)
            proc.communicate(timeout=30)
            raise
        if proc.returncode:
            raise RuntimeError(stdout[-1000:])
    folder = Path(stdout.splitlines()[0].removeprefix('Session '))
    print(folder, flush=True)
    return folder


def visual(folder, terrain):
    text = (folder / 'view.log').read_text(errors="replace")
    assert "RC Cessna: 12 parts" in text
    if terrain:
        assert 'XOVIUM_TERRAIN_READY' in text and 'XOVIUM_TERRAIN_TILE' in text
    poses = re.findall(r'XOVIUM_POSE time_us=(\d+) world_cm=.*?Z=([-\d.]+) frame=(\d+)', text)
    assert len(poses) > 5 and max(float(p[1]) for p in poses) > 500, poses
    assert all(int(b[0]) > int(a[0]) for a, b in zip(poses, poses[1:]))
    return poses


def view_parity(work, terrain):
    options = ['--demo', '--speed', '2', '--seconds', '14']
    if terrain:
        options += ['--terrain', terrain.resolve()]
    csv_path = work / 'headless.csv'
    flight(csv_path, '--headless', *options)
    reference = csv_path.read_bytes()
    for fps in (30, 60, 120):
        csv_path = work / f'view-{fps}.csv'
        folder = flight(csv_path, '--offscreen', '--fps', str(fps), *options)
        poses = visual(folder, terrain)
        first, last = poses[1], poses[-1]
        rate = (int(last[2])-int(first[2])) * 2e6 / (int(last[0])-int(first[0]))
        assert 0 < rate < fps * 1.15, rate
        assert csv_path.read_bytes() == reference
        print(f"PASS {fps} fps cap, measured {rate:.1f}, CSV matches headless", flush=True)
    print("Demo sha256", hashlib.sha256(reference).hexdigest())


def sitl(work, with_view, screenshot, terrain):
    options = ['--px4', '--takeoff', '--hz', '1000', '--seconds', '75']
    if terrain:
        options += ['--terrain', terrain.resolve()]
    if with_view:
        options += ['--speed', '3', '--offscreen']
        if screenshot:
            options += ['--screenshot', screenshot.resolve(), '--shot-at', '23']
    else:
        options += ['--speed', '0', '--headless']
    output = work / 'sitl.csv'
    folder = flight(output, *options)
    if with_view:
        visual(folder, terrain)
    assert 'PX4 LOCKSTEP' in (folder / 'sim.log').read_text()
    assert 'Takeoff detected' in (folder / 'px4.log').read_text(errors='replace')
    with output.open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 75*250 + 1 and rows[0]['armed'] == '0'
    steady = rows[-20*250:]
    assert all(r['armed'] == '1' for r in steady)
    assert rows[0]['wheels_on_ground'] == '3'
    assert all(r['wheels_on_ground'] == '0' for r in steady)
    heights = [float(r['agl_m']) for r in steady]
    assert 20 < min(heights) <= max(heights) < 45, (min(heights), max(heights))
    print(f"PASS PX4 75 s, last 20 s height {min(heights):.2f}..{max(heights):.2f} m", flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--unreal', action='store_true')
    p.add_argument('--px4', action='store_true')
    terrain = p.add_mutually_exclusive_group()
    terrain.add_argument('--terrain', nargs='?', type=Path, metavar='FILE',
                         const=ROOT.parent/'xovium/shared/worlds/dynamic_terrain/terrain.json')
    terrain.add_argument('--synthetic-terrain', action='store_true', help='use a local sloped DEM without tile services')
    p.add_argument('--screenshot', type=Path, help='save a PNG from the PX4 and Unreal test')
    args = p.parse_args()
    if args.screenshot and not (args.px4 and args.unreal):
        p.error("--screenshot requires --px4 --unreal")
    if not (args.px4 or args.unreal):
        p.error("choose --unreal or --px4 or both")
    with tempfile.TemporaryDirectory() as path:
        if args.synthetic_terrain:
            from tiles import fill_cache
            origin = dict(latitude=47.397742, longitude=8.545594)
            fill_cache(Path(path), zoom=15, **origin)
            args.terrain = Path(path)/'terrain.json'
            args.terrain.write_text(json.dumps(dict(schema=1, origin=dict(**origin, altitude=489.4),
                                                    cache='cache', zoom=15, radius=1)))
        if args.unreal:
            view_parity(Path(path), args.terrain)
        if args.px4:
            sitl(Path(path), args.unreal, args.screenshot, args.terrain)
