#!/usr/bin/env python3
"""Compare Xovium Sim with numerical references or a supplied time-aligned flight CSV."""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
BASELINE = ROOT / 'tests/data/cessna-1000hz.csv'
REVISION = 'f172f00be70c257d5bec8b3c192928e0f9afe659'
UNITS = {**dict.fromkeys(('n', 'e', 'd', 'agl_m', 'altitude_msl_m', 'ground_msl_m'), 'm'),
         **dict.fromkeys(('vn', 've', 'vd', 'tas_mps'), 'm/s'),
         **dict.fromkeys(('p', 'q', 'r', 'gx', 'gy', 'gz'), 'rad/s'),
         **dict.fromkeys(('ax', 'ay', 'az'), 'm/s²'),
         **dict.fromkeys(('aileron', 'elevator', 'rudder', 'throttle', 'servo', 'motor'), '1'),
         **dict.fromkeys(('pitot_pa', 'pressure_pa'), 'Pa'),
         **dict.fromkeys(('lift', 'drag', 'thrust', 'gear'), 'N')}
# Limits are numerical regression budgets in channel units, not real aircraft tolerances.
LIMITS = {**dict.fromkeys(('n', 'e', 'agl_m'), (1e-4, 5e-4)),
          **dict.fromkeys(('tas_mps', 'vn', 've', 'vd', 'p', 'q', 'r'), (3e-5, 2e-4)),
          **dict.fromkeys(('lift', 'drag', 'thrust'), (1e-10, 1e-9)),
          'gear': (5e-4, 1e-3), 'servo': (5e-6, 3e-5), 'motor': (1e-6, 5e-6)}
LABELS = {'n': 'North', 'e': 'East', 'agl_m': 'Height AGL', 'tas_mps': 'True airspeed',
          'q': 'Pitch rate', 'servo': 'Aileron response', 'gear': 'Gear support',
          'motor': 'Throttle response'}


def headers(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        fields = next(csv.reader(stream), [])
    if 'time_us' not in fields or len(set(fields)) != len(fields):
        raise ValueError(f'{path.name} requires unique headers including time_us')
    return fields


def read_trace(path, fields):
    times, rows = [], []
    with path.open(encoding='utf-8-sig', newline='') as stream:
        for i, row in enumerate(csv.DictReader(stream), 2):
            try:
                stamp = int(row['time_us'])
                sample = [float(row[k]) for k in fields]
            except (TypeError, ValueError, KeyError) as exc:
                raise ValueError(f'{path.name} line {i} has an invalid time or measurement') from exc
            if (times and stamp <= times[-1]) or not all(map(math.isfinite, sample)):
                raise ValueError(f'{path.name} line {i} requires increasing time and finite measurements')
            times.append(stamp)
            rows.append(sample)
    if len(times) < 2:
        raise ValueError(f'At least two samples required in {path.name}')
    return times, rows


def compare(flight, reference, channels=None, regression=False):
    available = set(headers(flight)) & set(headers(reference))
    fields = channels or [key for key in UNITS if key in available]
    if not fields or len(fields) != len(set(fields)) or not set(fields) <= available.intersection(UNITS):
        raise ValueError('Choose distinct supported channels present in both CSV files')
    t, values = read_trace(flight, fields)
    times, expected = read_trace(reference, fields)
    if times[0] < t[0] or times[-1] > t[-1]:
        raise ValueError('Simulation must cover the entire reference interval. No extrapolation.')
    if regression and (t != list(range(0, 60_000_001, 4000)) or times != list(range(0, 60_000_001, 100000))):
        raise ValueError('Unexpected flight sampling grid')
    errors = {k: [] for k in fields}
    for stamp, row in zip(times, expected):
        j = max(1, bisect.bisect_left(t, stamp))
        fraction = (stamp - t[j-1]) / (t[j] - t[j-1])
        for k, a, b, target in zip(fields, values[j-1], values[j], row):
            value = b if fraction == 1 else a + fraction * (b-a)
            errors[k].append(((stamp-times[0])/1e6, value-target))
    return errors


def analytic(key, x):
    if key in ('lift', 'drag'):
        alpha = math.radians(x)
        cl = .25 + 4.8*alpha
        cd = .035 + .065*cl**2 + .3*(1-math.cos(alpha))
        return .5 * 1.2 * 16**2 * .45 * (cl if key == 'lift' else cd)
    if key == 'thrust':
        return 17 * max(0., 1-x/40)
    if key == 'gear':
        return 1.67000006 * 9.80665
    # Closed-form continuous response. The production servo integrates in half-steps.
    rate, tau = {'servo': (8., .04), 'motor': (4., .08)}[key]
    switch = .733/rate - tau
    return rate*x if x <= switch else .733 - rate*tau*math.exp(-(x-switch)/tau)


def benchmark(build):
    with tempfile.TemporaryDirectory() as tmp:
        flight = Path(tmp)/'demo.csv'
        subprocess.run([build/'xovium-sim', '--demo', '--speed', '0', '--seconds', '60',
                        '--hz', '500', '--csv', flight], stdout=subprocess.DEVNULL, check=True)
        fields = ['n', 'e', 'agl_m', 'tas_mps', 'vn', 've', 'vd', 'p', 'q', 'r']
        errors = compare(flight, BASELINE, fields, regression=True)
    bench = subprocess.check_output([build/'physics_probe'], text=True)
    for name, position, value in csv.reader(bench.splitlines()):
        x = float(position)
        errors.setdefault(name, []).append((x, float(value) - analytic(name, x)))
    counts = dict(lift=23, drag=23, thrust=46, servo=250, motor=250, gear=251)
    if errors.keys() != LIMITS.keys() or any(len(errors[k]) != n for k, n in counts.items()):
        raise ValueError('Incomplete numerical benchmark')
    return errors


def metrics(values):
    errors = [y for _, y in values]
    if not all(math.isfinite(v) for sample in values for v in sample):
        raise ValueError('Non-finite residual')
    return dict(samples=len(errors), rmse=math.sqrt(math.fsum(e*e for e in errors)/len(errors)),
                bias=math.fsum(errors)/len(errors), peak=max(map(abs, errors)))


def plot(path, series, results):
    # Each panel has an independent, symmetric vertical scale with an explicit zero line.
    height = 68 + 194*((len(series)+1)//2)
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="1080" height="{height}" viewBox="0 0 1080 {height}">',
           '<title>Simulation minus reference, by channel</title>',
           '<style>text{font:14px sans-serif;fill:#41556b}.title{font:bold 18px sans-serif;fill:#132d48}</style>',
           '<rect width="100%" height="100%" fill="#f1f5fa"/>',
           '<text x="24" y="39" class="title">RC Cessna   /   Simulation − reference</text>',
           '<text x="1050" y="39" text-anchor="end">Independent scales · elapsed time in seconds</text>']
    for i, (key, samples) in enumerate(series.items()):
        peak = results[key]['peak'] or 1
        start = samples[0][0] if key == 'gear' else 0
        span = samples[-1][0]-start
        points = ' '.join(f'{98+390*(x-start)/span:.2f},{99-49*y/peak:.2f}' for x, y in samples)
        svg.extend([f'<g transform="translate({20+530*(i%2)} {58+194*(i//2)})">',
                    '<rect width="510" height="180" rx="9" fill="#fff"/>',
                    f'<text class="title" x="18" y="27">{LABELS.get(key,key)} ({UNITS[key]})</text>',
                    f'<text x="488" y="27" text-anchor="end">RMSE  {results[key]["rmse"]:.3g}</text>'])
        for y, v in [(50, peak), (99, 0), (148, -peak)]:
            color = '#b1c1d1' if v == 0 else '#e4eaf1'
            svg += [f'<path d="M98 {y}h390" stroke="{color}"/>',
                    f'<text x="87" y="{y+5}" text-anchor="end">{v:.2g}</text>']
        for j in range(5):
            svg.append(f'<text x="{98+97.5*j}" y="169" text-anchor="middle">{start+span*j/4:.4g}</text>')
        svg += [f'<polyline points="{points}" stroke="#007971" stroke-width="1.8" fill="none"/>', '</g>']
    path.write_text('\n'.join(svg+['</svg>'])+'\n', encoding='utf-8')


def report(output, series, conditions, regression):
    output.mkdir(parents=True, exist_ok=True)
    results = {}
    failed = []
    for key, samples in series.items():
        entry = metrics(samples)
        entry['unit'] = UNITS[key]
        if regression:
            rms, peak = LIMITS[key]
            entry.update(rmse_limit=rms, peak_limit=peak, passed=entry['rmse'] <= rms and entry['peak'] <= peak)
            if not entry['passed']:
                failed.append(key)
        results[key] = entry
    kind = 'Numerical regression' if regression else 'Supplied CSV comparison'
    data = dict(kind=kind, conditions=conditions, channels=results)
    if regression:
        data['baseline_commit'] = REVISION
    (output/'metrics.json').write_text(json.dumps(data, indent=2, allow_nan=False, ensure_ascii=False)+'\n')
    charts = ('n', 'e', 'agl_m', 'tas_mps', 'q', 'servo', 'motor', 'gear') if regression else series
    plot(output/'residuals.svg', {k: series[k] for k in charts}, results)
    lines = [f'# RC Cessna · {kind}', '', conditions, '']
    if regression:
        lines += [f'The frozen 1000 Hz reference comes from [`{REVISION[:7]}`](https://github.com/Xovium-Tech/xovium-sim/commit/{REVISION}). '
                  'The comparison measures discretization and model changes. No aircraft measurements were used.', '',
                  '## Bench conditions', '',
                  '- Lift and drag use the unstalled polar at 16 m/s, 1.2 kg/m³, 0.45 m² and −10° to +12° in 1° steps. '
                  'Thrust is the full-minus-idle axial force from 0 to 45 m/s in 1 m/s steps.',
                  '- Servo and motor responses use a 0.733 step for 1 s. The references integrate a rate limit of 8 or 4 per second '
                  'followed by exponential settling with time constants of 40 or 80 ms.',
                  '- Gear support uses the sum of three wheel compressions at 1750 N/m against the static weight '
                  'of 1.67000006 kg at 9.80665 m/s² from 1 to 2 s. The aircraft is disarmed.', '']
    lines += ['## Residuals', '', 'Errors are simulated minus reference values. Each reference sample has equal weight. '
              'Bias is the signed mean. Peak is the largest absolute error. RMSE is the square root of the mean squared error.',
              '', '![Residuals with independent units and scales](residuals.svg)', '',
              '| Channel | Unit | Samples | RMSE | Bias | Peak | RMSE / peak limits | Result |',
              '|:--|:--|--:|--:|--:|--:|--:|:--|']
    for name, m in results.items():
        limits = f"{m['rmse_limit']:g} / {m['peak_limit']:g}" if regression else '—'
        verdict = ('FAIL' if name in failed else 'PASS') if regression else 'Measured difference'
        lines.append(f"| {name} | {m['unit']} | {m['samples']} | {m['rmse']:.5g} | {m['bias']:.5g} | "
                     f"{m['peak']:.5g} | {limits} | {verdict} |")
    lines += ['', '[Full precision results](metrics.json)', '']
    (output/'README.md').write_text('\n'.join(lines), encoding='utf-8')
    if failed:
        raise SystemExit('Numerical limits exceeded for '+', '.join(failed))
    print(f'{kind} · {len(results)} channels · {output}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--build-dir', type=Path)
    parser.add_argument('--flight', type=Path, help='Simulator CSV')
    parser.add_argument('--reference', type=Path, help='Reference CSV on the same time base')
    parser.add_argument('--conditions', help='Source, aircraft, weather and test conditions')
    parser.add_argument('--channels', nargs='+', choices=sorted(UNITS))
    args = parser.parse_args()
    if args.build_dir:
        if any((args.reference, args.flight, args.conditions, args.channels)):
            parser.error('Choose the standard benchmark or a CSV comparison')
        series = benchmark(args.build_dir.resolve())
        conditions = ('RC Cessna demo controller, flat runway at 489.4 m MSL, zero wind, 60 s. '
                      'The candidate integrates at 500 Hz and exchanges controls at 250 Hz. '
                      'The flight trace is compared at 10 Hz from brake release through climb and orbit. '
                      'Thresholds below are regression budgets for the software.')
    elif args.flight and args.reference and args.conditions:
        series = compare(args.flight, args.reference, args.channels)
        conditions = args.conditions
    else:
        parser.error('Provide --build-dir or --flight, --reference and --conditions')
    report(args.output, series, conditions, bool(args.build_dir))


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        raise SystemExit(str(error))
