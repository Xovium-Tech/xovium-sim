"""Verify CSV time alignment, error signs, report output and regression failure."""
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import validate

with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    flight, ref = root/'flight.csv', root/'ref.csv'
    flight.write_text('time_us,n,tas_mps\n100,0,10\n4100,2,12\n8100,4,14\n')
    ref.write_text('time_us,n,tas_mps\n100,-1,10\n2100,2,11\n8100,2,13\n')
    subprocess.run([sys.executable, '-B', validate.__file__, '--flight', flight, '--reference', ref,
                    '--conditions', 'Synthetic interpolation fixture', '--output', root], check=True)
    data = json.loads((root/'metrics.json').read_text())
    assert data['channels']['n'] == dict(unit='m', samples=3, rmse=math.sqrt(2), peak=2., bias=2/3)
    assert data['channels']['tas_mps']['peak'] == 1
    assert 'PASS' not in (root/'README.md').read_text()
    ET.parse(root/'residuals.svg')
    assert list(validate.compare(flight, ref, ['n'])) == ['n']
    for bad in ['time_us,n\n0,1\n4500,2', 'time_us,n\n100,0\n9100,1',
                'time_us,n\n100,0\n100,1', 'time_us,n\n200,2\n100,1',
                'time_us,n\n100,0\n200,nan', 'time_us,n\n100,0\n200,',
                'time_us,n,n\n100,0,1\n200,1,2', 'time_us,other\n100,0\n200,1']:
        ref.write_text(bad)
        try:
            validate.compare(flight, ref)
        except ValueError:
            continue
        raise AssertionError(f'Bad reference accepted: {bad}')
    errors = {key: [(0., 0.), (1., 0.)] for key in validate.LIMITS}
    errors['n'][1] = (1., .01)
    try:
        validate.report(root, errors, 'Synthetic regression failure', True)
    except SystemExit as error:
        assert 'exceeded' in str(error)
        assert not json.loads((root/'metrics.json').read_text())['channels']['n']['passed']
    else:
        raise AssertionError('Excessive error did not fail the regression test')
