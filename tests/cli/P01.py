"""Exercise the installed binary interface without requiring Qt or ROS."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

cli = Path(sys.argv[1]).resolve()


def run(*args, ok=True):
    result = subprocess.run([cli, *args], capture_output=True)
    if ok:
        assert result.returncode == 0, (args, result.returncode, result.stderr)
        return json.loads(result.stdout)
    assert result.returncode != 0 and result.stderr, args


info = run('doctor', '--json')
assert info['schema_version'] == 2 and info['version'].startswith('2.')
assert info['modules']['mono'] and not info['bridges']['ros1'] and not info['bridges']['ros2']
assert all(info['dependencies'][key] for key in ('OpenCV', 'Ceres', 'Eigen', 'OpenSSL', 'SQLite'))
assert len(info['models']) == 4
run('doctor', '--invalid', ok=False)
with tempfile.TemporaryDirectory(dir='.') as tmp:
    root = Path(tmp).resolve()
    old = root / '旧工程.json'
    out = root / '新工程'
    legacy = dict(version=1, root='照片', board=dict(inner_cols=9, inner_rows=6),
                  step_m=0.03, size=[640,480], options={}, frames=[], key='', id='',
                  final='', recommended='', runs={})
    legacy['history'] = [legacy.copy()]
    legacy['A'] = legacy['history'][0]
    source = json.dumps(legacy, ensure_ascii=False).encode()
    old.write_bytes(source)
    stamp = old.stat().st_mtime_ns
    def migrate(ok):
        return run('migrate', '--project', old, '--output', out, ok=ok)
    migrate(True)
    assert old.read_bytes() == source and old.stat().st_mtime_ns == stamp
    assert (out/'backup'/'project.v1.json').read_bytes() == source
    migrated = json.loads((out/'project.json').read_bytes())
    assert migrated['schema_version'] == 2
    for item in (migrated['mono'], migrated['mono']['A'], migrated['mono']['history'][0]):
        assert (out / item['root']).resolve() == root / '照片'
        assert item['step_m'] == 0.03
    migrate(False)
    out = root / '拒绝损坏'
    legacy['history'][0]['version'] = 5
    old.write_text(json.dumps(legacy))
    migrate(False)
    assert not out.exists()
print('PASS P01 doctor and migration')
