"""Independently check timing and SI samples against TUM VI static2 rows."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

p = argparse.ArgumentParser()
p.add_argument("--cli", type=Path, required=True)
p.add_argument("--config", type=Path, required=True)
p.add_argument("--out", type=Path)
args = p.parse_args()
if not args.config.is_file():
    print("BLOCKED_REAL_DATA prepare TUM VI static2 first")
    raise SystemExit(77)
source = args.config.with_name("imu.csv")
with tempfile.TemporaryDirectory() as temp:
    target = args.out or Path(temp) / "normalized"
    run = subprocess.run([args.cli, "channels", "--config", args.config, "--output", target],
                         capture_output=True, check=True, timeout=120)
    doc = json.loads(run.stdout)
    assert doc == json.loads((target / "diagnostics.json").read_bytes())
    d = doc["channels"][0]
    assert d["sha256"] == hashlib.sha256(source.read_bytes()).hexdigest()
    assert d["samples"] == 786430 and d["six_axis"]
    assert d["saturation_fraction"] is None
    assert sum(d["counts"].values()) == 0
    with source.open() as raw, (target / d["rows"]).open() as norm:
        a, b = csv.reader(raw), csv.reader(norm)
        keys, fields = next(a), next(b)
        indices = [fields.index(k) for k in keys]
        times = []
        for i, x in enumerate(a):
            y = next(b)
            times.append(int(x[0]))
            assert int(y[0]) == i+2 and y[indices[0]] == x[0]
            if i % 997 == 0 or i == d["samples"]-1:
                assert all(float(y[j]) == float(v) for j, v in zip(indices[1:], x[1:]))
        assert not next(b, None) and len(times) == d["samples"]
    dt = sorted(b-a for a, b in zip(times, times[1:]))
    assert d["median_ns"] == dt[len(dt)//2] and d["max_ns"] == dt[-1]
    assert d["p95_ns"] == dt[(95*len(dt)-1)//100]
    assert d["valid_ns"] == times[-1] - times[0]
    print({k: d[k] for k in ("samples", "valid_ns", "rate_hz", "median_ns", "p95_ns", "max_ns", "sha256")})
