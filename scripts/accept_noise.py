"""Independently recompute overlapping Allan points for a held static window."""
import argparse
import csv
import json
import math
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

with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    dest = args.out or root / "fit"
    config = json.loads(args.config.read_bytes())
    data = args.config.with_name("imu.csv").resolve()
    config["channels"][0]["path"] = str(data)
    request = root / "request.json"
    cmd = [args.cli, "allan", "--config", request, "--output", dest]
    request.write_text(json.dumps(config))
    rejected = subprocess.run(cmd, capture_output=True, timeout=90)
    assert rejected.returncode != 0 and b"temperature" in rejected.stderr and not dest.exists()
    begin = 300000
    config["window"] = dict(begin=begin)
    request.write_text(json.dumps(config))
    result = subprocess.run(cmd, capture_output=True, timeout=90)
    assert result.returncode == 0, result.stderr
    d = json.loads(result.stdout)
    assert d == json.loads((dest / "noise.json").read_bytes())
    assert d["window"]["samples"] == 786430-begin and d["static"]["scale_warning"]
    assert d["source"] == "static_fit"
    print(d["window"],d["static"])
    gyro = []
    with data.open() as f:
        reader = csv.reader(f)
        next(reader)
        for i, row in enumerate(reader):
            if i >= begin:
                gyro.append(float(row[1]))
    errors = []
    for p in d["axes"]["gx"]["curve"]:
        m = p["m"]
        if m not in (1,4,16):
            continue
        # Direct sliding sums, without using the implementation's prefix sums.
        count = len(gyro)-2*m+1
        err = math.fsum((sum(gyro[i+m:i+2*m]) - sum(gyro[i:i+m]))**2 for i in range(count))
        errors.append(abs(math.sqrt(err/(2*count))/m - p["sigma"]))
    assert len(errors)==3 and max(errors)<1e-11
    print("max_abs_diff",max(errors))
    for axis, a in d["axes"].items():
        print(axis, a["N"], a["K"])
        for key, slope in (("N", -.5),("K",.5)):
            if a[key] is not None:
                assert abs(a[key]["slope"]-slope) <= .1 and a[key]["r2"] >= .965
        assert a["N"] and a["N"]["value"]>0
