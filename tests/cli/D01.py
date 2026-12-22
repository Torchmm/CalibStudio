"""Check original order, time units, coverage and rejection in the real binary."""
import csv
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

cli = Path(sys.argv[1]).resolve()
with tempfile.TemporaryDirectory() as folder:
    root = Path(folder)
    raw = root / "采集.csv"
    stamps = [0, 5, 10, 10, 9, 15, 20, 25, 40, 45, 50, 55, 60, 1060, 1065, 0, 5]
    raw.write_text('ms;X;Y;Z;ax;ay;az;host_ns;temperature;status\n' + ''.join(
        f'{t};180;0;{500 if i == 2 else 1};0;0;1;{i//2*10000000};24.2;"a;b"\n'
        for i, t in enumerate(stamps)), encoding="utf-8-sig")
    paired = root / "pair.csv"
    paired.write_text('t_ms,gx,gy,gz,vx,vy,vz\n' + ''.join(
        f'{i*5},0,0,1,0,0,1\n' for i in range(16)))
    imu = dict(id="a", path=raw.name, clock="dev", separator=";", time_unit="ms",
               columns=dict(stamp="ms", gx="X", gy="Y", gz="Z"),
               gyro_unit="deg/s", accel_unit="g", gyro_limit=500, expected_hz=200)
    pair = dict(id="b", path=paired.name, clock="dev")

    def run(channels, output, success=True):
        (root / "in.json").write_text(json.dumps(dict(channels=channels)))
        p = subprocess.run([cli, "channels", "--config", "in.json", "--output", output],
                           cwd=root, capture_output=True, timeout=15)
        if not success:
            assert p.returncode != 0
            return p.stderr.decode("utf8", "replace")
        assert p.returncode == 0, p.stderr
        doc = json.loads(p.stdout)
        assert doc == json.loads((root / output / "diagnostics.json").read_bytes())
        return doc

    d = run([imu, pair], "first")
    a, b = d["channels"]
    assert a["samples"] == len(stamps) and a["median_ns"] == 5000000
    assert a["max_ns"] == 1000000000 and a["rate_hz"] == 200
    assert a["accel_present"] and b["paired"] and not b["six_axis"]
    assert a["counts"]["host_batch"] == 8
    for reason in ["duplicate", "out_of_order", "gap", "stop", "restart", "saturation"]:
        assert a["counts"][reason] == 1, a
    assert d["overlap"][0]["reason"] == "ambiguous_segments"
    rows = list(csv.DictReader((root / "first/0.csv").open(encoding="utf8")))
    assert [int(r["stamp_ns"]) for r in rows] == [t*1000000 for t in stamps]
    assert math.isclose(float(rows[0]["gx"]), math.pi)
    assert float(rows[0]["az"]) == 9.80665 and rows[0]["status"] == "a;b"
    assert rows[-1]["segment"] != rows[0]["segment"]
    run([imu], "first", False)
    assert (root / "first/0.csv").exists()
    assert "unit" in run([dict(pair, time_unit="ns")], "bad", False)
    assert "unit" in run([dict(imu, time_unit="ns")], "rate", False)
    assert "column" in run([dict(imu, columns=dict(stamp="ms", gx="X", gy="Y", gz="Y"))], "dup", False)
    replay = [cli, "channels", "--config", "first/request.json", "--output", "reopened"]
    subprocess.run(replay, cwd=root, check=True, capture_output=True)
    assert (root / "first/0.csv").read_bytes() == (root / "reopened/0.csv").read_bytes()
    raw.write_text("1700000000000000001,3,4,5\n1700000000005000001,0,0,0\n")
    replay[-1] = "bad-hash"
    assert b"fingerprint" in subprocess.run(replay, cwd=root, capture_output=True).stderr
    plain = dict(id="c", path=raw.name, clock="dev", header=False, time_unit="ns",
                 columns=dict(stamp=0, gx=1, gy=2, gz=3))
    d = run([plain, dict(plain, id="d")], "ok")
    assert d["overlap"][0]["duration_ns"] == 5000000
    assert d["channels"][0]["first_ns"] == 1700000000000000001
    assert run([plain, dict(plain, id="d", clock="pc")], "other")["overlap"][0]["duration_ns"] is None
    raw.write_text("0,0,1,nan\n")
    assert "line 1" in run([plain], "nan", False)
    assert not (root / "nan").exists()
