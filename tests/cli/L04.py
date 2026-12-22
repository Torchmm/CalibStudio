"""Independently reconstruct withheld RMS, time and sample rows from a raw LI run."""
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

cli, config = map(Path, sys.argv[1:3])
if not config.is_file():
    sys.exit(77)


def check(folder, *args, code=0):
    proc = subprocess.run([cli, "li-check", "--input", folder, *args], capture_output=True)
    assert proc.returncode == code, (proc.stdout, proc.stderr)
    return json.loads(proc.stdout) if not code else proc.stderr


with tempfile.TemporaryDirectory() as tmp:
    dest = Path(tmp) / "result"
    subprocess.run([cli, "li", "--config", config, "--output", dest], check=True)
    report = check(dest)
    data = json.loads((dest / "li.json").read_bytes())
    assert not report["verified"] and report["repeat"] is None
    assert report["held"] == len(data["holdout_ids"]) > 0
    assert sum(row["count"] for row in report["direction"].values()) == report["holdout"]["count"]
    frames = data["review"]["frames"]
    rows = [row["plane"] for row in frames if row["held"] and row["plane"]["count"]]
    assert rows and data["review"]["imu"]
    for key in ("before_rms_m", "after_rms_m"):
        value = math.sqrt(sum(r["count"] * r[key]**2 for r in rows) / sum(r["count"] for r in rows))
        assert abs(value - report["holdout"][key]) < 1.e-10
    for name, count in [("trajectory.csv", len(data["trajectory"]["knots"])),
                        ("bias.csv", len(data["bias"])), ("point_time.csv", sum(len(f["points"]) for f in frames))]:
        path = dest / name
        assert hashlib.sha256(path.read_bytes()).hexdigest() == data["files"][name]
        with path.open() as stream:
            reader = csv.DictReader(stream)
            if name == "point_time.csv":
                for i, f in enumerate(frames):
                    for index, dt, ring, raw, ref in f["points"]:
                        row = next(reader)
                        assert int(row["scan"]) == i and int(row["point"]) == index
                        assert int(row["time_ns"]) == f["stamp_ns"] + dt
                        assert row["ring"] == (str(ring) if ring is not None else "")
                        assert [float(row[k]) for k in ("x", "y", "z", "cx", "cy", "cz")] == raw + ref
                assert next(reader, None) is None
            else:
                assert sum(1 for _ in reader) == count
    assert b"same raw input" in check(dest, "--compare", dest, code=2)
    with (dest / "bias.csv").open("ab") as f:
        f.write(b"extra")
    check(dest, code=2)
