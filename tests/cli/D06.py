"""Raw IMU knot comparison using one independent TUM recording, never a calibration result."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import math

cli, request = map(Path, sys.argv[1:])
if not request.is_file():
    print("BLOCKED_REAL_DATA", request)
    raise SystemExit(77)
config = json.loads(request.read_bytes())
channel = config["channels"][0]
source = request.parent/channel["path"]
with tempfile.TemporaryDirectory() as tmp:
    folder=Path(tmp)
    channel["path"]="imu.csv"
    path=folder/"selection.json"
    path.write_text(json.dumps({"channels":[channel]}))
    def run(rows):
        (folder/channel["path"]).write_text("".join(rows))
        return json.loads(subprocess.check_output([cli,"trajectory-check","--config",path]))
    rows=source.read_text().splitlines(keepends=True)
    a=run(rows)
    assert a["task"]=="trajectory_check"
    assert [c["step_ms"] for c in a["candidates"]]==[10,20,40]
    assert len(set(c["score"]["samples"] for c in a["candidates"]))==1
    assert all(c["score"]["samples"]>1000 for c in a["candidates"])
    for c in a["candidates"]:
        for k in ("gyro_rms_rad_s","accel_rms_m_s2"):
            assert math.isfinite(c["score"][k]) and c["score"][k]>0
    b=run(rows[:900]+rows[1150:])
    assert len(b["segments"])>len(a["segments"])
    assert all(c["score"]["samples"]<d["score"]["samples"] for c,d in zip(b["candidates"],a["candidates"]))
    print(json.dumps(a["candidates"]))
