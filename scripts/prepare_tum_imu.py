"""Extract complete rows from a verified TUM VI static2 NPY prefix."""
import argparse
import hashlib
import json
from pathlib import Path
import struct

p = argparse.ArgumentParser()
p.add_argument("prefix", type=Path)
p.add_argument("output", type=Path)
args = p.parse_args()
data = args.prefix.read_bytes()
sha = hashlib.sha256(data).hexdigest()
if sha != "3eb10c75141df7d608f840409e91d5b54b06b06cbf80fe227b7bfc12c075e701":
    p.error("expected TUM VI dataset-calib-imu-static2.npy bytes 0-50331647")
args.output.mkdir(parents=True, exist_ok=False)
count = (len(data) - 80) // 64
with (args.output / "imu.csv").open("w", encoding="ascii", newline="") as out:
    out.write("stamp_ns,gx,gy,gz,ax,ay,az,temperature\n")
    for stamp, *values in struct.iter_unpack("<8d", memoryview(data)[80:80+64*count]):
        out.write(str(round(stamp * 1e9)) + "," + ",".join(map(str, values)) + "\n")
source = dict(prefix_sha256=sha, rows=count, unit="s", timestamp="relative rounded to nearest ns",
              url="https://cvg.cit.tum.de/tumvi/imu_static/dataset-calib-imu-static2.npy")
channel = dict(id="imu0", path="imu.csv", clock="tum_vi", expected_hz=200,
               gyro_unit="rad/s", accel_unit="m/s2", source=source)
(args.output / "request.json").write_text(json.dumps(dict(channels=[channel]), indent=2))
print(count, "complete rows")
