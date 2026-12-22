"""Convert a raw Mandeye LAZ chunk and one IMU to indexed scan input, without calibration values."""
import argparse
import hashlib
from pathlib import Path
import json
import numpy as np
import laspy

p = argparse.ArgumentParser()
p.add_argument("--data", type=Path, required=True)
p.add_argument("--chunk", type=int, required=True)
p.add_argument("--sensor", type=int, choices=[0, 1], default=0)
p.add_argument("--ms", type=int, choices=[25, 40, 50, 80, 100], default=50)
p.add_argument("--output", type=Path, required=True)
args = p.parse_args()
d = args.data
a = args.output
a.mkdir(parents=True, exist_ok=False)
points = d/f"lidar{args.chunk:04}.laz"
imu = d/f"imu{args.chunk:04}.csv"
ids = d/f"lidar{args.chunk:04}.sn"
assert str(args.sensor) in dict(line.split() for line in ids.read_text().splitlines())
source = {f.name: hashlib.sha256(f.read_bytes()).hexdigest() for f in (points, imu, ids)}
with (a/"imu.csv").open("x", encoding="utf-8") as out:
    out.write("stamp_ns,gx,gy,gz,ax,ay,az\n")
    lines = imu.read_text().splitlines()
    assert lines[0].split()[:8] == "timestamp gyroX gyroY gyroZ accX accY accZ imuId".split()
    for line in lines[1:]:
        v = line.split()
        if int(v[7]) == args.sensor:
            out.write(",".join(v[:7])+"\n")
cloud = laspy.read(points)
mask = (np.asarray(cloud.user_data)==args.sensor)
xyz = np.column_stack([np.asarray(cloud[k]) for k in ["x","y","z"]])
mask &= np.linalg.norm(xyz, axis=1) > .25
ts = np.asarray(cloud.gps_time)[mask]
sec = np.floor(ts).astype(np.int64)
time = sec*1000000000 + np.rint((ts-sec)*1e9).astype(np.int64)
xyz = xyz[mask]
strength = np.asarray(cloud.intensity)[mask]
order = np.argsort(time, kind="stable")
time = time[order]
step = args.ms*1000000
scans = []
for start in range(int(time[0]), int(time[-1])-step, step):
    left, right = np.searchsorted(time, [start, start+step])
    which = order[left:right]
    if not len(which):
        raise ValueError("empty interval")
    arr = np.empty(len(which), dtype=[("p","<f4",3), ("intensity","<f4"), ("dt","<u4")])
    arr["p"] = xyz[which]
    arr["intensity"] = strength[which]
    arr["dt"] = time[left:right]-start
    path = a/f"s{len(scans):05}.pcd"
    with path.open("xb") as f:
        f.write(f"""VERSION 0.7
FIELDS x y z intensity dt
SIZE 4 4 4 4 4
TYPE F F F F U
COUNT 1 1 1 1 1
WIDTH {len(which)}
HEIGHT 1
POINTS {len(which)}
DATA binary
""".encode())
        f.write(arr.tobytes())
    scans.append(dict(id=path.stem, path=path.name, format="pcd", stamp_ns=start, state="raw", duration_ns=step,
                      time=dict(field="dt", unit="ns", reference="start", sign=1)))
(a/"raw.json").write_text(json.dumps(dict(scans=scans), indent=2))
spec = dict(cloud="indexed", scan_pattern="nonrepetitive",
            channels=[dict(id="imu", path="imu.csv", clock="mid", expected_hz=200,
                           gyro_unit="rad/s", accel_unit="g")],
            source=dict(sha256=source, sensor=args.sensor, chunk=args.chunk, series="continousScanning_0078",
                        time_note="GPS time stored as double seconds. Stable sorted. Resolution limited by original float."),
            lag=dict(min_ms=-50, max_ms=50))
(a/"li.json").write_text(json.dumps(spec, indent=2))
print(a, len(scans), len(order), "points / time reorders", np.count_nonzero(order!=np.arange(len(time))))
