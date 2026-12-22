"""Independent rate, timestamp, integration and held-out metric checks for D05."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

p = argparse.ArgumentParser()
p.add_argument("--config", type=Path, required=True)
p.add_argument("--cli", type=Path)
p.add_argument("--report", type=Path)
args = p.parse_args()
if not args.config.is_file():
    print("BLOCKED_REAL_DATA", args.config)
    raise SystemExit(77)
import numpy as np

cfg = json.loads(args.config.read_bytes())
base = args.config.parent
with tempfile.TemporaryDirectory() as tmp:
    if args.report:
        path = args.report
    else:
        dest = Path(tmp)/"out"
        subprocess.run([args.cli, "timecheck", "--config", args.config, "--output", dest],
                       check=True, stdout=subprocess.DEVNULL)
        path = dest/"timecheck.json"
    raw = path.read_bytes()
    assert hashlib.sha256(raw).hexdigest() == path.with_suffix(".sha256").read_text()
    d = json.loads(raw)
assert d["request"] == cfg and d["mode"] == "board_magnitude"
gyro = base/cfg["channels"][0]["path"]
assert hashlib.sha256(gyro.read_bytes()).hexdigest() == d["sha256"]
with gyro.open() as f:
    rows = list(csv.DictReader(f))
ts = np.array([int(r["stamp_ns"]) for r in rows], dtype=np.int64)
w = np.array([[float(r[k]) for k in ("gx","gy","gz")] for r in rows])
timing = base/cfg["camera"]["timing"]
poses = {}
with timing.open() as f:
    for ref, frame in zip(csv.DictReader(f),d["frames"],strict=True):
        t = int(ref["stamp_ns"])
        assert t == frame["time_ns"] and ref["path"] == frame["path"]
        assert hashlib.sha256((timing.parent/ref["path"]).read_bytes()).hexdigest() == frame["sha256"]
        if "rms_px" in frame:
            poses[t] = np.array(frame["T_camera_board"])[:3,:3]
shift = round(d["candidate_ms"]*1e6)
errors, norms, visual = [], [], []
for s in d["series"]:
    a,b = s["begin_ns"], s["end_ns"]
    R = poses[a] @ poses[b].T
    q = np.array([R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]])
    angle = np.arctan2(np.linalg.norm(q),np.trace(R)-1)
    pred = q*angle/max(np.linalg.norm(q),1.e-30)*1.e9/(b-a)
    errors.append(np.linalg.norm(pred-s["visual"]))
    def integrated(delta):
        start, end = a+delta, b+delta
        i,j = np.searchsorted(ts,[start,end])
        x = ts[i-1:j+1]-start
        assert x[0]<=0 and x[-1]>=end-start and np.max(np.diff(x))<8_000_000
        y = w[i-1:j+1]
        t = np.clip(x,0,end-start)
        val = np.array([np.trapezoid(np.interp(t,x,axis),t)/(b-a) for axis in y.T])
        return val-d["gyro_bias"]
    imu = integrated(shift)
    errors.append(np.linalg.norm(imu-s["imu"]))
    if s["split"] == "fit":
        last = b
    if s["split"] == "holdout":
        assert a+cfg["lag"]["min_ms"]*1_000_000 > last+cfg["lag"]["max_ms"]*1_000_000
        norms.append([np.linalg.norm(imu),np.linalg.norm(integrated(0))])
        visual.append(np.linalg.norm(pred))
for tag, estimated in zip(["holdout","holdout_zero"],np.array(norms).T):
    assert abs(np.mean((estimated-visual)**2)**.5-d[tag]["rms"]) < 1.e-9
    assert abs(np.corrcoef(estimated,visual)[0,1]-d[tag]["score"]) < 1.e-9
assert max(errors)<1.e-8 and len(visual)>50 and d["fit"]["score"]>.9 and d["holdout"]["score"]>.85
print(len(poses), "poses", len(visual), "holdout", max(errors), "max error (rad/s)",d["candidate_ms"],d["reason"])
