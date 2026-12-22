"""Extend a TUM VI D05 request with published noise coefficients only."""
import argparse
import json
import hashlib
from pathlib import Path
import zipfile
from ruamel.yaml import YAML

p=argparse.ArgumentParser()
p.add_argument("--motion",type=Path,required=True)
p.add_argument("--intrinsics",type=Path,default=Path("build/tum-512.zip"))
p.add_argument("--step-ms",type=int,default=20)
p.add_argument("--fixed-ms",type=float)
args=p.parse_args()
cfg=json.loads(args.motion.read_bytes())
assert hashlib.sha256(args.intrinsics.read_bytes()).hexdigest()==cfg["camera"]["profile"]["source_sha256"]
with zipfile.ZipFile(args.intrinsics) as z:
    imu=YAML(typ="safe").load(z.read("pinhole-equi-512/imu-imucalib.yaml"))["imu0"]
def six(key):
    return [imu["gyroscope_"+key]]*3+[imu["accelerometer_"+key]]*3
cfg["vi"]=dict(step_ms=args.step_ms,noise=dict(source="user",provenance="TUM VI imu-imucalib.yaml",
    units="SI",axis_order=["gx","gy","gz","ax","ay","az"],dt_s=1/imu["update_rate"],
    N=six("noise_density"),K=six("random_walk")))
suffix="" if args.fixed_ms is None else "-fixed"
if args.fixed_ms is not None:
    cfg["vi"]["fixed_ms"]=args.fixed_ms
path=args.motion.with_name(f"vi-{args.motion.stem}-{args.step_ms}{suffix}.json")
with path.open("x") as f:
    json.dump(cfg,f,indent=2)
print(path)
