"""Build a fixed-board D05 request using published intrinsics only."""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile
from ruamel.yaml import YAML

p=argparse.ArgumentParser()
p.add_argument("--record",type=Path,required=True,help="D04 converted directory")
p.add_argument("--camera",choices=["cam0","cam1"],default="cam0")
p.add_argument("--intrinsics",type=Path,default=Path("build/tum-512.zip"))
p.add_argument("--grid",type=Path,default=Path("build/tum-board.zip"))
args=p.parse_args()
base=args.record
reader=YAML(typ="safe")
with zipfile.ZipFile(args.intrinsics) as z:
    cam=reader.load(z.read("pinhole-equi-512/camchain-imucam-imucalib.yaml"))[args.camera]
with zipfile.ZipFile(args.grid) as z:
    grid=reader.load(z.read("april_6x6_80x80cm.yaml"))
assert cam["distortion_model"]=="equidistant" and cam["resolution"]==[512,512]
params=dict(zip(["fx","fy","cx","cy","k1","k2","k3","k4"],cam["intrinsics"]+cam["distortion_coeffs"],strict=True))
profile=dict(schema_version=1,model="opencv_fisheye",image_size=cam["resolution"],parameters=params,
             source="TUM VI pinhole-equi-512",source_sha256=hashlib.sha256(args.intrinsics.read_bytes()).hexdigest())
target=dict(schema_version=2,board_id="tum",kind=grid["target_type"],cols=grid["tagCols"],rows=grid["tagRows"],
            feature_mm=grid["tagSize"]*1000,gap_ratio=grid["tagSpacing"],dictionary="36h11")
camera=dict(sensor_id=args.camera,profile=profile,target=target,fixed_board=True,layout="kalibr",meaning="mid",
            timing=args.camera+"/timing.csv",shutter="global",max_gap_ns=80000000)
request=dict(channels=[dict(id="imu0",path="imu0/imu.csv",expected_hz=200)],camera=camera,
             lag=dict(min_ms=-40,max_ms=40))
path=base/("motion-"+args.camera+".json")
with path.open("x",encoding="utf8") as out:
    json.dump(request,out,indent=2)
print(path)
