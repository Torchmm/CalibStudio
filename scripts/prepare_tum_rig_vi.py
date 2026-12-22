"""Prepare a locked stereo rig request. Extract only relative camera geometry from the TUM archive."""
from pathlib import Path
import argparse
import json
import zipfile
from ruamel.yaml import YAML
import numpy as np

p=argparse.ArgumentParser()
p.add_argument("--base",type=Path,required=True)
p.add_argument("--intrinsics",type=Path,default=Path("build/tum-512.zip"))
p.add_argument("--shared",action="store_true")
args=p.parse_args()
root=args.base
cfg=json.loads((root/"vi-motion-cam0-20.json").read_bytes())
second=json.loads((root/"motion-cam1.json").read_bytes())["camera"]
with zipfile.ZipFile(args.intrinsics) as z:
    cam=YAML(typ="safe").load(z.read("pinhole-equi-512/camchain-imucam-imucalib.yaml"))["cam1"]
rc=np.linalg.inv(np.array(cam["T_cn_cnm1"])).tolist()
rig=dict(reference="cam0",geometry_source="TUM VI published T_cn_cnm1",members=[
    dict(id="cam1",camera=second,T_R_C=rc,clock="independent")])
if args.shared:
    import csv
    def times(k):
        with (root/k/"timing.csv").open() as f:
            return set(int(r["header_ns"]) for r in csv.DictReader(f))
    a,b=times("cam0"),times("cam1")
    assert len(a&b)>=.99*max(len(a),len(b))
    rig["members"][0].update(clock="shared",clock_evidence=f"TUM VI synchronized calibrated stereo, {len(a&b)} identical acquisition stamps")
cfg["rig"]=rig
with (root/("vi-rig-shared.json" if args.shared else "vi-rig.json")).open("x") as f:
    json.dump(cfg,f,indent=2)
