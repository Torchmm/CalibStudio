"""Prepare the raw IRCVLab example subset. No use of preselected points."""
from pathlib import Path
import json
import hashlib
import argparse
from ruamel.yaml import YAML
import cv2
import numpy as np

p=argparse.ArgumentParser()
p.add_argument("--data",type=Path,default=Path("build/ir-data"))
p.add_argument("--tree",type=Path,default=Path("build/tree-IRCVLab.json"))
p.add_argument("--output",type=Path)
p.add_argument("--expanded",action="store_true",help="add the remaining pairs from 32 through 65")
args=p.parse_args()
root=args.data
tree=json.loads(args.tree.read_bytes())
assert tree["sha"]=="0ba4a2c2d4d99b5fc0003b47d2795a8b65987e3f"
meta={i["path"]:i["sha"] for i in tree["tree"] if i["type"]=="blob"}
def checked(key,path):
    data=path.read_bytes()
    blob=b"blob "+str(len(data)).encode()+b"\0"+data
    if hashlib.sha1(blob).hexdigest()!=meta[key]:
        raise ValueError(f"input mismatch {path}")
    return data
cam=YAML(typ="safe").load(checked("configs/example.yaml",root/"example.yaml"))
k=cam["camera_matrix"]["data"]
assert cam["distortion_model"]=="fisheye"
params=dict(zip(["fx","fy","cx","cy","k1","k2","k3","k4"],[k[0],k[4],k[2],k[5]]+cam["distortion_coefficients"]["data"],strict=True))
groups=[]
indices=set(range(0,66,5))
holdout={5,20,40,55,65}
if args.expanded:
    indices.update(range(32,66))
    holdout=set(range(53,66))  # contiguous viewpoint block, development check only
for i in sorted(indices):
    image=f"Image/{i:06}.png"
    cloud=f"PCD/{i:06}.pcd"
    raw=checked("example/"+image,root/image)
    checked("example/"+cloud,root/cloud)
    assert cv2.imdecode(np.frombuffer(raw,np.uint8),0).shape==(1080,1920)
    groups.append({"id":f"pose{i:03}","image":image,"cloud":cloud,"static":True,
                   "split":"holdout" if i in holdout else "fit"})
request=dict(profile=dict(schema_version=1,model="opencv_fisheye",image_size=[1920,1080],parameters=params),
             target=dict(schema_version=2,board_id="ir",kind="checkerboard",feature_mm=150.,cols=5,rows=6,border_mm=25.),
             groups=groups,extraction=dict(mount_bound_m=1.0,cluster_m=.07,tolerance_m=.025),
             notes="Source dimensions transposed. Nominal square size. Border estimated. Board thickness and trigger unverified.")
with (args.output or root/("expanded.json" if args.expanded else "request.json")).open("x",encoding="utf8") as f:
    json.dump(request,f,indent=2)
