"""End-to-end locked rig with two real channels and disjoint validation."""
from pathlib import Path
import argparse
import hashlib
import subprocess
import json
import tempfile
import zipfile

p=argparse.ArgumentParser()
p.add_argument("--cli",type=Path,required=True)
p.add_argument("--config",type=Path,required=True)
p.add_argument("--reference",type=Path,default=Path("build/tum-512.zip"))
p.add_argument("--output",type=Path)
p.add_argument("--ui",type=Path)
args=p.parse_args()
if not args.config.is_file() or not args.reference.is_file():
    print("BLOCKED_REAL_DATA")
    raise SystemExit(77)
import numpy as np
from ruamel.yaml import YAML
import os
cfg=json.loads(args.config.read_bytes())
assert "T_cam_imu" not in str(cfg)
with tempfile.TemporaryDirectory() as tmp:
    out=args.output or Path(tmp)/"out"
    if args.ui:
        env=dict(os.environ,V03_INPUT=str(args.config.resolve()),V03_OUTPUT=str(out.resolve()))
        subprocess.run([args.ui,"-platform","offscreen","vi"],check=True,env=env)
    else:
        subprocess.run([args.cli,"vi-solve","--config",args.config,"--output",out],check=True,stdout=subprocess.DEVNULL)
    raw=(out/"vi.json").read_bytes()
    assert hashlib.sha256(raw).hexdigest()==(out/"vi.sha256").read_text()
    d=json.loads(raw)
    assert d["seed"]["request"]==cfg and d["task"]=="rig_vi_solve"
    assert d["direct_count"]==2,d["cameras"]
    assert d["training"]["last_ns"]<d["holdout"]["first_ns"]
    hold=d["holdout"]["additional"]["cam1"]
    assert not set(hold["support_ids"])&set(hold["score_ids"])
    assert not set(d["training"]["additional"]["cam1"]["support_ids"])&set(hold["score_ids"])
    assert d["training"]["metrics"]["pixels/cam1"]["samples"]>2000
    members=d["cameras"]
    rc=np.array(cfg["rig"]["members"][0]["T_R_C"])
    np.testing.assert_allclose(np.array(members["cam0"]["T_C_I"])@np.array(members["cam1"]["T_I_C"]),rc,atol=1e-9)
    if cfg["rig"]["members"][0]["clock"]=="shared":
        assert members["cam0"]["delta_ms"]==members["cam1"]["delta_ms"]
    with zipfile.ZipFile(args.reference) as z:
        chain=YAML(typ="safe").load(z.read("pinhole-equi-512/camchain-imucam-imucalib.yaml"))
    info={}
    for key,cam in members.items():
        estimate=np.array(cam["T_I_C"])
        ref=np.linalg.inv(np.array(chain[key]["T_cam_imu"]))
        deg=float(np.degrees(np.arccos(np.clip((np.trace(estimate[:3,:3]@ref[:3,:3].T)-1)/2,-1,1))))
        mm=float(np.linalg.norm(estimate[:3,3]-ref[:3,3])*1000)
        info[key]=dict(deg=deg,mm=mm,delta_ms=cam["delta_ms"],fit_points=cam["fit_points"],holdout=cam["holdout_rms_px"])
        print(key,info[key])
        assert cam["direct"] and deg<1. and mm<15. and cam["holdout_rms_px"]<1. and abs(cam["delta_ms"])<2.
    assert d["usable"],d["status"]
    if args.output:
        (out/"independent.json").write_text(json.dumps(info,indent=2))
