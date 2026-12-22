"""Compare V01 after solving with withheld public TUM VI extrinsics."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
import zipfile

p=argparse.ArgumentParser()
p.add_argument("--cli", type=Path, required=True)
p.add_argument("--config", type=Path, required=True)
p.add_argument("--reference", type=Path, required=True)
p.add_argument("--output", type=Path)
args=p.parse_args()
if not args.config.is_file() or not args.reference.is_file():
    print("BLOCKED_REAL_DATA")
    raise SystemExit(77)
import numpy as np
from ruamel.yaml import YAML

with tempfile.TemporaryDirectory() as tmp:
    dest=args.output or Path(tmp)/"result"
    cfg=json.loads(args.config.read_bytes())
    assert "T_cam_imu" not in str(cfg)
    raw=subprocess.check_output([args.cli,"vi-seed","--config",args.config,"--output",dest])
    report=json.loads(raw)
    record=(dest/"seed.json").read_bytes()
    assert hashlib.sha256(record).hexdigest()==(dest/"seed.sha256").read_text()
    doc=json.loads(record)
    assert doc["request"]==cfg and all(doc[k]==v for k,v in report.items())
    assert report["usable"] and report["direction"]=="t_imu=t_camera+delta", report
    model=cfg["camera"]["profile"]
    assert hashlib.sha256(args.reference.read_bytes()).hexdigest()==model["source_sha256"]
    camera=Path(cfg["camera"]["timing"]).parent.name
    with zipfile.ZipFile(args.reference) as z:
        camera_data=YAML(typ="safe").load(z.read("pinhole-equi-512/camchain-imucam-imucalib.yaml"))[camera]
    estimate=np.array(report["R_I_C"])
    np.testing.assert_allclose(estimate.T@estimate,np.eye(3),atol=1.e-10)
    assert abs(np.linalg.det(estimate)-1)<1.e-10
    relative=estimate@np.array(camera_data["T_cam_imu"])[:3,:3]
    deg=np.rad2deg(np.arccos(np.clip((np.trace(relative)-1)/2,-1,1)))
    result=dict(error_deg=float(deg),delta_ms=report["delta_ms"],holdout=report["holdout"],camera=camera)
    print(json.dumps(result))
    assert deg < 1.0 and abs(report["delta_ms"])<3 and report["holdout"]["median_rad_s"]<.15
    if args.output:
        (dest/"independent.json").write_text(json.dumps(result,indent=2))
    # Stationary target is a prerequisite, not an inferred truth.
    cfg["camera"]["fixed_board"]=False
    f=Path(tmp)/"moving.json"
    f.write_text(json.dumps(cfg))
    bad=subprocess.run([args.cli,"vi-seed","--config",f,"--output",Path(tmp)/"bad"],capture_output=True)
    assert bad.returncode!=0 and not (Path(tmp)/"bad").exists()
