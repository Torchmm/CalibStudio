"""Run a native solve, then compare to an independent reference without loading it into CalibStudio."""
import argparse
from pathlib import Path
import hashlib
import json
import subprocess
import tempfile
import zipfile

p=argparse.ArgumentParser()
p.add_argument("--cli",type=Path,required=True)
p.add_argument("--config",type=Path,required=True)
p.add_argument("--reference",type=Path,default=Path("build/tum-512.zip"))
p.add_argument("--output",type=Path)
args=p.parse_args()
if not args.config.is_file() or not args.reference.is_file():
    print("BLOCKED_REAL_DATA")
    raise SystemExit(77)
import numpy as np
from ruamel.yaml import YAML
cfg=json.loads(args.config.read_bytes())
assert "T_cam_imu" not in str(cfg)
with tempfile.TemporaryDirectory() as tmp:
    dest=args.output or Path(tmp)/"out"
    summary=json.loads(subprocess.check_output([args.cli,"vi-solve","--config",args.config,"--output",dest]))
    raw=(dest/"vi.json").read_bytes()
    assert hashlib.sha256(raw).hexdigest()==(dest/"vi.sha256").read_text()
    d=json.loads(raw)
    assert d["seed"]["request"]==cfg
    h=d["holdout"]
    assert d["training"]["last_ns"]<h["first_ns"]
    assert not set(h["support_ids"])&set(h["score_ids"])
    assert not set(d["training"]["support_ids"])&(set(h["support_ids"])|set(h["score_ids"]))
    assert len(h["score_ids"])>=10 and h["score_points"]>100
    assert d["T_I_C"]==summary["T_I_C"] and d["direction"]=="t_imu=t_camera+delta"
    assert abs(np.linalg.norm(d["gravity_world_m_s2"])-9.80665)<1.e-8
    for phase in [d["training"],h]:
        assert phase["stages"][-1]["final_cost"]<=phase["stages"][0]["initial_cost"]
        assert phase["metrics"]["gyro"]["samples"]==phase["metrics"]["accel"]["samples"]
    ic=np.array(d["T_I_C"])
    np.testing.assert_allclose(ic@np.array(d["T_C_I"]),np.eye(4),atol=1.e-9)
    # Independent SO(3) spline evaluation and fisheye reprojection using OpenCV.
    import cv2
    def rotation(c):
        x,y,z,w=c["q_xyzw"]
        M=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
        return np.eye(3)+2*w*M+2*M@M
    params=cfg["camera"]["profile"]["parameters"]
    intr=np.array([[params["fx"],0.,params["cx"]],[0.,params["fy"],params["cy"]],[0.,0.,1.]])
    dist=np.array([params["k"+str(i)] for i in range(1,5)])
    frames={r["sequence"]:r for r in d["seed"]["timing"]["frames"]}
    residuals=[]
    for seq in h["score_ids"]:
        f=frames[seq]
        index,delta=divmod(f["time_ns"]+round(d["delta_ms"]*1e6)-h["first_ns"],h["step_ns"])
        u=delta/h["step_ns"]
        weights=np.array([(1-u)**3,3*u**3-6*u*u+4,-3*u**3+3*u*u+3*u+1,u**3])/6
        controls=h["controls"][index:index+4]
        wi=np.eye(4)
        wi[:3,3]=weights@np.array([c["p"] for c in controls])
        rot=[rotation(c) for c in controls]
        R=rot[0]
        for j in range(1,4):
            axis=cv2.Rodrigues(rot[j-1].T@rot[j])[0]
            R=R@cv2.Rodrigues(axis*sum(weights[j:]))[0]
        wi[:3,:3]=R
        cw=np.linalg.inv(wi@ic)
        points=np.array(f["observations"])
        camera_xyz=points[:,1:4]@cw[:3,:3].T+cw[:3,3]
        pixels=cv2.fisheye.projectPoints(camera_xyz[:,None,:],np.zeros(3),np.zeros(3),intr,dist)[0]
        residuals.extend(np.linalg.norm(pixels[:,0,:]-points[:,4:6],axis=1))
    recomputed=np.mean(np.square(residuals))**.5
    assert len(residuals)==h["score_points"]
    assert abs(recomputed-h["rms_px"])<1.e-5,(recomputed,h["rms_px"])
    camera=Path(cfg["camera"]["timing"]).parent.name
    assert hashlib.sha256(args.reference.read_bytes()).hexdigest()==cfg["camera"]["profile"]["source_sha256"]
    with zipfile.ZipFile(args.reference) as z:
        ref=YAML(typ="safe").load(z.read("pinhole-equi-512/camchain-imucam-imucalib.yaml"))[camera]
    truth=np.linalg.inv(np.array(ref["T_cam_imu"]))
    rel=ic[:3,:3]@truth[:3,:3].T
    deg=np.degrees(np.arccos(np.clip((np.trace(rel)-1)/2,-1,1)))
    mm=np.linalg.norm(ic[:3,3]-truth[:3,3])*1000
    info=dict(status=d["status"],camera=camera,angle_deg=float(deg),lever_error_mm=float(mm),
        delta_ms=d["delta_ms"],holdout_px=h["rms_px"],recomputed_px=float(recomputed),points=h["score_points"],
        stages=[(s["stage"],s["status"],len(s["iterations"]),round(s["seconds"],2))
                for s in d["training"]["stages"]+h["stages"]])
    print(json.dumps(info))
    if args.output:
        (dest/"independent.json").write_text(json.dumps(info,indent=2))
    assert d["usable"] and h["rms_px"]<1. and deg<1 and mm<15 and abs(d["delta_ms"])<2
