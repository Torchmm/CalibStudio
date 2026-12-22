"""Sensor-time injection and disjoint raw laser checks. Numerical and field tests are separate."""
from pathlib import Path
import tempfile
import json
import subprocess
import sys
import numpy as np
import cv2
import L01

cli = Path(sys.argv[1]).resolve()


def run(cfg, dest, expected):
    p = subprocess.run([cli,"li","--config",cfg,"--output",dest])
    assert p.returncode == expected, p.returncode
    if expected==2:
        assert not dest.exists()
        return None
    return json.loads((dest/"li.json").read_bytes())


def verify(r):
    assert r["task"] == "li_solve" and r["usable"] and not r["verified"]
    assert not r["time_boundary"]
    assert r["information"]["rank"]==r["information"]["dimension"]
    assert np.max(abs(np.array(r["T_I_L"])@r["T_L_I"]-np.eye(4)))<1e-8
    assert r["fit"]["count"]>300 and r["holdout"]["count"]>100
    assert r["holdout"]["after_rms_m"] < r["holdout"]["before_rms_m"]
    knots = np.array([x["p"] for x in r["trajectory"]["knots"]])
    assert np.max(np.linalg.norm(np.diff(knots, axis=0), axis=1)) < 1.
    for frame in r["review"]["frames"]:
        for point in frame["points"]:
            assert abs(np.linalg.norm(point[3])-np.linalg.norm(point[4])) < .6
    held=set(r["holdout_ids"])
    assert held and not held & set(r["training_ids"])
    for a in r["initializer"]["registration"]:
        assert a["from"] not in held and a["to"] not in held
    for s in r["iterations"]:
        assert s["final_cost"]<=s["initial_cost"]+1e-8
        assert s["point_factors"]>=300 and s["inertial_pairs"]>=100


with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp)
    if len(sys.argv)>2:
        src=Path(sys.argv[2])
        if not src.exists():
            sys.exit(77)
        cfg=json.loads(src.read_bytes())
        cfg["cloud"]=str((src.parent/cfg["cloud"]).resolve())
        cfg["channels"][0]["path"]=str((src.parent/cfg["channels"][0]["path"]).resolve())
        cfg["holdout_ids"]=[s["id"] for s in json.loads((src.parent/"raw.json").read_bytes())["scans"]][15:-3:17]
        f=root/"real.json"
        f.write_text(json.dumps(cfg))
        result=run(f,root/"field",0)
        verify(result)
        assert len(result["holdout_ids"])>=8
    else:
        R, lever = L01.generate(root)
        f=root/"li.json"
        cfg=json.loads(f.read_bytes())
        raw=json.loads((root/"raw.json").read_bytes())
        cfg["holdout_ids"]=[s["id"] for s in raw["scans"]][15:-3:17]
        cfg["optimization"]=dict(gyro_sigma_rad_s=.004,accel_sigma_m_s2=.025,
                                 gyro_walk=.0001,accel_walk=.001,point_sigma_m=.002,points_per_scan=64,
                                 passes=10,iterations=8,noise_source="numerical_regression")
        f.write_text(json.dumps(cfg))
        def index(data, folder):
            file=root/(folder+".json")
            file.write_text(json.dumps(data))
            subprocess.run([cli,"cloud-index","--config",file,"--output",root/folder],check=True,stdout=subprocess.DEVNULL)
        index(raw,"indexed")
        r=run(f,root/"free",0)
        verify(r)
        m=np.array(r["T_I_L"])
        angle=np.linalg.norm(cv2.Rodrigues(m[:3,:3]@R.T)[0])*180/np.pi
        translation=np.linalg.norm(m[:3,3]-lever)*1000
        delay=abs(r["delta_ms"]-11)
        print("errors deg mm ms",angle,translation,delay)
        assert angle<.15 and translation<3 and delay<.5
        cfg["optimization"].update(fixed_ms=11,passes=2)
        f.write_text(json.dumps(cfg))
        locked=run(f,root/"locked",0)
        assert locked["fixed_delta"] and abs(locked["delta_ms"]-11)<1e-8
        for key in ["compensated","no_point_time","wrong_unit"]:
            first=raw["scans"][0].copy()
            if key=="compensated":
                first["state"]="compensated"
            elif key=="no_point_time":
                del first["time"]
            else:
                first["time"]=dict(first["time"],unit="us")
            index({"scans":[first,raw["scans"][1]]},key)
            cfg["cloud"]=key
            f.write_text(json.dumps(cfg))
            run(f,root/(key+"-out"),2)
