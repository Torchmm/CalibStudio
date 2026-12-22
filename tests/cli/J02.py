"""Numerical joint recovery from raw modalities, including single-modality ablations."""
import json
import tempfile
from pathlib import Path
import numpy as np
import cv2
import JointInput as fixture

def verify(r,laser,camera):
    assert r["joint"] and r["kind"]=="joint_board" and not r["verified"]
    assert r["trajectory"]["knots"] and r["bias"]
    assert r["graph"]["shared_controls"]>50
    for role in ["camera","laser","gyro","accel"]:
        g=r["graph"]["modalities"][role]
        assert g["nonzero_blocks"]>50 and g["end_ns"]>g["begin_ns"]
        assert g["cost"]>=0 and g["count"]>50
    assert r["iterations"][0]["release"]=="trajectory"
    assert r["iterations"][1]["release"]=="geometry"
    assert r["iterations"][2]["release"]=="clocks"
    assert not set(r["visual_fit"]["ids"]) & set(r["visual_holdout"]["ids"])
    assert r["visual_fit"]["rms_px"]<1 and r["visual_holdout"]["rms_px"]<3
    assert r["holdout"]["after_rms_m"]<r["holdout"]["before_rms_m"]
    for name,(q,t),key,delay in [("T_I_C",camera,"camera_ms",-8),("T_I_L",laser,"laser_ms",11)]:
        m=np.array(r[name])
        angle=np.linalg.norm(cv2.Rodrigues(m[:3,:3]@q.T)[0])*180./np.pi
        shift=np.linalg.norm(m[:3,3]-t)*1000
        error=abs(r[key]-delay)
        print(name,angle,shift,error)
        assert angle<.2 and shift<5 and error<.5

def settings(root):
    cfg=json.loads((root/"joint.json").read_bytes())
    cfg["optimization"]=dict(gyro_sigma_rad_s=.004,accel_sigma_m_s2=.025,
                             gyro_walk=.0001,accel_walk=.001,point_sigma_m=.002,
                             points_per_scan=48,passes=7,iterations=8,noise_source="numerical_regression")
    return cfg

if __name__=="__main__":
    with tempfile.TemporaryDirectory() as tmp:
        root=Path(tmp)
        laser,camera=fixture.prepare(root)
        cfg=settings(root)
        r=fixture.execute(root,"full",cfg,"lvi")
        verify(r,laser,camera)
        cfg["optimization"].update(passes=3,iterations=3,points_per_scan=20)
        for role in ["camera","laser","imu"]:
            d=fixture.execute(root,"without-"+role,dict(cfg,omit=role),"lvi")
            assert not d["joint"] and d["kind"]=="ablation" and d["omitted"]==role
            groups=d["graph"]["modalities"]
            for missing in (["gyro","accel"] if role=="imu" else [role]):
                assert missing not in groups
            assert d["graph"]["shared_controls"]==0
        fixture.execute(root,"invalid",dict(mode="preview",T_I_L=r["T_I_L"],T_I_C=r["T_I_C"]),"lvi",True)
