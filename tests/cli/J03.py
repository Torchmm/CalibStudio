"""Natural-mode pixel pipeline. Render independent textures without markers or known pixel identities."""
from pathlib import Path
import tempfile
import json
import cv2
import numpy as np
import JointInput as fixture
import L01
from J02 import settings


def scenes(root, blank=False):
    rng=np.random.default_rng(312)
    wall=rng.integers(0,256,(600,600),dtype=np.uint8)
    wall=cv2.GaussianBlur(wall,(3,3),.6)
    k=np.array([[425.,0.,399.5],[0.,425.,299.5],[0.,0.,1.]])
    q=cv2.Rodrigues(np.array([-.05,.06,.045]))[0]
    t=np.array([.05,.025,-.03])
    rotations, positions, _=L01.trajectory(np.arange(160)/20.-.008)
    for i,(r,p) in enumerate(zip(rotations,positions,strict=True)):
        plane=np.array([[.01,0.,-3.],[0.,.01,-3.],[0.,0.,1.6]])
        plane[:,2]-=p+r@t
        image=cv2.warpPerspective(wall,k@(r@q).T@plane,(800,600),borderMode=cv2.BORDER_REFLECT)
        if blank:
            image.fill(100)
        assert cv2.imwrite(str(root/"front"/f"{i}.png"),image)
    cfg=settings(root)
    cfg["mode"]="natural"
    del cfg["camera"]["target"],cfg["camera"]["fixed_board"]
    rough=np.eye(4)
    rough[:3,:3]=cv2.Rodrigues(np.array([-.03,.05,.055]))[0]
    rough[:3,3]=[.035,.04,-.02]
    cfg.update(initial_T_I_C=rough.tolist(),initial_camera_ms=-5.)
    cfg["optimization"].update(passes=4,camera_search_ms=9,map_margin=12,iterations=9)
    return cfg


if __name__=="__main__":
    with tempfile.TemporaryDirectory() as tmp:
        root=Path(tmp)
        fixture.prepare(root)
        cfg=scenes(root)
        result=fixture.execute(root,"natural",cfg,"lvi")
        assert result["kind"]=="joint_natural" and result["joint"]
        assert len(result["landmarks"])>60 and result["graph"]["shared_controls"]>40
        assert result["visual_fit"]["rms_px"]<1.4 and result["visual_holdout"]["rms_px"]<2
        assert abs(result["camera_ms"]+8)<1.5
        assert result["visual_holdout"]["count"]>100
        assert not set(result["visual_fit"]["ids"]) & set(result["visual_holdout"]["ids"])
        assert any(s.startswith("landmark/") for s in result["graph"]["parameters"])
        cfg=scenes(root,True)
        assert b"texture" in fixture.execute(root,"flat",cfg,"lvi",True)
