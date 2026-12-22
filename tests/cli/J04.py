"""Four models in one raw fixed-board run, with derived channels and mixed trigger sources."""
from pathlib import Path
import json
import cv2
import numpy as np
import tempfile
from copy import deepcopy
import JointInput as fixture
import J02


def mixed(root):
    fixture.prepare(root)
    cfg=J02.settings(root)
    cfg["optimization"].update(passes=4,map_margin=12)
    members=[]
    yy,xx=np.mgrid[:600,:800]
    x,y=(xx-399.5)/425,(yy-299.5)/425
    r=x*x+y*y
    for i,model in enumerate(["opencv_fisheye","double_sphere","eucm"],1):
        name="cam"+str(i)
        # Back-project the target image onto the source pinhole raster.
        if i==1:
            norm=np.sqrt(r)
            scale=np.tan(norm)/norm
            params=dict(k1=0.,k2=0.,k3=0.,k4=0.)
        else:
            alpha=.32
            z=(1-alpha*alpha*r)/(alpha*np.sqrt(1-(2*alpha-1)*r)+1-alpha)
            scale=1/z
            params=dict(alpha=alpha,xi=0.) if i==2 else dict(alpha=alpha,beta=1.)
        remap=((x*scale*425+399.5).astype('f'),(y*scale*425+299.5).astype('f'))
        m=np.eye(4)
        m[:3,3]=[.04*i,.008*i,0.]
        m[:3,:3]=cv2.Rodrigues(np.array([.01*i,-.018*i,.01*i]))[0]
        fixture.render(root,delay=.006 if i==2 else -.008,name=name,baseline=m,remap=remap)
        cam=deepcopy(cfg["camera"])
        cam["timing"]=name+"/timing.csv"
        cam["profile"].update(model=model,parameters=dict(fx=425.,fy=425.,cx=399.5,cy=299.5,**params))
        members.append(dict(id=name,T_R_C=m.tolist(),clock="independent" if i==2 else "shared",
                            clock_evidence="" if i==2 else "common trigger",camera=cam))
    cfg["rig"]=dict(reference="front",members=members)
    (root/"rig.json").write_text(json.dumps(cfg))
    return cfg


if __name__=="__main__":
    with tempfile.TemporaryDirectory() as tmp:
        root=Path(tmp)
        cfg=mixed(root)
        out=fixture.execute(root,"direct",cfg,"lvi")
        assert out["joint"] and out["direct_count"]==4
        for m in cfg["rig"]["members"]:
            c=out["cameras"][m["id"]]
            assert c["direct"] and c["fit_points"]>300 and c["holdout_rms_px"]<3.
            assert np.allclose(np.array(out["T_I_C"])@m["T_R_C"],c["T_I_C"])
            if m["clock"]=="shared":
                assert c["delta_ms"]==out["camera_ms"]
            else:
                assert abs(c["delta_ms"]-6.)<.8
        offline=deepcopy(cfg)
        del offline["rig"]["members"][1]["camera"]
        fallback=fixture.execute(root,"offline",offline,"lvi")
        assert fallback["direct_count"]==3
        assert fallback["cameras"]["cam2"]["delta_ms"] is None
        assert fallback["cameras"]["cam2"]["source"]=="rig_derived"
        for member in cfg["rig"]["members"]:
            del member["camera"]
        derived=fixture.execute(root,"derived",cfg,"lvi")
        assert derived["direct_count"]==1
        assert derived["cameras"]["cam2"]["delta_ms"] is None
        for i in (1,2,3):
            assert not derived["cameras"]["cam"+str(i)]["direct"]
        del cfg["rig"]["members"][0]["clock_evidence"]
        fixture.execute(root,"invalid",cfg,"lvi",True)
