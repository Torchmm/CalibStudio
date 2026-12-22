"""No external solver stand-in. Test version checks, configuration and serialization only."""
import json
from pathlib import Path
import sys
import tempfile
import subprocess

cli = Path(sys.argv[1]).resolve()
script = cli.parent/"bridges/ikalibr/bridge.py"
sys.path.insert(0,str(script.parent))
import bridge as ik
from ruamel.yaml import YAML
import numpy as np


def rejected(f):
    try:
        f()
    except (KeyError, ValueError):
        return
    raise AssertionError("invalid request accepted")


assert json.loads(subprocess.check_output([cli,"doctor","--json"]))["modules"]["ikalibr_exchange"]
spec = dict(image_size=[320,240],model="opencv_fisheye",
            parameters=dict(fx=210.,fy=211.,cx=160.,cy=120.,k1=.1,k2=.2,k3=.03,k4=-.04))
cam=ik.camera(spec)
assert cam["Intrinsics"]["ptr_wrapper"]["data"]["disto_param"]==[.1,.2,.03,-.04]
for model in ("double_sphere","eucm","opencv_rational"):
    rejected(lambda:ik.camera(dict(spec,model=model)))
rejected(lambda:ik.camera(dict(spec,parameters=dict(spec["parameters"],skew=.1))))
pose=ik.transform(dict(qw=.5,qx=.5,qy=.5,qz=.5),dict(r0c0=.1,r1c0=.2,r2c0=.3))
assert np.allclose(np.array(pose)@[1.,0.,0.,1.],[.1,1.2,.3,1.])
rejected(lambda:ik.transform(dict(qw=2,qx=0,qy=0,qz=0),dict(r0c0=1,r1c0=2,r2c0=3)))
with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp)
    order=ik.colmap(root,"/cam0/image_raw",[1.,2.,3.,4.])
    assert [cmd[1] for cmd in order]==["feature_extractor","matches_importer","mapper","model_converter"]
    rejected(lambda:ik.colmap(root,"/cam/../../escape",[1.,2.,3.,4.]))
    bag=Path(sys.argv[2])
    if bag.exists():
        request=dict(bag=str(bag.resolve()),session="flatwall_06",
          imu=dict(topic="/livox/imu",type="SENSOR_IMU_G",assume_factory=True),
          laser=dict(topic="/livox/lidar",type="LIVOX_CUSTOM"))
        cfg=root/"input.json"
        cfg.write_text(json.dumps(request))
        proc=[sys.executable,"-B",script,"prepare","--config",cfg,"--output",root/"prepared"]
        subprocess.run(proc,check=True)
        config=YAML(typ="safe").load(root/"prepared/config.yaml")["Configor"]
        assert config["DataStream"]["LiDARTopics"][0]["value"]["Type"]=="LIVOX_CUSTOM"
        assert not (root/"prepared/external.json").exists()
        request["laser"]["topic"]="/livox/imu"
        cfg.write_text(json.dumps(request))
        proc[-1]=root/"invalid"
        assert subprocess.run(proc,capture_output=True).returncode!=0 and not proc[-1].exists()
    # A non-zero or missing solver must never create a comparison artifact.
    (root/"run.json").write_text(json.dumps(dict(status="blocked",pin=ik.PIN)))
    p=subprocess.run([cli,"ikalibr-replay","--input",root,"--external",root,
                      "--config",root/"run.json","--output",root/"comparison"],capture_output=True)
    assert p.returncode==2 and b"incomplete" in p.stderr and not (root/"comparison").exists()
    altered=dict(pin="local",request={})
    (root/"plan.json").write_text(json.dumps(altered))
    rejected(lambda:ik.run(root,1))
    brown=dict(image_size=[320,240],model="pinhole_radtan",
               parameters=dict(fx=200.,fy=199.,cx=165.,cy=123.,k1=.1,k2=.2,p1=.04,p2=.05,k3=.03))
    assert ik.camera(brown)["Intrinsics"]["ptr_wrapper"]["data"]["disto_param"]==[.1,.2,.03,.04,.05]
