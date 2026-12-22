"""Rebuild both spectra from a raw solve. Never import pre-filled rank scores."""
from pathlib import Path
import json
import subprocess
import sys
import tempfile

cli, config = map(Path,sys.argv[1:])
if not config.exists():
    sys.exit(77)
with tempfile.TemporaryDirectory() as tmp:
    dest=Path(tmp)/"solve"
    subprocess.run([cli,"lvi","--config",config,"--output",dest],check=True,stdout=subprocess.DEVNULL)
    def info(*extra):
        data=subprocess.check_output([cli,"lvi-info","--input",dest,*extra])
        return json.loads(data)
    d=info()
    assert len(d["parameters"])==15 and d["data"]["dimension"]==15
    assert d["data"]["residuals"]<d["with_priors"]["residuals"]
    assert d["motion"]["normal_samples"]>300
    assert "rig_geometry" in d["locked"]
    p=Path(tmp)/"prior.json"
    p.write_text(json.dumps({"R_I_L.x":.00001}))
    s=info("--config",p)
    assert s["data"]==d["data"] and s["sensitivity"]["prior_dependent"]
    assert not s["sensitivity"]["applied_to_fit"]
    p.write_text(json.dumps({"typo":1.}))
    assert subprocess.run([cli,"lvi-info","--input",dest,"--config",p],capture_output=True).returncode==2
    assert info()==d
    scene=json.loads(subprocess.check_output([cli,"scene-check","--config",config]))
    assert scene["scans"] and not scene["verified"] and "T_I_L" not in scene
