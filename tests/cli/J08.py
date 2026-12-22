"""Package a newly fitted mixed rig. Capture identity and holdout failures must stay visible."""
from pathlib import Path
import json
import subprocess
import sys
import tempfile

cli, cfg = map(Path,sys.argv[1:])
if not cfg.exists():
    sys.exit(77)
with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp)
    native=root/"native"
    subprocess.run([cli,"lvi","--config",cfg,"--output",native],check=True,stdout=subprocess.DEVNULL)
    request=root/"review.json"
    def call(*args,error=False):
        p=subprocess.run([cli,*args],capture_output=True)
        assert p.returncode==(2 if error else 0), (p.stderr,p.stdout[:200])
        return None if error else json.loads(p.stdout)
    def pack(name,**extra):
        request.write_text(json.dumps(dict(source=str(cfg.resolve()),**extra)))
        return ["lvi-check","--input",native,"--config",request,"--output",root/name]
    out=call(*pack("checked"))
    assert out["task"]=="joint_check" and not out["verified"] and not out["evidence_complete"]
    assert {"numerical_or_undeclared","missing_static","missing_repeat","missing_ablations"}<=set(out["blockers"])
    assert len(out["cameras"])==4 and all(c["direct"] for c in out["cameras"].values())
    assert len(out["projections"])==4
    assert sum(x["laser_points"] for x in out["speed_bins"].values())>1000
    read=["lvi-read","--input",root/"checked","--config",cfg]
    assert call(*read)["matched"]==4
    call(*pack("reuse",repeat=str(native)),error=True)
    assert not (root/"reuse").exists()
    call(*pack("loop",static_check=str(native)),error=True)
    assert not (root/"loop").exists()
    call(*pack("fake",ablations=dict(camera=str(native),laser=str(native),imu=str(native))),error=True)
    target=root/"checked"/"view-0"/"overlay.png"
    target.write_bytes(target.read_bytes()+b"x")
    call(*read,error=True)
