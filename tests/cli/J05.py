"""Read genuine saved trajectories; verify traceable hit identities and lossless reversal."""
from pathlib import Path
import json
import sys
import subprocess
import tempfile
import hashlib
import cv2

cli,src,cfg=map(Path,sys.argv[1:4])
if not (src/"joint.json").exists() or not cfg.is_file():
    sys.exit(77)
before=hashlib.sha256((src/"joint.json").read_bytes()).digest()

with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp)
    def run(tag,extra,code=0):
        review=root/(tag+".json")
        args=dict(source=str(cfg.resolve()),camera_id="front",sequence=141)
        args.update(extra)
        review.write_text(json.dumps(args))
        dest=root/tag
        p=subprocess.run([cli,"lvi-project","--input",src,"--config",review,"--output",dest],capture_output=True)
        assert p.returncode==code,(p.returncode,p.stderr)
        if code:
            assert not dest.exists()
            return
        data=json.loads((dest/"projection.json").read_bytes())
        assert cv2.imread(str(dest/"overlay.png")).shape[:2]==(600,800)
        assert data["stats"]["visible"]==len(data["hits"])
        assert not data["verified"]
        return data
    r=run("baseline",{})
    assert not r["manual"] and len(r["hits"])>50 and r["held_camera"]
    assert len(set(v[0] for v in r["hits"]))==len(r["hits"])
    shifted=run("shift",dict(laser_ms_add=3.,translation_mm=[0,10,0],rotation_deg=[0,.5,0]))
    assert shifted["manual"] and shifted["hits"]!=r["hits"]
    assert run("restored",{})==r
    other=run("secondary",dict(camera_id="cam2"))
    assert other["camera_ms"]!=r["camera_ms"]
    hidden=run("hidden",dict(rotation_deg=[0.,180.,0.],mask="mask.png")) if cv2.imwrite(
        str(root/"mask.png"),cv2.imread(str(root/"baseline/overlay.png"),0)*0) else None
    assert hidden and not hidden["hits"] and hidden["edge_rms_px"] is None
    run("absent",dict(camera_id="none"),2)
    run("stale",dict(source=str(root/"absent.json")),2)
    assert hashlib.sha256((src/"joint.json").read_bytes()).digest()==before
