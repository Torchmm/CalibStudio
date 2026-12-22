"""Compare independent native VI solves and validate perturbation isolation."""
import json
import sys
import subprocess
import hashlib
import numpy as np
from pathlib import Path
cli,a,b=map(Path,sys.argv[1:])
if not all((d/"vi.json").is_file() for d in [a,b]):
    print("BLOCKED_REAL_DATA")
    raise SystemExit(77)
def read(d):
    raw=(d/"vi.json").read_bytes()
    assert hashlib.sha256(raw).hexdigest()==(d/"vi.sha256").read_text()
    return json.loads(raw)
A,B=read(a),read(b)
def run(*options):
    return json.loads(subprocess.check_output([cli,"vi-check","--input",a,"--compare",b,*options]))
result=run()
assert not result["manual"]
assert result["independent_recordings"]
assert abs(result["rms_px"]-A["holdout"]["rms_px"])<1.e-8
for key,row in result["repeatability"].items():
    x,y=[np.array(d["cameras"][key]["T_I_C"]) for d in [A,B]]
    deg=np.degrees(np.arccos(np.clip((np.trace(x[:3,:3]@y[:3,:3].T)-1)*.5,-1,1)))
    assert abs(row["angle_deg"]-deg)<1.e-7
    assert abs(row["lever_mm"]-np.linalg.norm(x[:3,3]-y[:3,3])*1000)<1.e-8
    assert abs(row["delta_ms"]-(B["cameras"][key]["delta_ms"]-A["cameras"][key]["delta_ms"]))<1.e-9
assert run("--camera","cam1")["points"]>100
for key in ["--rx-deg","--dy-mm","--dt-ms"]:
    d=run(key,"2")
    assert d["manual"] and d["points"]==result["points"]
    assert d["rms_px"]>result["rms_px"]
assert read(a)==A and read(b)==B
print(json.dumps(result["repeatability"]))
