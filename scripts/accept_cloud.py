"""Verify PCL LMS400 static cloud against direct, field-major source samples."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import subprocess
import tempfile

parser = argparse.ArgumentParser()
parser.add_argument("--cli", type=Path, required=True)
parser.add_argument("--input", type=Path, required=True)
parser.add_argument("--out", type=Path)
args = parser.parse_args()
if not args.input.exists():
    print("BLOCKED_REAL_DATA PCL table_scene_lms400.pcd")
    raise SystemExit(77)
raw = args.input.read_bytes()
sha = hashlib.sha256(raw).hexdigest()
assert sha == "e285d415641e0d9de695b611db874cc8fe995e8089b77a50d6056d24d8cbcc58"
data = raw.split(b"DATA binary_compressed\n", 1)[1]
packed, size = struct.unpack_from("<II", data)
assert size == 460400*6*4 and data[8+packed:] == bytes(3870)
data = data[:8+packed]
out = bytearray()
pos = 8
while pos < len(data):
    code = data[pos]
    pos += 1
    if code < 32:
        out.extend(data[pos:pos+code+1])
        pos += code+1
    else:
        n = (code >> 5)+2
        if n == 9:
            n += data[pos]
            pos += 1
        back = (code % 32)*256 + data[pos] + 1
        pos += 1
        while n:
            k = min(back,n)
            start = len(out)-back
            out.extend(out[start:start+k])
            n -= k
assert len(out) == size

def call(*argv):
    r = subprocess.run([args.cli, *argv], capture_output=True, timeout=100)
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)

with tempfile.TemporaryDirectory() as tmp:
    config = Path(tmp)/"input.json"
    config.write_text(json.dumps(dict(scans=[dict(id="lms400",path=str(args.input.resolve()),format="pcd")])))
    directory = args.out or Path(tmp)/"cloud"
    doc = call("cloud-index", "--config", config, "--output", directory)
    assert doc == json.loads((directory/"cloud.json").read_bytes())
    assert doc["sources"][0]["sha256"] == sha and not doc["dynamic_eligible"]
    scan = doc["scans"][0]
    assert scan["valid"]+scan["invalid"] == 460400 and scan["timed"] == 0
    assert sum(b["count"] for b in scan["blocks"])==scan["valid"]
    print({k:v for k,v in scan.items() if k != "blocks"})
    count=0
    for block in (0, len(scan["blocks"])//2, len(scan["blocks"])-1):
        part = call("cloud-block", "--input", directory, "--scan", "0", "--block", str(block))
        for point in part["points"]:
            index = point["source_index"]
            values = [struct.unpack_from("<f",out,4*(axis*460400+index))[0] for axis in range(4)]
            assert point["xyz_m"] == values[:3]
            assert point["intensity"] == (values[3] if math.isfinite(values[3]) else None)
            assert point["time_ns"] is None
            count += 1
    print(len(scan["blocks"]), "blocks", count,"exact XYZ and intensity checks")
