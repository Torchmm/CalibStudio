"""Check raw image and PCD provenance, not just the candidate count."""
from pathlib import Path
import hashlib
import json
import subprocess
import sys
import tempfile
import numpy as np

cli, cfg = sys.argv[1], Path(sys.argv[2])
if not cfg.is_file():
    sys.exit(77)
with tempfile.TemporaryDirectory() as tmp:
    dest = Path(tmp)/"extract"
    subprocess.run([cli, "lc-extract", "--config", cfg, "--output", dest], check=True)
    raw = (dest/"lc.json").read_bytes()
    assert hashlib.sha256(raw).hexdigest() == (dest/"lc.sha256").read_text()
    original = raw
    data = json.loads(raw)
    assert data["valid"] >= 5
    assert data["request"] == json.loads(cfg.read_bytes())
    seen = set()
    for g in data["groups"]:
        for key in ["cloud", "image"]:
            h = hashlib.sha256((cfg.parent/g[key]).read_bytes()).hexdigest()
            assert h == g[key+"_sha256"] and h not in seen
            seen.add(h)
        if "inliers" not in g:
            assert g["reason"]
            continue
        l = g["lidar"]
        assert not l["assisted"] and l["input"] == 230400
        c = l["candidates"][l["selected"]]
        with (cfg.parent/g["cloud"]).open("rb") as f:
            for _ in range(32):
                if f.readline().strip() == b"DATA binary":
                    break
            raw = np.fromfile(f, dtype="<f4").reshape(-1, 4)
        a = raw[c["inlier_rows"], :3].astype(float)
        assert np.array_equal(a, g["inliers"])
        e = a@c["normal"] + c["d"]
        assert abs(np.sqrt(np.mean(e**2))-c["rms_m"]) < 1e-9
        assert c["d"] > 0 and g["camera"]["d"] > 0 and len(g["camera"]["corners"]) == 30
        assert g["id"] not in {"pose000", "pose020"}
        assert c["occupancy"] > .8 and c["density_cv"] <= 1.05
    fail = subprocess.run([cli, "lc-extract", "--config", cfg, "--output", dest])
    assert fail.returncode and (dest/"lc.json").read_bytes() == original
