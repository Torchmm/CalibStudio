"""Independently refit the weighted static initialization using NumPy."""
import sys
import tempfile
from pathlib import Path
import json
import numpy as np
import subprocess
import hashlib

cli, root = sys.argv[1], Path(sys.argv[2])
if not (root/"lc.json").is_file():
    sys.exit(77)
data = json.loads((root/"lc.json").read_bytes())
with tempfile.TemporaryDirectory() as tmp:
    dest = Path(tmp)/"solved"
    subprocess.run([cli, "lc-solve", "--input", root, "--output", dest], check=True)
    raw = (dest/"lc.json").read_bytes()
    assert hashlib.sha256(raw).hexdigest() == (dest/"lc.sha256").read_text()
    r = json.loads(raw)
    assert r["source_digest"] == (root/"lc.sha256").read_text()
    assert r["delta_s"] is None and not r["verified"]
    assert r["iterations"][-1]["cost"] <= r["iterations"][0]["cost"] + 1e-10
    assert len(r["fit_ids"]) >= 12
    assert not r["assisted"] and not r["edge_factors"]
    assert r["surface"]["thickness_mm"] is None
    selected = [g for g in data["groups"] if g["id"] in r["fit_ids"]]
    assert all(g["split"] == "fit" for g in selected)
    pairs = [(g["camera"], g["lidar"]["candidates"][g["lidar"]["selected"]]) for g in selected]
    a, b = [np.array([p[i]["normal"] for p in pairs]) for i in range(2)]
    w = np.clip([.01/p["rms_m"] for c, p in pairs], .25, 2)
    u, s, v = np.linalg.svd(a.T@(w[:, None]*b))
    rotation = u@np.diag([1., 1., np.linalg.det(u@v)])@v
    y = np.array([p["d"]-c["d"] for c, p in pairs])
    t = np.linalg.lstsq(np.sqrt(w)[:, None]*a, np.sqrt(w)*y, rcond=None)[0]
    assert np.max(abs(np.c_[rotation, t]-np.array(r["seed"])[:3])) < 1e-8
    assert np.max(abs(np.array(r["T_C_L"])@r["T_L_C"]-np.eye(4))) < 1e-9
    assert np.linalg.det(np.array(r["T_C_L"])[:3, :3]) > .999999
    assert np.isfinite(r["condition"]) and r["condition"] < 50
