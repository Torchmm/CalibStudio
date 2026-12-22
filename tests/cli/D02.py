"""Noise provenance, dimensional conversion and rejection."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

cli = Path(sys.argv[1]).resolve()
with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    profile = dict(source="manufacturer", provenance="unit test", units="SI",
                   axis_order=["gx","gy","gz","ax","ay","az"],
                   dt_s=.01, N=[.01]*6, K=[.001]*6)

    def run(p, path, ok=False):
        (root / "in.json").write_text(json.dumps(dict(profile=p)))
        r = subprocess.run([cli, "allan", "--config", "in.json", "--output", path],
                           cwd=root, capture_output=True, timeout=10)
        assert (r.returncode == 0) == ok, r.stderr
        if ok:
            doc = json.loads(r.stdout)
            assert doc == json.loads((root / path / "noise.json").read_bytes())
            assert doc["source"] == p["source"]
            for axis in doc["axes"].values():
                assert axis["sample_sigma"] == .1
                assert axis["bias_increment_sigma"] == .0001
                assert "slope" not in axis["N"]

    run(profile,"one",True)
    run(dict(profile,source="user"),"two",True)
    run(profile,"one")
    run(dict(profile,N=[0]*6),"invalid")
    run(dict(profile,K=[.2]),"missing")
    run(dict(profile,units="g"),"scale")
    run(dict(profile,source="static_fit"),"false")
    run(dict(profile,axis_order=list(reversed(profile["axis_order"]))),"axes")
