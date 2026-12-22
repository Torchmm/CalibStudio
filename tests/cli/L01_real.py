"""Verify registration provenance and rejection paths on original timestamped MID-360 data."""
import sys
import subprocess
from pathlib import Path
import json
import tempfile
import numpy as np

cli, data = sys.argv[1], Path(sys.argv[2])
def path(i):
    return data/f"mid-{i}-50-0"
if not all((path(i)/"indexed/cloud.json").is_file() for i in [34,49,10]):
    sys.exit(77)

with tempfile.TemporaryDirectory() as tmp:
    for i in [34,49,10]:
        folder = Path(tmp)/str(i)
        rc = subprocess.run([cli,"li-seed","--config",path(i)/"li.json","--output",folder]).returncode
        d = json.loads((folder/"li.json").read_bytes())
        index = json.loads((path(i)/"indexed/cloud.json").read_bytes())
        assert d["index_digest"] == (path(i)/"indexed/cloud.sha256").read_text()
        assert rc == (0 if d["usable"] else 4)
        assert len(d["registration"])+1 == len(index["scans"])
        assert not d["verified"]
        if i == 10:
            assert not d["usable"]
        else:
            assert d["longest_segment"]>=90
            assert d["timing"]["mode"] == "lidar_magnitude"
            assert d["timing"]["fit"]["score"] > .5
            for a,b in zip(d["trajectory"],d["trajectory"][1:]):
                assert b["index"] == a["index"]+1
                link = d["registration"][a["index"]]
                assert link["usable"] and link["from"] == b["id"]
                assert link["levels"][-1]["normal_ratio"] >= .008
                assert np.allclose(np.array(a["T_W_L"])@link["T_previous_current"],b["T_W_L"],atol=1e-7)
        if not d["usable"]:
            assert d["reason"] and d["delta_ms"] is None and d["T_I_L"] is None
        else:
            assert d["timing"]["unique"] and d["translation"]["windows"]>=12
            assert d["rotation"]["R_I_L"] and abs(d["delta_ms"])<50
