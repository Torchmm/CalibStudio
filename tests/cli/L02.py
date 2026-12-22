"""Validate uncompensated and compensated measurements against the same cross-scan map."""
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import numpy as np

cli, cfg = sys.argv[1], Path(sys.argv[2])
if not cfg.exists():
    sys.exit(77)
with tempfile.TemporaryDirectory() as tmp:
    seed = Path(tmp)/"seed"
    dest = Path(tmp)/"deskew"
    subprocess.run([cli,"li-seed","--config",cfg,"--output",seed],check=True)
    subprocess.run([cli,"li-deskew","--config",cfg,"--seed",seed,"--output",dest],check=True)
    r = json.loads((dest/"li.json").read_bytes())
    assert r["inertial_seed"] and r["state"] == "compensated"
    assert r["seed_digest"] == (seed/"li.sha256").read_text()
    assert len(r["scans"]) >= 100
    for name,h in r["files"].items():
        assert hashlib.sha256((dest/name).read_bytes()).hexdigest()==h
    for i in [0,len(r["scans"])//2,-1]:
        meta = r["scans"][i]
        rows = list(csv.DictReader((dest/meta["file"]).open()))
        assert len(rows)==meta["points"]
        dt = [int(row["stamp_ns"])-meta["midpoint_ns"] for row in rows]
        assert min(dt)<0<max(dt)
        assert len({row["source_index"] for row in rows}) == len(rows)
    ss = np.zeros((2,2))
    n = np.zeros(2,dtype=int)
    with (dest/"associations.csv").open() as f:
        for row in csv.DictReader(f):
            scan = int(row["scan"])
            refs = set(map(int,row["reference_scans"].split("|")))
            assert len(refs)>=2 and all((x+scan)%2==1 for x in refs)
            k = 1-scan%2
            n[k]+=1
            ss[k,0]+=float(row["before_m"])**2
            ss[k,1]+=float(row["after_m"])**2
    for i,score in enumerate(r["scores"]):
        assert n[i]==score["count"] and n[i]>100
        before,after = np.sqrt(ss[i]/n[i])
        assert abs(before-score["before_rms_m"]) < 1e-9 and abs(after-score["after_rms_m"]) < 1e-9
        assert after < before
