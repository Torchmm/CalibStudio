"""Shared IMU clock, true detection, metric alignment and preview demotion."""
import tempfile
from pathlib import Path
import json
import numpy as np
import JointInput as fixture

with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp)
    fixture.prepare(root)
    config=json.loads((root/"joint.json").read_bytes())
    d=fixture.execute(root,"seed",config)
    assert not d["joint"] and d["kind"]=="aligned_seed" and d["world"]=="board"
    a=d["alignment"]
    assert a["inliers"]>80 and a["median_m"]<.12 and a["median_deg"]<4.
    assert a["last_ns"]>a["first_ns"] and a["scale"]==1.
    assert abs(d["camera_ms"]+8)<2 and abs(d["laser_ms"]-11)<8
    assert d["laser"]["imu_digest"] == d["visual"]["timing"]["sha256"]
    assert np.allclose(np.array(d["T_I_C"]) @ d["T_C_L"],d["T_I_L"])
    pair={k:d[k] for k in ["T_I_L","T_I_C"]}
    out=fixture.execute(root,"derived",dict(mode="preview", **pair))
    assert out["kind"]=="derived_preview" and not out["joint"] and out["T_C_L"]==d["T_C_L"]
    fixture.execute(root,"matrices",dict(mode="board",**pair),error=True)
    fixture.execute(root,"stale",dict(config, profile_digest="bad"),error=True)
    clock=root/"front/timing.csv"
    rows=clock.read_text().splitlines()
    for i,row in enumerate(rows[1:],1):
        v=row.split(",")
        for k in [1,2,3]:
            v[k]=str(int(v[k])+90000000000)
        rows[i]=",".join(v)
    clock.write_text("\n".join(rows)+"\n")
    fixture.execute(root,"apart",config,error=True)
