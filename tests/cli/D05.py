"""Signed prototype offset, holdout, periodicity, flat data and gaps."""
from pathlib import Path
import tempfile
import subprocess
import sys
import csv
import math
import json

cli = Path(sys.argv[1]).resolve()
def wave(t,k):
    return [1,.76,.15][k]*(math.sin(.023*t+k)+.57*math.sin(.039*t+2*k)+.29*math.cos(.066*t+k))

with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp)
    def call(*args,ok=True):
        run=subprocess.run([cli,*args],cwd=root,capture_output=True,timeout=20)
        assert (run.returncode==0)==ok,run.stderr
        if ok:
            return json.loads(run.stdout)

    def run(name,fn,dt,gap=False):
        path=root/(name+".csv")
        with path.open("w",newline="") as f:
            writer=csv.writer(f)
            writer.writerow(["t_ms","gx","gy","gz","vx","vy","vz"])
            for t in range(0,2401,5):
                if gap and 600<t<1000:
                    continue
                writer.writerow([t]+[round(fn(t+s,k),7) for s in (0,dt) for k in range(3)])
        cfg=dict(channels=[dict(id=name,path=path.name)],lag=dict(min_ms=-55,max_ms=55))
        (root/"config.json").write_text(json.dumps(cfg))
        d=call("timecheck","--config","config.json","--output",name)
        assert d==json.loads((root/name/"timecheck.json").read_bytes())
        assert (root/name/"lag.csv").is_file()
        assert len(d["windows"])==3
        assert d["direction"]=="t_imu=t_camera+delta"
        return d

    for name,dt in [("positive",12),("negative",-9.7),("zero",0)]:
        result=run(name,wave,dt)
        assert result["unique"] and abs(result["delta_ms"]-dt)<.2,result["peaks"]
        assert result["holdout"]["rms"] < .01
        assert result["holdout"]["samples"]>30
        assert all(abs(w["best_ms"]-dt)<.4 for w in result["windows"])
    periodic=run("periodic",lambda t,k:math.sin(2*math.pi*(t/40+k/3)),7)
    assert not periodic["unique"] and periodic["delta_ms"] is None
    assert len(periodic["peaks"])>1
    low=run("flat",lambda t,k:1e-7*wave(t,k),10)
    assert low["delta_ms"] is None and not low["unique"]
    missing=run("gap",wave,-4,True)
    assert abs(missing["delta_ms"]+4)<.3 and missing["segments"]==2
    assert all(not 545<s["time_ns"]/1e6<1055 for s in missing["series"])
    (root/"config.json").write_text(json.dumps(dict(channels=[dict(id="q",path="positive.csv")],
        lag=dict(min_ms=4,max_ms=-4))))
    call("timecheck","--config","config.json","--output","bad",ok=False)
