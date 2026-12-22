"""Exercise binary input records and the real recorder, without claiming physical capture."""
from pathlib import Path
import tempfile
import json
import subprocess
import sys
import cv2
import numpy as np

cli=Path(sys.argv[1]).resolve()
def run(*args,data=b"",code=0):
    p=subprocess.run([cli,*args],input=data,capture_output=True,timeout=60)
    assert p.returncode==code,(p.stderr,p.stdout[:150])
    if code==0:
        return json.loads(p.stdout)

def event(what,raw=b"",**fields):
    return json.dumps(dict(event=what,size=len(raw),**fields)).encode()+b"\n"+raw

assert isinstance(run("devices")["devices"],list)
with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp)/"多路录制"
    root.mkdir()
    cfg=root/"session.json"
    settings=dict(task="rig",session="test",reserve_mb=1,channels=[
        dict(id="left",kind="image",source="replay",clock="c",expected_hz=10),
        dict(id="right",kind="image",source="replay",clock="c",expected_hz=10),
        dict(id="imu",kind="imu",source="replay",clock="i",expected_hz=100),
        dict(id="lidar",kind="cloud",source="replay",clock="l",expected_hz=10)])
    cfg.write_text(json.dumps(settings))
    start=1700000000123456789
    data=b""
    photo=cv2.imencode(".png",np.zeros((48,64),np.uint8))[1].tobytes()
    for i in [0,1,4,5,6]:
        if i==5:
            data+=event("disconnect",id="left",host_ns=start+i*100000000)
        if i==6:
            data+=event("pause",host_ns=start+i*100000000)+event("resume",host_ns=start+i*100000000)
        for ch in settings["channels"]:
            t=start+i*round(1e9/ch["expected_hz"])
            v=dict(id=ch["id"],host_ns=start+i*100000000,device_ns=t,sequence=i,trigger=i,pps_ns=start)
            if ch["kind"]=="image":
                data+=event("sample",photo,**v)
            elif ch["kind"]=="imu":
                data+=event("sample",axes=[0.,0.,0.,0.,0.,9.81],**v)
            else:
                data+=event("sample",np.array([1,2,3],dtype="<f4").tobytes(),
                            scan=dict(format="pointcloud2",width=1,height=1,row_step=12,point_step=12,
                                      fields=[dict(name=k,offset=i*4,count=1,datatype=7) for i,k in enumerate("xyz")],
                                      is_bigendian=False,state="unknown"),**v)
    def record(name):
        return ["capture-ingest","--config",cfg,"--output",root/name]
    body=data+event("end")
    d=run(*record("ok"),data=body)
    assert d["samples"]==20 and d["channels"]["left"]["segments"]==3
    assert d["channels"]["imu"]["missing"]==2
    assert d["origin"]=="replay" and not d["verified"]
    assert d==run("capture-read","--input",root/"ok")
    run(*record("ok"),data=body,code=2)
    run(*record("bad"),data=data+b'{"event":',code=2)
    recovered=run("capture-recover","--input",root/"bad","--output",root/"copy")
    assert 0<recovered["samples"]<=20 and recovered["recovered"]
    assert run("capture-read","--input",root/"copy")==recovered
    block=next((root/"ok").glob("*.block"))
    block.write_bytes(block.read_bytes()[:-1])
    run("capture-read","--input",root/"ok",code=2)
    settings["reserve_mb"]=10**9
    cfg.write_text(json.dumps(settings))
    run(*record("space"),data=body,code=2)
    assert not (root/"space/capture.json").exists()
