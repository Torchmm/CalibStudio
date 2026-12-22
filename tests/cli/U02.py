"""Check raw retention, diversity, synchronized bridge coverage and manual selection."""
from pathlib import Path
import subprocess
import tempfile
import json
import cv2
import numpy as np
import sys

cli=Path(sys.argv[1]).resolve()
def evt(name,payload=b"",**kw):
    return json.dumps(dict(event=name,size=len(payload),**kw)).encode()+b"\n"+payload

with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp)
    source=root/"input.json"
    cfg=dict(task="rig",session="pose test",channels=[
        dict(id=key,source="replay",kind="image",clock="trigger",expected_hz=10) for key in ("left","right")])
    cfg["coach"]=dict(target=dict(schema_version=2,board_id="grid",kind="checkerboard",cols=8,rows=6,
                                  feature_mm=30,border_mm=12))
    source.write_text(json.dumps(cfg))
    data=b""
    for i,x in enumerate([60,60,60,220,220]):
        frame=np.full((480,640),170,np.uint8)
        for y in range(7):
            for z in range(9):
                frame[80+40*y:120+40*y,x+40*z:x+40*(z+1)]=255*((z+y)%2)
        raw=cv2.imencode(".png",frame)[1].tobytes()
        for key in ("left","right"):
            t=1700000000000000000+i*100000000
            data+=evt("sample",raw,id=key,host_ns=t+10,device_ns=t,sequence=i)
        if i==2:
            data+=evt("mark",id="left",sample=2)
    rec=root/"capture"
    subprocess.run([cli,"capture-ingest","--config",source,"--output",rec],input=data+evt("end"),
                   check=True,stdout=subprocess.DEVNULL)
    dest=root/"out"
    report=json.loads(subprocess.check_output([cli,"capture-dataset","--input",rec,"--output",dest]))
    assert report["samples"]==10
    assert sorted(report["coach"]["selected"]["left"])==[0,2,3]
    assert report["coach"]["selected"]["right"]==[0,3]
    assert report["coach"]["bridges"][0]["together"]==5
    assert len(list(dest.rglob("*.png")))==10
    check=[cli,"dataset-read","--input",dest]
    assert json.loads(subprocess.check_output(check))["samples"]==10
    photo=next(dest.rglob("*.png"))
    photo.write_bytes(b"corrupt")
    assert subprocess.run(check,capture_output=True).returncode==2
