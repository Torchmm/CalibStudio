"""Stream D04-compatible samples through the standalone bridge and native journal."""
from pathlib import Path
import subprocess
import tempfile
import sys
import json
import cv2
import numpy as np

cli=Path(sys.argv[1]).resolve()
bridge=cli.parent/"bridges/live.py"
with tempfile.TemporaryDirectory() as scratch:
    root=Path(scratch)
    cam=root/"相机"
    cam.mkdir()
    (cam/"frame.png").write_bytes(cv2.imencode(".png",np.ones((80,140),np.uint8))[1].tobytes())
    with (cam/"timing.csv").open("w") as f:
        print("sequence,stamp_ns,header_ns,record_ns,source,path",file=f)
        for i in range(80):
            t=1700000000123456789+i*50000000
            print(f"{i},{t},{t},{t+19000},header,frame.png",file=f)
    cfg=root/"rig.json"
    target=root/"session"
    cfg.write_text(json.dumps(dict(task="rig",session="two cameras",channels=[
        dict(id=key,kind="image",source="replay",path=cam.name,expected_hz=20)
        for key in ("cam0","cam1")])))
    cmd=[sys.executable,"-B",bridge,"record","--config",cfg,"--output",target,"--interactive"]
    p=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    state=0
    for line in p.stdout:
        msg=json.loads(line)
        if msg["event"]=="sample" and state==0:
            assert msg["thumbnail"]
            p.stdin.write(b"pause\n")
            p.stdin.flush()
            state=1
        elif msg["event"]=="pause" and state==1:
            p.stdin.write(b"resume\n")
            p.stdin.flush()
            state=2
        elif msg["event"]=="sample" and state==2 and msg["count"]>=4:
            p.stdin.write(b"stop\n")
            p.stdin.flush()
            state=3
    assert p.wait(timeout=20)==0 and state==3
    d=json.loads(subprocess.check_output([cli,"capture-read","--input",target]))
    assert d["all_present"] and d["origin"]=="replay" and d["samples"]<160
    assert max(c["segments"] for c in d["channels"].values())>=2
    cfg.write_text(json.dumps(dict(task="mono",session="invalid",channels=[
        dict(id="cam0",kind="image",source="replay",path="absent")])))
    cmd[cmd.index(target)]=root/"failure"
    proc=subprocess.run(cmd[:-1],capture_output=True,timeout=20)
    assert proc.returncode!=0 and not (root/"failure/capture.json").exists()
