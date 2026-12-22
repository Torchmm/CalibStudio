"""Compare the offline bridge with the official TUM VI calibration recording."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys

p=argparse.ArgumentParser()
p.add_argument("--cli",required=True,type=Path)
p.add_argument("--input",required=True,type=Path)
p.add_argument("--out",required=True,type=Path)
args=p.parse_args()
if not args.input.is_file():
    print("BLOCKED_REAL_DATA missing TUM VI calibration sequence")
    raise SystemExit(77)
import numpy as np
import cv2
from rosbags.highlevel import AnyReader

bag=args.input.resolve()
with bag.open("rb") as f:
    sha=hashlib.file_digest(f,"sha256").hexdigest()
with bag.open("rb") as f:
    assert hashlib.file_digest(f,"md5").hexdigest()==bag.with_suffix(".bag.md5").read_text().split()[0]
print("source",sha,flush=True)
bridge=Path(__file__).resolve().parents[1]/"bridges/bag.py"
root=args.out.resolve()
root.mkdir(parents=True)
def call(*command):
    r=subprocess.run(command,capture_output=True,timeout=900)
    if r.returncode:
        raise RuntimeError(r.stderr[-900:])
    return json.loads(r.stdout)
def save(name,obj):
    (root/name).write_text(json.dumps(obj,indent=2),encoding="utf8")
listing=call(sys.executable,bridge,"list","--input",bag)
save("listing.json",listing)
print(listing,flush=True)
topics={}
for info in listing["topics"]:
    if info["kind"] in ("Image","CompressedImage","Imu") and info["supported"]:
        name=info["topic"].strip("/").split("/")[0]
        topics[info["topic"]]=dict(id=name,clock="tumvi_calibrated")
assert len(topics)==3 and len({x["id"] for x in topics.values()})==3
save("map.json",dict(topics=topics))
dest=root/"converted"
call(sys.executable,bridge,"convert","--input",bag,"--config",root/"map.json","--output",dest)
doc=call(args.cli,"bridge-read","--input",dest)
save("readback.json",doc)
assert doc["verified"]
evidence={}
with AnyReader([bag]) as reader:
    for desc in doc["channels"]:
        directory=dest/desc["id"]
        with (directory/"timing.csv").open() as f:
            timed=list(csv.DictReader(f))
        connections=[c for c in reader.connections if c.topic==desc["topic"]]
        assert len(timed)==sum(c.msgcount for c in connections)
        if desc["kind"]=="Imu":
            with (directory/"imu.csv").open() as f:
                imu=list(csv.reader(f))[1:]
        matches=0
        for i,(conn,t,raw) in enumerate(reader.messages(connections=connections)):
            row=timed[i]
            assert int(row["record_ns"])==t
            if i not in {0,len(timed)//2,len(timed)-1}:
                continue
            msg=reader.deserialize(raw,conn.msgtype)
            assert int(row["stamp_ns"])==msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if desc["kind"]=="Imu":
                assert [getattr(v,k) for v in (msg.angular_velocity,msg.linear_acceleration) for k in "xyz"]==list(map(float,imu[i][1:]))
            else:
                decoded=cv2.imdecode(np.frombuffer((directory/row["path"]).read_bytes(),np.uint8),-1)
                assert msg.encoding=="mono16" and not msg.is_bigendian
                assert np.array_equal(decoded,msg.data.view("<u2").reshape(msg.height,msg.width))
            matches+=1
        evidence[desc["id"]]=dict(count=len(timed),samples=matches,first_ns=int(timed[0]["stamp_ns"]),last_ns=int(timed[-1]["stamp_ns"]))
save("evidence.json",dict(sha256=sha,channels=evidence))
print(evidence)
