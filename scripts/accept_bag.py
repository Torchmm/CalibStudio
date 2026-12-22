"""Round-trip real sensor samples through ROS 1 and two ROS 2 storage engines."""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile

p = argparse.ArgumentParser()
p.add_argument("--cli", required=True, type=Path)
p.add_argument("--out", type=Path)
p.add_argument("--ui", type=Path)
args = p.parse_args()
repo = Path(__file__).resolve().parents[1]
bridge = repo/"bridges/bag.py"
imu = repo/"runs/d01-tum/imu.csv"
image = repo/"data/sample/left01.jpg"
if not (imu.exists() and image.exists()):
    print("BLOCKED_REAL_DATA TUM VI and sample photo required")
    raise SystemExit(77)
try:
    import cv2
    import numpy as np
    from rosbags.rosbag1 import Writer as Bag
    from rosbags.rosbag2 import Writer, StoragePlugin, CompressionMode, CompressionFormat
    from rosbags.typesys import Stores, get_typestore
except ImportError as e:
    print("BLOCKED_BRIDGE", e)
    raise SystemExit(77)

with imu.open() as src:
    rows = csv.reader(src)
    next(rows)
    samples = [next(rows) for _ in range(120)]
jpg = np.frombuffer(image.read_bytes(),dtype=np.uint8)
frame = cv2.imdecode(jpg, cv2.IMREAD_COLOR)
epoch = 1700000000000000001  # container test epoch, not a claim of cross-sensor sync
sys.path.insert(0,str(bridge.parent))
from bag import register
mapping = {"/livox":dict(id="custom",state="raw",duration_ns=10000000,time=dict(reference="start",field="offset_time",sign=1,unit="ns")),"/gyro":dict(id="imu0"),"/raw":dict(id="cam0"),"/jpg":dict(id="cam1"),
           "/cloud":dict(id="laser",state="raw",duration_ns=10000000,
                         time=dict(reference="start",field="offset_ns",sign=1,unit="ns"))}

def write(path,storage):
    old=storage is None
    store=get_typestore(Stores.ROS1_NOETIC if old else Stores.ROS2_HUMBLE)
    register(store)
    T=store.types
    writer=Bag(path) if old else Writer(path,version=9,storage_plugin=storage)
    if old:
        writer.set_compression(Bag.CompressionFormat.LZ4)
    elif storage==StoragePlugin.SQLITE3:
        writer.set_compression(CompressionMode.MESSAGE,CompressionFormat.ZSTD)
    enc=store.serialize_ros1 if old else store.serialize_cdr
    def header(t):
        stamp=T["builtin_interfaces/msg/Time"](*divmod(t,10**9))
        return T["std_msgs/msg/Header"](*([0] if old else []),stamp,"device")

    def send(topic,msg,t):
        key=msg.__msgtype__
        if topic not in streams:
            streams[topic]=writer.add_connection(topic,key,typestore=store)
        writer.write(streams[topic],t+129,enc(msg,key))
    streams={}
    with writer:
        h=header(epoch)
        send("/raw",T["sensor_msgs/msg/Image"](h,*frame.shape[:2],"bgr8",0,frame.shape[1]*3,frame.reshape(-1)),epoch)
        send("/jpg",T["sensor_msgs/msg/CompressedImage"](header(0),"jpeg",jpg),epoch)
        send("/other",T["std_msgs/msg/String"]("unsupported"),epoch)
        # This tiny layout fixture checks the wire format only.
        fields=[T["sensor_msgs/msg/PointField"](key,i*4,7 if i<3 else 6,1) for i,key in enumerate(["x","y","z","offset_ns"])]
        import struct
        cloud=np.frombuffer(struct.pack("<fffIfffI",1,2,3,0,4,5,6,10000000),dtype=np.uint8)
        send("/cloud",T["sensor_msgs/msg/PointCloud2"](h,1,2,fields,False,16,32,cloud,True),epoch)
        point=T["livox_ros_driver2/msg/CustomPoint"]
        custom=T["livox_ros_driver2/msg/CustomMsg"](h,epoch,2,3,np.zeros(3,dtype=np.uint8),
            [point(0,1.,2.,3.,24,16,1),point(10000000,2.,3.,4.,26,17,2)])
        send("/livox",custom,epoch)
        for row in samples:
            t=epoch+int(row[0])
            vec=T["geometry_msgs/msg/Vector3"]
            q=T["geometry_msgs/msg/Quaternion"](0.,0.,0.,1.)
            cov=np.zeros(9,dtype=np.float64)
            msg=T["sensor_msgs/msg/Imu"](header(t),q,cov,vec(*map(float,row[1:4])),cov,vec(*map(float,row[4:7])),cov)
            send("/gyro",msg,t)

def call(*cmd,ok=True):
    proc=subprocess.run(cmd,capture_output=True,timeout=60)
    assert (proc.returncode==0)==ok,(cmd,proc.stderr)
    return json.loads(proc.stdout) if ok else proc.stderr

# rosbags 0.11.3 passes the path into a SQLite URI unescaped. On Windows the
# sandbox temp directory can include '#', which truncates the database path.
with tempfile.TemporaryDirectory(dir=repo/"build") as tmp:
    root=args.out or Path(tmp)
    if args.out:
        root.mkdir(parents=True)
    config=root/"map.json"
    config.write_text(json.dumps(dict(topics=mapping)))
    baseline=None
    for name,storage in [("legacy.bag",None),("sqlite",StoragePlugin.SQLITE3),("mcap",StoragePlugin.MCAP)]:
        path=root/name
        write(path,storage)
        dest=root/(name+"-read")
        listing=call(sys.executable,bridge,"list","--input",path)
        topics={r["topic"]:r for r in listing["topics"]}
        assert topics["/gyro"]["count"]==120 and not topics["/other"]["supported"]
        call(sys.executable,bridge,"convert","--input",path,"--config",config,"--output",dest)
        doc=call(args.cli,"bridge-read","--input",dest)
        assert doc["verified"] and doc["messages"]==124
        timed=list(csv.DictReader((dest/"imu0/timing.csv").open()))
        assert [int(t["stamp_ns"]) for t in timed]==[epoch+int(r[0]) for r in samples]
        assert all(int(t["record_ns"])-int(t["stamp_ns"])==129 for t in timed)
        fallback=next(csv.DictReader((dest/"cam1/timing.csv").open()))
        assert fallback["source"]=="record" and int(fallback["stamp_ns"])==epoch+129
        for key in ["cam0","cam1"]:
            pixels=cv2.imdecode(np.frombuffer((dest/key/"00000000.png").read_bytes(),dtype=np.uint8),cv2.IMREAD_COLOR)
            assert np.array_equal(pixels,frame)
        table=list(csv.reader((dest/"imu0/imu.csv").open()))[1:]
        for x,y in zip(samples,table,strict=True):
            assert list(map(float,x[1:7]))==list(map(float,y[1:7]))
        out=root/(name+"-index")
        info=call(args.cli,"cloud-index","--config",dest/"laser/scans.json","--output",out)
        assert info["dynamic_eligible"] and info["scans"][0]["last_ns"]==epoch+10000000
        custom=call(args.cli,"cloud-index","--config",dest/"custom/scans.json","--output",root/(name+"-custom"))
        assert custom["dynamic_eligible"] and custom["scans"][0]["last_ns"]==epoch+10000000
        result=[(dest/k).read_bytes() for k in ["imu0/imu.csv","imu0/timing.csv","laser/00000000.bin","custom/00000000.json","cam0/00000000.png","cam1/00000000.png"]]
        if baseline is not None:
            assert baseline==result
        baseline=result
        if name=="legacy.bag":
            import shutil
            second=root/"split.bag"
            shutil.copyfile(path,second)
            split=call(sys.executable,bridge,"list","--input",path,"--input",second)
            assert next(t["count"] for t in split["topics"] if t["topic"]=="/gyro")==240
            stop=root/"cancel"
            stop.touch()
            error=call(sys.executable,bridge,"convert","--input",path,"--cancel-file",stop,"--output",root/"cancelled",ok=False)
            assert b"cancelled" in error and not (root/"cancelled").exists()
        if args.ui and name=="legacy.bag":
            import os
            subprocess.run([args.ui,"-platform","offscreen","bag"],env=dict(os.environ,D04_BAG=str(path.resolve())),check=True,timeout=50)
        if not args.out:
            (dest/"imu0/imu.csv").write_text("changed")
            call(args.cli,"bridge-read","--input",dest,ok=False)
        print(name,doc["messages"],"verified")
