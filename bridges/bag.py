"""Isolated offline bag conversion. Emit a directory portable across ROS versions."""
import argparse
from contextlib import ExitStack
import csv
import hashlib
import heapq
import json
import math
from pathlib import Path
import re
import sys
import tempfile

try:
    import cv2
    import numpy as np
    from rosbags.typesys import get_types_from_msg
    from ros1 import adapter as ros1
    from ros2 import adapter as ros2
except ImportError as error:
    sys.exit(f"{error}. Install Python dependencies using pip install -r bridges/requirements.txt")

TYPES = {"sensor_msgs/msg/"+kind: kind for kind in ("Image","CompressedImage","PointCloud2","Imu")}
for package in ("livox_ros_driver","livox_ros_driver2"):
    TYPES[package+"/msg/CustomMsg"] = "Livox"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def register(store):
    for package in ("livox_ros_driver","livox_ros_driver2"):
        data = get_types_from_msg(
            "uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\nuint8 reflectivity\nuint8 tag\nuint8 line\n",
            package+"/msg/CustomPoint")
        data.update(get_types_from_msg(
            f"std_msgs/Header header\nuint64 timebase\nuint32 point_num\nuint8 lidar_id\nuint8[3] rsvd\n{package}/CustomPoint[] points\n",
            package+"/msg/CustomMsg"))
        store.register(data)


def write(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, allow_nan=False, indent=2),encoding="utf8")


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f,"sha256").hexdigest()


def image(msg, compressed):
    if compressed:
        frame = cv2.imdecode(msg.data, cv2.IMREAD_UNCHANGED)
        require(frame is not None, "compressed image is unreadable")
        return frame
    types = {"mono8":(1,1), "8UC1":(1,1), "mono16":(1,2), "16UC1":(1,2),
             "rgb8":(3,1), "bgr8":(3,1), "rgba8":(4,1), "bgra8":(4,1)}
    require(msg.encoding in types, f"unsupported image encoding {msg.encoding}")
    channels,size=types[msg.encoding]
    width=msg.width*channels*size
    require(msg.width and msg.height and msg.step>=width and len(msg.data)==msg.step*msg.height,
            "invalid Image step")
    raw=msg.data.reshape(msg.height,msg.step)[:,:width].copy()
    dtype=np.dtype((">" if msg.is_bigendian else "<")+"u"+str(size))
    arr=raw.view(dtype).astype(dtype.newbyteorder("="),copy=False)
    if channels==1:
        return arr
    arr=arr.reshape(msg.height,msg.width,channels)
    if msg.encoding.startswith("rgb"):
        arr=arr[:,:,[2,1,0]+([3] if channels==4 else [])]
    return np.ascontiguousarray(arr)


class Output:
    def __init__(self, root, info, spec, stack):
        self.info=dict(info,id=spec["id"],clock=spec.get("clock",""),samples=0,record_fallbacks=0)
        self.spec=spec
        self.directory=root/spec["id"]
        self.directory.mkdir()
        self.scans=[]
        self.timing=self.csv(stack,"timing.csv",["sequence","stamp_ns","header_ns","record_ns","source","path"])
        if info["kind"]=="Imu":
            self.imu=self.csv(stack,"imu.csv",["stamp_ns","gx","gy","gz","ax","ay","az"])
            self.info["units"]=["rad/s","m/s2"]

    def csv(self,stack,name,keys):
        out=csv.writer(stack.enter_context((self.directory/name).open("w",newline="",encoding="utf8")))
        out.writerow(keys)
        return out

    def append(self,msg,record):
        seq=self.info["samples"]
        kind=self.info["kind"]
        stamp=msg.header.stamp
        valid=0<=stamp.nanosec<10**9 and stamp.sec>=0
        raw=stamp.sec*10**9+stamp.nanosec if valid else None
        use_header=valid and raw>0
        t=raw if use_header else record
        require(0<=t<2**63 and 0<=record<2**63,"time out of int64 range")
        self.info["record_fallbacks"]+=int(not use_header)
        self.info.setdefault("first_ns",t)
        self.info["last_ns"]=t
        name=f"{seq:08}"
        if kind=="Imu":
            values=[getattr(vec,axis) for vec in (msg.angular_velocity,msg.linear_acceleration) for axis in "xyz"]
            require(all(map(math.isfinite,values)),"nonfinite IMU")
            require(msg.angular_velocity_covariance[0]!=-1 and msg.linear_acceleration_covariance[0]!=-1,
                    "Imu message reports unavailable gyro or acceleration")
            self.imu.writerow([t,*values])
            name="imu.csv"
        elif kind in ("Image","CompressedImage"):
            frame=image(msg,kind=="CompressedImage")
            ok,encoded=cv2.imencode(".png",frame)
            require(ok and np.array_equal(frame,cv2.imdecode(encoded,cv2.IMREAD_UNCHANGED)),
                    "lossless pixel readback failed")
            name+=".png"
            (self.directory/name).write_bytes(encoded.tobytes())
        else:
            scan={k:self.spec[k] for k in ("state","time","duration_ns","xyz_scale") if k in self.spec}
            if kind=="PointCloud2":
                name+=".bin"
                require(msg.width*msg.point_step<=msg.row_step and len(msg.data)==msg.height*msg.row_step,
                        "invalid point cloud layout")
                for field in msg.fields:
                    require(1<=field.datatype<=8 and field.count>0 and field.offset+
                            (0,1,1,2,2,4,4,4,8)[field.datatype]*field.count<=msg.point_step,
                            "incorrect PointField")
                (self.directory/name).write_bytes(msg.data.tobytes())
                scan.update(format="pointcloud2",fields=[dict(name=f.name,offset=f.offset,count=f.count,
                               datatype=f.datatype) for f in msg.fields],width=msg.width,height=msg.height,
                            point_step=msg.point_step,row_step=msg.row_step,is_bigendian=msg.is_bigendian)
                if use_header:
                    scan["stamp_ns"]=t
                else:
                    scan["state"]="unknown"
            else:
                name+=".json"
                require(msg.point_num==len(msg.points),"Livox count mismatch")
                keys=("offset_time","x","y","z","reflectivity","tag","line")
                write(self.directory/name,dict(timebase=msg.timebase,point_num=msg.point_num,
                      lidar_id=msg.lidar_id,rsvd=msg.rsvd.tolist(),
                      points=[{k:getattr(p,k) for k in keys} for p in msg.points]))
                scan.update(format="livox")
            scan.update(path=name,id=str(seq))
            self.scans.append(scan)
        self.timing.writerow([seq,t,raw,record,"header" if use_header else "record",name])
        self.info["samples"]+=1

    def close(self):
        require(self.info["samples"]==self.info["count"], "connection message count mismatch")
        if self.scans:
            write(self.directory/"scans.json",dict(scans=self.scans))
        if self.info["kind"]=="Imu":
            clock=self.info["clock"] if not self.info["record_fallbacks"] else ""
            write(self.directory/"request.json",dict(channels=[dict(id=self.info["id"],path="imu.csv",
                  gyro_unit="rad/s",accel_unit="m/s2",clock=clock)]))


def main(args):
    if args.command=="doctor":
        from importlib.metadata import version
        return dict(ros1=True,ros2=True,rosbags=version("rosbags"),opencv=cv2.__version__)
    require(args.input,"--input required")
    legacy=args.input[0].suffix.lower()==".bag"
    require(all((p.suffix.lower()==".bag")==legacy for p in args.input),"mixed ROS versions")
    channels={}
    with ExitStack() as stack:
        readers=[]
        for path in args.input:
            reader,store,decode=(ros1 if legacy else ros2)(path)
            register(store)
            stack.enter_context(reader)
            readers.append((reader,decode))
            for c in reader.connections:
                known=c.msgtype in TYPES
                info=channels.setdefault(c.topic,dict(topic=c.topic,type=c.msgtype,kind=TYPES.get(c.msgtype),
                        count=0,supported=known,reason="" if known else "unregistered message type"))
                if info["type"]!=c.msgtype:
                    info.update(supported=False,reason="conflicting topic types")
                if known:
                    if legacy and c.digest!=store.generate_msgdef(c.msgtype)[1]:
                        info.update(supported=False,reason="ROS1 message definition mismatch")
                    if not legacy and c.ext.serialization_format!="cdr":
                        info.update(supported=False,reason="expected ROS 2 CDR serialization")
                info["count"]+=c.msgcount

        def stream(reader,decode):
            for c,t,data in reader.messages():
                yield t,c,data,decode

        def merged():
            return heapq.merge(*(stream(r,d) for r,d in readers),key=lambda x:x[0])

        def progress(i):
            if i%256==0:
                print(json.dumps(dict(processed=i,total=total)),file=sys.stderr,flush=True)
                if args.cancel_file and args.cancel_file.exists():
                    raise InterruptedError("cancelled")

        total=sum(t["count"] for t in channels.values())
        if args.command=="list":
            for i,(t,c,_,_) in enumerate(merged()):
                progress(i)
                s=channels[c.topic]
                s.setdefault("first_record_ns",t)
                s["last_record_ns"]=t
            for s in channels.values():
                dt=s.get("last_record_ns",0)-s.get("first_record_ns",0)
                s["hz"]=(s["count"]-1)*1e9/dt if dt>0 else None
            return dict(ros=1 if legacy else 2,topics=list(channels.values()))

        dest=args.output
        require(dest and not dest.exists(),"new --output directory required")
        selected={k:dict(id=f"sensor{i}") for i,(k,v) in enumerate(channels.items()) if v["supported"] and v["count"]}
        if args.config:
            selected=json.loads(args.config.read_bytes())["topics"]
        require(selected,"no supported channels selected")
        ids=set()
        for topic,spec in selected.items():
            require(topic in channels and channels[topic]["supported"] and channels[topic]["count"],
                    f"{topic}: missing, empty or unsupported topic")
            ident=spec["id"]
            require(re.fullmatch("[A-Za-z][A-Za-z0-9_-]{0,63}",ident) and ident.lower() not in ids,
                    "expected unique alphanumeric sensor id")
            ids.add(ident.lower())
        dest.parent.mkdir(parents=True,exist_ok=True)
        with tempfile.TemporaryDirectory(dir=dest.parent,prefix=".bridge-") as tmp:
            root=Path(tmp)/"staged"
            root.mkdir()
            with ExitStack() as handles:
                outputs={topic:Output(root,channels[topic],spec,handles) for topic,spec in selected.items()}
                for i,(t,c,raw,decode) in enumerate(merged()):
                    progress(i)
                    if c.topic in outputs:
                        outputs[c.topic].append(decode(raw,c.msgtype),t)
                for channel in outputs.values():
                    channel.close()
            info=dict(schema_version=2,task="ros_import",ros=1 if legacy else 2,
                      channels=[s.info for s in outputs.values()],
                      skipped=[v for k,v in channels.items() if k not in selected])
            info["files"]={p.relative_to(root).as_posix():digest(p) for p in root.rglob("*") if p.is_file()}
            write(root/"bridge.json",info)
            write(root/"request.json",dict(topics=selected))
            if args.cancel_file and args.cancel_file.exists():
                raise InterruptedError("cancelled")
            require(not dest.exists(),"output already exists")
            root.rename(dest)
            return dict(channels=info["channels"],skipped=info["skipped"])


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("command",choices=["doctor","list","convert"])
    parser.add_argument("--input",action="append",type=Path)
    parser.add_argument("--output",type=Path)
    parser.add_argument("--config",type=Path)
    parser.add_argument("--cancel-file",type=Path)
    try:
        print(json.dumps(main(parser.parse_args()),allow_nan=False))
    except (Exception,KeyboardInterrupt) as exc:
        print(str(exc) or "cancelled",file=sys.stderr)
        raise SystemExit(2)
