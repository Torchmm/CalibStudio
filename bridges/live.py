"""Isolated device readers. CalibStudio C++ owns storage, timing and recovery."""
import argparse
import base64
import csv
import json
import os
from pathlib import Path
import queue
import re
import subprocess
import sys
import threading
import time

import cv2
import numpy as np

CAMERA = {"width":cv2.CAP_PROP_FRAME_WIDTH, "height":cv2.CAP_PROP_FRAME_HEIGHT,
          "fps":cv2.CAP_PROP_FPS, "exposure":cv2.CAP_PROP_EXPOSURE,
          "gain":cv2.CAP_PROP_GAIN, "focus":cv2.CAP_PROP_FOCUS,
          "auto_focus":cv2.CAP_PROP_AUTOFOCUS, "auto_exposure":cv2.CAP_PROP_AUTO_EXPOSURE,
          "trigger":cv2.CAP_PROP_TRIGGER}


def require(valid, message):
    if not valid:
        raise ValueError(message)


def emit(**values):
    print(json.dumps(values,ensure_ascii=True,allow_nan=False),flush=True)


def connected(cli, spec):
    rows = json.loads(subprocess.check_output([cli,"devices"],timeout=15))["devices"]
    matches = [r for r in rows if r["id"]==spec["device_id"] and
               (not spec.get("serial") or r["serial"]==spec["serial"])]
    require(len(matches)==1,"bound camera not present")
    return matches[0]


def video(spec, cli, stop, send):
    while not stop.is_set():
        cap=None
        try:
            if spec["source"]=="usb":
                row=connected(cli,spec)
                cap=cv2.VideoCapture(row["device"],cv2.CAP_DSHOW if row["backend"]=="dshow" else cv2.CAP_V4L2)
                require(row==connected(cli,spec),"device order changed")
            else:
                url=os.environ.get(spec.get("url_env",""),"")
                require(url.startswith(("rtsp://","rtsps://")),"missing RTSP environment variable")
                cap=cv2.VideoCapture(url,cv2.CAP_FFMPEG,[cv2.CAP_PROP_OPEN_TIMEOUT_MSEC,5000,
                                                       cv2.CAP_PROP_READ_TIMEOUT_MSEC,3000])
            require(cap.isOpened(),"cannot open device")
            values={}
            for name,key in CAMERA.items():
                value=spec.get("settings",{}).get(name)
                state="not_requested"
                if value is not None:
                    state="accepted" if cap.set(key,float(value)) else "unsupported"
                actual=cap.get(key)
                values[name]=dict(state=state,readback=actual if np.isfinite(actual) else None)
            send("open",properties=values)
            while not stop.is_set():
                ok,image=cap.read()
                host=time.time_ns()
                require(ok and image is not None,"stream interrupted")
                pts=cap.get(cv2.CAP_PROP_POS_MSEC) if spec["source"]=="rtsp" else None
                send("sample",image,host_ns=host,pts_ms=pts if pts is not None and np.isfinite(pts) else None)
        except Exception:
            send("disconnect",reason="unavailable_or_interrupted")
        finally:
            if cap is not None:
                cap.release()
        stop.wait(1.)


def replay(spec, base, stop, send):
    root=(base/spec["path"]).resolve()
    kind=spec["kind"]
    scans=[]
    if kind=="cloud":
        scans=json.loads((root/"scans.json").read_bytes())["scans"]
    send("open",properties=dict(origin="D04"))
    with (root/"timing.csv").open(encoding="utf-8-sig",newline="") as timing:
        axes = (root/"imu.csv").open(encoding="utf8",newline="") if kind=="imu" else None
        try:
            if axes:
                rows=csv.DictReader(axes)
            first=None
            for i,row in enumerate(csv.DictReader(timing)):
                if stop.is_set():
                    break
                stamp=int(row["stamp_ns"])
                if first is None:
                    first=stamp
                    start=time.monotonic()
                if spec.get("realtime",True):
                    stop.wait(max(0.,start+(stamp-first)*1e-9-time.monotonic()))
                if stop.is_set():
                    break
                event=dict(sequence=int(row["sequence"]),record_ns=int(row["record_ns"]),
                           device_ns=int(row["header_ns"]) if row["source"]=="header" else None)
                raw=b""
                if axes:
                    line=next(rows)
                    require(int(line["stamp_ns"])==stamp,"IMU time mismatch")
                    event["axes"]=[float(line[k]) for k in ("gx","gy","gz","ax","ay","az")]
                else:
                    name=row["path"]
                    require(Path(name).name==name and (root/name).resolve().parent==root,"unsafe replay path")
                    raw=(root/name).read_bytes()
                    if kind=="cloud":
                        event["scan"]=scans[i]
                        require(scans[i]["path"]==name,"point ordering mismatch")
                send("sample",raw,**event)
        finally:
            if axes:
                axes.close()


def ros_event(msg,spec,send):
    host=time.time_ns()
    h=msg.header
    if hasattr(h.stamp,"to_nsec"):
        stamp=h.stamp.to_nsec()
    else:
        stamp=int(h.stamp.sec)*10**9+int(h.stamp.nanosec)
    data=dict(host_ns=host,device_ns=stamp,sequence=getattr(h,"seq",None))
    for key in ["trigger","pps_ns"]:
        field=spec.get(key+"_field")
        if field:
            require(re.fullmatch("[A-Za-z][A-Za-z0-9_]*",field),"invalid event mapping")
            data[key]=int(getattr(msg,field))
    raw=b""
    if spec["kind"]=="imu":
        data["axes"]=[float(getattr(v,c)) for v in [msg.angular_velocity,msg.linear_acceleration] for c in "xyz"]
    elif spec["kind"]=="cloud":
        scan={k:spec[k] for k in ["time","duration_ns","state"] if k in spec}
        scan.setdefault("state","unknown")
        if hasattr(msg,"point_step"):
            raw=bytes(msg.data)
            require(len(raw)==msg.height*msg.row_step,"invalid cloud size")
            scan.update(format="pointcloud2",stamp_ns=stamp,width=msg.width,height=msg.height,
                        row_step=msg.row_step,point_step=msg.point_step,is_bigendian=msg.is_bigendian,
                        fields=[dict(name=f.name,offset=f.offset,datatype=f.datatype,count=f.count) for f in msg.fields])
        else:
            scan.update(format="livox")
            require(len(msg.points)==msg.point_num,"Livox count mismatch")
            raw=json.dumps(dict(timebase=msg.timebase,point_num=msg.point_num,lidar_id=msg.lidar_id,
                                rsvd=list(msg.rsvd),points=[{k:getattr(p,k) for k in
                                ("offset_time","x","y","z","reflectivity","tag","line")} for p in msg.points]),
                           allow_nan=False,separators=(",",":")).encode()
        data["scan"]=scan
    elif hasattr(msg,"encoding"):
        formats={"mono8":(np.uint8,1),"mono16":(np.uint16,1),"rgb8":(np.uint8,3),"bgr8":(np.uint8,3)}
        dtype,n=formats[msg.encoding]
        dt=np.dtype(dtype).newbyteorder(">" if msg.is_bigendian else "<")
        pixels=np.frombuffer(msg.data,dtype=dt).reshape(msg.height,msg.step//dt.itemsize)
        raw=pixels[:,:msg.width*n].reshape(msg.height,msg.width,n).astype(dtype,copy=True)
        if msg.encoding=="rgb8":
            raw=cv2.cvtColor(raw,cv2.COLOR_RGB2BGR)
    else:
        raw=cv2.imdecode(np.frombuffer(msg.data,np.uint8),cv2.IMREAD_UNCHANGED)
        require(raw is not None,"invalid compressed frame")
    send("sample",raw,**data)


ROS_TYPES={"image":["Image","CompressedImage"],"imu":["Imu"],"cloud":["PointCloud2","CustomMsg"]}


def ros_streams(version,specs,stop,callbacks):
    def callback(spec):
        def receive(msg):
            send=callbacks[spec["id"]]
            try:
                ros_event(msg,spec,send)
            except Exception:
                send("drop",count=1,reason="decode")
        return receive
    if version=="ros1":
        import rospy
        from roslib.message import get_message_class
        rospy.init_node("calibstudio_capture",anonymous=True,disable_signals=True)
        subs=[]
        for spec in specs:
            cls=get_message_class(spec["message_type"])
            require(cls is not None,"unknown message type")
            subs.append(rospy.Subscriber(spec["topic"],cls,callback(spec),queue_size=128,buff_size=32*1024*1024))
        while not stop.wait(.1) and not rospy.is_shutdown():
            pass
        for sub in subs:
            sub.unregister()
        rospy.signal_shutdown("capture closed")
    else:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message
        rclpy.init(args=[])
        node=rclpy.create_node("calibstudio_capture_"+str(os.getpid()))
        for spec in specs:
            node.create_subscription(get_message(spec["message_type"]),spec["topic"],callback(spec),qos_profile_sensor_data)
        try:
            while rclpy.ok() and not stop.is_set():
                rclpy.spin_once(node,timeout_sec=.1)
        finally:
            node.destroy_node()
            rclpy.shutdown()


def discover(version):
    if version=="ros1":
        import rospy
        rospy.init_node("calibstudio_discovery",anonymous=True,disable_signals=True)
        topics=[(k,[v]) for k,v in rospy.get_published_topics()]
    else:
        import rclpy
        rclpy.init(args=[])
        node=rclpy.create_node("calibstudio_discovery_"+str(os.getpid()))
        time.sleep(1.)
        topics=node.get_topic_names_and_types()
        node.destroy_node()
        rclpy.shutdown()
    emit(topics=[dict(source=version,topic=k,message_type=v,kind=kind)
                 for k,values in topics for v in values for kind,names in ROS_TYPES.items() if v.split("/")[-1] in names])

def cloud_preview(raw, scan):
    # A preview carries only decimated xyz. The recorder always gets the original payload.
    if scan["format"]=="livox":
        data=json.loads(raw)["points"]
        xyz=np.array([[p["x"],p["y"],p["z"]] for p in data[::max(1,len(data)//5000)]],dtype="<f4")
    elif scan["format"]=="pointcloud2":
        axes={f["name"]:f for f in scan["fields"]}
        fields=[axes[k] for k in "xyz"]
        scalar=">" if scan["is_bigendian"] else "<"
        types=[scalar+{7:"f4",8:"f8"}[f["datatype"]] for f in fields]
        dtype=np.dtype(dict(names=list("xyz"),formats=types,offsets=[f["offset"] for f in fields],
                            itemsize=scan["point_step"]))
        points=np.ndarray((scan["height"],scan["width"]),dtype=dtype,buffer=raw,
                          strides=(scan["row_step"],scan["point_step"]))
        p=points.reshape(-1)[::max(1,points.size//5000)]
        xyz=np.column_stack([p[k] for k in "xyz"]).astype("<f4")
        xyz*=scan.get("xyz_scale",1.)
    else:
        return None
    return base64.b64encode(xyz.tobytes()).decode()


def run(args):
    cfg=json.loads(args.config.read_bytes())
    specs={item["id"]:item for item in cfg["channels"]}
    require(len(specs)==len(cfg["channels"])>0,"duplicate stream name")
    limit=float(args.duration if args.duration is not None else cfg.get("duration_seconds",0))
    require(0<=limit<=86400,"bad recording duration")
    for key,s in specs.items():
        require(re.fullmatch("[A-Za-z][A-Za-z0-9_-]{0,63}",key),"invalid stream name")
        require(s["source"] in ["usb","rtsp","ros1","ros2","replay"],"invalid stream type")
        if s["source"].startswith("ros"):
            require(s["message_type"].split("/")[-1] in ROS_TYPES[s["kind"]],"ROS message mismatch")
        elif s["source"]!="replay":
            require(s["kind"]=="image" and set(s.get("settings",{}))<=set(CAMERA),"unsupported camera control")
    cli=args.cli.resolve()
    proc=None
    if args.action=="record":
        require(not args.output.exists(),"choose an unused capture directory")
        proc=subprocess.Popen([cli,"capture-ingest","--config",args.config,"--output",args.output],
                              stdin=subprocess.PIPE,stdout=subprocess.DEVNULL)
    q=queue.Queue(128)
    stop=threading.Event()
    paused=threading.Event()
    automatic=cfg.get("coach",{}).get("automatic",True)
    counts={k:0 for k in specs}
    dropped={k:0 for k in specs}
    last={}
    previous={}
    preview={}
    lock=threading.Lock()
    workers=[]
    def sender(key):
        def send(event,raw=b"",**attributes):
            if stop.is_set() or paused.is_set():
                return
            attributes.setdefault("host_ns",time.time_ns())
            msg=dict(event=event,id=key,**attributes)
            if specs[key]["source"]=="replay":
                while not stop.is_set():
                    try:
                        q.put((msg,raw),timeout=.1)
                        return
                    except queue.Full:
                        pass
            else:
                try:
                    q.put_nowait((msg,raw))
                except queue.Full:
                    with lock:
                        dropped[key]+=1
        return send
    callbacks={k:sender(k) for k in specs}
    def start(fn,*values):
        def target():
            try:
                fn(*values)
            except Exception as e:
                q.put((dict(event="error",reason=type(e).__name__),b""))
        worker=threading.Thread(target=target,daemon=True)
        workers.append(worker)
        worker.start()
    def controls():
        buf=b""
        while not stop.is_set():
            data=os.read(0,1024)
            if not data:
                stop.set()
                return
            buf+=data
            while b"\n" in buf:
                line,buf=buf.split(b"\n",1)
                if line.strip()==b"stop":
                    stop.set()
                    return
                if line.startswith(b"mark "):
                    key,index=line.decode().strip().split()[1:]
                    q.put((dict(event="mark",sample=int(index),id=key,host_ns=time.time_ns()),b""))
                if line.strip() in (b"auto",b"manual",b"pause",b"resume"):
                    q.put((dict(event=line.strip().decode(),host_ns=time.time_ns()),b""))
    def store(msg,raw=b""):
        if proc:
            proc.stdin.write(json.dumps(dict(msg,size=len(raw)),separators=(",",":"),allow_nan=False).encode()+b"\n")
            if len(raw):
                proc.stdin.write(raw)
            proc.stdin.flush()
    def gaps():
        with lock:
            missed=dict(dropped)
            for key in dropped:
                dropped[key]=0
        for key,count in missed.items():
            if count:
                store(dict(event="drop",id=key,count=count,host_ns=time.time_ns()))
                emit(event="drop",id=key,count=count)
    def handle(msg,raw):
        nonlocal automatic
        kind=msg["event"]
        if kind in ("auto","manual"):
            automatic=kind=="auto"
            return
        if kind=="mark":
            if msg["id"] in specs and 0<=msg["sample"]<counts[msg["id"]]:
                store(msg)
                emit(**msg)
            return
        if kind=="error":
            raise ValueError("reader failure: "+msg["reason"])
        if kind in ("pause","resume"):
            if paused.is_set()!=(kind=="pause"):
                store(msg)
                (paused.set if kind=="pause" else paused.clear)()
                last.clear()
                previous.clear()
                emit(event=kind)
            return
        if paused.is_set():
            return
        key=msg["id"]
        spec=specs[key]
        if kind!="sample":
            store(msg)
            emit(**msg)
            if kind=="disconnect":
                last.pop(key,None)
                previous.pop(key,None)
            return
        now=time.monotonic()
        last[key]=now
        stamp=msg.get("device_ns") or msg.get("record_ns") or msg["host_ns"]
        seq=msg.get("sequence")
        if key in previous:
            prev,number=previous[key]
            dt=stamp-prev
            if (dt<=0 or dt*1e-9*spec.get("expected_hz",0)>1.6
                    or (seq is not None and number is not None and seq!=number+1)):
                emit(event="gap",id=key,delta_ns=dt)
        previous[key]=(stamp,seq)
        msg["auto_select"]=automatic
        show=key not in preview or now-preview[key]>=.15
        if spec["kind"]=="image":
            if isinstance(raw,np.ndarray):
                frame=raw
                if proc:
                    ok,encoded=cv2.imencode(".png",frame,[cv2.IMWRITE_PNG_COMPRESSION,1])
                    require(ok,"image encoding failed")
                    raw=encoded.tobytes()
            elif show:
                frame=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_UNCHANGED)
                require(frame is not None,"invalid preview image")
        store(msg,raw)
        counts[key]+=1
        if show:
            preview[key]=now
            status=dict(event="sample",id=key,count=counts[key],host_ns=msg["host_ns"],
                        device_ns=msg.get("device_ns"),axes=msg.get("axes"))
            if spec["kind"]=="image":
                scale=min(1.,600/frame.shape[1],400/frame.shape[0])
                thumb=cv2.resize(frame,None,fx=scale,fy=scale,interpolation=cv2.INTER_AREA)
                if thumb.dtype==np.uint16:
                    thumb=(thumb>>8).astype(np.uint8)
                status["thumbnail"]=base64.b64encode(cv2.imencode(".jpg",thumb)[1]).decode()
            if spec["kind"]=="cloud":
                status["bytes"]=len(raw)
                try:
                    status["xyz"]=cloud_preview(raw,msg["scan"])
                except (ValueError, KeyError, TypeError):
                    status["xyz"]=None
            emit(**status)
    def close(success):
        stop.set()
        if not proc:
            return
        try:
            if success:
                store(dict(event="end"))
        finally:
            try:
                proc.stdin.close()
            except BrokenPipeError:
                pass
            require(proc.wait()==0,"recording interrupted; inspect the completed blocks")
    try:
        for key,s in specs.items():
            if s["source"]=="replay":
                start(replay,s,args.config.parent,stop,callbacks[key])
            elif s["source"] in ("rtsp","usb"):
                start(video,s,cli,stop,callbacks[key])
        for version in ["ros1","ros2"]:
            group=[s for s in specs.values() if s["source"]==version]
            if group:
                start(ros_streams,version,group,stop,callbacks)
        if args.interactive:
            threading.Thread(target=controls,daemon=True).start()
        begin=time.monotonic()
        try:
            while not stop.is_set():
                if proc and proc.poll() is not None:
                    raise ValueError("recorder closed unexpectedly")
                now=time.monotonic()
                if limit and now-begin>=limit:
                    break
                gaps()
                for key,stamp in list(last.items()):
                    spec=specs[key]
                    if spec["source"].startswith("ros") and now-stamp>spec.get("timeout_seconds",3.):
                        handle(dict(event="disconnect",id=key,host_ns=time.time_ns(),reason="topic_timeout"),b"")
                try:
                    handle(*q.get(timeout=.05))
                except queue.Empty:
                    if not any(w.is_alive() for w in workers):
                        break
        except KeyboardInterrupt:
            pass
        stop.set()
        for w in workers:
            w.join(timeout=.4)
        while not q.empty():
            handle(*q.get_nowait())
        gaps()
    except BaseException:
        close(False)
        raise
    close(True)
    if proc:
        emit(event="materializing")
        dataset=subprocess.check_output([cli,"capture-dataset","--input",args.output,"--output",args.output/"dataset"])
        emit(event="dataset",report=json.loads(dataset))
    emit(event="closed",counts=counts,recorded=bool(proc))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("action",choices=["ros1","ros2","preview","record"])
    p.add_argument("--config",type=Path)
    p.add_argument("--output",type=Path)
    p.add_argument("--duration",type=float)
    p.add_argument("--interactive",action="store_true")
    p.add_argument("--cli",type=Path,default=Path(__file__).resolve().parents[1]/("calib_cli.exe" if os.name=="nt" else "calib_cli"))
    args=p.parse_args()
    if args.action.startswith("ros"):
        discover(args.action)
        return
    require(args.config and (args.action!="record" or args.output),"session and new recording directory required")
    run(args)


if __name__=="__main__":
    try:
        main()
    except Exception as e:
        print(str(e),file=sys.stderr)
        sys.exit(2)
