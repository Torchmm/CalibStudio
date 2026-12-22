"""Offline Kalibr exchange. No shell execution, no conversion of external answers to native solutions."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import re
import tempfile
import cv2
import numpy as np
from ruamel.yaml import YAML


def check(condition, why):
    if not condition:
        raise ValueError(why)


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def images(root, src):
    path = (root/src["timing"]).parent
    for item in src["frames"]:
        f = path/item["path"]
        check(f.name == item["path"], "expected image filename")
        yield item["stamp_ns"], src["key"], (f, item["sha256"])


def inertial(root, manifest):
    path = root/manifest["imu_path"]
    check(sha(path.read_bytes()) == manifest["imu_sha256"], "changed measurements")
    with path.open(encoding="utf-8-sig", newline="") as stream:
        data = csv.DictReader(stream)
        cols = "stamp_ns gx gy gz ax ay az".split()
        check(data.fieldnames == cols, "convert to canonical SI IMU CSV first")
        for row in data:
            yield int(row["stamp_ns"]), "imu0", [float(row[k]) for k in cols[1:]]


def bag(dest, root, doc, cameras):
    from rosbags.rosbag1 import Writer, Reader
    from rosbags.typesys import Stores, get_typestore
    import heapq
    store = get_typestore(Stores.ROS1_NOETIC)
    types = store.types
    streams = [inertial(root, doc)]+[images(root, src) for src in doc["sources"]]
    topics = {k: v["rostopic"] for k,v in cameras.items()}
    topics["imu0"] = doc["imu"]["rostopic"]
    counts = {k: 0 for k in topics}
    connections = {}
    prior = {}
    with Writer(dest) as writer:
        for t, key, data in heapq.merge(*streams, key=lambda row: row[0]):
            check(0 <= t < (2**32)*10**9 and t > prior.get(key,-1), "invalid ROS acquisition time")
            prior[key] = t
            stamp = types["builtin_interfaces/msg/Time"](*divmod(t,10**9))
            header = types["std_msgs/msg/Header"](counts[key],stamp,key)
            if key == "imu0":
                check(np.isfinite(data).all(), "invalid IMU measurement")
                vec = types["geometry_msgs/msg/Vector3"]
                empty = np.zeros(9,dtype=np.float64)
                unknown = empty.copy()
                unknown[0] = -1
                q = types["geometry_msgs/msg/Quaternion"](0.,0.,0.,1.)
                message = types["sensor_msgs/msg/Imu"](header,q,unknown,vec(*data[:3]),empty,vec(*data[3:]),empty)
            else:
                f, digest = data
                raw = f.read_bytes()
                check(sha(raw) == digest, "changed frame")
                im = cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_GRAYSCALE|cv2.IMREAD_IGNORE_ORIENTATION)
                check(im is not None and list(im.shape[::-1]) == cameras[key]["resolution"], "image resolution changed")
                message = types["sensor_msgs/msg/Image"](header,*im.shape,"mono8",0,im.shape[1],im.ravel())
            typename = message.__msgtype__
            if key not in connections:
                connections[key] = writer.add_connection(topics[key],typename,typestore=store)
            writer.write(connections[key],t,store.serialize_ros1(message,typename))
            counts[key] += 1
    with Reader(dest) as reader:
        check({c.topic:c.msgcount for c in reader.connections} == {topics[k]:n for k,n in counts.items()}, "bag message count mismatch")
        for connection,t,raw in reader.messages():
            msg = store.deserialize_ros1(raw,connection.msgtype)
            check(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec == t, "bag timestamp mismatch")
    return counts


def prepare(args, folder):
    path = args.input/"exchange.json"
    raw = path.read_bytes()
    check(sha(raw) == (args.input/"exchange.json.sha256").read_text(), "manifest mismatch")
    doc = json.loads(raw)
    check(doc["task"] == "kalibr_exchange", "wrong manifest")
    # Keep answers in a separate audit artifact. The calibration input has only locked internal geometry.
    chain = {k:{field:value for field,value in v.items() if field not in ("T_cam_imu","timeshift_cam_imu")}
             for k,v in doc["chain"].items()}
    yaml = YAML(typ="safe")
    yaml.default_flow_style = False
    for name, value in [("camchain",chain),("imu",doc["imu"]),("target",doc["target"])]:
        out = folder/(name+".yaml")
        yaml.dump(value,out)
        check(yaml.load(out)==value, "YAML readback failed")
    counts = bag(folder/"input.bag",args.base,doc,chain)
    report = dict(task="kalibr_input",messages=counts,manifest_sha256=sha(raw),
                  encoding="mono8 via OpenCV grayscale (16 bit source reduced to high byte)",
                  argv=["kalibr_calibrate_imu_camera","--bag","input.bag","--target","target.yaml",
                        "--cam","camchain.yaml","--imu","imu.yaml","--imu-model","calibrated","--dont-show-report"])
    (folder/"job.json").write_text(json.dumps(report,indent=2))
    return report


def read_external(args,folder):
    chain = YAML(typ="safe").load(args.chain)
    log = args.log.read_text(encoding="utf8",errors="replace")
    report = args.report.read_text(encoding="utf8",errors="replace")
    check(isinstance(chain,dict) and chain, "empty camera chain")
    counts = [int(n) for n in re.findall(r"Number of messages:\s*(\d+)",log)]
    check(counts and "Detailed results written" in log and "Calibration results" in report, "incomplete external run")
    summary = dict(message_counts=counts,residuals={},log_sha256=sha(args.log.read_bytes()),
                   report_sha256=sha(args.report.read_bytes()),chain_sha256=sha(args.chain.read_bytes()))
    for label,unit,mean,median,std in re.findall(r"(?m)^([^\n]+ error \(\w+\)) \[([^\]]+)\]:\s+mean ([^,]+), median ([^,]+), std: (\S+)",report):
        values = [float(x) for x in [mean,median,std]]
        check(np.isfinite(values).all(), "invalid residual")
        summary["residuals"][label] = dict(unit=unit,mean=values[0],median=values[1],std=values[2])
    check(summary["residuals"], "missing physical residuals")
    for key,cam in chain.items():
        check(re.fullmatch(r"cam\d+",key) and isinstance(cam,dict), "invalid camera ID")
        transform = np.asarray(cam["T_cam_imu"],dtype=float)
        check(transform.shape==(4,4) and np.isfinite(transform).all(), "invalid extrinsic")
        match = re.search(r"T_ci:\s*\(imu0 to "+key+r"\):\s*\[\[(.*?)\]\]",report,re.S)
        check(match, "missing transform in report")
        matrix = np.fromstring(match.group(1).replace("["," ").replace("]"," "),sep=" ").reshape(4,4)
        check(np.allclose(matrix,transform,atol=2.e-6,rtol=0), "report and camera chain disagree")
        m = re.search(r"timeshift "+key+r" to imu0: \[s\] \(t_imu = t_cam \+ shift\)\s+(\S+)",report)
        if m:
            delta = float(m.group(1))
            check(abs(delta-cam.get("timeshift_cam_imu",delta))<1.e-7, "inconsistent clock shift")
            cam["timeshift_cam_imu"] = delta
    result = dict(schema_version=2,task="kalibr_external",chain=chain,summary=summary)
    raw = json.dumps(result,indent=2,allow_nan=False).encode()
    (folder/"external.json").write_bytes(raw)
    (folder/"external.sha256").write_text(sha(raw))
    return summary


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(required=True)
    for command,func,keys in [("prepare",prepare,["input","base"]),("import",read_external,["chain","report","log"])]:
        p = sub.add_parser(command)
        for key in keys+["output"]:
            p.add_argument("--"+key,type=Path,required=True)
        p.set_defaults(run=func)
    args = parser.parse_args()
    check(not args.output.exists(), "new output required")
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.output.parent) as tmp:
        folder = Path(tmp)/"stage"
        folder.mkdir()
        out = args.run(args,folder)
        folder.rename(args.output)
        print(json.dumps(out))


if __name__=="__main__":
    main()
