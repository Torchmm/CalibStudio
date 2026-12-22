"""Pinned ROS 1 iKalibr exchange. A workspace contains no measurement copies."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from rosbags.rosbag1 import Reader
from ruamel.yaml import YAML

PIN = "7785ce756290b0113cdaa0ce3037d5e3d6bae0d2"
WRAPPER = 2147483649
TYPES = {"LIVOX_CUSTOM": "livox_ros_driver/msg/CustomMsg",
         "SENSOR_IMAGE_GS": "sensor_msgs/msg/Image", "SENSOR_IMAGE_COMP_GS": "sensor_msgs/msg/CompressedImage",
         "SENSOR_IMU": "sensor_msgs/msg/Imu", "SENSOR_IMU_G": "sensor_msgs/msg/Imu"}


def require(test, message):
    if not test:
        raise ValueError(message)


def digest(path):
    with path.open("rb") as file:
        return hashlib.file_digest(file, "sha256").hexdigest()


def write(path, data):
    path.write_text(json.dumps(data, allow_nan=False, indent=2), encoding="utf-8")


def yaml_file(path, data):
    y = YAML(typ="safe")
    y.default_flow_style = False
    y.dump(data, path)
    require(y.load(path) == data, "YAML readback failed")


def topic(name):
    require(re.fullmatch(r"/[a-zA-Z][a-zA-Z0-9_]*(?:/[a-zA-Z0-9_]+)*", name), "invalid ROS topic")
    return name


def camera(profile):
    model = profile["model"]
    keys = {"pinhole_radtan": ("pinhole_brown_t2", ["k1","k2","k3","p1","p2"]),
            "opencv_fisheye": ("pinhole_fisheye", ["k1","k2","k3","k4"])}
    require(model in keys, "camera not representable by pinned iKalibr")
    name, order = keys[model]
    p = profile["parameters"]
    require(set(p) == set(order + ["fx","fy","cx","cy"]) and all(math.isfinite(x) for x in p.values()),
            "missing or unrepresentable lens coefficients")
    w,h = profile["image_size"]
    require(all(type(v) is int and v>0 for v in [w,h]) and min(p["fx"],p["fy"])>0, "invalid camera")
    body = dict(img_width=w,img_height=h,focal_length=[p["fx"],p["fy"]],
                principal_point=[p["cx"],p["cy"]],disto_param=[p[k] for k in order])
    return dict(Intrinsics=dict(polymorphic_id=WRAPPER,polymorphic_name=name,
                                ptr_wrapper=dict(id=WRAPPER,data=body)))


def nominal_imu():
    def vec(values):
        return {"r%dc0"%i: v for i,v in enumerate(values)}
    def axis():
        return dict(BIAS=vec([0.,0.,0.]),MAP_COEFF=vec([1.,1.,1.,0.,0.,0.]))
    data = dict(ACCE=axis(),GYRO=axis(),SO3_AtoG=dict(qx=0.,qy=0.,qz=0.,qw=1.))
    return dict(Intrinsics=dict(ptr_wrapper=dict(id=WRAPPER,data=data)))


def colmap(output, name, k):
    folder = output/"images"/topic(name).lstrip("/")
    ws = folder/"sfm_ws"
    db = ["--database_path",str(ws/"database.db")]
    images = ["--image_path",str(folder/"images")]
    dest = ["--output_path",str(ws)]
    return [["colmap","feature_extractor",*db,*images,"--ImageReader.camera_model","PINHOLE",
             "--ImageReader.single_camera","1","--ImageReader.camera_params",",".join(f"{v:.3f}" for v in k)],
            ["colmap","matches_importer",*db,"--match_list_path",str(ws/"matches.txt"),"--match_type","pairs"],
            ["colmap","mapper",*db,*images,*dest,"--Mapper.init_min_tri_angle","25",
             "--Mapper.init_max_error","1","--Mapper.tri_min_angle","3","--Mapper.ba_refine_focal_length","0",
             "--Mapper.ba_refine_principal_point","0"],
            ["colmap","model_converter","--input_path",str(ws/"0"),*dest,"--output_type","TXT"]]


def prepare(cfg, dest):
    r = json.loads(cfg.read_bytes())
    bag = (cfg.parent/r["bag"]).resolve()
    require(not dest.exists() and r.get("session") and ("laser" in r or "camera" in r), "new workspace and input required")
    with Reader(bag) as reader:
        streams = {}
        for c in reader.connections:
            streams.setdefault(c.topic, set()).add(c.msgtype)
        length = reader.duration*1e-9
        counts = {name:sum(c.msgcount for c in reader.connections if c.topic==name) for name in streams}
    def sensor(key, allowed):
        s = r[key]
        t = topic(s["topic"])
        require(s["type"] in allowed and streams.get(t)=={TYPES[s["type"]]} and counts[t]>0,
                "check topic, type and units for "+key)
        return dict(key=t,value=dict(Type=s["type"]))
    imu = sensor("imu",["SENSOR_IMU","SENSOR_IMU_G"])
    imu["value"].update(Intrinsics=str(dest/"imu.yaml"),AcceWeight=17.68,GyroWeight=57.66)
    if r["imu"].get("intrinsics"):
        intri = YAML(typ="safe").load(cfg.parent/r["imu"]["intrinsics"])
        body = intri["Intrinsics"]["ptr_wrapper"]["data"]
        require(all(k in body for k in ["ACCE","GYRO","SO3_AtoG"]),"invalid iKalibr IMU intrinsics")
    else:
        require(r["imu"].get("assume_factory") is True, "supply IMU intrinsics or acknowledge factory assumption")
        intri = nominal_imu()
    inputs = {"imu.yaml":intri}
    begin = float(r.get("begin_seconds",0))
    duration = float(r.get("duration_seconds",length-begin))
    require(0<=begin<length and duration>0 and begin+duration<=length+.001,"invalid bag interval")
    data = dict(IMUTopics=[imu],LiDARTopics=[],RadarTopics=[],CameraTopics=[],RGBDTopics=[],ReferIMU=imu["key"],
                BeginTime=begin,Duration=duration,BagPath=str(bag),OutputPath=str(dest/"output"))
    commands = []
    if "laser" in r:
        laser = sensor("laser",["LIVOX_CUSTOM"])
        laser["value"]["Weight"] = 100.
        data["LiDARTopics"].append(laser)
    if "camera" in r:
        c = sensor("camera",["SENSOR_IMAGE_GS","SENSOR_IMAGE_COMP_GS"])
        require(r["camera"].get("shutter")=="global","only known global shutter cameras supported")
        c["value"].update(Intrinsics=str(dest/"camera.yaml"),Weight=50.,TrackLengthMin=10,ScaleSplineType="LIN_POS_SPLINE")
        data["CameraTopics"].append(c)
        inputs["camera.yaml"] = camera(r["camera"]["profile"])
        lens = inputs["camera.yaml"]["Intrinsics"]["ptr_wrapper"]["data"]
        commands = colmap(dest/"output",c["key"],lens["focal_length"]+lens["principal_point"])
    prior = dict(SpatTempPrioriPath="",GravityNorm=9.80665,OptTemporalParams=True,TimeOffsetPadding=.1,
                 ReadoutTimePadding=.01,MapDownSample=.05,KnotTimeDist=dict(SO3Spline=.05,ScaleSpline=.05),
                 NDTLiDAROdometer=dict(Resolution=.5,KeyFrameDownSample=.1),
                 LiDARDataAssociate=dict(PointToSurfelMax=.1,PlanarityMin=.6))
    pref = dict(UseCudaInSolving=False,Outputs=[],OutputDataFormat="YAML",ThreadsToUse=-1,
                SplineScaleInViewer=3.,CoordSScaleInViewer=.3)
    inputs["config.yaml"] = dict(Configor=dict(DataStream=data,Prior=prior,Preference=pref))
    dest.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        staging = Path(tmp)/"work"
        staging.mkdir()
        for name, obj in inputs.items():
            yaml_file(staging/name,obj)
        manifest = dict(pin=PIN,request=r,bag_sha256=digest(bag),counts=counts,
                        files={name:digest(staging/name) for name in inputs},sfm=commands,
                        command=["roslaunch","ikalibr","ikalibr-prog.launch","config_path:="+str(dest/"config.yaml")],
                        status="prepared",verified=False)
        write(staging/"plan.json",manifest)
        staging.rename(dest)
    print(json.dumps(dict(status="prepared",pin=PIN,counts=counts)))


def transform(q,t):
    x,y,z,w = (float(q["q"+k]) for k in "xyzw")
    v = [float(t["r%dc0"%i]) for i in range(3)]
    require(abs(x*x+y*y+z*z+w*w-1)<1e-7 and all(map(math.isfinite,v)), "invalid rotation or translation")
    return [[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y),v[0]],
            [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x),v[1]],
            [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y),v[2]],[0.,0.,0.,1.]]

def read_result(root, plan):
    path = root/"output/ikalibr_param.yaml"
    data = YAML(typ="safe").load(path)["CalibParam"]
    require(data["Header"]["Software"]=="iKalibr" and str(data["Header"]["Version"])=="2.0.0","unexpected solution format")
    req = plan["request"]
    out = dict(pin=PIN,task="external_ikalibr",session=req["session"],bag_sha256=plan["bag_sha256"],
               parameter_sha256=digest(path),config_sha256=plan["files"]["config.yaml"],verified=False,
               direction="t_imu=t_sensor+delta_ms/1000",joint=False)
    for key, code, tag in [("imu","Bi","I"),("laser","Lk","L"),("camera","Cm","C")]:
        if key not in req:
            continue
        def value(rows):
            matches = [row["value"] for row in rows if row["key"]==req[key]["topic"]]
            require(len(matches)==1, "missing or ambiguous output topic")
            return matches[0]
        pose = transform(value(data["EXTRI"]["SO3_"+code+"ToBr"]),value(data["EXTRI"]["POS_"+code+"InBr"]))
        ms = float(value(data["TEMPORAL"]["TO_"+code+"ToBr"]))*1000.
        require(math.isfinite(ms), "invalid time shift")
        if key=="imu":
            require(abs(ms)<1e-6 and all(abs(pose[i][j]-int(i==j))<1e-7 for i in range(4) for j in range(4)),
                    "reference IMU is not identity")
        else:
            out["T_I_"+tag] = pose
            out[key+"_ms"] = ms
    if "camera" in req:
        out["camera_profile"] = req["camera"]["profile"]
    return out


def run(root, limit):
    plan = json.loads((root/"plan.json").read_bytes())
    require(plan["pin"]==PIN and not (root/"output").exists(), "pin mismatch or used workspace")
    for name in ["config.yaml","imu.yaml"] + (["camera.yaml"] if "camera" in plan["request"] else []):
        require(digest(root/name)==plan["files"][name], "configuration changed")
    streams = YAML(typ="safe").load(root/"config.yaml")["Configor"]["DataStream"]
    require(Path(streams["OutputPath"])==root/"output" and digest(Path(streams["BagPath"]))==plan["bag_sha256"],
            "moved workspace or changed bag; prepare a new workspace")
    tools = ["rospack","roslaunch","git"] + (["colmap"] if streams["CameraTopics"] else [])
    missing = [tool for tool in tools if not shutil.which(tool)]
    if missing:
        write(root/"run.json",dict(status="blocked",missing=missing,pin=PIN,verified=False))
        raise ValueError("missing "+", ".join(missing))
    def query(*args):
        return subprocess.check_output(args,text=True,timeout=25).strip()
    repo = Path(query("rospack","find","ikalibr"))
    require(query("git","-C",repo,"rev-parse","HEAD")==PIN and
            not query("git","-C",repo,"status","--porcelain","--untracked-files=no"), "iKalibr source pin mismatch")
    record = dict(pin=PIN,source=str(repo),status="running",steps=[],verified=False)
    def execute(label, args):
        log = root/(label+".log")
        record["steps"].append(dict(argv=args,log=log.name))
        write(root/"run.json",record)
        with log.open("xb") as file:
            code = subprocess.run(args,stdout=file,stderr=subprocess.STDOUT,timeout=limit).returncode
        record["steps"][-1].update(exit=code,sha256=digest(log))
        require(code==0, "failed "+label)
        return log
    try:
        output = root/"output"
        output.mkdir()
        launch = ["roslaunch","ikalibr","ikalibr-prog.launch","config_path:="+str(root/"config.yaml")]
        if streams["CameraTopics"]:
            execute("initial",launch)
            name = topic(streams["CameraTopics"][0]["key"])
            folder = output/"images"/name.lstrip("/")
            ws = folder/"sfm_ws"
            require((ws/"matches.txt").is_file() and (ws/"sfm-command-line.txt").is_file() and
                    (folder/"info.yaml").is_file() and not (output/"ikalibr_param.yaml").exists(),
                    "no complete SfM input from pinned initializer")
            lens = YAML(typ="safe").load(root/"camera.yaml")["Intrinsics"]["ptr_wrapper"]["data"]
            for cmd in colmap(output,name,lens["focal_length"]+lens["principal_point"]):
                execute(cmd[1],cmd)
            require(all((ws/f).stat().st_size for f in ["images.txt","points3D.txt","cameras.txt"]),
                    "incomplete reconstruction")
        log = execute("solve",launch)
        require(b"solving and outputting finished" in log.read_bytes(), "no solver completion marker")
        result = read_result(root,plan)
        write(root/"external.json",result)
        record.update(status="external_complete",sha256=digest(root/"external.json"))
    except Exception as e:
        record.update(status="failed",reason=str(e))
        raise
    finally:
        write(root/"run.json",record)
    print(json.dumps(record))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="verb",required=True)
    export = sub.add_parser("prepare")
    export.add_argument("--config",type=Path,required=True)
    export.add_argument("--output",type=Path,required=True)
    execute = sub.add_parser("run")
    execute.add_argument("--input",type=Path,required=True)
    execute.add_argument("--timeout",type=int,default=3600)
    args = parser.parse_args()
    if args.verb=="prepare":
        prepare(args.config.resolve(),args.output.resolve())
    else:
        run(args.input.resolve(),args.timeout)


if __name__=="__main__":
    try:
        main()
    except Exception as e:
        print(str(e),file=sys.stderr)
        sys.exit(2)
