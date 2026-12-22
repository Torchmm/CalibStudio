"""Numerical regression only. Generate timestamped wall returns and a separate six-axis stream."""
from pathlib import Path
import tempfile
import subprocess
import sys
import cv2
import numpy as np
import json

cli = Path(sys.argv[1]).resolve()


def trajectory(t):
    t = np.asarray(t)[..., None]
    a = np.array([.35,.27,.3])
    b = np.array([2.7,3.1,2.1])
    w = np.array([.83,1.72,1.09])
    pos = a*np.sin(t*b)
    aa = .35*np.sin(t*w) + .11*np.cos(t*np.array([4.9,5.8,6.3]))
    rot = np.stack([cv2.Rodrigues(x)[0] for x in aa])
    return rot, pos, -pos*b*b


def generate(root, delta=.011, seconds=8, pattern="mechanical", noise=0., seed=143):
    rng = np.random.default_rng(seed)
    R = cv2.Rodrigues(np.array([.15,-.21,.23]))[0]
    lever = np.array([.1,-.06,.04])
    tt = np.arange(-50, int(200*seconds)+51)/200.
    rot, _, acc = trajectory(tt)
    before, _, _ = trajectory(tt-1e-5)
    after, _, _ = trajectory(tt+1e-5)
    omega = (rot.transpose(0,2,1)@((after-before)/2e-5))
    gyro = omega[:,[2,0,1],[1,2,0]]
    force = np.einsum("nji,nj->ni", rot, acc-[0.,0.,-9.80665])
    origin = 1650000000000000000
    with (root/"imu.csv").open("w") as f:
        f.write("stamp_ns,gx,gy,gz,ax,ay,az\n")
        for t,g,a in zip(tt,gyro,force,strict=True):
            f.write(str(origin+round(t*1e9))+","+",".join(map(str,[*g,*a]))+"\n")
    scans = []
    for i in range(int(seconds*20)):
        n = 2400
        dt = np.arange(n,dtype=float)*.05/n
        theta = 2*np.pi*(dt/.05)
        phi = np.tile(np.linspace(-.66,.66,20),n//20)
        if pattern == "nonrepetitive":
            theta,phi = rng.uniform(-np.pi,np.pi,n),rng.uniform(-.7,.7,n)
        rays = np.stack([np.cos(theta)*np.cos(phi), np.sin(theta)*np.cos(phi), np.sin(phi)],axis=1)
        rr, pos, _ = trajectory(i*.05+dt+delta)
        p = pos + rr@lever
        direction = np.einsum("nij,nj->ni",rr,rays@R.T)
        dist = np.min(((np.sign(direction)*[3.,3.,1.6])-p)/direction,axis=1)
        xyz = rays*(dist+rng.normal(0.,noise,n))[:,None]
        buf = np.empty(n,dtype=[("p","<f4",3),("dt","<u4")])
        buf["p"] = xyz
        buf["dt"] = np.rint(dt*1e9)
        path = root/f"{i}.pcd"
        with path.open("wb") as f:
            f.write(f"VERSION 0.7\nFIELDS x y z dt\nSIZE 4 4 4 4\nTYPE F F F U\nCOUNT 1 1 1 1\nWIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA binary\n".encode())
            f.write(buf.tobytes())
        scans.append(dict(id=f"s{i}",path=path.name,format="pcd",stamp_ns=origin+i*50000000,
                          duration_ns=50000000,state="raw",time=dict(field="dt",unit="ns",reference="start",sign=1)))
    (root/"raw.json").write_text(json.dumps(dict(scans=scans)))
    cfg = dict(cloud="indexed",scan_pattern=pattern,source="numerical_regression",
               channels=[dict(id="imu",path="imu.csv",clock="imu",expected_hz=200)],
               lag=dict(min_ms=-65,max_ms=65))
    (root/"li.json").write_text(json.dumps(cfg))
    return R, lever


def execute(root, delta=.011, pattern="mechanical"):
    R, lever = generate(root,delta,pattern=pattern)
    subprocess.run([cli,"cloud-index","--config",root/"raw.json","--output",root/"indexed"],stdout=subprocess.DEVNULL,check=True)
    proc = subprocess.run([cli,"li-seed","--config",root/"li.json","--output",root/"seed"])
    result = json.loads((root/"seed/li.json").read_bytes())
    assert proc.returncode == 0 and result["usable"], result["reason"]
    assert not result["verified"]
    m = np.array(result["T_I_L"])
    angle = np.linalg.norm(cv2.Rodrigues(m[:3,:3]@R.T)[0])*180/np.pi
    pos = np.linalg.norm(m[:3,3]-lever)
    print(pattern,angle,pos,result["delta_ms"]-delta*1000)
    assert angle<5 and pos<.25 and abs(result["delta_ms"]-delta*1000)<8


if __name__=="__main__":
    if len(sys.argv)>2:
        path = Path(sys.argv[2])
        path.mkdir()
        execute(path)
    else:
        for pattern,delay in [("mechanical",.011),("nonrepetitive",-.007)]:
            with tempfile.TemporaryDirectory() as tmp:
                execute(Path(tmp),delay,pattern)
