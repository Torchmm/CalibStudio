"""Raw three-stream numerical regression. No pose, correspondence or ground truth input to solver."""
import json
from pathlib import Path
import subprocess
import sys
import cv2
import numpy as np
import L01


def render(root, seconds=8, delay=-.008, name="front", baseline=None, remap=None):
    directory = root / name
    directory.mkdir()
    R = cv2.Rodrigues(np.array([-.05, .06, .045]))[0]
    lever = np.array([.05, .025, -.03])
    if baseline is not None:
        lever += R @ baseline[:3,3]
        R = R @ baseline[:3,:3]
    tag = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    width = 6*200+5*60
    paper = np.full((width, width), 255, np.uint8)
    for i in range(36):
        u,v = 260*(i%6),260*(i//6)
        paper[v:v+200,u:u+200] = cv2.aruco.generateImageMarker(tag, i, 200)
    origin = 1650000000000000000
    times = np.arange(seconds*20) / 20.
    rotations, positions, _ = L01.trajectory(times+delay)
    size = (800,600)
    k = np.array([[425.,0.,399.5],[0.,425.,299.5],[0.,0.,1.]])
    # Metric grid raster in the wall at z=1.6. Pixel centers lie half a sample inside the paper.
    board = np.array([[.0008,0.,-.5996],[0.,.0008,-.5996],[0.,0.,1.6]])
    with (directory/"timing.csv").open("w") as table:
        table.write("sequence,stamp_ns,header_ns,record_ns,source,path\n")
        for i,(q,p) in enumerate(zip(rotations, positions, strict=True)):
            cam = board.copy()
            cam[:,2] -= p + q @ lever
            homography = k @ (q @ R).T @ cam
            # Supersample the actual tag raster before area reduction.
            high = np.array([[3.,0.,1.],[0.,3.,1.],[0.,0.,1.]]) @ homography
            photo = cv2.warpPerspective(paper,high,(size[0]*3,size[1]*3),borderValue=255)
            photo = cv2.resize(photo,size,interpolation=cv2.INTER_AREA)
            if remap is not None:
                photo=cv2.remap(photo,*remap,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT,borderValue=255)
            assert cv2.imwrite(str(directory/f"{i}.png"),photo)
            t = origin + i*50000000
            table.write(f"{i},{t},{t},{t},header,{i}.png\n")
    if name!="front":
        return R,lever
    profile = dict(schema_version=1,model="pinhole_radtan",image_size=list(size),
                   parameters=dict(fx=425.,fy=425.,cx=399.5,cy=299.5,k1=0.,k2=0.,k3=0.,p1=0.,p2=0.))
    camera = dict(profile=profile, timing="front/timing.csv", fixed_board=True, meaning="mid",
                  shutter="global", target=dict(schema_version=2,board_id="wall",kind="aprilgrid",
                  cols=6, rows=6, feature_mm=160., border_mm=50., gap_ratio=.3, dictionary="36h11"))
    cfg = json.loads((root/"li.json").read_bytes())
    cfg.update(camera=camera, holdout_ids=[f"s{i}" for i in range(15,seconds*20-3,17)],
               session="regression", mode="board")
    (root/"joint.json").write_text(json.dumps(cfg))
    return R,lever


def prepare(root, seconds=8):
    laser = L01.generate(root, seconds=seconds)
    camera = render(root, seconds)
    subprocess.run([L01.cli, "cloud-index", "--config", root/"raw.json", "--output", root/"indexed"],
                   check=True, stdout=subprocess.DEVNULL)
    return laser, camera


def execute(root, name, config, verb="lvi-seed", error=False):
    request = root/(name+".json")
    request.write_text(json.dumps(config))
    dest = root/name
    p = subprocess.run([L01.cli, verb, "--config", request, "--output", dest],
                       capture_output=True)
    if error:
        assert p.returncode == 2 and not dest.exists(), (p.returncode, p.stderr, p.stdout)
        return p.stderr
    assert p.returncode == 0, (p.returncode,p.stderr,p.stdout)
    result = json.loads((dest/"joint.json").read_bytes())
    assert not result["verified"]
    return result
