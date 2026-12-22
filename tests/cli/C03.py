"""Recompute visibility and holdout distance using independent OpenCV fisheye projection."""
from pathlib import Path
import csv
import hashlib
import json
import subprocess
import sys
import tempfile

import cv2
import numpy as np

cli, src = sys.argv[1], Path(sys.argv[2])
if not (src/"lc.json").is_file():
    sys.exit(77)
d = json.loads((src/"lc.json").read_bytes())
with tempfile.TemporaryDirectory() as tmp:
    sol, dest = Path(tmp)/"solution", Path(tmp)/"check"
    subprocess.run([cli, "lc-solve", "--input", src, "--output", sol], check=True)
    subprocess.run([cli, "lc-check", "--input", src, "--solution", sol, "--output", dest], check=True)
    r = json.loads((dest/"lc.json").read_bytes())
    assert r["T_C_L"] == json.loads((sol/"lc.json").read_bytes())["T_C_L"]
    assert not set(r["fit_ids"]) & set(r["holdout_ids"])
    assert len(r["holdout_ids"]) > 5 and not r["assisted"]
    assert len(list(csv.DictReader((dest/"planes.csv").open()))) == len(d["groups"])
    for name, h in r["files"].items():
        assert hashlib.sha256((dest/name).read_bytes()).hexdigest() == h
    t = np.array(r["T_C_L"])[:3]
    cam = d["request"]["profile"]["parameters"]
    mat = np.array([[cam["fx"], 0., cam["cx"]], [0., cam["fy"], cam["cy"]], [0., 0., 1.]])
    dist = np.array([cam["k"+str(j)] for j in range(1,5)])
    errors = []
    for g, row in zip(d["groups"], r["groups"], strict=True):
        assert row["id"] == g["id"]
        if g["id"] not in r["holdout_ids"]:
            continue
        x = np.fromfile(Path(d["input_root"])/g["cloud"], offset=190, dtype="<f4").reshape(-1,4)
        q = x[:, :3].astype(float)@t[:,:3].T + t[:,3]
        uv = cv2.fisheye.projectPoints(q.reshape(-1,1,3), np.zeros(3), np.zeros(3), mat, dist)[0][:,0]
        valid = (q[:,2]>0)&(uv[:,0]>=0)&(uv[:,0]<1920)&(uv[:,1]>=0)&(uv[:,1]<1080)
        valid &= np.isfinite(q).all(axis=1)
        ids = np.flatnonzero(valid)
        ids = ids[np.argsort(np.linalg.norm(q[ids], axis=1), kind="stable")]
        ix, iy = uv[ids].astype(int).T
        near = ids[np.unique(ix+1920*iy, return_index=True)[1]]
        l = g["lidar"]
        board = l["candidates"][l["selected"]]["inlier_rows"]
        chosen = np.intersect1d(near, board)
        e = 1000*(q[chosen]@g["camera"]["normal"] + g["camera"]["d"])
        assert len(e) == row["point_plane_mm"]["count"]
        assert abs(np.sqrt(np.mean(e**2)) - row["point_plane_mm"]["rms"]) < 1e-6
        assert row["outline_px"]["count"] > 0
        errors.extend(e.tolist())
    score = np.sqrt(np.mean(np.square(errors)))
    assert abs(score-r["holdout"]["point_plane_mm"]["rms"]) < 1e-6
    print("visible board points", len(errors), "holdout RMS mm", score)
