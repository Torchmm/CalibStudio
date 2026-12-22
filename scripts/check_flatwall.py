"""Run raw scene diagnostics and a separate real-return single-plane stress case.

Input directory must be a D04 conversion of flatwall_06.bag with /livox/imu
mapped to imu and /livox/lidar mapped to avia. Original streams are read only.
"""
import argparse
import json
from pathlib import Path
import subprocess
import numpy as np


def save(target, value):
    target.write_text(json.dumps(value), encoding="utf-8")


def wall(data, rng):
    samples = data["points"]
    xyz = np.array([[p[k] for k in "xyz"] for p in samples])
    valid = np.linalg.norm(xyz, axis=1) > .4
    subset = xyz[valid][::10]
    a, b, c = subset[rng.integers(0, len(subset), (3, 200))]
    n = np.cross(b-a, c-a)
    ok = np.linalg.norm(n, axis=1) > 1e-5
    a, n = a[ok], n[ok]
    n /= np.linalg.norm(n, axis=1)[:, None]
    support = np.abs(subset @ n.T - (a*n).sum(axis=1)) < .025
    k = np.argmax(support.sum(axis=0))
    mask = valid & (np.abs((xyz-a[k]) @ n[k]) < .025)
    indices = np.flatnonzero(mask)
    return dict(data, point_num=len(indices), points=[samples[i] for i in indices]), indices.tolist()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cli", type=Path)
    parser.add_argument("converted", type=Path)
    parser.add_argument("dest", type=Path)
    args = parser.parse_args()
    src = args.converted.resolve()
    root = args.dest.resolve()
    root.mkdir(parents=True)
    original = json.loads((src/"avia/scans.json").read_bytes())
    rng = np.random.default_rng(61)
    for kind in ["raw", "wall"]:
        cfg = root/(kind+".json")
        spec = dict(original, scans=[])
        for s in original["scans"]:
            path = src/"avia"/s["path"]
            if kind == "wall":
                if int(s["id"]) >= 40:
                    continue
                sub, indices = wall(json.loads(path.read_bytes()), rng)
                path = root/path.name
                save(path, sub)
                save(path.with_suffix(".indices.json"), indices)
            spec["scans"].append(dict(s, path=str(path), time=dict(
                field="offset_time", unit="ns", sign=1, reference="start")))
        save(cfg, spec)
        subprocess.run([args.cli, "cloud-index", "--config", cfg, "--output", root/kind],
                       check=True, stdout=subprocess.DEVNULL)
        request = root/(kind+"-request.json")
        save(request, dict(cloud=kind, scan_pattern="nonrepetitive",
                           channels=[dict(id="imu", path=str(src/"imu/imu.csv"), clock="avia",
                                          expected_hz=200, gyro_unit="rad/s", accel_unit="g")]))
        data = json.loads(subprocess.check_output([args.cli, "scene-check", "--config", request]))
        save(root/(kind+"-review.json"), data)
        print(kind, len(data["scans"]), data["single_plane_scans"], list(data["warnings"]))
        assert not data["verified"] and "T_I_L" not in data
        if kind == "wall":
            assert "single_plane" in data["warnings"]
        else:
            assert data["ineligible_scans"] == 6


if __name__ == "__main__":
    main()
