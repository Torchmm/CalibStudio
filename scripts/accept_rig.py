"""Rebuild both camera profiles, then inspect the published OpenCV stereo pairs."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import statistics
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = "https://github.com/opencv/opencv/blob/4.x/modules/calib3d/test/test_fisheye.cpp#L1301-L1307"
parser = argparse.ArgumentParser()
parser.add_argument("--cli", type=Path, required=True)
parser.add_argument("--out", type=Path)
parser.add_argument("--ui", type=Path)
parser.add_argument("--pair", action="store_true")
args = parser.parse_args()
cli = args.cli.resolve()


def call(*params, reject=False):
    p = subprocess.run([cli, *params], capture_output=True, timeout=180)
    if reject:
        assert p.returncode != 0, p.stdout
    else:
        assert p.returncode == 0, (p.stderr[-900:], p.stdout[-400:])
    return p.stdout


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_pose(profile, obs, fit):
    """Independent pixel check on this fixture. Every detected point has a valid ray."""
    k = profile["parameters"]
    errors = []
    for point in obs["points"]:
        xyz = point["xyz_m"] + [1]
        x, y, z = [sum(a*b for a, b in zip(row, xyz)) for row in fit["matrix"][:3]]
        r = math.hypot(x, y)
        if profile["model"] == "opencv_fisheye":
            theta = math.atan2(r, z)
            distorted = theta + sum(k[f"k{i}"]*theta**(2*i+1) for i in range(1, 5))
            h = r / distorted if r else z
        else:
            assert profile["model"] == "eucm"
            h = k["alpha"] * math.sqrt(k["beta"]*r*r + z*z) + (1-k["alpha"])*z
        u, v = point["uv"]
        errors.append((k["fx"]*x/h + k["cx"] - u)**2 + (k["fy"]*y/h + k["cy"] - v)**2)
    assert len(errors) == fit["valid_points"] and fit["unit"] == "m"
    return abs(math.sqrt(statistics.mean(errors)) - fit["rms_px"])


def accept(out):
    photos = json.loads((root / "scripts/photos.json").read_text(encoding="utf-8-sig"))
    cfg = dict(schema_version=2, sensors=["left", "right"], association="dataset_pair",
               pair_source=source, profiles={}, frames=[],
               target=dict(schema_version=2, board_id="jy", kind="checkerboard",
                           cols=8, rows=6, feature_mm=30))
    for sensor, folder, model in [("left", "wide", "opencv_fisheye"), ("right", "wide-right", "eucm")]:
        images = root / "data" / folder
        train = out / (sensor + "-intrinsics") if args.pair else images
        if args.pair:
            train.mkdir()
        for i in range(34):
            key = f"{i:03d}"
            path = images / f"stereo_pair_{key}.jpg"
            if not path.exists():
                print("BLOCKED_REAL_DATA", path)
                raise SystemExit(77)
            content = path.read_bytes()
            blob = f"blob {len(content)}\0".encode() + content
            assert hashlib.sha1(blob).hexdigest() == photos[path.relative_to(root).as_posix()][1]
            cfg["frames"].append(dict(sensor_id=sensor, frame_id=sensor+key, session="JY",
                                      segment="published", split="inspection", pair_id=key,
                                      path=os.path.relpath(path, out), sha256=sha(path)))
            if args.pair:
                cfg["frames"][-1]["review_partition"] = "development" if i < 24 else "evaluation"
                if i < 24:
                    shutil.copyfile(path, train/path.name)
        call("mono", "--images", train, "--board", "8x6", "--square-mm", "30", "--model", model,
             "--no-cache", "--output", out / sensor)
        profile = out / sensor / model / "result.json"
        doc = json.loads(profile.read_bytes())
        cfg["profiles"][sensor] = dict(path=profile.relative_to(out).as_posix(),
                                       profile_id=doc["run_id"], sha256=sha(profile))
    config = out / "input.json"
    config.write_text(json.dumps(cfg, indent=2))
    cmd = ["rig-groups", "--config", config]
    dry = json.loads(call(*cmd, "--dry-run"))
    assert len(dry["groups"]) == 34 and not dry["unmatched"]
    first = out / "prepared"
    second = out / "reused"
    original = json.loads(call(*cmd, "--output", first))
    if args.pair:
        from check_pair import check
        check(out, call, args.ui, verify_pose)
        return
    repeat = json.loads(call(*cmd, "--output", second, "--reuse", first))
    assert original["cache_hits"] == 0 and repeat["cache_hits"] == 68
    rig = json.loads((first / "rig.json").read_bytes())
    cached = json.loads((second / "rig.json").read_bytes())
    assert not original["eligible_fit_groups"] and original["poses"] >= 60
    assert rig["groups"] == cached["groups"]
    for a, b in zip(rig["observations"], cached["observations"]):
        assert not a["usable_for_rig"] and a["points"] == b["points"]
        assert a["candidates"] == b["candidates"] and a["selected"] == b["selected"]
    delta = max(verify_pose(rig["profiles"][o["sensor_id"]], o, fit)
                for o in rig["observations"] for fit in o["candidates"])
    assert delta < 1e-8, delta
    print(original, "reuse", repeat["cache_hits"], "independent RMS difference", delta)
    for sensor in cfg["sensors"]:
        obs = [o for o in rig["observations"] if o["sensor_id"] == sensor]
        rms = [o["candidates"][o["selected"]]["rms_px"] for o in obs if o["selected"] is not None]
        assert len(rms) >= 30 and all(math.isfinite(x) for x in rms)
        print(sensor, "points", sum(len(o["points"]) for o in obs), "poses", len(rms),
              "median RMS px", statistics.median(rms), "max", max(rms))
    bad = out / "invalid.json"
    for ref in [cfg["profiles"]["right"], cfg["frames"][0]]:
        saved = ref["sha256"]
        ref["sha256"] = "0"*64
        bad.write_text(json.dumps(cfg))
        call("rig-groups", "--config", bad, "--output", out/"invalid", "--reuse", first, reject=True)
        assert not (out/"invalid").exists()
        ref["sha256"] = saved
    # Reusing an image under a new id cannot create an independent observation.
    cfg["frames"][1].update({k: cfg["frames"][0][k] for k in ("path", "sha256")})
    bad.write_text(json.dumps(cfg))
    call("rig-groups", "--config", bad, "--output", out/"invalid", "--reuse", first, reject=True)
    assert not (out/"invalid").exists()
    bad.unlink()
    damaged = out / "damaged"
    damaged.mkdir()
    cached["observations"][0]["points"][0]["uv"][0] += 1
    (damaged / "rig.json").write_text(json.dumps(cached))
    call(*cmd, "--output", out/"invalid", "--reuse", damaged, reject=True)
    assert not (out/"invalid").exists()
    (damaged / "rig.json").unlink()
    damaged.rmdir()
    call(*cmd, "--output", first, reject=True)
    print("PASS stereo inspection and cache checks")
    if args.ui:
        subprocess.run([args.ui.resolve(), "-platform", "offscreen", "rigGroups"],
                       env=dict(os.environ, M01_RUN=str(first)), check=True, timeout=45)


if args.out:
    args.out.mkdir(parents=True)
    accept(args.out.resolve())
else:
    with tempfile.TemporaryDirectory(dir=".") as folder:
        accept(Path(folder).resolve())
