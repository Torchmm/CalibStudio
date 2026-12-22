"""End-to-end checks for a separate public-image experiment, never hardware acceptance."""
import csv
import json
import math
import os
import subprocess


def check(out, call, ui, verify_pose):
    prepared = out / "prepared"
    dest = out / "pair"
    cmd = ["rig-pair", "--input", prepared, "--output", dest]
    call(*cmd, reject=True)
    assert not dest.exists()
    call(*cmd, "--dataset-review")
    data = json.loads((dest / "pair.json").read_bytes())
    assert data["mode"] == "dataset_review" and data["measured_baseline_mm"] is None
    assert data["fit_groups"] >= 12 and len(data["directions"]) == 2
    print(data["fit_groups"], "baseline (nominal mm)", data["baseline_mm"])
    a, b = [d["matrix"] for d in data["directions"]]
    for i in range(4):
        for j in range(4):
            assert abs(sum(a[i][k]*b[k][j] for k in range(4)) - (i == j)) < 1e-9
    rig = json.loads((prepared / "rig.json").read_bytes())
    lookup = {o["frame_id"]: o for o in rig["observations"]}
    groups = {g["group_id"]: int(g["key"]) for g in rig["groups"]}
    assert all(groups[row["group_id"]] < 24 for row in data["boards"])
    for folder in ("left-intrinsics", "right-intrinsics"):
        assert {p.name for p in (out/folder).glob("*.jpg")} == {f"stereo_pair_{i:03d}.jpg" for i in range(24)}
    withheld = {r["sha256"] for r in rig["manifest"]["frames"] if r["review_partition"] == "evaluation"}
    assert len(withheld) == 20
    for sensor in ("left", "right"):
        with (out/sensor/"detection.csv").open(encoding="utf-8-sig", newline="") as stream:
            hashes = {r["sha256"] for r in csv.DictReader(stream)}
        assert len(hashes) == 24 and not hashes.intersection(withheld)
    delta = 0
    for d in data["directions"]:
        s = d["prediction"]
        print(d["from"], d["to"], s)
        assert s["groups"] >= 6 and s["points"] == s["groups"]*48
        assert math.isfinite(s["p95_px"]) and s["p95_px"] < 10
        for row in d["per_group"]:
            assert groups[row["group_id"]] >= 24
            m, pose = d["matrix"], row["source_pose"]
            combined = [[sum(m[i][k]*pose[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
            points = lookup[row["target_frame"]]["points"]
            pixels = list(reversed(points)) if row["target_reversed"] else points
            obs = {"points": [dict(p, uv=q["uv"]) for p, q in zip(points, pixels)]}
            assert [p["observed"] for p in row["pixels"]] == [p["uv"] for p in pixels]
            rms = math.sqrt(sum(math.dist(p["observed"], p["predicted"])**2 for p in row["pixels"])/48)
            assert abs(rms-row["rms_px"]) < 1e-9
            fit = dict(matrix=combined, valid_points=row["points"], unit="m", rms_px=row["rms_px"])
            delta = max(delta, verify_pose(data["profiles"][d["to"]], obs, fit))
    assert delta < 1e-8, delta
    print("independent cross-view RMS difference", delta)
    call(*cmd, "--dataset-review", reject=True)
    if ui:
        subprocess.run([ui.resolve(), "-platform", "offscreen", "pairReview"],
                       env=dict(os.environ, M02_RUN=str(prepared)), check=True, timeout=60)
