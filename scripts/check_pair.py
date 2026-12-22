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
    graph = ["rig-graph", "--input", prepared, "--reference", "right"]
    call(*graph, reject=True)
    graph.append("--dataset-review")
    init = json.loads(call(*graph))
    assert init["reachable"] == 2 and init["cycles"] == 0 and init["bridges"] == 1
    assert init["fit_groups"] == data["fit_groups"] and init["held_groups"] == 10
    for i, row in enumerate(init["nodes"]["left"]["matrix"]):
        assert math.dist(row, data["initial_matrix"][i]) < 1e-9
    cut = json.loads(call(*graph, "--ignore", "right", "left"))
    assert cut["components"] == 2 and cut["nodes"]["left"]["matrix"] is None
    assert cut["fit_groups"] == init["fit_groups"] and cut["removed_points"] == 0
    reduced = json.loads(call(*graph, "--remove", "0"))
    assert reduced["removed_points"] == 48 and reduced["fit_groups"] == init["fit_groups"]-1
    call(*graph, "--remove", "30", reject=True)
    for ref in ("left", "right"):
        folder = out / ("bundle-" + ref)
        bundle_cmd = ["rig-bundle", "--input", prepared, "--reference", ref, "--output", folder]
        call(*bundle_cmd, reject=True)
        call(*bundle_cmd, "--dataset-review", "--ignore", "left", "right", reject=True)
        assert not folder.exists()
        receipt = json.loads(call(*bundle_cmd, "--dataset-review"))
        result = json.loads((folder/"bundle.json").read_bytes())
        assert result["profiles"] == rig["profiles"] and result["mode"] == "dataset_review"
        assert receipt["pixels"] == 2*48*data["fit_groups"] and not receipt["rank_deficient"]
        assert result["data_information"]["rank"] == 6
        assert all(groups[g["group_id"]] < 24 for g in result["boards"])
        expected, other = (b, "right") if ref == "left" else (a, "left")
        for i, row in enumerate(result["poses"][other]):
            assert math.dist(expected[i], row) < 1e-5
        ss = sum(p["du"]**2+p["dv"]**2 for g in result["boards"]
                 for view in g["views"].values() for p in view["residuals_px"])
        assert abs(math.sqrt(ss/result["pixels"])-result["rms_px"]) < 1e-9
        print("bundle", ref, receipt)
    export = ["rig-export", "--input", prepared, "--bundle", out/"bundle-right", "--reference", "left",
              "--cameras", "left", "right", "--output", out/"transforms"]
    transformed = json.loads(call(*export))
    assert transformed == json.loads((out/"transforms"/"transforms.json").read_bytes())
    assert transformed["mode"] == "dataset_review" and transformed["pair"]["direct_support"]
    for i in range(4):
        assert math.dist(transformed["pair"]["matrix"][i], a[i]) < 1e-5
        assert math.dist(transformed["poses"]["right"][i], b[i]) < 1e-5
    call(*export, reject=True)
    damaged = out/"modified"
    damaged.mkdir()
    (damaged/"bundle.json").write_bytes((out/"bundle-right"/"bundle.json").read_bytes()+b" ")
    (damaged/"bundle.sha256").write_bytes((out/"bundle-right"/"bundle.sha256").read_bytes())
    call(*export[:4], damaged, *export[5:-1], out/"invalid", reject=True)
    assert not (out/"invalid").exists()
    for file in ("bundle.json", "bundle.sha256"):
        (damaged/file).unlink()
    damaged.rmdir()
    verification = out/"checks"
    verify = ["rig-check", "--input", prepared, "--bundle", out/"bundle-right", "--cameras", "left", "right", "--output", verification]
    call(*verify, "--baseline-mm", "125", reject=True)
    call(*verify)
    check_doc = json.loads((verification/"checks.json").read_bytes())
    spec = check_doc["rectification"]
    assert spec["available"] and 0.05 <= spec["common_fraction"] <= 1
    assert check_doc["vertical"]["points"] > 0
    assert check_doc["vertical"]["p95_px"] < 10
    for path in ["mask1.png", "mask2.png", "common.png"] + [name for g in check_doc["groups"] for name in g["images"]]:
        assert (verification/path).read_bytes().startswith(b"\x89PNG")
    for i, d in enumerate(check_doc["directions"]):
        assert d["points"] == data["directions"][i]["prediction"]["points"]
        assert abs(d["p95_px"]-data["directions"][i]["prediction"]["p95_px"]) < .01
    print("rectification", spec["common_fraction"], "absolute vertical disparity", check_doc["vertical"])
    call(*cmd, "--dataset-review", reject=True)
    if ui:
        subprocess.run([ui.resolve(), "-platform", "offscreen", "pairReview"],
                       env=dict(os.environ, M02_RUN=str(prepared)), check=True, timeout=60)
