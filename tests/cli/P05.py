"""Exercise direction, exact timestamps and input rejection via the installed CLI."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile

cli = Path(sys.argv[1]).resolve()
fixture = Path(__file__).parents[2] / "handoff/CalibStudio_Mono_Codex_v1.0/contracts/frame_time_cases.json"
case = json.loads(fixture.read_bytes())


def clock(name):
    return dict(clock=name, segment="boot1", anchor_ns=case["lidar_stamp_ns"],
                source="synthetic_test", uncertainty_ns="0",
                residual_ns=case[f"delta_{name}_ns"])


def run(config, error=False):
    with tempfile.TemporaryDirectory(dir=".") as folder:
        file = Path(folder) / "换算.json"
        file.write_text(json.dumps(config), encoding="utf8")
        p = subprocess.run([cli, "transform", "--config", file], capture_output=True, timeout=20)
    if error:
        assert p.returncode == 2 and p.stderr, (p.returncode, p.stdout)
        return
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout)


# Only input fields cross the boundary. Expected answers stay in this test.
cfg = dict(schema_version=2, reference_frame="C", clock_ref="I",
           transforms=[dict(to="I", from_id=s, matrix=case["T_I_"+s], unit="m") for s in "CL"],
           points=[dict(frame="L", xyz_m=case["p_L"][:3])],
           clocks=[clock("C"), clock("L")],
           samples=[dict(clock="L", segment="boot1", raw_ns=case["lidar_stamp_ns"],
                         target_clock="C", target_segment="boot1")],
           point_times=[dict(scan_ns=t, offset_ns=d) for t, d in case["point_time_pairs_ns"]])
result = run(cfg)
assert result["mode"] == "derived"
for actual, expected in zip(result["frames"]["L"]["matrix"], case["expected_T_C_L"]):
    assert max(abs(x-y) for x,y in zip(actual,expected)) <= 1e-9
assert max(abs(x-y) for x,y in zip(result["points_m"][0],case["expected_p_C"][:3])) <= 1e-9
assert result["samples"][0]["reference_ns"] == case["expected_imu_ns"]
assert result["samples"][0]["target_ns"] == case["expected_cam_ns"]
assert result["point_times_ns"] == [case["expected_point_ns"]]*2
for invalid in [dict(raw_ns=1700000001000000000), dict(segment="boot2"),
                dict(compensated=True), dict(raw_ns=None), dict(meaning="presentation"),
                dict(meaning="mid", midpoint_applied=True, exposure_shift_ns="50000")]:
    bad = copy.deepcopy(cfg)
    bad["samples"][0].update(invalid)
    run(bad, True)
for invalid in [dict(unit="ft"), dict(from_id="I"), dict(to="X")]:
    bad = copy.deepcopy(cfg)
    bad["transforms"][0].update(invalid)
    run(bad, True)
bad = copy.deepcopy(cfg)
bad["transforms"][0]["matrix"][2][2] = -1
run(bad, True)
# Add a real driver shift and a residual to an exposure-start timestamp.
cfg["clocks"][1].update(driver_ns="3000000", residual_ns="-1000000")
cfg["samples"][0].update(driver_stamp_ns="1700000001003000000",
                         meaning="start", exposure_ns="2000000")
stamp = run(cfg)["samples"][0]
assert stamp["reference_ns"] == "1700000001003000000"
assert stamp["total_ns"] == "3000000" and stamp["downstream_ns"] == "0"
cfg["samples"][0]["driver_stamp_ns"] = "1700000001006000000"
run(cfg, True)
print("PASS frame_time_cases, negative point offset, epoch precision and invalid inputs")
