"""Test the public grouping contract. Do not pass expected associations to the matcher."""
from pathlib import Path
import json
import subprocess
import sys
import tempfile

cli = Path(sys.argv[1]).resolve()


def run(cfg, ok=True):
    with tempfile.TemporaryDirectory(dir=".") as temp:
        file = Path(temp) / "同步.json"
        file.write_text(json.dumps(cfg))
        p = subprocess.run([cli, "rig-groups", "--config", file, "--dry-run"],
                           capture_output=True, timeout=20)
        if not ok:
            assert p.returncode != 0
            return
        assert p.returncode == 0, p.stderr
        return json.loads(p.stdout)


def frame(sensor, idx, **kw):
    return dict(sensor_id=sensor, frame_id=sensor + str(idx), session="s", segment="1", split="fit", **kw)


def timed(s, i, t):
    return frame(s, i, reference_ns=str(1700000000000000000+t), time_source="corrected")


cfg = dict(schema_version=2, sensors=["a","b"], association="time", clock_ref="I",
           max_motion_px_s=100000000, allowed_shift_px=0.5,
           frames=[timed("a",0,5),timed("a",1,9),timed("b",0,1),timed("b",1,6)])
# A greedy nearest-neighbour pass would match 5 to 6 and lose the second pair.
r = run(cfg)
assert [g["span_ns"] for g in r["groups"]] == ["4","3"], r
assert r["window_ns"] == "5" and not r["unmatched"]
cfg["frames"] = [timed("a",0,5),timed("b",1,6),timed("b",0,4)]
r = run(cfg)
assert not r["groups"] and len(r["ambiguous"]) == 1
assert all(x["reason"]=="tied_candidate" for x in r["unmatched"])
cfg["frames"][1]["time_source"] = "presentation"
r = run(cfg)
assert len(r["groups"])==1 and r["unmatched"][0]["reason"]=="unknown_time"
cfg["frames"] = [timed("a",0,5),dict(timed("b",0,6),segment="2")]
r = run(cfg)
assert not r["groups"] and all(x["reason"]=="different_segment" for x in r["unmatched"])
cfg["sensors"].append("c")
cfg["frames"] = [timed("a",0,5),timed("b",0,1),timed("c",0,9)]
assert not run(cfg)["groups"]  # each near a, but the total span is too large
cfg["max_motion_px_s"] = 0
run(cfg, False)
cfg = dict(schema_version=2, sensors=["a","b","c"], association="trigger",
           frames=[frame(s,0,trigger_id="34") for s in "abc"])
cfg["frames"][2]["segment"]="2"
r = run(cfg)
assert r["groups"][0]["missing"] == ["c"] and r["unmatched"][0]["reason"]=="different_segment"
cfg["frames"].append(frame("a",1,trigger_id="34"))
r = run(cfg)
assert not r["groups"] and any(f["reason"]=="duplicate_key" for f in r["unmatched"])
cfg["frames"] = [frame("a",0),frame("b",0)]
assert not run(cfg)["groups"]
cfg.update(association="stationary", frames=[frame(s,0,pose_id="fixed") for s in "ab"])
assert not run(cfg)["groups"]
for f in cfg["frames"]:
    f["stationary"]=True
assert len(run(cfg)["groups"])==1
cfg["frames"][1]["split"]="holdout"
run(cfg, False)
cfg["frames"][1]["split"]="fit"
cfg["frames"].append(cfg["frames"][0])
run(cfg, False)
print("PASS optimal non-reusing groups, span, ties, resets, split protection and stationary evidence")
