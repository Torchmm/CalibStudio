"""Exercise board generation, marker identity and detection on a real checkerboard."""
from pathlib import Path
import json
import subprocess
import sys
import tempfile

cli = Path(sys.argv[1]).resolve()
photo = Path(__file__).parents[2] / "data/sample/left01.jpg"

with tempfile.TemporaryDirectory(dir=".") as temp:
    root = Path(temp).resolve()
    config = root / "target.json"
    board = dict(schema_version=2, board_id="test", kind="aprilgrid", cols=4, rows=3,
                 feature_mm=30, gap_ratio=0.3, first_id=12, dictionary="36h11",
                 border_mm=12, thickness_mm=3, face_offset_mm=1.5)
    config.write_text(json.dumps(board))

    def run(name, image=None, ok=True):
        args = [cli, "target", "--config", config, "--output", root / name]
        if image:
            args += ["--image", image]
        p = subprocess.run(args, capture_output=True, timeout=40)
        if not ok:
            assert p.returncode and p.stderr
            return
        assert p.returncode == 0, p.stderr
        return json.loads(p.stdout)

    run("first")
    run("first", ok=False)
    spec = json.loads((root / "first/target.json").read_bytes())
    assert spec["gap_mm"] == 9 and "gap_ratio" not in spec
    assert spec["face_offset_mm"] == 1.5 and spec["thickness_mm"] == 3
    config.write_text(json.dumps(spec))
    run("second", root / "first/board.png")
    obs = json.loads((root / "second/observation.json").read_bytes())
    assert len(obs["points"]) == 48 and obs["orientation_resolved"]
    assert not obs["usable_for_rig"]  # nominal dimensions only
    assert (root / "second/overlay.png").is_file()
    assert (root / "first/board.png").read_bytes() == (root / "second/board.png").read_bytes()
    config.write_text(json.dumps(dict(board, gap_mm=9)))
    run("bad", ok=False)
    assert not (root / "bad").exists()
    if not photo.exists():
        sys.exit(77)
    config.write_text(json.dumps(dict(schema_version=2, board_id="opencv", kind="checkerboard",
                                      cols=9, rows=6, feature_mm=30)))
    run("real", photo)
    obs = json.loads((root / "real/observation.json").read_bytes())
    assert len(obs["points"]) == 54 and not obs["usable_for_rig"]
    assert not obs["orientation_resolved"]
print("PASS printed layout, real photo corners and orientation gate")
