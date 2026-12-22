"""Create raw numerical regression data and solve it for J05 and J06 readback."""
from pathlib import Path
import json
import sys
import subprocess

if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit("prepare_joint_review.py CLI NEW_RAW_DIRECTORY NEW_SOLUTION_DIRECTORY")
    import J04
    cli, raw, dest = (Path(v).resolve() for v in sys.argv[1:])
    if dest.exists():
        sys.exit("Choose an unused solution directory")
    raw.mkdir(parents=True)
    J04.mixed(raw)
    request = dict(source="rig.json", camera_id="front", sequence=141)
    (raw / "review.json").write_text(json.dumps(request))
    subprocess.run([cli, "lvi", "--config", raw / "rig.json", "--output", dest],
                   check=True, stdout=subprocess.DEVNULL)
    data = json.loads((dest / "joint.json").read_bytes())
    assert data["joint"] and data["direct_count"] == 4 and not data["verified"]
