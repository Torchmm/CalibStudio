"""Use a private cache and the real detector. A plausible but corrupted grid must be rejected."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

photo = Path(__file__).resolve().parents[2]/'data/sample/left01.jpg'
if not photo.is_file():
    print("BLOCKED_REAL_DATA")
    sys.exit(77)
cli = Path(sys.argv[1]).resolve()
with tempfile.TemporaryDirectory(dir='.') as tmp:
    root = Path(tmp).resolve()
    photos = root/'input'
    photos.mkdir()
    (photos/photo.name).write_bytes(photo.read_bytes())
    def detect(tag):
        env = dict(os.environ,TMP=str(root),TEMP=str(root),TMPDIR=str(root))
        # A single view exercises detection only. No calibration is expected.
        subprocess.run([cli,'mono','--images',photos,'--board','9x6','--square-mm','30',
                        '--model','pinhole_radtan','--output',root/tag],env=env,capture_output=True)
        files = list((root/'CalibStudio-cache').glob('*.json'))
        assert len(files)==1, files
        return files[0]
    path=detect('first')
    good=json.loads(path.read_bytes())
    assert len(good['uv'])==54
    bad=json.loads(path.read_bytes())
    bad['uv'][2][0]+=0.25
    path.write_text(json.dumps(bad))
    assert json.loads(detect('second').read_bytes())==good, 'altered coordinates reused'
    path.write_bytes(b'{')
    assert json.loads(detect('third').read_bytes())==good
print("PASS detection cache recovery")
