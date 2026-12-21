"""Fetch the exact OpenCV test images into the local workspace only."""
import hashlib
import json
from pathlib import Path
from urllib.request import urlopen

for filename, (url, sha) in json.loads(Path('scripts/photos.json').read_text()).items():
    path = Path(filename)
    path.parent.mkdir(exist_ok=True, parents=True)
    blob = path.read_bytes() if path.exists() else urlopen(url, timeout=60).read()
    if hashlib.sha1(b"blob %d\0" % len(blob)+blob).hexdigest()!=sha:
        raise SystemExit(f'Unexpected photo {path}, check upstream version and existing files')
    if not path.exists():
        with path.open('xb') as output:
            output.write(blob)
    print(path)
