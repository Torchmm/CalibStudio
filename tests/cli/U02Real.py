"""Replay an unmodified dual-camera TUM VI calibration session through the recording bridge."""
from pathlib import Path
import csv
import json
import subprocess
import sys
import tempfile

cli=Path(sys.argv[1]).resolve()
request=Path(sys.argv[2]).resolve()
src=request.parent
if not request.exists() or not all((src/k/"timing.csv").exists() for k in ("cam0","cam1","imu0")):
    sys.exit(77)
spec=json.loads(request.read_bytes())["camera"]
channels=[dict(id=k,source="replay",path=str(src/k),kind="imu" if k=="imu0" else "image",
               realtime=False,clock="tum",expected_hz=200 if k=="imu0" else 20)
          for k in ("cam0","cam1","imu0")]
cfg=dict(task="vi",session="TUM VI replay",channels=channels,
         coach=dict(layout=spec["layout"],target=spec["target"],interval=10))
bridge=Path(__file__).resolve().parents[2]/"bridges/live.py"
with tempfile.TemporaryDirectory() as td:
    root=Path(td)
    config=root/"cfg.json"
    config.write_text(json.dumps(cfg),encoding="utf8")
    subprocess.run([sys.executable,"-B",bridge,"record","--config",config,"--cli",cli,
                    "--output",root/"recording"],check=True,stdout=subprocess.DEVNULL)
    dest=root/"recording/dataset"
    d=json.loads(subprocess.check_output([cli,"dataset-read","--input",dest]))
    assert {c['id'] for c in d['streams']}=={"cam0","cam1","imu0"}
    assert len(d["streams"])==3 and d["coach"]["bridges"][0]["together"]>=5
    assert all(len(d["coach"]["selected"][k])>5 for k in ("cam0","cam1"))
    def rows(path):
        with path.open(encoding="utf-8-sig") as stream:
            return list(csv.DictReader(stream))

    for c in d["streams"]:
        a, b = src/c["id"], dest/c["path"]
        x, y = rows(a/"timing.csv"), rows(b/"timing.csv")
        assert len(x) == len(y) == c["samples"]
        for i, (v, w) in enumerate(zip(x, y)):
            for k in ("stamp_ns", "header_ns", "record_ns", "source"):
                assert v[k] == w[k], (k, i, v, w)
            if c["kind"] == "image":
                assert (a/v["path"]).read_bytes() == (b/w["path"]).read_bytes()
        if c["kind"] == "imu":
            r, s = rows(a/"imu.csv"), rows(b/"imu.csv")
            assert len(r) == len(s) == len(x)
            for v, w in zip(r, s):
                assert v["stamp_ns"] == w["stamp_ns"]
                assert all(float(v[k]) == float(w[k]) for k in "gx gy gz ax ay az".split())
        print(c["id"], len(x), "ok")
    coach = d["coach"]
    print(coach["channels"], coach["bridges"], {k:len(v) for k,v in coach["selected"].items()})
