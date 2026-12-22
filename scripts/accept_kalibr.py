"""Verify the isolated bag export and official Kalibr results independently."""
from pathlib import Path
import argparse
import json
import sys
import subprocess
import tempfile
import zipfile

p=argparse.ArgumentParser()
p.add_argument("--cli",type=Path,required=True)
p.add_argument("--native",type=Path,required=True)
p.add_argument("--reference",type=Path,required=True)
p.add_argument("--base",type=Path,required=True)
args=p.parse_args()
if not (args.native/"vi.json").is_file() or not args.reference.is_file() or not args.base.is_dir():
    print("BLOCKED_REAL_DATA")
    raise SystemExit(77)
from ruamel.yaml import YAML
import numpy as np
bridge=Path(__file__).resolve().parents[1]/"bridges/kalibr/bridge.py"
def call(*args,ok=True):
    q=subprocess.run(args,capture_output=True,timeout=240)
    assert (q.returncode==0)==ok,q.stderr[-1000:]
    if ok:
        return json.loads(q.stdout)
with tempfile.TemporaryDirectory() as tmp:
    work=Path(tmp)
    export=work/"exchange"
    external=work/"external"
    reference=[]
    with zipfile.ZipFile(args.reference) as z:
        for key,name in [("chain","camchain-imucam-imucalib.yaml"),("log","imucalib.log"),("report","results-imucam-imucalib.txt")]:
            path=work/name
            path.write_bytes(z.read("pinhole-equi-512/"+name))
            reference.extend(["--"+key,path])
    report=call(sys.executable,bridge,"import",*reference,"--output",external)
    assert len(report["residuals"])==4
    result=call(args.cli,"kalibr-compare","--input",args.native,"--external",external,"--output",work/"comp")
    call(args.cli,"kalibr-export","--input",args.native,"--output",export)
    exchange=json.loads((export/"exchange.json").read_bytes())
    reference_chain=json.loads((external/"external.json").read_bytes())["chain"]
    assert len(result["cameras"])==2
    for key,d in result["cameras"].items():
        assert d["angle_deg"]<1. and d["lever_difference_mm"]<15. and d["projection_max_px"]<1.e-8
        assert abs(d["native_minus_reference_ms"]-1000*exchange["chain"][key]["timeshift_cam_imu"])<1.e-9
        np.testing.assert_allclose(d["external_T_I_C"],np.linalg.inv(np.array(reference_chain[key]["T_cam_imu"])),atol=1.e-9)
    job=work/"job"
    data=call(sys.executable,bridge,"prepare","--input",export,"--base",args.base,"--output",job)
    assert data["messages"]=={"imu0":10345,"cam0":1038,"cam1":1038}
    chain=YAML(typ="safe").load(job/"camchain.yaml")
    for k,c in chain.items():
        assert "T_cam_imu" not in c and "timeshift_cam_imu" not in c
    np.testing.assert_allclose(chain["cam1"]["T_cn_cnm1"],reference_chain["cam1"]["T_cn_cnm1"],atol=1.e-9)
    path=reference[1]
    path.write_text(path.read_text().replace("-0.9995250378696743","0.25"))
    call(sys.executable,bridge,"import",*reference,"--output",work/"changed",ok=False)
    assert not (work/"changed").exists()
