"""Two raw segments with separate motion and clock restart. No claim of field repeatability."""
from pathlib import Path
import json
import tempfile
import numpy as np
import JointInput as fixture
import J02


def requests(root):
    config=dict(mode="sessions",sessions=[],rig_id="fixture-A")
    for i in range(2):
        path=root/f"trial{i}"
        path.mkdir()
        fixture.prepare(path,8-i)
        cfg=J02.settings(path)
        cfg["session"]=path.name
        cfg["optimization"].update(passes=4,map_margin=12,iterations=7,points_per_scan=32)
        if i:
            csv=path/"front"/"timing.csv"
            lines=csv.read_text().splitlines()
            for j,line in enumerate(lines[1:],1):
                row=line.split(",")
                for k in [1,2,3]:
                    row[k]=str(int(row[k])-14000000)
                lines[j]=",".join(row)
            csv.write_text("\n".join(lines)+"\n")
        (path/"config.json").write_text(json.dumps(cfg))
        config["sessions"].append(dict(config=path.name+"/config.json",rig_id="fixture-A",
                                 camera_epoch=f"reboot{i}",laser_epoch="triggerA"))
    (root/"sessions.json").write_text(json.dumps(config))
    return config


if __name__=="__main__":
    with tempfile.TemporaryDirectory() as tmp:
        root=Path(tmp)
        cfg=requests(root)
        result=fixture.execute(root,"batch",cfg,"lvi")
        assert result["joint"] and result["kind"]=="joint_sessions"
        groups=result["resampling"]["groups"]
        assert groups["laser/triggerA_ms"]["mean_interval_95"] is not None
        assert groups["camera/reboot0_ms"]["mean_interval_95"] is None
        assert len(groups["t_I_C_mm.x"]["independent_fit_values"])==2
        a,b=result["sessions"]
        assert a["joint"] and b["joint"]
        assert a["trajectory"]!=b["trajectory"] and a["bias"]!=b["bias"]
        assert a["T_I_C"]==b["T_I_C"] and a["T_I_L"]==b["T_I_L"]
        assert abs(a["camera_ms"]+8)<1 and abs(b["camera_ms"]-6)<1
        assert a["laser_ms"]==b["laser_ms"]
        assert result["global_fit"]["final_cost"]<=result["global_fit"]["initial_cost"]
        cfg["sessions"][1]["rig_id"]="remounted"
        fixture.execute(root,"mismatch",cfg,"lvi",True)
        cfg["sessions"][1]=cfg["sessions"][0]
        fixture.execute(root,"duplicate",cfg,"lvi",True)
