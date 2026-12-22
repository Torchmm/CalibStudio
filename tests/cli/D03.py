"""Timing equivalence, ROS field layouts, PCD and data integrity."""
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

cli = Path(sys.argv[1]).resolve()
t = 1700000000000000001
with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)

    def invoke(*args, ok=True):
        p = subprocess.run([cli, *args], cwd=root, capture_output=True, timeout=12)
        assert (p.returncode == 0) == ok, (args,p.stderr)
        return json.loads(p.stdout) if ok else p.stderr

    def index(name, *scans, ok=True):
        (root / "request.json").write_text(json.dumps(dict(scans=scans)))
        return invoke("cloud-index","--config","request.json","--output",name,ok=ok)

    def points(name,i=0,ok=True):
        return invoke("cloud-block","--input",name,"--scan",str(i),"--block","0",ok=ok)

    def timing(field="offset_ns", reference="start", sign=1):
        return dict(field=field, unit="ns", reference=reference, sign=sign)

    def scan(name, fmt, **kw):
        opts=dict(id="test", stamp_ns=t, duration_ns=10000000, state="raw", time=timing())
        opts.update(kw)
        return dict(path=name,format=fmt,**opts)

    header = b"VERSION .7\nFIELDS x y z intensity ring offset_ns\nSIZE 4 4 4 2 1 4\nTYPE F F F U U U\nCOUNT 1 1 1 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA "
    values = [(1,2,3,66,7,0),(4,5,6,88,9,10000000)]
    (root/"a.pcd").write_bytes(header+b"ascii\n1 2 3 66 7 0\n4 5 6 88 9 10000000\n")
    (root/"b.pcd").write_bytes(header+b"binary\n"+b"".join(struct.pack("<fffHBI",*p) for p in values))
    for key in ("a","b"):
        s=scan(key+".pcd","pcd")
        doc=index(key,s)
        assert doc["dynamic_eligible"]
        rows=points(key)["points"]
        assert [r["time_ns"] for r in rows] == [t,t+10000000]
        assert rows[1]["ring"] == 9 and rows[0]["intensity"] == 66
        index(key,s,ok=False)

    for name,stamp,times,spec in [
        ("end", t+10000000, [-10000000,0], timing(reference="end")),
        ("reverse", t+10000000, [10000000,0], timing(reference="end",sign=-1)),
        ("absolute", t, [t,t+10000000], timing("timestamp","absolute"))]:
        src = root/(name+".csv")
        src.write_text("scan_id,scan_ns,x,y,z,"+spec["field"]+",intensity,ring\n"+
                       "".join(f"test,{stamp},1,2,3,{v},1,2\n" for v in times))
        doc=index(name,scan(src.name,"table",stamp_ns=stamp,time=spec))
        assert doc["dynamic_eligible"]
        assert [p["time_ns"] for p in points(name)["points"]] == [t,t+10000000]

    (root/"cloud.bin").write_bytes(b"".join(struct.pack(">fffHBI",*p)+b"012345" for p in values))
    fields = [dict(name=n,offset=o,datatype=k,count=1) for n,o,k in zip(
        ["x","y","z","intensity","ring","offset_ns"],[0,4,8,12,14,15],[7,7,7,4,2,6])]
    ros = scan("cloud.bin","pointcloud2",fields=fields,width=1,height=2,point_step=19,row_step=25,is_bigendian=True)
    assert index("ros",ros)["dynamic_eligible"]
    assert points("ros") == points("a")
    index("stride",dict(ros,row_step=18),ok=False)
    index("field",dict(ros,fields=[dict(fields[0],count=8)]+fields[1:]),ok=False)
    assert not index("deskew",dict(ros,state="compensated"))["dynamic_eligible"]
    assert not index("wrap",dict(ros,duration_ns=1000))["dynamic_eligible"]
    assert not index("scale",dict(ros,duration_ns=10000000000))["dynamic_eligible"]
    assert not index("jump",ros,dict(ros,id="next",stamp_ns=t-10000000))["dynamic_eligible"]

    (root/"livox.json").write_text(json.dumps(dict(timebase=t,point_num=2,lidar_id=1,rsvd=[0]*3,
        points=[dict(x=x,y=y,z=z,reflectivity=i,line=r,tag=16,offset_time=o) for x,y,z,i,r,o in values])))
    livox=scan("livox.json","livox",time=timing("offset_time"))
    assert index("livox",livox)["dynamic_eligible"]
    last=points("livox")["points"][1]
    assert last["ring"]==9 and last["tag"]==16 and last["time_ns"]==t+10000000
    (root/"c.xyz").write_text("1 2 3\nnan 1 2\n5 6 7\n")
    doc=index("static",dict(id="c",path="c.xyz",format="xyz"))
    assert not doc["dynamic_eligible"] and doc["scans"][0]["invalid"]==1
    assert points("static")["points"][1]["source_index"]==2
    b=root/"static"/doc["scans"][0]["blocks"][0]["file"]
    b.write_bytes(b.read_bytes()[:-1])
    points("static",ok=False)
    (root/"bad.pcd").write_bytes(header+b"binary_compressed\n"+struct.pack("<II",2,38)+b"\x20\xff")
    index("malformed",scan("bad.pcd","pcd"),ok=False)
    assert not (root/"malformed").exists()
    literal = b"".join(struct.pack("<"+fmt*2,*pair)
                       for fmt,pair in zip("fffHBI", zip(*values)))
    lzf = bytes([31])+literal[:32]+bytes([5])+literal[32:]
    compressed = header+b"binary_compressed\n"+struct.pack("<II",len(lzf),len(literal))+lzf
    (root/"pad.pcd").write_bytes(compressed+bytes(17))
    index("pad",scan("pad.pcd","pcd"))
    assert points("pad")==points("a")
    (root/"pad.pcd").write_bytes(compressed+b"x")
    index("trailer",scan("pad.pcd","pcd"),ok=False)
