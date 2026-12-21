"""Assemble the local, offline review prototype with existing mono evidence."""
import base64, json, csv, re
from pathlib import Path
src=Path(__file__).resolve().parent
root=src.parents[1]
h=root/'handoff/CalibStudio_Mono_Codex_v1.0'
out=h/'reference/CalibStudio_v2.0.html'
def read(file):
    return file.read_text(encoding='utf-8-sig')
def rows(file):
    return list(csv.DictReader(read(file).splitlines()))
def b64(file):
    return base64.b64encode(file.read_bytes()).decode('ascii')
def js(data):
    return json.dumps(data,ensure_ascii=False,separators=(',',':')).replace('<',r'\u003c')
db={}
for model in ('pinhole_radtan','opencv_fisheye','double_sphere','eucm'):
    folder=root/'runs/uncertainty'/model/model
    data='sample' if model=='pinhole_radtan' else 'wide'
    result=json.loads(read(folder/'result.json'))
    assert result['source']=='real_images' and result['init_mode']=='auto'
    solver=json.loads(read(folder/'solver.json'))
    frames={}
    for frame,det in zip(rows(folder/'frames.csv'),rows(folder.parent/'detection.csv')):
        idx=frame['frame_id']
        assert idx==det['frame_id']
        file=frame['relative_path']
        db.setdefault(data,{})
        if file not in db[data]:
            db[data][file]=b64(root/'data'/data/file)
        frames[idx]={'id':idx,'file':file,'rms':float(frame['rms_px']),'part':frame['split'],'sharp':float(det['sharpness']),'points':[]}
    for r in rows(folder/'corners.csv'):
        if r['valid']=='1':
            frames[r['frame_id']]['points'].append([int(r['corner_id'])]+[round(float(r[k]),7) for k in ('u_obs','v_obs','u_pred','v_pred','norm_px')])
    for r in rows(folder/'poses.csv'):
        frames[r['frame_id']]['pose']=[float(x) for x in list(r.values())[3:]]
    db[model]=dict(data=data,frames=list(frames.values()),K=result['parameters'],initial=solver['initial'],
                   unc=result['quality']['uncertainty'],run=result['run_id'],stages=solver['stages'],source=solver['source'],
                   fit=result['fit']['rms_px'],select=result['select']['rms_px'],hold=result['holdout']['rms_px'],time=result['elapsed_s'])
plan=read(h/'docs/superpowers/plans/2026-12-21-calibstudio-full.md')
tasks=re.findall(r'^\| \*\*([A-Z]\d\d)\s+([^*]+)\*\*',plan,re.M)+re.findall(r'^#### (T\d\d)\s+(.+)',plan,re.M)
gates=re.findall(r'^\| (E\d\d) \| (.*?) \| (.*?) \|',plan,re.M)
assert len(tasks)==62 and len(gates)==10
db.update(tasks=tasks,gates=gates,classic=b64(h/'reference/CalibStudio_v0.5.html'),icons=json.loads(read(src/'icons.json')))
html='''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>CalibStudio 2.0 · 多传感器标定工作台</title><style>'''+read(src/'studio.css')+'''</style></head>
<body><div id="app"></div><dialog id="dialog"></dialog><div id="toast" role="status"></div>
<input id="files" type="file" multiple hidden><input id="folder" type="file" webkitdirectory multiple hidden><input type="file" id="open" accept=".json" hidden>
<script id="payload" type="application/json">'''+js(db)+'''</script><script>
'use strict'
'''+ '\n'.join(read(src/name) for name in ['studio.js','views.js','panels.js','events.js'])+'''</script></body></html>'''
out.write_text(html+'\n<!--\n'+read(src/'LUCIDE-LICENSE.txt')+'\n-->',encoding='utf8')
print(out,out.stat().st_size)
