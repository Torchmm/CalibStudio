"""Build a project with real photos, bad inputs and a separately imported calibration."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

cli = Path(sys.argv[1]).resolve()
repo = Path(__file__).resolve().parents[2]
if not (repo/'data/sample/left01.jpg').exists():
    sys.exit(77)

def call(*args,ok=True):
    p=subprocess.run([cli,*args],capture_output=True,timeout=100)
    if not ok:
        assert p.returncode != 0
        return
    assert p.returncode==0,(p.stderr[-400:],p.stdout[-400:])
    return json.loads(p.stdout.splitlines()[-1])

with tempfile.TemporaryDirectory(dir='.') as tmp:
    root=Path(tmp).resolve()
    files=root/'照片'
    shutil.copytree(repo/'data/sample',files/'cam2')
    dest=files/'cam2'
    (dest/'broken.png').write_bytes(b'damaged')
    shutil.copyfile(dest/'left01.jpg',dest/'z-copy.jpg')
    shutil.copyfile(repo/'data/wide/stereo_pair_000.jpg',dest/'wide.jpg')
    (files/'fake.bag').write_bytes(b'not bag data')
    (files/'settings.json').write_text('{"unknown":42}')
    old=root/'baseline'
    subprocess.run([cli,'mono','--images',repo/'data/sample','--model','pinhole_radtan',
                    '--board','9x6','--square-mm','30','--output',old],capture_output=True,check=True)
    shutil.copyfile(old/'pinhole_radtan/result.json',dest/'profile.yaml')
    config=root/'import.json'
    options=dict(paths=['照片'],mapping={'cam2':'front'},board=dict(inner_cols=9,inner_rows=6,square_mm=30),
                 active_channel='front',size=[640,480])
    config.write_text(json.dumps(options))
    project=root/'lab/project.json'
    args=['import','--config',config,'--project',project]
    preview=call(*args,'--dry-run')
    assert not project.parent.exists()
    assert preview['images']==13 and preview['skipped']==4 and preview['profiles']==1,preview
    call(*args)
    data=json.loads(project.read_bytes())['mono']
    assert len(data['frames'])==13 and not data['runs']
    assert all(len(f[19])==54 for f in data['frames'])
    assert data['catalog']['active_channel']=='front'
    assert sum(row['kind']=='profile' for row in data['catalog']['files'] if not row['problem'])==1
    assert call('inspect','--project',project)['sources_ok']
    assert call('mono','--project',project,'--model','pinhole_radtan','--dry-run')['phase']=='ready'
    archive=root/'portable'
    call('archive','--project',project,'--output',archive)
    bundled=json.loads((archive/'project.json').read_bytes())['mono']['catalog']
    for row in bundled['files']:
        if row['problem']:
            continue
        assert not Path(row['path']).is_absolute() and (archive/row['path']).is_file(),row['path']
    shutil.move(files,root/'moved')
    assert call('inspect','--project',archive/'project.json')['sources_ok']
    extra=next(archive/row['path'] for row in bundled['files'] if row['kind']=='profile' and not row['problem'])
    extra.write_bytes(b'changed')
    inspected=call('inspect','--project',archive/'project.json')
    assert not inspected['sources_ok'] and inspected['issues'][0]['snapshot']=='catalog'
    shutil.move(root/'moved',files)
    result=json.loads((dest/'profile.yaml').read_bytes())
    k=result['parameters']
    (dest/'opencv.yml').write_text(f'''%YAML:1.0
image_width: 640
image_height: 480
distortion_model: plumb_bob
camera_matrix: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [ {k['fx']}, 0., {k['cx']}, 0., {k['fy']}, {k['cy']}, 0., 0., 1. ]
distortion_coefficients: !!opencv-matrix
   rows: 1
   cols: 5
   dt: d
   data: [ {k['k1']}, {k['k2']}, {k['p1']}, {k['p2']}, {k['k3']} ]
''')
    yaml_project=root/'yaml'/'project.json'
    assert call('import','--config',config,'--project',yaml_project)['profiles']==2
    rows=json.loads(yaml_project.read_bytes())['mono']['catalog']['files']
    assert next(r['profile']['parameters'] for r in rows if r['path'].endswith('opencv.yml'))==k
    call(*args,ok=False)
    options['size']=[200,100]
    config.write_text(json.dumps(options))
    call('import','--config',config,'--project',root/'bad/project.json',ok=False)
    assert not (root/'bad').exists()
print('PASS mixed import, channel remap, image geometry, profile isolation and project inspect')
