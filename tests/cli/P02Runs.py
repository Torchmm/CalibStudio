"""Force a failure between directory publication and SQLite commit using a private database."""
import hashlib
import json
from pathlib import Path
import shutil
import sqlite3
import subprocess
import sys
import tempfile

photos = Path(__file__).resolve().parents[2]/'data/sample'
if not (photos/'left01.jpg').is_file():
    sys.exit(77)
cli = Path(sys.argv[1]).resolve()


def run(*args, code=0):
    p = subprocess.run([cli, *args], capture_output=True, timeout=90)
    assert p.returncode == code, (args,p.returncode,p.stderr[-800:],p.stdout[-400:])
    return p.stdout


with tempfile.TemporaryDirectory(dir='.') as tmp:
    root = Path(tmp).resolve()
    data = root/'photos'
    shutil.copytree(photos,data)
    first = root/'initial'
    run('mono','--images',data,'--board','9x6','--square-mm','30','--no-cache',
        '--model','pinhole_radtan','--output',first,'--save-project')
    folder = root/'工程'
    run('migrate','--project',first/'project.json','--output',folder)
    project = folder/'project.json'
    original = project.read_bytes()
    command = ['mono','--project',project,'--model','pinhole_radtan']
    dry=json.loads(run(*command,'--dry-run'))
    assert dry['phase']=='ready' and dry['parameters']['pinhole_radtan']['estimated']==9
    assert dry['split']['fit'] and dry['input_hash']
    assert not (folder/'runs').exists()
    db = sqlite3.connect(folder/'index.sqlite')
    before = db.execute('SELECT id,state FROM run').fetchall()
    assert before
    db.execute("CREATE TRIGGER fail BEFORE INSERT ON run BEGIN SELECT RAISE(ABORT,'power loss'); END")
    db.commit()
    run(*command,code=7)
    assert project.read_bytes()==original
    assert db.execute('SELECT id,state FROM run').fetchall()==before
    dirs = list((folder/'runs').iterdir())
    assert len(dirs)==1
    path=dirs[0]
    info=json.loads((path/'run.json').read_bytes())
    assert info['run_id']==path.name
    for name in ['environment.json','request.json','source_manifest.json','split.json','solver.jsonl',
                 'validation.json','report.html','pinhole_radtan/result.json','pinhole_radtan/corners.csv']:
        assert (path/name).is_file(), name
    for name,digest in json.loads((path/'checksums.json').read_bytes()).items():
        assert hashlib.sha256((path/name).read_bytes()).hexdigest()==digest
    db.execute('DROP TRIGGER fail')
    db.commit()
    def recover():
        return json.loads(run('recover','--project',project))
    target=path/'pinhole_radtan/result.json'
    good=target.read_bytes()
    assert json.loads(good)['parameters']==json.loads((first/'pinhole_radtan/result.json').read_bytes())['parameters']
    target.write_bytes(b'corrupt')
    assert recover()['invalid'] and db.execute('SELECT id,state FROM run').fetchall()==before
    target.write_bytes(good)
    photo=data/'left01.jpg'
    photo.rename(data/'missing.jpg')
    assert recover()['invalid']
    (data/'missing.jpg').rename(photo)
    partial=folder/'runs'/'.partial-job'
    partial.mkdir()
    report=recover()
    assert report['recovered']==[path.name] and report['incomplete']==[partial.name],report
    assert not recover()['recovered']
    assert db.execute('SELECT state FROM run WHERE id=?',(path.name,)).fetchone()==('evaluated',)
    assert db.execute('SELECT count(*) FROM dependency WHERE child_artifact=?',('run:'+path.name,)).fetchone()==(1,)
    target.write_bytes(b'after commit')
    assert recover()['invalid']
    target.write_bytes(good)
    run(*command)
    assert db.execute("SELECT count(*) FROM event WHERE kind='published'").fetchone()==(2,)
    db.close()
    archive=root/'portable'
    run('archive','--project',project,'--output',archive)
    assert (archive/'runs'/path.name/'pinhole_radtan/result.json').read_bytes()==good
    assert not (archive/'runs'/partial.name).exists()
    assert not json.loads(run('recover','--project',archive/'project.json'))['invalid']
    assert project.read_bytes()==original
    repeated=root/'repeated'
    repeated.mkdir()
    for i in range(6):
        (repeated/f'{i}.jpg').write_bytes(photo.read_bytes()+bytes([i]))
    failed=root/'degenerate'
    run('mono','--images',repeated,'--board','9x6','--square-mm','30','--model','pinhole_radtan',
        '--output',failed,'--save-project',code=3)
    failureProject=root/'failure-project'
    run('migrate','--project',failed/'project.json','--output',failureProject)
    result=run('mono','--project',failureProject/'project.json','--model','pinhole_radtan',code=4)
    events=[json.loads(line) for line in result.splitlines()]
    assert events[0]['phase']=='ready' and events[-1]['state']=='failed'
    assert any(e.get('phase')=='running' for e in events)
    recovered=json.loads(run('recover','--project',failureProject/'project.json'))
    assert not recovered['available'] and recovered['failed']==[events[-1]['run_id']],recovered
    run('mono','--project',first/'project.json','--model','pinhole_radtan','--dry-run',code=2)
print('PASS real mono publication, orphan recovery, rollback, corruption and portable history')
