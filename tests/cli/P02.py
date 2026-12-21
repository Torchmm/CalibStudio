"""Run the actual CLI on a movable project and check publication and input identity."""
import hashlib
import json
from pathlib import Path
import sqlite3
import subprocess
import sys
import tempfile

cli = Path(sys.argv[1]).resolve()


def run(*args, ok=True):
    p = subprocess.run([cli, *args], capture_output=True)
    if ok:
        assert p.returncode == 0, p.stderr
        return json.loads(p.stdout)
    assert p.returncode != 0


with tempfile.TemporaryDirectory(dir='.') as tmp:
    root = Path(tmp).resolve()
    raw = root/'数据'
    raw.mkdir()
    photo = raw / '同名.jpg'
    photo.write_bytes(b'original')
    h = hashlib.sha256(photo.read_bytes()).hexdigest()
    frame = ['cam-a:1',photo.name,h,'g','fit','','SB',True,640,480,0,1,1,3,4,0.1,20,30,[1],[[1,2],[3,4]]]
    data = dict(version=1,root=raw.name,board=dict(inner_cols=9,inner_rows=6),step_m=0.03,
                size=[640,480],options={},frames=[frame],key='',id='',final='',recommended='',runs={})
    old = root/'v1.json'
    old.write_text(json.dumps(data))
    dest = root/'实验'
    project = dest/'project.json'
    run('migrate','--project',old,'--output',dest)
    assert (dest/'index.sqlite').exists(), 'missing SQLite index'
    db = sqlite3.connect(dest/'index.sqlite')
    tables = {r[0] for r in db.execute("select name from sqlite_master where type='table'")}
    assert set('sensor session stream sample sync_group observation exclusion artifact dependency run event'.split()) <= tables
    assert db.execute('select stamp_ns,raw_hash from sample').fetchall() == [(None,h)]
    assert db.execute('select point_id,u,v from observation order by point_id').fetchall() == [(0,1,2),(1,3,4)]
    assert db.execute('select point_id from exclusion').fetchall() == [(1,)]
    assert db.execute('pragma foreign_key_check').fetchall() == []
    # A second camera and its unrelated result must survive changes to cam-a.
    db.executemany('insert into artifact values(?,?,NULL)',[
        ('rig','model'),('joint','model'),('cam-b','image'),('cam-b-only','model')])
    db.executemany('insert into dependency values(?,?)',[
        ('mono-input','rig'),('rig','joint'),('cam-b','rig'),('cam-b','cam-b-only')])
    db.commit()
    db.close()
    def inspect():
        return run('inspect','--project',project)
    v2=json.loads(project.read_bytes())
    v2['layout']={'active':'mono'}
    project.write_text(json.dumps(v2))
    assert inspect()['sources_ok']
    # Crash a test-only SQLite writer after spilling an uncommitted change to disk.
    crash = subprocess.run([sys.executable, '-c', """
import os, sqlite3, sys
db=sqlite3.connect(sys.argv[1])
db.execute("PRAGMA cache_size = 1")
db.execute("BEGIN IMMEDIATE")
db.execute("DELETE FROM dependency")
db.execute("INSERT INTO event(kind,value) VALUES('uncommitted',zeroblob(500000))")
os._exit(79)
""", dest/'index.sqlite'])
    assert crash.returncode==79
    # Reopening writable allows SQLite to roll back its hot journal.
    db=sqlite3.connect(dest/'index.sqlite')
    assert db.execute('select count(*) from dependency').fetchone()[0]==5
    assert not db.execute("select * from event where kind='uncommitted'").fetchall()
    db.close()
    assert inspect()['sources_ok']
    history=root/'历史'
    history.mkdir()
    history_file=history/'过去.jpg'
    history_file.write_bytes(b'past')
    prev=frame.copy()
    prev[1]=history_file.name
    prev[2]=hashlib.sha256(b'past').hexdigest()
    extended=dict(data,history=[dict(data,root=history.name,frames=[prev])])
    old.write_text(json.dumps(extended))
    run('migrate','--project',old,'--output',root/'历史工程')
    history_file.rename(history/'曾经.jpg')
    check=run('inspect','--project',root/'历史工程/project.json')
    assert not check['sources_ok'] and check['issues'][0]['snapshot']=='history/0'
    assert not check['stale_artifacts']
    photo.rename(raw/'改名.jpg')
    photo.write_bytes(b'replaced')
    result = inspect()
    assert not result['sources_ok'] and result['issues'][0]['reason']=='changed'
    assert result['stale_artifacts'] == ['joint','mono-input','rig']
    checks=root/'checks'
    run('inspect','--project',project,'--output',checks)
    assert json.loads((checks/'inspection.json').read_bytes()) == result
    copy = root/'归档'
    run('archive','--project',project,'--output',copy,ok=False)
    assert not copy.exists()
    run('archive','--project',project,'--output',copy,'--reconnect',raw)
    assert json.loads((copy/'project.json').read_bytes())['layout']==v2['layout']
    archived=sqlite3.connect(copy/'index.sqlite')
    assert archived.execute("select child_artifact from dependency where parent_artifact='rig'").fetchall()==[('joint',)]
    archived.close()
    (raw/'改名.jpg').unlink()
    assert run('inspect','--project',copy/'project.json')['sources_ok']
    assert not inspect()['sources_ok']
    run('archive','--project',copy/'project.json','--output',copy,ok=False)
    data['frames'].append(frame)
    old.write_text(json.dumps(data))
    run('migrate','--project',old,'--output',root/'重复ID',ok=False)
    assert not (root/'重复ID').exists()
    assert not list(root.glob('*.partial-*'))
    (dest/'index.sqlite').write_bytes(b'bad index')
    run('inspect','--project',project,ok=False)
print('PASS P02 index, rollback, changed sources, reconnect and offline archive')
