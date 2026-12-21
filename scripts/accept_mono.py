"""Public-photo functional regression, no model priors or fixture access."""
import argparse, csv, json, math, statistics, subprocess
from pathlib import Path

def read(p):
    return json.loads(p.read_text(encoding='utf8'))

def rows(p):
    with p.open(encoding='utf8', newline='') as f:
        return list(csv.DictReader(f))

def predict(d, pose, idx):
    # Reconstruct T_C_B from the exported quaternion and metric translation.
    x,y,z,w,tx,ty,tz = (float(pose[k]) for k in 'qx qy qz qw tx_m ty_m tz_m'.split())
    b = d['board']
    j,i = divmod(idx,b['inner_cols'])
    u,v = (val*b['square_mm']/1000 for val in (i,j))
    X = (1-2*(y*y+z*z))*u+2*(x*y-z*w)*v+tx
    Y = 2*(x*y+z*w)*u+(1-2*(x*x+z*z))*v+ty
    Z = 2*(x*z-y*w)*u+2*(y*z+x*w)*v+tz
    k = d['parameters']
    r = math.hypot(X,Y)
    if d['model']=='pinhole_radtan':
        a,c = X/Z,Y/Z
        s = a*a+c*c
        L = 1+s*(k['k1']+s*(k['k2']+s*k['k3']))
        a,c = (a*L+2*k['p1']*a*c+k['p2']*(s+2*a*a),
               c*L+k['p1']*(s+2*c*c)+2*k['p2']*a*c)
    else:
        if d['model']=='opencv_fisheye':
            t = math.atan2(r,Z)
            h = r/(t+sum(k['k'+str(n)]*t**(2*n+1) for n in range(1,5))) if r else Z
        else:
            A = k['alpha']
            zz = Z+k.get('xi',0)*math.hypot(r,Z)
            h = A*math.sqrt(k.get('beta',1)*r*r+zz*zz)+(1-A)*zz
        a,c = X/h,Y/h
    return k['fx']*a+k['cx'], k['fy']*c+k['cy']

def check_uncertainty(folder):
    d = read(folder/'result.json')
    u = d['quality']['uncertainty']
    assert u == read(folder/'solver.json')['uncertainty'] == read(folder/'quality.json')['uncertainty']
    assert '内参不确定度' in (folder/'report.html').read_text(encoding='utf8')
    n = len(d['parameters'])
    assert u['rank'] == n and set(u['order']) == set(d['parameters'])
    assert u['dof'] == 2*d['fit']['points'] - 6*len(d['split']['fit']) - n
    if u['downweighted']:
        assert not u['available'] and u['reason'] == 'huber_active' and u['covariance'] is None
        return
    assert u['available']
    sigma = d['fit']['rms_px'] * math.sqrt(d['fit']['points'] / u['dof'])
    assert math.isclose(u['sigma_px'], sigma, rel_tol=1e-8)
    cov = u['covariance']
    for i, name in enumerate(u['order']):
        assert u['stddev'][name] > 0 and math.isclose(u['stddev'][name]**2, cov[i][i])
        for j in range(n):
            assert math.isclose(cov[i][j], cov[j][i], abs_tol=1e-12)
            assert abs(cov[i][j]) <= 1.00000001*math.sqrt(cov[i][i]*cov[j][j])

def check(folder,model):
    d = read(folder/'result.json')
    assert d['model']==model and d['source']=='real_images' and d['init_mode']=='auto'
    assert d['converged'] and d['status']=='review'
    poses = {(r['frame_id'],r['fold']):r for r in rows(folder/'poses.csv')}
    errors = {k:[] for k in ('fit','select','holdout')}
    delta = 0
    seen = set()
    for r in rows(folder/'corners.csv'):
        if r['valid']!='1':
            continue
        fid,idx,fold = r['frame_id'],int(r['corner_id']),r['fold']
        assert (fid,idx) not in seen and fid in d['split'][r['split']]
        seen.add((fid,idx))
        if fold!='-1':
            assert sum(divmod(idx,d['board']['inner_cols']))%2!=int(fold)
        p = predict(d,poses[fid,fold],idx)
        delta = max(delta, math.dist(p,(float(r['u_pred']),float(r['v_pred']))))
        errors[r['split']].append(math.dist(p,(float(r['u_obs']),float(r['v_obs'])))**2)
    assert delta<1e-6
    for name,e in errors.items():
        assert len(e)==d[name]['points'] and e
        assert abs(math.sqrt(math.fsum(e)/len(e))-d[name]['rms_px'])<1e-6
    return {'id':d['run_id'],'max_reprojection_diff':delta,'model':model,
            'fit':d['fit']['rms_px'],'holdout':d['holdout']['rms_px']}

def check_region(folder, baseline, rect, opened):
    d = read(folder/'result.json')
    original = read(baseline/'result.json')
    for key in ('observation_key','split','parameters','status','fit','select','holdout','common'):
        assert d[key] == original[key], (folder, key)
    assert 'measurement_roi' not in original['quality']
    roi = d['quality']['measurement_roi']
    assert roi == read(folder/'quality.json')['measurement_roi']
    assert roi['xywh'] == rect and roi['diagnostic_only']
    assert ('holdout' in roi) == opened
    assert '测量区' in (folder/'report.html').read_text(encoding='utf8')
    left, top, width, height = rect
    corners = rows(folder/'corners.csv')
    poses = {(p['frame_id'],p['fold']):p for p in rows(folder/'poses.csv')}
    for part in (['fit','select','holdout'] if opened else ['fit','select']):
        errors, frames, invalid = [], set(), 0
        for point in corners:
            if point['split'] != part or point['exclusion_reason'] in ('inactive','excluded','unopened'):
                continue
            u, v = float(point['u_obs']), float(point['v_obs'])
            if not (left <= u < left+width and top <= v < top+height):
                continue
            if point['valid'] != '1':
                invalid += 1
                continue
            fid = point['frame_id']
            frames.add(fid)
            p = predict(d, poses[fid,point['fold']], int(point['corner_id']))
            errors.append(math.dist(p,(u,v)))
        s = roi[part]
        n = len(errors)
        assert n == s['points'] and sorted(frames) == s['frames']
        assert invalid == s['invalid'] and n+invalid == s['input']
        if not errors:
            assert all(s[k] is None for k in ('rms_px','median','p95','max'))
            continue
        metrics = dict(rms_px=math.sqrt(math.fsum(e*e for e in errors)/n),
                       median=statistics.median(errors), max=max(errors),
                       p95=sorted(errors)[math.ceil(.95*n)-1])
        for key, value in metrics.items():
            assert abs(s[key]-value) < 1e-6, (folder,part,key)
        print(folder.name, part, n, 'RMS', round(s['rms_px'],6), 'P95', round(s['p95'],6))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cli',type=Path,default=Path('build/win-release/bin/calib_cli.exe'))
    ap.add_argument('--data',type=Path,default=Path('data'))
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--region-baseline', type=Path, help='Check central 60%% against a previous no-ROI run')
    a = ap.parse_args()
    if not __debug__:
        raise SystemExit('Assertions required: run Python without -O')
    a.out.mkdir(parents=True,exist_ok=False)
    records=[]
    for i,m in enumerate(['pinhole_radtan','opencv_fisheye','double_sphere','eucm','all']):
        source=a.data/('wide' if i else 'sample')
        if not list(source.glob('*.jpg')):
            raise SystemExit('BLOCKED_REAL_DATA '+str(source))
        dest=a.out/m
        cmd=[a.cli,'mono','--images',source,'--board','8x6' if i else '9x6',
             '--square-mm','30','--model',m,'--output',dest,'--no-cache','--seed','723']
        if m!='all':
            cmd+=['--final-model',m]
        if a.region_baseline:
            rect = [256,160,768,480] if i else [128,96,384,288]
            config = a.out/(m+'.json')
            config.write_text(json.dumps({'measurement_roi':rect}), encoding='utf8')
            cmd+=['--config',config]
        with (a.out/(m+'.log')).open('wb') as log:
            status=subprocess.run(cmd,stdout=log,stderr=log).returncode
        print(m,status,flush=True)
        assert status==0 or (m=='all' and status==4)
        assert all(f['cached']=='0' for f in rows(dest/'detection.csv'))
        for model, status in read(dest/'run.json')['status'].items():
            if status != 'failed':
                check_uncertainty(dest/model)
        if a.region_baseline:
            base = a.region_baseline/m
            assert read(dest/'run.json')['recommendation'] == read(base/'run.json')['recommendation']
            assert read(dest/'resolved_config.json')['measurement_roi'] == rect
            for model, status in read(dest/'run.json')['status'].items():
                assert status != 'failed'
                check_region(dest/model,base/model,rect,m!='all')
        if m=='all':
            for rec in records[1:]:
                name=rec['model']
                single=read(a.out/name/name/'result.json')
                batch=read(dest/name/'result.json')
                for k in ('split','observation_key','parameters'):
                    assert single[k]==batch[k]
                assert batch['holdout']['points']==0
            break
        rec=check(dest/m,m)
        d=read(dest/m/'result.json')
        file=next(x['path'] for x in rows(dest/'detection.csv') if x['frame_id']==d['split']['holdout'][0])
        subprocess.run([a.cli,'rectify','--calibration',dest/m/'result.json','--image',source/file,
                        '--output',dest/'readback.png'],check=True)
        records.append(rec)
    (a.out/'independent.json').write_text(json.dumps(records,indent=2))
    print(records)
if __name__=='__main__':
    main()
