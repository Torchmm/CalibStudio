"""Check the CalibStudio mono result contract and recompute fit RMS.
Standard library only. Does not certify optical quality or file provenance.
"""
from pathlib import Path
import argparse, json, math as m, csv
names={'pinhole_radtan':'k1 k2 p1 p2 k3','opencv_fisheye':'k1 k2 k3 k4','double_sphere':'xi alpha','eucm':'alpha beta'}
def require(condition, msg):
    if not condition: raise ValueError(msg)
def finite(v):return type(v) in (int,float) and m.isfinite(v)
def check(folder,expected,allow_synthetic=False):
    doc=json.loads((folder/'result.json').read_text(encoding='utf-8-sig'))
    require(doc['schema_version']==1 and doc['model']==expected, 'schema/model mismatch')
    require(doc['source']=='real_images' or (allow_synthetic and doc['source']=='synthetic_test'), 'source')
    require(doc['init_mode']=='auto' and doc['solver_usable'] is True and doc['converged'] is True, 'not converged with auto init')
    require(doc['status'] in ('fit_only','review','verified'), 'not a current successful result')
    require(doc['run_id'] and doc['input_fingerprint'], 'missing run identity')
    w,h=doc['image_size']
    require(all(type(v)==int and v>0 for v in (w,h)), 'image_size')
    p=doc['parameters']
    require(set(p)==set(('fx fy cx cy '+names[expected]).split()) and all(map(finite,p.values())), 'parameter names or values')
    require(p['fx']>0 and p['fy']>0 and 0<=p.get('alpha',0)<=1 and p.get('beta',1)>0,'invalid intrinsics')
    fit_ids=set(doc['split']['fit'])
    select_ids=set(doc['split']['select'])
    final_ids=set(doc['split']['holdout'])
    require(fit_ids and not (fit_ids&select_ids or fit_ids&final_ids or select_ids&final_ids),'split overlap')
    sums=[];seen=set();frames=set()
    with (folder/'corners.csv').open(encoding='utf-8-sig',newline='') as f:
        for row in csv.DictReader(f):
            if row['used_in_fit']!='1':continue
            key=(row['frame_id'],row['corner_id'])
            require(key[0] in fit_ids and key not in seen and row['split']=='fit','bad frame or duplicate corner')
            seen.add(key);frames.add(key[0])
            x,y,u,v=(float(row[k]) for k in ['u_obs','v_obs','u_pred','v_pred'])
            require(0<=x<w and 0<=y<h and all(map(m.isfinite,(u,v))),'invalid point')
            sums.append((x-u)**2+(y-v)**2)
    require(frames==fit_ids and len(sums)==doc['fit']['points'] and len(sums)>0,'fit counts')
    actual=m.sqrt(m.fsum(sums)/len(sums))
    require(finite(doc['fit']['rms_px']) and abs(doc['fit']['rms_px']-actual)<1e-6,'fit RMS')
    if doc['status']=='verified':
        require(doc['source']=='real_images' and final_ids and doc['holdout']['points']>0 and finite(doc['holdout']['rms_px']),'holdout evidence')
        require(doc['quality']['policy_id'] and doc['quality']['all_required_passed'] is True,'quality evidence')
    print('PASS',expected,'frames',len(frames),'points',len(sums),'fit RMS',actual,'px',doc['status'])
if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('folder',type=Path)
    ap.add_argument('--model',choices=names,required=True)
    ap.add_argument('--allow-synthetic',action='store_true')
    args=ap.parse_args()
    try:check(args.folder,args.model,args.allow_synthetic)
    except (ValueError,KeyError,TypeError,OSError,OverflowError) as e:ap.exit(1,'FAIL '+str(e)+'\n')
