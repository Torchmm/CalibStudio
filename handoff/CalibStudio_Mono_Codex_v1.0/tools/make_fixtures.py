"""Generate deterministic mathematical fixtures for the CalibStudio mono task.
Run in Python 3.9+. Never expose truth files or row-wise expected values to the fitter.
"""
from pathlib import Path
import math as m
import random, json, csv
OUT = Path(__file__).resolve().parents[1]/'fixtures'
KEYS = ['fx','fy','cx','cy']
MODELS = {
    'pinhole_radtan': (['k1','k2','p1','p2','k3'],[862,858,641.3,397.6,-.13,.034,.0012,-.0017,-.004]),
    'opencv_fisheye': (['k1','k2','k3','k4'],[402,399.2,638.8,402.1,-.036,.006,-.001,.00012]),
    'double_sphere': (['xi','alpha'],[473.7,471.1,640.3,400.6,.22,.59]),
    'eucm': (['alpha','beta'],[389,391.2,639.1,397.9,.59,1.11])
}
def project(model, xyz):
    x,y,z=xyz
    fx,fy,cx,cy,*q=MODELS[model][1]
    r=m.hypot(x,y)
    if model=='pinhole_radtan':
        if z<=0:return None
        u,v=x/z,y/z
        k1,k2,p1,p2,k3=q
        s=u*u+v*v
        a=1+s*(k1+s*(k2+s*k3))
        u,v=u*a+2*p1*u*v+p2*(s+2*u*u),v*a+2*p2*u*v+p1*(s+2*v*v)
    elif model=='opencv_fisheye':
        if z<=0:return None
        t=m.atan2(r,z)
        f=t*(1+sum(k*t**(2*i+2) for i,k in enumerate(q)))/r if r else 1/z
        u,v=f*x,f*y
    else:
        if model=='double_sphere':
            xi,a=q
            d=m.hypot(r,z)
            w=min(a/(1-a),(1-a)/a)
            if z<=-d*(w+xi)/m.sqrt(2*w*xi+xi**2+1):return None
            z=z+xi*d
            d=m.hypot(r,z)
        else:
            a,b=q
            d=m.hypot(m.sqrt(b)*r,z)
            if z<=-d*min(a/(1-a),(1-a)/a):return None
        den=a*d+(1-a)*z
        u,v=x/den,y/den
    return (fx*u+cx,fy*v+cy)
def rotate(p,angles):
    x,y,z=p
    a,b,c=angles
    y,z=m.cos(a)*y-m.sin(a)*z,m.sin(a)*y+m.cos(a)*z
    x,z=m.cos(b)*x+m.sin(b)*z,-m.sin(b)*x+m.cos(b)*z
    return [m.cos(c)*x-m.sin(c)*y,m.sin(c)*x+m.cos(c)*y,z]
def save(path,obj):
    path.write_text(json.dumps(obj,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf-8')
def generate(name):
    out=OUT/name
    out.mkdir(parents=True,exist_ok=True)
    rng=random.Random(723)
    noise=random.Random(100)
    truth=dict(model=name,parameters=dict(zip(KEYS+MODELS[name][0],MODELS[name][1])),poses=[])
    rows=[]
    with (out/'projection.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.writer(f)
        w.writerow(['x','y','z','domain_valid','u','v','in_image'])
        for p in [(0,0,1),(1e-10,-1e-10,1),(.25,-.17,.97),(-.7,.63,1),(1,.1,.08),(1,0,0),(1,0,-.08),(0,0,-1),(0,0,0)]:
            uv=project(name,p)
            inside=bool(uv and 0<=uv[0]<1280 and 0<=uv[1]<800)
            w.writerow([*p,int(uv is not None),*(uv or ('','')),int(inside)])
    for j in range(32):
        for _ in range(4000):
            a=[rng.uniform(-.66,.66),rng.uniform(-.72,.72),rng.uniform(-.95,.95)]
            ang=rng.uniform(-1.15,1.15) if name!='pinhole_radtan' else rng.uniform(-.58,.58)
            elev=rng.uniform(-.45,.45) if name!='pinhole_radtan' else rng.uniform(-.25,.25)
            radius=rng.uniform(.31,.85) if name!='pinhole_radtan' else rng.uniform(.47,1.02)
            center=[radius*m.sin(ang)*m.cos(elev),radius*m.sin(elev),radius*m.cos(ang)*m.cos(elev)]
            offset=rotate([.12,.075,0],a)
            t=[c-o for c,o in zip(center,offset)]
            normal=rotate([0,0,1],a)
            if sum(u*v for u,v in zip(normal,center))<.46*radius:continue
            pts=[]
            for k in range(54):
                p=rotate([.03*(k%9),.03*(k//9),0],a)
                pc=[v+h for v,h in zip(p,t)]
                uv=project(name,pc)
                if not uv or not (14<uv[0]<1265 and 14<uv[1]<785):break
                pts.append(uv)
            if len(pts)==54:break
        else:raise RuntimeError('pose generation')
        truth['poses'].append(dict(frame=j,radians_xyz=a,t_m=t))
        for k,(x,y) in enumerate(pts):
            rows.append([j,'fit' if j<22 else 'select' if j<27 else 'holdout',k,x,y,x+noise.gauss(0,.15),y+noise.gauss(0,.15)])
    with (out/'observations.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.writer(f)
        w.writerow(['frame','split','corner_id','u_clean','v_clean','u_noisy','v_noisy'])
        w.writerows(rows)
    save(out/'truth.json',truth)
    print(name,len(rows),'observations')
if __name__=='__main__':
    for model in MODELS:generate(model)
