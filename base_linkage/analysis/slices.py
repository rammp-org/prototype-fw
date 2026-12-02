import pickle, numpy as np, trimesh
from shapely.ops import unary_union
from shapely.geometry import Polygon, MultiPolygon
body=pickle.load(open('body.pkl','rb')); mesh=pickle.load(open('holo_mesh.pkl','rb'))
STEP=0.5
out={}
for i,v in body.items():
    b=v['b']
    if not (b.startswith('c_') or b.startswith('m_')): continue
    m=mesh[i]
    if m['V'] is None: continue
    tm=trimesh.Trimesh(m['V'],m['F'],process=True)
    zlo,zhi=tm.bounds[0][2],tm.bounds[1][2]
    zs=np.arange(np.floor(zlo/STEP)*STEP+STEP/2, zhi, STEP)
    sl={}
    try:
        secs=tm.section_multiplane(plane_origin=[0,0,0],plane_normal=[0,0,1],heights=list(zs))
    except Exception as e:
        secs=[None]*len(zs)
    for z,s in zip(zs,secs):
        if s is None: continue
        polys=[]
        for d in s.discrete:
            if len(d)>=3:
                p=Polygon(d)
                if not p.is_valid: p=p.buffer(0)
                if p.area>0.05: polys.append(p)
        if polys: sl[round(float(z),2)]=polys
    out[i]=dict(b=b,side=v['side'],x=v['x'],name=v['name'],zlo=zlo,zhi=zhi,sl=sl)
pickle.dump(out,open('slices.pkl','wb')); print(len(out))
# sanity: drive link slice should look like kLinkPoly region
i=[k for k,v in out.items() if v['name']=='Linkage Drive Link' and v['x']<0 and v['side']=='L'][0]
z=sorted(out[i]['sl'])[len(out[i]['sl'])//2]; print('drive link slice z',z,out[i]['sl'][z][0].bounds)
