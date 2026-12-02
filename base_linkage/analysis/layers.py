import pickle, numpy as np
from shapely.ops import unary_union
from shapely.geometry import MultiPolygon, Polygon
from band import S, ZM
K=pickle.load(open('keep.pkl','rb'))
TOL=0.3
def sl_at(i,z):
    return unary_union([p.buffer(0) for p in S[i]['sl'].get(z,[])]) if z in S[i]['sl'] else None
def layers_for(i,j):
    a,b=S[i],S[j]; z1=max(a['zlo'],b['zlo']); z2=min(a['zhi'],b['zhi'])
    zs=sorted(z for z in set(a['sl'])&set(b['sl']) if z1-ZM<=z<=z2+ZM)
    out=[]; cur=None
    for z in zs:
        A=sl_at(i,z); B=sl_at(j,z)
        if A is None or B is None or A.is_empty or B.is_empty: continue
        if cur and A.hausdorff_distance(cur['A0'])<=TOL and B.hausdorff_distance(cur['B0'])<=TOL:
            cur['A']=cur['A'].union(A); cur['B']=cur['B'].union(B); cur['z'][1]=z
        else:
            cur=dict(A0=A,B0=B,A=A,B=B,z=[z,z]); out.append(cur)
    def polys(g):
        gs=list(g.geoms) if isinstance(g,MultiPolygon) else [g]
        return [Polygon(p.exterior) for p in gs if p.area>0.3]
    return [dict(pa=polys(L['A']),pb=polys(L['B']),z=L['z']) for L in out]
NK={}
tot=0
for k,v in K.items():
    NK[k]=[]
    for p in v:
        for L in layers_for(p['i'],p['j']):
            if not L['pa'] or not L['pb']: continue
            q=dict(p); q.update(pa=L['pa'],pb=L['pb'],z=L['z']); NK[k].append(q)
    print(k,len(v),'->',len(NK[k])); tot+=len(NK[k])
pickle.dump(NK,open('keep_layers.pkl','wb')); print('total',tot)
