import pickle, numpy as np, math
from shapely.geometry import Polygon, MultiPolygon
from shapely.ops import unary_union
from shapely import affinity
from kin import *
S=pickle.load(open('slices.pkl','rb'))
A1H,A2H=mid_ik(np.array([0.0,144.0]))
ZM=0.0
def band_poly(i,z1,z2):
    ps=[p for z,pl in S[i]['sl'].items() if z1-ZM<=z<=z2+ZM for p in pl]
    if not ps: return None
    u=unary_union([p.buffer(0) for p in ps])
    polys=list(u.geoms) if isinstance(u,MultiPolygon) else [u]
    return [Polygon(p.exterior).simplify(0.1) for p in polys if p.area>0.5]
def make_pairs(side,which):
    cp=[i for i,s in S.items() if s['side']==side and s['b'].startswith('c_') and ((s['x']<0)==(which=='front'))]
    mp=[j for j,s in S.items() if s['side']==side and s['b'].startswith('m_')]
    out=[]
    for i in cp:
        for j in mp:
            a,b=S[i],S[j]
            if a['b']=='c_fixed' and b['b']=='m_fixed': continue
            z1=max(a['zlo'],b['zlo']); z2=min(a['zhi'],b['zhi'])
            if z1>z2+ZM: continue
            pa=band_poly(i,z1,z2); pb=band_poly(j,z1,z2)
            if not pa or not pb: continue
            out.append(dict(i=i,j=j,pa=pa,pb=pb,ca=a['b'][2:],cb=b['b'][2:],na=a['name'],nb=b['name']))
    return out
def tf(polys,T):
    Rm,t=T
    return [affinity.affine_transform(p,[Rm[0,0],Rm[0,1],Rm[1,0],Rm[1,1],t[0],t[1]]) for p in polys]
def gapb(pairs,side,s_f,s_r,a1,a2,which_list=('front','rear')):
    cf=corner_bodies(s_f); cr=corner_bodies(s_r); mb=mid_bodies(a1,a2,A1H,A2H)
    if cf is None or cr is None or mb is None: return None
    res={}
    for which in which_list:
        cbs=cf if which=='front' else {k:mirror_x(T) for k,T in cr.items()}
        best=(1e9,None,-1)
        for k,p in enumerate(pairs[(side,which)]):
            A=tf(p['pa'],cbs[p['ca']]); B=tf(p['pb'],mb[p['cb']])
            d=min(x.distance(y) for x in A for y in B)
            p.setdefault('dmin',1e9); p['dmin']=min(p['dmin'],d)
            if d<best[0]: best=(d,(p['na'][:26],p['nb'][:26]),k)
        res[which]=best
    return res
if __name__=='__main__':
    import time
    t=time.time()
    P={(sd,w):make_pairs(sd,w) for sd in 'LR' for w in ('front','rear')}
    print({k:len(v) for k,v in P.items()}, time.time()-t)
    pickle.dump(P,open('pairs.pkl','wb'))
    a1,a2=mid_ik(np.array([-100.0,118.85])); print('R fwd',gapb(P,'R',49.58,0,a1,a2))
    a1,a2=mid_ik(np.array([0.0,118.85])); print('L fwd(CAD)',gapb(P,'L',49.58,0,a1,a2))
    a1,a2=mid_ik(np.array([-100.0,118.85])); print('L fwd intended',gapb(P,'L',49.58,0,a1,a2))
    a1,a2=mid_ik(np.array([0.0,144.0])); print('holo L',gapb(P,'L',0,0,a1,a2),'R',gapb(P,'R',0,0,a1,a2))
