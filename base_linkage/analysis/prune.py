import pickle, numpy as np, math, time
from band import *
t=time.time()
P={(sd,w):make_pairs(sd,w) for sd in 'LR' for w in ('front','rear')}
print({k:len(v) for k,v in P.items()}, round(time.time()-t))
# numpy vertex arrays
for k,v in P.items():
    for p in v:
        p['va']=[np.array(x.exterior.coords) for x in p['pa']]; p['vb']=[np.array(x.exterior.coords) for x in p['pb']]
def bbx(vs,T):
    Rm,t=T; a=np.vstack(vs)@Rm.T+t; return a.min(0),a.max(0)
from shapely.geometry import Polygon
poses=[]
for s in range(-150,56,5):
    for hx in range(-120,71,10):
        for hy in range(70,231,10):
            ik=mid_ik(np.array([float(hx),float(hy)]))
            if ik: poses.append((s,ik))
print('poses',len(poses))
for side in 'LR':
    for (s,(a1,a2)) in poses:
        cf=corner_bodies(s); mb=mid_bodies(a1,a2,A1H,A2H)
        if cf is None or mb is None: continue
        for which in ('front','rear'):
            cbs=cf if which=='front' else {k:mirror_x(T) for k,T in cf.items()}
            for p in P[(side,which)]:
                Ta=cbs[p['ca']]; Tb=mb[p['cb']]
                la,ha=bbx(p['va'],Ta); lb,hb=bbx(p['vb'],Tb)
                gap=max(np.max(lb-ha),np.max(la-hb),0)
                if gap>25: continue
                A=[Polygon(v@Ta[0].T+Ta[1]) for v in p['va']]; B=[Polygon(v@Tb[0].T+Tb[1]) for v in p['vb']]
                d=min(x.distance(y) for x in A for y in B)
                p['dmin']=min(p.get('dmin',1e9),d)
print(round(time.time()-t))
keep={k:[p for p in v if p.get('dmin',1e9)<20] for k,v in P.items()}
for k,v in keep.items():
    print(k,len(v))
    for p in sorted(v,key=lambda p:p['dmin'])[:40]: print('   %6.1f %-10s %-28s %-8s %-28s'%(p['dmin'],p['ca'],p['na'][:28],p['cb'],p['nb'][:28]))
pickle.dump(keep,open('keep.pkl','wb'))
