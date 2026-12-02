import pickle, numpy as np, math, fcl
from kin import *
body=pickle.load(open('body.pkl','rb'))
mesh=pickle.load(open('holo_mesh.pkl','rb'))
A1H,A2H=mid_ik(np.array([0.0,144.0]))
objs={}
for i,v in body.items():
    m=mesh[i]
    if m['V'] is None or len(m['F'])==0: continue
    if not (v['b'].startswith('c_') or v['b'].startswith('m_')): continue
    if v['b']=='c_fixed' : pass
    bvh=fcl.BVHModel(); bvh.beginModel(len(m['V']),len(m['F'])); bvh.addSubModel(m['V'],m['F']); bvh.endModel()
    objs[i]=dict(bvh=bvh,V=m['V'],b=v['b'],side=v['side'],x=v['x'],name=v['name'])
def T3(T):
    Rm,t=T; R3=np.eye(3); R3[:2,:2]=Rm; return R3,np.array([t[0],t[1],0.0])
def side_gaps(side, s_front, s_rear, a1, a2, minpairs=False, corners=('front','rear')):
    cf=corner_bodies(s_front); cr=corner_bodies(s_rear); mb=mid_bodies(a1,a2,A1H,A2H)
    if cf is None or cr is None or mb is None: return None
    out={}
    for which in corners:
        cbs=cf if which=='front' else {k:mirror_x(T) for k,T in cr.items()}
        cparts=[(i,o) for i,o in objs.items() if o['side']==side and o['b'].startswith('c_') and ((o['x']<0)==(which=='front'))]
        mparts=[(i,o) for i,o in objs.items() if o['side']==side and o['b'].startswith('m_')]
        best=(1e9,None,None)
        Tm={i:T3(mb[o['b'][2:]]) for i,o in mparts}
        Tc={i:T3(cbs[o['b'][2:]]) for i,o in cparts}
        # bbox prefilter
        def bb(o,T):
            P=o['V']@T[0].T+T[1]; return P.min(0),P.max(0)
        bbm={i:bb(o,Tm[i]) for i,o in mparts}; bbc={i:bb(o,Tc[i]) for i,o in cparts}
        for i,o in cparts:
            for j,p in mparts:
                if o['b']=='c_fixed' and p['b']=='m_fixed': continue
                lo1,hi1=bbc[i]; lo2,hi2=bbm[j]
                if np.any(lo1>hi2+best[0]) or np.any(lo2>hi1+best[0]) or np.any(lo1>hi2+40) or np.any(lo2>hi1+40): continue
                o1=fcl.CollisionObject(o['bvh'],fcl.Transform(*Tc[i])); o2=fcl.CollisionObject(p['bvh'],fcl.Transform(*Tm[j]))
                r=fcl.DistanceResult(); d=fcl.distance(o1,o2,fcl.DistanceRequest(),r)
                if d<best[0]: best=(d,o['name'][:28],p['name'][:28])
        out[which]=best
    return out
if __name__=='__main__':
    import time
    t=time.time()
    a1,a2=mid_ik(np.array([0.0,118.85])); print('L fwd',side_gaps('L',49.58,0.0,a1,a2), time.time()-t)
    a1,a2=mid_ik(np.array([-100.0,118.85])); print('R fwd',side_gaps('R',49.58,0.0,a1,a2))
    a1,a2=mid_ik(np.array([0.0,144.0])); print('L holo',side_gaps('L',0,0,a1,a2)); print('R holo',side_gaps('R',0,0,a1,a2), time.time()-t)
