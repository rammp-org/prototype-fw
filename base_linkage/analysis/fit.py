import json, numpy as np, math, pickle
from kin import *
F=json.load(open('fwd.json')); H=json.load(open('holo.json'))
a1h,a2h=mid_ik(np.array([0.0,144.0]))
mids_f={'L':mid_ik(np.array([0.0,118.85])),'R':mid_ik(np.array([-100.0,118.85]))}
cb=corner_bodies(49.58)
body={}
for i,(f,h) in enumerate(zip(F,H)):
    Mh=np.array(h['M']); Mf=np.array(f['M'])
    oh=Mh[:2,3]; of=Mf[:2,3]; z=Mh[2,3]; side='L' if z>0 else 'R'
    Q=Mf[:,:3]@Mh[:,:3].T
    planar=abs(Q[2,2]-1)<1e-6
    th=math.degrees(math.atan2(Q[1,0],Q[0,0])) if planar else None
    moved=np.abs(Q-np.eye(3)).max()>1e-5 or np.linalg.norm(of-oh)>0.02
    cands={}
    x=oh[0]; ismid='Center Wheel' in h['path']
    if not ismid and x<0:
        for k,T in cb.items(): cands['c_'+k]=T
    if ismid:
        a1,a2=mids_f[side]
        for k,T in mid_bodies(a1,a2,a1h,a2h).items(): cands['m_'+k]=T
    res=[]
    for k,(Rm,t) in cands.items():
        e=np.linalg.norm(Rm@oh+t-of)
        ta=math.degrees(math.atan2(Rm[1,0],Rm[0,0]))
        ea=abs((ta-th+180)%360-180) if th is not None else 0
        res.append((e+ea*2,k))
    res.sort()
    if not moved and (not res or res[0][0]>0.05): b='fixed'
    elif res and res[0][0]<0.3: b=res[0][1]
    else: b='UNMATCHED'
    amb = len(res)>1 and res[1][0]<0.3 and res[0][1].split('_')[1]!='fixed'
    if not ismid and b=='fixed': b='c_fixed' if x<0 else 'UNMATCHED'
    if ismid and b=='fixed': b='m_fixed'
    body[i]=dict(mid=ismid,b=b,side=side,x=x,y=oh[1],z=z,name=h['part'],amb=[r[1] for r in res if r[0]<0.3] if amb else None)
# rear corners: mirror the front-corner assignment
for i,v in body.items():
    if not v['mid'] and v['x']>0:
        for j,u in body.items():
            if not u['mid'] and u['x']<0 and u['name']==v['name'] and abs(u['x']+v['x'])<0.5 and abs(u['y']-v['y'])<0.5 and abs(u['z']-v['z'])<0.5 and u['b'].startswith('c_'):
                v['b']=u['b']; break
from collections import Counter
print(Counter(v['b'] for v in body.values()))
for i,v in body.items():
    if v['b'] in('UNMATCHED',) or v['amb']: print(i,v['name'][:38],v['b'],v['side'],round(v['x'],1),round(v['y'],1),round(v['z'],1),v['amb'])
pickle.dump(body,open('body.pkl','wb'))
# position-only fallback for pin hardware
for i,v in body.items():
    if v['b']!='UNMATCHED': continue
    f=F[i]; h=H[i]; Mh=np.array(h['M']); Mf=np.array(f['M']); oh=Mh[:2,3]; of=Mf[:2,3]
    cands={}
    if not v['mid'] and v['x']<0:
        for k,T in cb.items(): cands['c_'+k]=T
    if v['mid']:
        a1,a2=mids_f[v['side']]
        for k,T in mid_bodies(a1,a2,a1h,a2h).items(): cands['m_'+k]=T
    res=sorted((np.linalg.norm(Rm@oh+t-of),k) for k,(Rm,t) in cands.items())
    if res and res[0][0]<0.3: v['b']=res[0][1]; v['pin']=True
for i,v in body.items():
    if not v['mid'] and v['x']>0 and v['b']=='UNMATCHED':
        for j,u in body.items():
            if not u['mid'] and u['x']<0 and u['name']==v['name'] and abs(u['x']+v['x'])<0.5 and abs(u['y']-v['y'])<0.5 and abs(u['z']-v['z'])<0.5 and u['b'].startswith('c_'):
                v['b']=u['b']; break
print('after fallback', Counter(v['b'] for v in body.values()))
for i,v in body.items():
    if v['b']=='UNMATCHED': print('  still',i,v['name'][:30],round(v['x'],1),round(v['y'],1),round(v['z'],1))
pickle.dump(body,open('body.pkl','wb'))
KW=[('Swing Arm','c_rocker'),('Lever Straight','c_lever'),('Fork','c_fork'),('Wedge','c_fork'),('91292A038','c_fork')]
for i,v in body.items():
    if v['b']=='UNMATCHED' and not v['mid'] and v['x']>0:
        for k,bn in KW:
            if k in v['name']: v['b']=bn
print('final', Counter(v['b'] for v in body.values()))
pickle.dump(body,open('body.pkl','wb'))
