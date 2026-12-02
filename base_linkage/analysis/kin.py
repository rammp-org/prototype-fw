import numpy as np, math, json
def R(t): c,s=math.cos(math.radians(t)),math.sin(math.radians(t)); return np.array([[c,-s],[s,c]])
def rot_about(t,p):  # returns (Rm, tvec) for x -> Rm x + tvec
    Rm=R(t); p=np.array(p); return Rm, p-Rm@p
def ang(v): return math.degrees(math.atan2(v[1],v[0]))
def cc(c1,r1,c2,r2):
    c1=np.array(c1,float);c2=np.array(c2,float); d=np.linalg.norm(c2-c1)
    if d>r1+r2 or d<abs(r1-r2): return None
    a=(d*d+r1*r1-r2*r2)/(2*d); h=math.sqrt(max(r1*r1-a*a,0)); v=(c2-c1)/d; m=c1+a*v
    return [m+h*np.array([-v[1],v[0]]), m-h*np.array([-v[1],v[0]])]
# ---- corner (canonical FL) ----
O=np.array([-325.0,160.7]); A=np.array([-235.0,110.7]); C0=np.array([-354.7,245.7]); D0=np.array([-260.4,278.8])
F10=np.array([-393.5,156.5]); P=np.array([-235.0,155.7])
rc=np.linalg.norm(C0-O); rl=np.linalg.norm(D0-C0); rr=np.linalg.norm(D0-A); CR=ang(C0-O)
def cross(d,c): return (d[0]-A[0])*(c[1]-A[1])-(d[1]-A[1])*(c[0]-A[0])
BR=np.sign(cross(D0,C0))
def corner_bodies(s):
    c=O+rc*np.array([math.cos(math.radians(CR-s)),math.sin(math.radians(CR-s))])
    sol=cc(A,rr,c,rl)
    if sol is None: return None
    d=sol[0] if np.sign(cross(sol[0],c))==BR else sol[1]
    dph=ang(d-A)-ang(D0-A); f1=A+R(dph)@(F10-A)
    lk=ang(d-c)-ang(D0-C0)
    Rl=R(lk)
    return dict(crank=rot_about(-s,O), link=(Rl, c-Rl@C0), rocker=rot_about(dph,A), lever=rot_about(dph,P), fork=(np.eye(2),f1-F10), fixed=(np.eye(2),np.zeros(2)))
def mirror_x(T):  # canonical transform -> rear corner actual (x -> -x)
    M=np.diag([-1.0,1.0]); Rm,t=T; return M@Rm@M, M@t
# ---- mid ----
M1=np.array([-65.0,260.7]); M2=np.array([65.0,260.7]); KC=160.01; KL=235.03
def mid_fk(a1,a2):
    j1=M1+KC*np.array([math.cos(math.radians(a1)),math.sin(math.radians(a1))]); j2=M2+KC*np.array([math.cos(math.radians(a2)),math.sin(math.radians(a2))])
    s=cc(j1,KL,j2,KL)
    if s is None: return None
    h=s[0] if s[0][1]<s[1][1] else s[1]
    return j1,j2,h
def mid_ik(h):
    s1=cc(M1,KC,h,KL); s2=cc(M2,KC,h,KL)
    if s1 is None or s2 is None: return None
    j1=s1[0] if s1[0][0]<s1[1][0] else s1[1]; j2=s2[0] if s2[0][0]>s2[1][0] else s2[1]
    return ang(j1-M1), ang(j2-M2)
def mid_bodies(a1,a2,a1h,a2h):
    j1,j2,h=mid_fk(a1,a2); j10,j20,h0=mid_fk(a1h,a2h)
    def link(j,j0):
        Rm=R(ang(h-j)-ang(h0-j0)); return Rm, j-Rm@j0
    return dict(crank1=rot_about(a1-a1h,M1), crank2=rot_about(a2-a2h,M2), link1=link(j1,j10), link2=link(j2,j20), axle=(np.eye(2),h-h0), fixed=(np.eye(2),np.zeros(2)))
