import sys, pickle, numpy as np
exec(open('/home/claude/gap.py').read().split('# FL quadrant')[0])
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.BRep import BRep_Tool
from OCP.TopoDS import TopoDS
from OCP.TopLoc import TopLoc_Location
out=[]
for nm,path,sh,bb in parts:
    if 'Base - Prototype' in nm or 'PHU-25H' in nm: 
        out.append(dict(name=nm,bb=bb,V=None,F=None)); continue
    BRepMesh_IncrementalMesh(sh,0.3,False,0.3,True)
    V=[];F=[];off=0
    e=TopExp_Explorer(sh,TopAbs_FACE)
    while e.More():
        f=TopoDS.Face(e.Current()); loc=TopLoc_Location()
        tri=BRep_Tool.Triangulation_s(f,loc)
        if tri is not None:
            T=loc.Transformation()
            for i in range(1,tri.NbNodes()+1):
                p=tri.Node(i).Transformed(T); V.append((p.X(),p.Y(),p.Z()))
            rev=f.Orientation()==TopAbs_REVERSED
            for i in range(1,tri.NbTriangles()+1):
                a,b,c=tri.Triangle(i).Get()
                F.append((off+a-1,off+c-1,off+b-1) if rev else (off+a-1,off+b-1,off+c-1))
            off+=tri.NbNodes()
        e.Next()
    out.append(dict(name=nm,bb=bb,V=np.array(V),F=np.array(F,dtype=np.int64)))
pickle.dump(out,open(sys.argv[2],'wb')); print(len(out))
