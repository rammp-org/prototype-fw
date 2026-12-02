import sys
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_Label
from OCP.collections import Sequence_TDF_Label as Seq
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
doc=TDocStd_Document(TCollection_ExtendedString("d")); r=STEPCAFControl_Reader(); r.SetNameMode(True)
r.ReadFile(sys.argv[1]); r.Transfer(doc); st=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
def name(l):
    a=TDataStd_Name(); return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(),a) else '?'
parts=[]
def walk(lab,loc,path):
    ref=TDF_Label()
    if st.IsReference_s(lab):
        st.GetReferredShape_s(lab,ref); walk(ref,loc*st.GetLocation_s(lab),path+[name(ref)]); return
    if st.IsAssembly_s(lab):
        s=Seq(); st.GetComponents_s(lab,s)
        for i in range(1,s.Length()+1): walk(s.Value(i),loc,path)
        return
    sh=st.GetShape_s(lab).Moved(loc); b=Bnd_Box(); BRepBndLib.Add_s(sh,b)
    m=b.CornerMin(); M=b.CornerMax()
    parts.append((name(lab),'/'.join(path),sh,(m.X(),m.Y(),m.Z(),M.X(),M.Y(),M.Z())))
roots=Seq(); st.GetFreeShapes(roots)
for k in range(1,roots.Length()+1): walk(roots.Value(k),TopLoc_Location(),[name(roots.Value(k))])
# FL quadrant: x<0, z>0
q=[p for p in parts if p[3][3]<0+60 and p[3][0]<-0 and p[3][2]>150]
mid=[p for p in q if 'Center Wheel' in p[1]]
CK=('Crank','Drive Link','4-Bar','Swing Arm','Omni','Clamp','Wedge')
cor=[p for p in q if 'Center Wheel' not in p[1] and any(k in p[0] for k in CK)]
print('corner parts',len(cor),'mid parts',len(mid))
res=[]
for a in cor:
  for b in mid:
    A=a[3];B=b[3]
    if any(A[i]>B[i+3]+30 or B[i]>A[i+3]+30 for i in range(3)): continue
    d=BRepExtrema_DistShapeShape(a[2],b[2])
    if d.IsDone(): 
      p=d.PointOnShape1(1); res.append((d.Value(),a[0][:30],b[0][:30],(round(p.X(),1),round(p.Y(),1),round(p.Z(),1))))
for x in sorted(res)[:10]: print(round(x[0],2),x[1:],sep='  ')
