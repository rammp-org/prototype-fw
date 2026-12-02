import sys, json, time, pickle
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_Label
from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepTools import BRepTools
from OCP.IFSelect import IFSelect_RetDone
t0=time.time()
doc=TDocStd_Document(TCollection_ExtendedString("doc"))
r=STEPCAFControl_Reader(); r.SetNameMode(True)
assert r.ReadFile(sys.argv[1])==IFSelect_RetDone
r.Transfer(doc); print('read',time.time()-t0,flush=True)
st=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
def name(l):
    a=TDataStd_Name()
    return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(),a) else '?'
out=[]; n=[0]

def walk(lab,loc,path):
    ref=TDF_Label()
    if st.IsReference_s(lab):
        st.GetReferredShape_s(lab,ref); l2=loc*st.GetLocation_s(lab); nm=name(ref)
        walk(ref,l2,path+[nm]); return
    if st.IsAssembly_s(lab):
        seq=TDF_LabelSequence(); st.GetComponents_s(lab,seq)
        for i in range(1,seq.Length()+1): walk(seq.Value(i),loc,path)
        return
    s=st.GetShape_s(lab).Moved(loc)
    b=Bnd_Box(); BRepBndLib.Add_s(s,b); 
    try: bb=b.Get()
    except Exception: bb=(0,)*6
    i=n[0]; n[0]+=1
    pass
    T=loc.Transformation(); M=[[T.Value(r_,c) for c in range(1,5)] for r_ in range(1,4)]
    out.append(dict(i=i,part=name(lab),path='/'.join(path),bbox=[round(v,2) for v in bb],M=M))
roots=TDF_LabelSequence(); st.GetFreeShapes(roots)
for k in range(1,roots.Length()+1): walk(roots.Value(k),TopLoc_Location(),[name(roots.Value(k))])
json.dump(out,open('tree.json','w'),indent=0); print('parts',len(out),time.time()-t0)
