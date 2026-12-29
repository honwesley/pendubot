import sys,time,collections,numpy as np
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool as T, XCAFDoc_ShapeTool as ST, XCAFDoc_ColorSurf, XCAFDoc_ColorGen
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.Quantity import Quantity_Color
from OCP.TopLoc import TopLoc_Location
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE,TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
def name(l):
    a=TDataStd_Name()
    return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(),a) else ''
def tess(path,lin,ang):
    """yields (path of names, faces: list of (color or None, verts Nx3, tris Mx3))"""
    doc=TDocStd_Document(TCollection_ExtendedString('x'))
    r=STEPCAFControl_Reader(); r.SetColorMode(True); r.SetNameMode(True)
    assert r.ReadFile(path)==1 or True
    r.Transfer(doc)
    st=T.ShapeTool_s(doc.Main()); ct=T.ColorTool_s(doc.Main())
    q=Quantity_Color()
    def col(s):
        for k in (XCAFDoc_ColorSurf,XCAFDoc_ColorGen):
            if ct.GetColor(s,k,q): return (q.Red(),q.Green(),q.Blue())
        return None
    cache={}
    def mesh(lab):
        key=lab.Tag(),lab.Depth(),lab.Father().Tag()
        if key in cache: return cache[key]
        s=ST.GetShape_s(lab); base=col(s)
        BRepMesh_IncrementalMesh(s,lin,False,ang,True)
        out=[]; ex=TopExp_Explorer(s,TopAbs_FACE)
        while ex.More():
            f=TopoDS.Face_s(ex.Current()); ex.Next()
            loc=TopLoc_Location(); t=BRep_Tool.Triangulation_s(f,loc)
            if t is None: continue
            tr=loc.Transformation()
            v=np.array([(lambda p:(p.X(),p.Y(),p.Z()))(t.Node(i).Transformed(tr)) for i in range(1,t.NbNodes()+1)],float)
            d=np.array([t.Triangle(i).Get() for i in range(1,t.NbTriangles()+1)],int)-1
            if f.Orientation()==TopAbs_REVERSED: d=d[:,::-1]
            out.append((col(f) or base,v,d))
        cache[key]=out; return out
    res=[]
    def walk(l,names,loc,c0):
        ref=l; n=name(l)
        if ST.IsReference_s(l):
            loc=loc*ST.GetLocation_s(l); ref=TDF_Label(); ST.GetReferredShape_s(l,ref)
        c=col(ST.GetShape_s(l)) or c0
        if ST.IsAssembly_s(ref):
            s=TDF_LabelSequence(); ST.GetComponents_s(ref,s,False)
            for i in range(1,s.Length()+1): walk(s.Value(i),names+[n or name(ref)],loc,c)
        else:
            m=np.array([[loc.Transformation().Value(i,j) for j in range(1,5)] for i in range(1,4)])
            fs=[(k or c,v@m[:,:3].T+m[:,3],d) for k,v,d in mesh(ref)]
            res.append((names+[n+'|'+name(ref)],fs))
    s=TDF_LabelSequence(); st.GetFreeShapes(s)
    for i in range(1,s.Length()+1): walk(s.Value(i),[],TopLoc_Location(),None)
    return res
if __name__=='__main__':
    t=time.time(); R=tess(sys.argv[1],float(sys.argv[2]),float(sys.argv[3]))
    print(len(R),'parts',sum(len(d) for _,f in R for _,_,d in f),'tris',time.time()-t)
    C=collections.Counter()
    for n,f in R:
        for c,v,d in f: C[c and tuple(round(x,2) for x in c)]+=len(d)
    print(C.most_common(20))
    big=sorted(R,key=lambda r:-sum(len(d) for _,_,d in r[1]))[:15]
    for n,f in big+R[:12]:
        V=np.vstack([v for _,v,_ in f]); print(n,sum(len(d) for _,_,d in f),V.min(0).round(1),V.max(0).round(1))
