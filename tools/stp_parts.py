"""STEP アセンブリの部品ごとのバウンディングボックスを一覧表示する（URDF の寸法拾い用）。

  python3 -m venv ~/.venvs/cad && ~/.venvs/cad/bin/pip install cadquery-ocp
  ~/.venvs/cad/bin/python tools/stp_parts.py material/仮置き_0.stp

単位は mm（CAD の座標系そのまま）。URDF への変換式は chair_description/urdf/chair.urdf.xacro の先頭に書いてある。
"""
import sys
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.TopLoc import TopLoc_Location
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

doc = TDocStd_Document(TCollection_ExtendedString("doc"))
r = STEPCAFControl_Reader(); r.SetNameMode(True)
r.ReadFile(sys.argv[1]); r.Transfer(doc)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

def name(l):
    a = TDataStd_Name()
    return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), a) else "?"

def bbox(s):
    b = Bnd_Box(); BRepBndLib.Add_s(s, b); return b.Get()

rows=[]
def walk(label, loc, depth):
    shape_label = label
    if st.IsReference_s(label):
        ref = TDF_Label(); st.GetReferredShape_s(label, ref)
        loc = loc.Multiplied(st.GetLocation_s(label)); shape_label = ref
    nm = name(shape_label)
    if st.IsAssembly_s(shape_label):
        ch = TDF_LabelSequence(); st.GetComponents_s(shape_label, ch)
        for i in range(1, ch.Length()+1): walk(ch.Value(i), loc, depth+1)
    else:
        s = st.GetShape_s(shape_label).Moved(loc)
        b = Bnd_Box(); BRepBndLib.Add_s(s, b)
        if b.IsVoid(): return
        x0,y0,z0,x1,y1,z1 = b.Get()
        p = GProp_GProps(); BRepGProp.VolumeProperties_s(s, p)
        rows.append((nm, x0,y0,z0,x1,y1,z1, p.Mass()))

top = TDF_LabelSequence(); st.GetFreeShapes(top)
for i in range(1, top.Length()+1): walk(top.Value(i), TopLoc_Location(), 0)
X0=min(r[1] for r in rows);Y0=min(r[2] for r in rows);Z0=min(r[3] for r in rows)
X1=max(r[4] for r in rows);Y1=max(r[5] for r in rows);Z1=max(r[6] for r in rows)
print(f"ALL bbox x[{X0:.0f},{X1:.0f}] y[{Y0:.0f},{Y1:.0f}] z[{Z0:.0f},{Z1:.0f}] mm  parts={len(rows)}")
for nm,x0,y0,z0,x1,y1,z1,v in sorted(rows, key=lambda r:r[0]):
    print(f"{nm[:34]:34s} x[{x0:7.0f},{x1:7.0f}] y[{y0:7.0f},{y1:7.0f}] z[{z0:7.0f},{z1:7.0f}] vol={v/1e3:9.1f}cm3")
