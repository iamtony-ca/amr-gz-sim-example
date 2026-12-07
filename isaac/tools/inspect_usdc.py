import sys
from pxr import Usd, UsdGeom
for f in sys.argv[1:]:
    st = Usd.Stage.Open(f)
    print(f, 'defaultPrim', st.GetDefaultPrim().GetPath() if st.GetDefaultPrim() else None, 'mpu', UsdGeom.GetStageMetersPerUnit(st), 'up', UsdGeom.GetStageUpAxis(st))
    n=0; tri=0
    for p in st.Traverse():
        if n<12: print('  ', p.GetPath(), p.GetTypeName(), [str(o) for o in UsdGeom.Xformable(p).GetOrderedXformOps()] if p.IsA(UsdGeom.Xformable) else '')
        n+=1
        if p.IsA(UsdGeom.Mesh):
            c = UsdGeom.Mesh(p).GetFaceVertexCountsAttr().Get(); tri += sum(k-2 for k in c)
    print('  prims', n, 'tris', tri)
