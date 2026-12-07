import sys
from isaacsim import SimulationApp
_app = SimulationApp({'headless': True})
from pxr import Usd, UsdGeom, UsdPhysics
st = Usd.Stage.Open(sys.argv[1])
st.GetDefaultPrim().GetVariantSets().GetVariantSet("Physics").SetVariantSelection("physx")
c = UsdGeom.XformCache()
for p in st.Traverse():
    apis = [str(a) for a in p.GetAppliedSchemas()]
    t = p.GetTypeName()
    if t in ("Cube", "Cylinder", "Sphere", "Mesh") or apis:
        m = c.GetLocalToWorldTransform(p)
        ex = ""
        if t == "Cube": ex = f"size={p.GetAttribute('size').Get()}"
        if t in ("Cylinder", "Sphere"): ex = f"r={p.GetAttribute('radius').Get()} h={p.GetAttribute('height').Get() if t=='Cylinder' else ''} axis={p.GetAttribute('axis').Get() if t=='Cylinder' else ''}"
        sc = [op.Get() for op in UsdGeom.Xformable(p).GetOrderedXformOps() if op.GetOpType()==UsdGeom.XformOp.TypeScale] if p.IsA(UsdGeom.Xformable) else []
        print(p.GetPath(), t, apis, "T=", tuple(round(v,4) for v in m.ExtractTranslation()), ex, "scale", sc, "purpose", UsdGeom.Imageable(p).GetPurposeAttr().Get() if p.IsA(UsdGeom.Imageable) else "")

_app.close()
