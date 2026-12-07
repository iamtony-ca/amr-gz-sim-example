"""Semantic diff of two exported stages (run_fleet --dump-stage): every prim under /World and /Render* with its type,
applied schemas, attribute values and relationship targets. Instancing prototypes (Flattened_Prototype_N) are compared
by content, independent of their numbering.  usage: $PXR_PY tools/stage_diff.py a.usda b.usda"""
import re
import sys

from pxr import Usd


def proto_key(st):
    """map Flattened_Prototype_N -> stable signature (sorted descendant paths + attribute values)."""
    keys = {}
    for p in st.GetPseudoRoot().GetChildren():
        if p.GetName().startswith("Flattened_Prototype"):
            sig = []
            for d in Usd.PrimRange(p):
                rel = str(d.GetPath())[len(str(p.GetPath())):]
                sig.append((rel, d.GetTypeName(), tuple(sorted((a.GetName(), str(a.Get())) for a in d.GetAttributes()))))
            keys[p.GetName()] = str(hash(tuple(sorted(sig))))
    return keys


def dump(path):
    st = Usd.Stage.Open(path)
    pk = proto_key(st)
    norm = lambda s: re.sub(r"Flattened_Prototype_\d+", lambda m: "PROTO_" + pk.get(m.group(0), m.group(0)), s)
    out = {}
    for p in st.Traverse():
        if p.GetName().startswith("Flattened_Prototype") or str(p.GetPath()).startswith("/Flattened_Prototype"):
            continue
        d = {"type": p.GetTypeName(), "api": tuple(p.GetAppliedSchemas())}
        for a in p.GetAttributes():
            d["a:" + a.GetName()] = norm(str(a.Get()))
        for r in p.GetRelationships():
            d["r:" + r.GetName()] = norm(str(r.GetTargets()))
        out[norm(str(p.GetPath()))] = d
    return out, sorted(pk.values())


a, pa = dump(sys.argv[1])
b, pb = dump(sys.argv[2])
nd = 0
for k in sorted(set(a) | set(b)):
    if a.get(k) != b.get(k):
        nd += 1
        if nd <= 20:
            da, db = a.get(k) or {}, b.get(k) or {}
            print("DIFF", k, {x: (da.get(x), db.get(x)) for x in set(da) | set(db) if da.get(x) != db.get(x)})
print(f"prims {len(a)} vs {len(b)}, differing prims {nd}, prototypes equal {pa == pb}")
