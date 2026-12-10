import bpy
from math import isfinite

def dump_active_curve_surface():
    ob = bpy.context.object
    if not ob or ob.type not in {'CURVE', 'SURFACE'}:
        print("[Diag] Select a CURVE or SURFACE object. Current:", ob and ob.type)
        return
    cu = ob.data
    print(f"[Diag] Object={ob.name} type={ob.type} Data={cu.name}")
    print(f"[Diag] splines={len(cu.splines)} dim={cu.dimensions}")
    for si, sp in enumerate(cu.splines):
        print(f"\n[Diag][Spline {si}] type={sp.type} pntsu={sp.point_count_u} pntsv={getattr(sp,'point_count_v',1)} orderu={getattr(sp,'order_u',None)} orderv={getattr(sp,'order_v',None)}")
        # Flags
        for key in ("use_cyclic_u","use_cyclic_v","use_endpoint_u","use_endpoint_v","use_bezier_u","use_bezier_v","use_smooth"):
            if hasattr(sp, key):
                print(f"  - {key} = {getattr(sp,key)}")
        # Resolution
        for key in ("resolution_u","resolution_v"):
            if hasattr(sp, key):
                print(f"  - {key} = {getattr(sp,key)}")
        # Knots (head/tail preview)
        for axis in ("u","v"):
            kname = f"knots_{axis}"
            if hasattr(sp, kname):
                kv = list(getattr(sp, kname))
                head = kv[:min(6,len(kv))]
                tail = kv[max(0,len(kv)-6):] if len(kv)>12 else []
                print(f"  - {kname} (len={len(kv)}): head={head}{' ... tail='+str(tail) if tail else ''}")
        # Weights sample
        w = []
        if sp.type == 'NURBS':
            pts = getattr(sp, 'points', [])
            for idx in range(min(8, len(pts))):
                wv = float(pts[idx].weight)
                w.append(round(wv, 6) if isfinite(wv) else wv)
            print(f"  - weights[0:{len(w)}] = {w}")
    print("\n[Diag] Done.")

if __name__ == "__main__":
    dump_active_curve_surface()

