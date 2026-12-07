"""Actual exported-mesh probes. Geometric evidence, NOT a force simulation.
Reproducible rack flank boundaries + bayonet withdrawal versus angle.
"""
from pathlib import Path
import sys,json,math,hashlib
import numpy as np
import trimesh
from shapely.geometry import Polygon
from shapely.affinity import rotate,translate
import manifold3d as mf
P=Path(__file__).resolve().parent;BASE=P.parent/'integrated-launcher';OUT=P/'interface-investigation';OUT.mkdir(exist_ok=True)
def read(n):
    t=trimesh.load_mesh(BASE/(n+'.stl'));assert t.is_volume,n;return t
def manifold(t):return mf.Manifold(mf.Mesh(np.ascontiguousarray(t.vertices,dtype=np.float32),np.ascontiguousarray(t.faces,dtype=np.uint32)))
def section(t,z):
    s=t.section(plane_origin=(0,0,z),plane_normal=(0,0,1));assert s is not None
    result=Polygon()
    for points in s.discrete:
        q=Polygon(points[:,:2]);assert q.is_valid
        result=result.symmetric_difference(q)
    assert result.is_valid and result.area>0
    return result

def run():
    names=['rack','input-gear','output-shaft','matched-top','case-left','case-right','case-brake-cover']
    meshes={n:read(n) for n in names}
    rack=section(meshes['rack'],8);gear=section(meshes['input-gear'],8)
    rp=4.5/math.pi*9;rows=[]
    # Sweep actual independent gear phase about expected kinematics. Both
    # contact boundaries are necessary; imposed exact gear motion misses them.
    for growth in [0.,.05,.10,.15]:
        R=rack.buffer(growth,join_style='mitre') if growth else rack
        G=gear.buffer(growth,join_style='mitre') if growth else gear
        for x in np.linspace(0,4.5,19):
            shifted=translate(R,xoff=float(x));nominal=10+x/rp*180/math.pi
            def area(delta):return shifted.intersection(rotate(G,nominal+delta,origin=(0,0))).area
            probes=np.linspace(-4,4,161);clear=[float(a) for a in probes if area(float(a))<1e-5]
            if not clear:
                rows.append(dict(profile_growth_each_mm=growth,stroke_phase_mm=float(x),clear=False,min_probe_overlap_mm2=min(area(float(a)) for a in probes)));continue
            bounds=[]
            for side,seed in [(-1,min(clear)),(1,max(clear))]:
                lo=seed;hi=seed+side*.1
                while area(hi)<1e-5 and abs(hi)<10:hi+=side*.1
                for _ in range(25):
                    mid=(lo+hi)/2
                    if area(mid)<1e-5:lo=mid
                    else:hi=mid
                bounds.append(lo)
            rows.append(dict(profile_growth_each_mm=growth,stroke_phase_mm=float(x),clear=True,negative_flank_boundary_deg=bounds[0],positive_flank_boundary_deg=bounds[1],tangential_backlash_mm=(bounds[1]-bounds[0])*math.pi/180*rp,nominal_overlap_mm2=area(0.)))
    (OUT/'rack-flank-probe.json').write_text(json.dumps(rows,indent=2))
    holder=manifold(meshes['output-shaft']);top=manifold(meshes['matched-top']);retention=[]
    for angle in np.linspace(0,30,61):
        locked=top.rotate((0,0,float(angle)));path=[]
        for drop in np.linspace(0,4,41):path.append(abs((holder^locked.translate((0,0,-float(drop)))).volume()))
        retention.append(dict(angle_deg=float(angle),seated_overlap_mm3=path[0],max_withdrawal_obstruction_mm3=max(path),drop3mm_obstruction_mm3=path[30],first_obstruction_drop_mm=next((i*.1 for i,v in enumerate(path) if v>1e-3),None)))
    (OUT/'hook-angle-withdrawal-probe.json').write_text(json.dumps(retention,indent=2))
    summary=dict(source_SHA256={n:hashlib.sha256((BASE/(n+'.stl')).read_bytes()).hexdigest() for n in names},rack=[dict(profile_growth_each_mm=g,phases=sum(r['profile_growth_each_mm']==g for r in rows),blocked_phases=sum(r['profile_growth_each_mm']==g and not r['clear'] for r in rows),minimum_backlash_mm=min((r['tangential_backlash_mm'] for r in rows if r['profile_growth_each_mm']==g and r['clear']),default=None)) for g in [0,.05,.10,.15]],hook=dict(axially_unretained_angles_deg=[r['angle_deg'] for r in retention if r['max_withdrawal_obstruction_mm3']<1e-3],locked_angle_control=retention[-1]),scope='Actual mesh cross-section flank boundaries and sampled rigid hook withdrawal. Profile growth is an explicit sensitivity, not measured print error. No force, elastic stability, handling detent or release-under-spin claim.')
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2),flush=True)
if __name__=='__main__':run()
