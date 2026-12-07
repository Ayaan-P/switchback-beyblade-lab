"""Assembly-path regression on exported meshes. --old is a failing control."""
from pathlib import Path
import runpy,json,sys
import numpy as np
P=Path(__file__).resolve().parent;d=runpy.run_path(str(P/'diagnose_interfaces.py'));c=runpy.run_path(str(P/'coupling_revision.py'));O=P/'detent-candidate';old='--old' in sys.argv;I=O/'nominal-only-before-access-check' if old else O
M=d['manifold'];read=lambda n:M(d['trimesh'].load_mesh(I/(n+'.stl')))
shaft=read('output-shaft-detent');screw=read('printed-coarse-screw');finger=read('spring-finger');angle=c['ANG'];rows=[]
for rise in np.linspace(0,5,41):
    dz=float(rise)*(1 if old else -1)
    s=screw.translate((-2.8,0,0)).rotate((0,0,360*dz)).translate((2.8,0,dz)).rotate((0,0,angle))
    remaining=[shaft] if old else [shaft,finger.rotate((0,0,angle)),finger.rotate((0,0,angle+180))]
    v=sum(abs((q^s).volume()) for q in remaining);rows.append(dict(case='screw helical withdrawal',travel_mm=float(rise),overlap_mm3=v))
if not old:
 for a in [angle,angle+180]:
  for offset in np.linspace(23,0,47):
    f=finger.translate((float(offset),0,0)).rotate((0,0,a));v=abs((shaft^f).volume());rows.append(dict(case='finger radial insertion',angle_deg=a,travel_mm=float(offset),overlap_mm3=v))
report=dict(old_negative_control=old,checks=len(rows),max_overlap_mm3=max(r['overlap_mm3'] for r in rows),failures=[r for r in rows if r['overlap_mm3']>1e-4],rows=rows)
(O/('nominal-only-access-regression.json' if old else 'assembly-access-checks.json')).write_text(json.dumps(report,indent=2));print('ACCESS',report['checks'],'checks; max overlap',report['max_overlap_mm3'],flush=True)
assert not report['failures'],'Assembly/removal path is obstructed'
