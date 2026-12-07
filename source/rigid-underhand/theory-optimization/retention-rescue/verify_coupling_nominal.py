"""Nominal assembly + hanging-state geometry, no imposed leaf deformation."""
from pathlib import Path
import runpy,json,itertools,hashlib
P=Path(__file__).resolve().parent;c=runpy.run_path(str(P/'coupling_revision.py'));d=runpy.run_path(str(P/'diagnose_interfaces.py'));O=P/'detent-candidate';M=d['manifold'];read=lambda n:M(d['trimesh'].load_mesh(O/(n+'.stl')))
shaft=read('output-shaft-detent');finger=read('spring-finger');screw=read('printed-coarse-screw');parts={'shaft':shaft}
for i,a in enumerate([c['ANG'],c['ANG']+180]):parts[f'finger{i}']=finger.rotate((0,0,a));parts[f'screw{i}']=screw.rotate((0,0,a))
bey=M(d['read']('matched-top')).translate((0,0,-c['FORK_DROP']));rows=[]
for (a,A),(b,B) in itertools.combinations(parts.items(),2):rows.append(dict(a=a,b=b,overlap_mm3=abs((A^B).volume())))
for name,A in parts.items():rows.append(dict(a=name,b='Bey at 30deg seated',overlap_mm3=abs((A^bey.rotate((0,0,30))).volume())))
lo=0.;hi=.6
for _ in range(22):
 z=(lo+hi)/2
 if abs((shaft^bey.rotate((0,0,30)).translate((0,0,-z))).volume())<1e-4:lo=z
 else:hi=z
hang=[]
for drop in [0.,.1,.2,lo,.35]:
 hang.append(dict(drop_mm=drop,seated_index_overlap_mm3=sum(abs((parts[f'finger{i}']^bey.rotate((0,0,30)).translate((0,0,-drop))).volume()) for i in range(2)),reverse_27deg_obstruction_mm3=sum(abs((parts[f'finger{i}']^bey.rotate((0,0,27)).translate((0,0,-drop))).volume()) for i in range(2))))
failures=[r for r in rows if r['overlap_mm3']>1e-4];report=dict(source_SHA256=hashlib.sha256((P/'coupling_revision.py').read_bytes()).hexdigest(),checks=len(rows),failures=failures,axial_seating_clearance_mm=lo,hanging_controls=hang,scope='Actual exported-mesh nominal assembly and index obstruction at actual gravity take-up. No prescribed flexible release is accepted here; requires structural/contact solution.')
(O/'nominal-hanging-checks.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),flush=True)
assert not failures,'Nominal body interference'
assert all(r['seated_index_overlap_mm3']<1e-4 and r['reverse_27deg_obstruction_mm3']>.001 for r in hang),'Hanging state loses index'
