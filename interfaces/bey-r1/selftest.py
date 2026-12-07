"""Executable positive/negative controls; no printed test pieces."""
from pathlib import Path
import sys,tempfile,json
K=Path(__file__).resolve().parent;sys.path.insert(0,str(K));import check_bey as q
import trimesh
reference=q.load(K/'reference-bey.stl');rows=[]
r=q.run(K/'reference-bey.stl');assert r['passed'];(K/'reference-check.json').write_text(json.dumps(r,indent=2));rows.append(dict(case='unchanged reference',expected_pass=True,actual_pass=r['passed'],checks=r['checks']))
with tempfile.TemporaryDirectory(prefix='bey-r1-') as temp:
 p=Path(temp)/'candidate.stl';bad=reference.copy();bad.apply_translation((1,0,0));bad.export(p);r=q.run(p);assert not r['passed'] and r['protected_difference_mm3']>.01;rows.append(dict(case='1mm datum error rejected',expected_pass=False,actual_pass=r['passed']))
 plug=q.mf.Manifold.cylinder(2.,12.,12.,circular_segments=120).translate((0,0,-12.));filled=q.M(reference)+plug;z=filled.to_mesh();trimesh.Trimesh(z.vert_properties[:,:3],z.tri_verts,process=True).export(p);r=q.run(p);assert not r['passed'] and r['protected_difference_mm3']>.01;rows.append(dict(case='filled central socket rejected',expected_pass=False,actual_pass=r['passed']))
(K/'checker-selftest.json').write_text(json.dumps(dict(passed=True,cases=rows),indent=2));print(json.dumps(rows,indent=2))
