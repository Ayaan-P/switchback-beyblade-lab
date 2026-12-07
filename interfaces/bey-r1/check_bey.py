"""Check a candidate Bey against the published bey-r1 geometry contract.
Usage: python check_bey.py candidate.stl [--json report.json]
Geometry checks only: not strength, balance, print-fit or release dynamics.
"""
from pathlib import Path
import argparse,json,math
import numpy as np,trimesh,manifold3d as mf
K=Path(__file__).resolve().parent;ROOT=K.parents[1];C=json.loads((K/'interface.json').read_text());BASE=ROOT/'source/rigid-underhand/theory-optimization/integrated-launcher'
def load(p):
 if str(p).lower().endswith('.step') or str(p).lower().endswith('.stp'):
  import cadquery as cq
  s=cq.importers.importStep(str(p)).val();assert s.isValid() and len(s.Solids())==1,'Invalid or disconnected STEP';vs,fs=s.tessellate(.01,.06);t=trimesh.Trimesh([v.toTuple() for v in vs],fs,process=True)
 else:t=trimesh.load_mesh(p)
 assert t.is_volume,'Candidate must be a watertight, consistently wound volume'
 assert sum(part.volume>1e-6 for part in t.split())==1,'Multiple disconnected material bodies'
 return t

def M(t):return mf.Manifold(mf.Mesh(np.ascontiguousarray(t.vertices,dtype=np.float32),np.ascontiguousarray(t.faces,dtype=np.uint32)))
def run(path):
 t=load(path);b=M(t);ref=M(load(K/'reference-bey.stl'));env=M(load(K/'protected-envelope.stl'));x=b^env;y=ref^env;diff=abs((x-y).volume())+abs((y-x).volume());fail=[];checks=0
 if diff>.01:fail.append(dict(case='protected hub material/void changed',difference_mm3=diff))
 rows=[];housing={n:M(load(BASE/(n+'.stl'))).translate((0,-C['output_axis_launcher_y_mm'],0)) for n in ['case-left','case-right','case-brake-cover']}
 for label,file,offset in [('legacy','legacy-holder.stl',0.),('repair-preview','output-shaft-detent.stl',C['repair_holder_bey_z_offset_mm'])]:
  holder=M(load(K/file));B=b.translate((0,0,offset))
  for dz in np.linspace(-25,0,51):rows.append(dict(holder=label,case='axial loading',position=float(dz),overlap_mm3=abs((holder^B.translate((0,0,float(dz)))).volume())))
  for a in np.linspace(0,30,61):rows.append(dict(holder=label,case='twist',position=float(a),overlap_mm3=abs((holder^B.rotate((0,0,float(a)))).volume())))
  held=abs((holder^B.rotate((0,0,30)).translate((0,0,-3))).volume());stop=abs((holder^B.rotate((0,0,45))).volume())
  if held<1:fail.append(dict(holder=label,case='no axial retention control',overlap_mm3=held))
  if stop<1:fail.append(dict(holder=label,case='no torque-stop control',overlap_mm3=stop))
  for angle in np.linspace(0,360,25):
   R=B.rotate((0,0,float(angle)))
   for name,body in housing.items():
    rows.append(dict(holder=label,case='housing rotation '+name,position=float(angle),overlap_mm3=abs((body^R).volume())))
 # The new holder's fingers intentionally flex while clocking. Check final
 # seated/hanging index geometry, never claim a rigid unclocking pass.
 finger=M(load(K/'spring-finger.stl'));B=b.translate((0,0,C['repair_holder_bey_z_offset_mm']))
 for drop in [0.,.25106492042541495,.35]:
  seated=sum(abs((finger.rotate((0,0,a))^B.rotate((0,0,30)).translate((0,0,-drop))).volume()) for a in C['detent_angles_deg']);reverse=sum(abs((finger.rotate((0,0,a))^B.rotate((0,0,27)).translate((0,0,-drop))).volume()) for a in C['detent_angles_deg'])
  if seated>1e-4 or reverse<.001:fail.append(dict(case='preview hanging detent',drop_mm=drop,seated_overlap_mm3=seated,reverse_obstruction_mm3=reverse))
 fail.extend(r for r in rows if r['overlap_mm3']>1e-4);checks=len(rows)+1+2*2+len([0.,.25106492042541495,.35])
 props=dict(mass_g_at_assumed_density_1p27=float(t.volume*.00127),polar_inertia_kg_m2=float(t.moment_inertia[2,2]*1.27e-12),centre_of_mass_mm=t.center_mass.tolist(),bounds_mm=t.bounds.tolist());warnings=[]
 if props['polar_inertia_kg_m2']>C['reference_properties']['polar_inertia_kg_m2']:warnings.append('Inertia exceeds the reference; no corresponding launcher load/energy/release qualification is established.')
 return dict(interface='bey-r1',passed=not fail,checks=checks,protected_difference_mm3=diff,failures=fail,properties=props,warnings=warnings,scope='Protected material/void, loading/twist, geometric retention/drive stops, housing rotation and preview seated/hanging detent. Not strength, fatigue, brake dynamics or physical fit qualification.')
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('candidate',type=Path);p.add_argument('--json',type=Path);a=p.parse_args();r=run(a.candidate)
 if a.json:a.json.write_text(json.dumps(r,indent=2))
 print(json.dumps(r,indent=2));raise SystemExit(0 if r['passed'] else 1)
