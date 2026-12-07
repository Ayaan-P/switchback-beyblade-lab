"""Actual-mesh clamp assembly, retention, and thread-service regressions."""
from pathlib import Path
import runpy,json,itertools
import numpy as np
P=Path(__file__).resolve().parent;c=runpy.run_path(str(P/'clamp_revision.py'));d=runpy.run_path(str(P/'diagnose_interfaces.py'));mf=d['mf'];O=P/'clamp-candidate'
read=lambda n:d['manifold'](d['trimesh'].load_mesh(O/(n+'.stl')))
def run():
 cap=read('end-frame');rod=read('tension-rod');nut=read('printed-nut');F=c['FRONT'];B=c['BACK'];N=c['B']
 front=cap.translate((0,F,0));back=cap.mirror((0,1,0)).translate((0,B,0))
 parts={'front-frame':front,'back-frame':back}
 for i,(x,z) in enumerate(c['RODS']):parts[f'rod{i}']=rod.translate((x,0,z));parts[f'nut{i}']=nut.rotate((-90,0,0)).translate((x,N,z))
 fixed={n:d['manifold'](d['read'](n)) for n in ['case-left','case-right','case-brake-cover']}
 rows=[];contact_rounding=[]
 def check(case,a,b,A,B):
    aa=A.bounding_box();bb=B.bounding_box();v=0.
    if all(aa[i+3]>=bb[i] and bb[i+3]>=aa[i] for i in range(3)):v=abs((A^B).volume())
    row=dict(case=case,a=a,b=b,overlap_mm3=v)
    # The designed rear end-face contact is transformed from local Y=0;
    # original binary-STL case ends were independently float32-quantized.
    # Accept ONLY a tiny raw volume which disappears on <=2 float32 ULPs
    # of outward axial separation. Retain raw evidence; no tolerance blanket.
    if v>1e-4 and v<1e-3 and a=='back-frame' and b.startswith('case'):
        ulp=float(np.spacing(np.float32(c['BACK'])))
        plane_error=bb[4]-c['BACK']
        separated=abs((A.translate((0,2*ulp,0))^B).volume())
        if 0<=plane_error<=2*ulp and separated<1e-6:
            row['surface_contact_float32_rounding']=dict(source_end_plane_error_mm=plane_error,two_ULP_separation_mm=2*ulp,separated_overlap_mm3=separated)
            contact_rounding.append(row.copy())
    rows.append(row);return v
 for (a,A),(b,Bb) in itertools.combinations(parts.items(),2):check('installed',a,b,A,Bb)
 for a,A in parts.items():
  for b,Bb in fixed.items():check('installed',a,b,A,Bb)
 for dist in np.linspace(35,0,36):
  for a,sign in [('front-frame',-1),('back-frame',1)]:
   A=parts[a].translate((0,sign*float(dist),0))
   for b,Bb in fixed.items():check('frame installation',a,b,A,Bb)
 # Nuts unscrew toward the rear. Rod remains fixed, actual pitch advances.
 for i,(x,z) in enumerate(c['RODS']):
  for travel in np.linspace(0,20,81):
   Q=nut.rotate((0,0,360*float(travel)/c['PITCH'])).rotate((-90,0,0)).translate((x,N+float(travel),z))
   for b,Bb in parts.items():
    if b!=f'nut{i}':check('helical nut removal',f'nut{i}',b,Q,Bb)
 # With nuts off, slide each rod OUT through the front frame (not a teleport).
 for i,(x,z) in enumerate(c['RODS']):
  for dy in np.linspace(0,-230,116):
   A=parts[f'rod{i}'].translate((0,float(dy),0))
   for b in ['front-frame','back-frame']:check('rod withdrawal',f'rod{i}',b,A,parts[b])
   for b,Bb in fixed.items():check('rod withdrawal',f'rod{i}',b,A,Bb)
 controls={}
 for a,A in fixed.items():
  for axis in [0,1,2]:
   for sign in [-1,1]:
    q=[0.,0.,0.];q[axis]=sign*(.4 if axis==1 else 1.0)
    controls[f'{a}_separation_{axis}_{sign}']=sum(abs((A.translate(q)^p).volume()) for n,p in list(parts.items())+list(fixed.items()) if n.endswith('frame') or (n.startswith('case') and n!=a))
 failures=[r for r in rows if r['overlap_mm3']>1e-4 and 'surface_contact_float32_rounding' not in r]
 report=dict(checks=len(rows),explicit_surface_contact_rounding=contact_rounding,max_overlap_mm3=max(r['overlap_mm3'] for r in rows),failures=failures,retention_controls=controls,scope='Actual exported-mesh operating fit and assembly/service paths; rigid obstruction controls, NOT loaded frame/rod/thread certification. Printed fit, preload, vibration, creep, printability and pull-force verification remain outstanding.')
 (O/'checks.json').write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items() if k!='failures'},indent=2));print('FAILURES',json.dumps(failures[:12],indent=2),flush=True)
 assert not failures,'Frame/thread/path interference'
 assert min(controls.values())>1e-3,'Some case degree of freedom is not captured'
if __name__=='__main__':run()
