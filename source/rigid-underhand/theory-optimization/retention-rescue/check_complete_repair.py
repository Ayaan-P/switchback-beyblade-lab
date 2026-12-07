"""Whole retrofit moving-part clearance and explicit load-bound supplement."""
from pathlib import Path
import runpy,json,math
import numpy as np
P=Path(__file__).resolve().parent;c=runpy.run_path(str(P/'clamp_revision.py'));d=runpy.run_path(str(P/'diagnose_interfaces.py'));h=runpy.run_path(str(P/'coupling_revision.py'));M=d['manifold'];mf=d['mf'];tm=d['trimesh'];g=c['g'];end=g.r.END
read=lambda folder,n:M(tm.load_mesh(P/folder/(n+'.stl')))
cap=read('clamp-candidate','end-frame');fixed={'front':cap.translate((0,c['FRONT'],0)),'back':cap.mirror((0,1,0)).translate((0,c['BACK'],0))}
for i,(x,z) in enumerate(c['RODS']):fixed[f'rod{i}']=read('clamp-candidate','tension-rod').translate((x,0,z));fixed[f'nut{i}']=read('clamp-candidate','printed-nut').rotate((-90,0,0)).translate((x,c['B'],z))
rows=[]
def check(label,A):
 for n,B in fixed.items():
  v=abs((A^B).volume());rows.append(dict(part=label,against=n,overlap_mm3=v))
for a in np.linspace(0,360,13):
 for n in ['input-gear','input-shaft','middle-gear','middle-shaft','output-gear']:
  mid=n.startswith('middle');out=n.startswith('output');angle=g.r.n1*g.r.n2/324*a if out else -g.r.n1/18*a if mid else a;yy=end if out else g.r.C1 if mid else 0.
  check(f'{n} phase {a}',M(d['read'](n)).rotate((0,0,float(angle))).translate((0,yy,0)))
 for n in ['output-shaft-detent','spring-finger','printed-coarse-screw']:
  out=g.r.n1*g.r.n2/324*a
  for ang in [0.] if n.startswith('output') else [h['ANG'],h['ANG']+180]:check(f'{n} phase {a}',read('detent-candidate',n).rotate((0,0,float(ang+out))).translate((0,end,0)))
check('existing rack',M(d['read']('rack')));check('brake shoe',M(d['read']('brake-shoe')))
for dx in np.linspace(0,17,35):check(f'brake cam {dx}',M(d['read']('brake-cam')).translate((float(dx),0,0)))
# Independent native exact-solids contact check for the STL ULP exception.
cq=g.cq;fc=cq.importers.importStep(str(P/'clamp-candidate/end-frame.step')).val();native=[]
for name,capshape in [('front',fc.translate((0,c['FRONT'],0))),('back',fc.mirror('XZ').translate((0,c['BACK'],0)))]:
 for case in ['case-left','case-right','case-brake-cover']:
  body=cq.importers.importStep(str(P.parent/'integrated-launcher'/(case+'.step'))).val();v=capshape.intersect(body).Volume();native.append(dict(frame=name,case=case,overlap_mm3=v));assert v<1e-6
# Engineering bounds, explicitly NOT a whole-frame structural qualification.
base=json.loads((P/'clamp-candidate/parts.json').read_text())['frame_bound'];I=base['channel_I_mm4'];E=1000.;L=46.;F=75.;delta=F*L**3/(48*E*I);stress=base['root_stress_MPa_including_K1p5']*F/base['axial_point_load_N'];neckL=19.;neckI=14*16**3/12;neckdelta=50*neckL**3/(3*E*neckI)
rodL=c['B']-c['A'];rodarea=math.pi*3**2;bounds=dict(assumed_total_preload_N=150,assumed_bay_point_load_N=F,bay_span_mm=L,bay_deflection_mm_at_E1000=delta,bay_stress_MPa_with_K1p5=stress,centre_neck_tip_deflection_mm_at_50N=neckdelta,centre_neck_root_stress_MPa_with_K1p5=1.5*50*neckL*8/neckI,rod_nominal_tensile_stress_MPa_at_50N=50/rodarea,rod_axial_extension_mm_at_50N_E1000=50*rodL/(E*rodarea),rod_extension_change_mm_per_10N_imbalance=10*rodL/(E*rodarea),scope='Ideal 46mm beam bays + cantilever neck + axial rod bounds. Not a 3D frame/contact/preload solution, material allowables or proof of loaded journal alignment. Three-point preload must be balanced; material and printed stiffness unmeasured.')
fail=[r for r in rows if r['overlap_mm3']>1e-4];out=dict(checks=len(rows),failures=fail,native_end_face_contacts=native,structural_bounds=bounds)
(P/'whole-retrofit-checks.json').write_text(json.dumps(out,indent=2));print(json.dumps(dict(checks=len(rows),failures=fail[:6],bounds=bounds),indent=2));assert not fail,'Retrofit interferes with existing moving parts'
