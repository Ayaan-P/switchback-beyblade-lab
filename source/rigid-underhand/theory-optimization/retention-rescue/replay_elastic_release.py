"""Replay SOLVED 3D elastic fields against actual fixed assembly and Bey.
No prescribed cantilever displacement. Bonded root is excluded only because
its actual unchanged geometry already passes nominal/access regressions.
"""
from pathlib import Path
import os,sys,json,runpy
for k in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS']:os.environ[k]='1'
import numpy as np
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P/'fem-vendor'))
from skfem import MeshTet,Basis,ElementTetP2
c=runpy.run_path(str(P/'coupling_revision.py'));d=runpy.run_path(str(P/'diagnose_interfaces.py'));mf=d['mf'];trimesh=d['trimesh'];O=P/'spring-fem/actual-spring/0.45'
z=np.load(O/'unit-solutions.npz');report=json.loads((O/'report.json').read_text());C=np.array(report['toe_compliance_mm_per_N_at_E1'])
mesh=MeshTet(z['mesh_p'],z['mesh_t']);b=Basis(mesh,ElementTetP2());V=b.doflocs.T;edge={tuple(sorted(q)):int(b.edge_dofs[0,j]) for j,q in enumerate(mesh.edges.T)};faces=[]
for a,bb,cc in mesh.facets[:,mesh.boundary_facets()].T:
 ab=edge[tuple(sorted((a,bb)))];bc=edge[tuple(sorted((bb,cc)))];ac=edge[tuple(sorted((a,cc)))];faces.extend([(a,ab,ac),(ab,bb,bc),(ac,bc,cc),(ab,bc,ac)])
t=trimesh.Trimesh(V,np.array(faces),process=False);t.fix_normals();assert t.is_volume,'FE surface not a closed volume';F=t.faces
read=lambda n:d['manifold'](trimesh.load_mesh(P/'detent-candidate'/(n+'.stl')))
shaft=read('output-shaft-detent');bey=d['manifold'](d['read']('matched-top')).translate((0,0,-c['FORK_DROP']))
fixedroot=mf.Manifold.cube((5.1,6.,80.)).translate((.4,-3.,-40.))
cl=runpy.run_path(str(P/'clamp_revision.py'));end=cl['g'].r.END
fixed={'shaft':shaft,**{n:d['manifold'](d['read'](n)).translate((0,-end,0)) for n in ['case-left','case-right','case-brake-cover']}}
cm=lambda n:d['manifold'](trimesh.load_mesh(P/'clamp-candidate'/(n+'.stl')))
fixed['front-frame']=cm('end-frame').translate((0,cl['FRONT']-end,0));fixed['back-frame']=cm('end-frame').mirror((0,1,0)).translate((0,cl['BACK']-end,0))
for i,(x,zz) in enumerate(cl['RODS']):
 fixed[f'rod{i}']=cm('tension-rod').translate((x,-end,zz));fixed[f'nut{i}']=cm('printed-nut').rotate((-90,0,0)).translate((x,cl['B']-end,zz))
rows=[];floor=[];low_lift_controls=[];cache={};contact_paths=[]
for slope in [-1.2,-.85,0.,.85,1.2]:
 unit=z['u_z']+slope*z['u_y'];unitV=np.column_stack([unit[z['component'+str(j)]] for j in range(3)])
 mask=(abs(V[:,2]+7)<1e-5)&(V[:,0]<6)&(V[:,1]>3.1)
 floor.append(dict(slope=slope,min_floor_z_change_mm=float((.9/(C[1,1]+slope*C[1,0])*unitV[mask,2]).min())))
 for delta in np.linspace(0,.9,19):
  moved=V+float(delta)/(C[1,1]+slope*C[1,0])*unitV
  M=d['manifold'](trimesh.Trimesh(moved,F,process=False))-fixedroot
  cache[round(float(delta),3)]=[M.rotate((0,0,a)) for a in [c['ANG'],c['ANG']+180]]
  for a in [c['ANG'],c['ANG']+180]:
   A=M.rotate((0,0,a))
   for n,B in fixed.items():
    v=abs((A^B).volume())
    if v>1e-4:rows.append(dict(slope=slope,delta_mm=float(delta),finger_angle=a,against=n,overlap_mm3=v,overlap_bounds=(A^B).bounding_box()))
  if delta in [0.,.9]:
   trimesh.Trimesh(moved,F,process=False).export(O/f'deformed-slope-{slope}-lift-{delta:.2f}.stl')
 # Contact-following capacity path. Find the first admissible solved
 # field on a 0.05mm lift grid; keep the lower colliding pose as a control.
 def needed(B):
  keys=sorted(cache)
  def clear(k):return sum(abs((A^B).volume()) for A in cache[keys[k]])<2e-4
  if clear(0):return 0.
  if not clear(len(keys)-1):return None
  lo=0;hi=len(keys)-1
  while hi-lo>1:
   mid=(lo+hi)//2
   if clear(mid):hi=mid
   else:lo=mid
  return keys[hi]
 def record(phase,angle,drop,B):
  lift=needed(B)
  if lift is None:rows.append(dict(against='contact-following path',slope=slope,phase=phase,angle=angle,drop_mm=drop));return
  q=lift/(C[1,1]+slope*C[1,0]);energy=2500*q*q*(C[1,1]+2*slope*C[1,0]+slope*slope*C[0,0])/1000
  contact_paths.append(dict(slope=slope,phase=phase,angle_deg=angle,drop_mm=drop,required_mean_lift_mm=lift,two_finger_elastic_energy_J_at_E2500=energy))
 for drop in [0.,.25106492042541495]:
  for angle in np.linspace(30,0,31):record('unclock',float(angle),drop,bey.rotate((0,0,float(angle))).translate((0,0,-drop)))
 for drop in np.linspace(0,12,49):
  B=bey.translate((0,0,-float(drop)));record('axial departure',0.,float(drop),B)
  for name,A in fixed.items():
   v=abs((A^B).volume())
   if v>1e-4:rows.append(dict(against=name,phase='axial Bey departure',drop_mm=float(drop),overlap_mm3=v))
 # Does a solved lifted state clear the actual unclocking/withdrawal path?
 for delta in [.7,.9]:
  moved=V+delta/(C[1,1]+slope*C[1,0])*unitV;M=d['manifold'](trimesh.Trimesh(moved,F,process=False))-fixedroot
  for angle in np.linspace(30,0,31):
   B=bey.rotate((0,0,float(angle)))
   for a in [c['ANG'],c['ANG']+180]:
    v=abs((M.rotate((0,0,a))^B).volume())
    if v>1e-4:
     row=dict(slope=slope,delta_mm=delta,unclock_deg=float(angle),against='Bey',overlap_mm3=v,overlap_bounds=(M.rotate((0,0,a))^B).bounding_box())
     (low_lift_controls if delta==.7 else rows).append(row)
out=dict(failures=rows,contact_following_paths=contact_paths,max_required_mean_lift_mm=max(x['required_mean_lift_mm'] for x in contact_paths),max_two_finger_elastic_energy_J_at_E2500=max(x['two_finger_elastic_energy_J_at_E2500'] for x in contact_paths),insufficient_0p7mm_lift_controls=low_lift_controls,floor=floor,scope='Replayed equilibrium fields from quadratic-tet linear isotropic FEA. No transient contact/friction or fatigue acceptance; fixed root verified separately.')
(P/'detent-candidate/elastic-replay.json').write_text(json.dumps(out,indent=2));print(json.dumps(dict(failures=len(rows),first_failures=rows[:12],floor=floor),indent=2))
assert not rows,'Elastic assembly/release capacity path failed'
assert len(contact_paths)==5*(2*31+49),'Contact path enumeration incomplete'
