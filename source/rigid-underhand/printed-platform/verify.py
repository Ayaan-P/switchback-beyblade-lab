"""Actual-tessellation assembly and prescribed-stroke replay.
This checks rigid material intersections; it is not a force/strength simulation.
"""
from pathlib import Path
import importlib.util,sys,json,itertools,math
import numpy as np
import trimesh
import manifold3d as mf
P=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('printed_model',P/'model.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

def mesh(shape):
 vs,fs=shape.tessellate(.01,.06)
 t=trimesh.Trimesh(vertices=[v.toTuple() for v in vs],faces=fs,process=True)
 before=t.volume;t.update_faces(t.nondegenerate_faces());t.remove_unreferenced_vertices()
 assert t.is_watertight,(len(t.faces),t.bounds)
 assert abs(before-t.volume)<1e-6
 s=mf.Manifold(mf.Mesh(np.asarray(t.vertices,dtype=np.float32),np.asarray(t.faces,dtype=np.uint32)))
 assert s.status()==mf.Error.NoError,s.status()
 return s

def run():
 raw=m.parts();p={k:mesh(v) for k,v in raw.items()};fixed=['case-left','case-right','lock-front','lock-back','lock-key']
 phase=180/m.N
 def spin(shape,deg,y=0):return shape.translate((0,-y,0)).rotate((0,0,deg)).translate((0,y,0))
 def keyrot(shape,deg):return shape.translate((-38,0,-25)).rotate((0,deg,0)).translate((38,0,25))
 def posed(x):
  a=x/m.R*180/math.pi
  q=dict(p)
  for k in ['compound','input-shaft']:q[k]=spin(p[k],a)
  for k in ['output','output-shaft']:q[k]=spin(p[k],phase-2*a,m.C)
  q['rack']=p['rack'].translate((x,0,0));return q
 rows=[]
 def check(label,a,b,sa,sb):
  v=abs((sa^sb).volume())
  rows.append(dict(case=label,a=a,b=b,mm3=v))
  return v
 operating=np.linspace(-180,35,87)
 for x in operating:
  q=posed(float(x))
  for a,b in itertools.combinations(q,2):
   if a in fixed and b in fixed:continue
   check(f'stroke {x:.6f}',a,b,q[a],q[b])
  (P/'paths-partial.json').write_text(json.dumps(rows))
 q=posed(-180)
 central=['compound','output','input-shaft','output-shaft']
 for dx in [40,30,20,10,5,2,1,0]:
  for k in central:check(f'gear pack install {dx}',k,'case-left',q[k].translate((dx,0,0)),q['case-left'])
  for side,sign in [('case-left',-1),('case-right',1)]:
   other='case-right' if side=='case-left' else 'case-left'
   moving=q[side].translate((sign*dx,0,0))
   for k in central+[other]:check(f'case closure {dx}',side,k,moving,q[k])
 for dist in [20,15,10,5,2,1,0]:
  for k,sign in [('lock-front',-1),('lock-back',1)]:
   moving=q[k].translate((0,sign*dist,0))
   for k2 in ['case-left','case-right']+central:check(f'hoop install {dist}',k,k2,moving,q[k2])
 flat=keyrot(p['lock-key'],-90)
 for dist in list(range(90,-1,-5)):
  moving=flat.translate((0,-dist,0))
  for k in fixed[:-1]+central:check(f'key feed {dist}','lock-key',k,moving,q[k])
 for a in np.linspace(-90,0,19):
  moving=keyrot(p['lock-key'],float(a))
  for k in fixed[:-1]+central:check(f'key turn {a}','lock-key',k,moving,q[k])
 wrong=abs((p['compound']^p['output']).volume())
 blocked=abs((p['lock-key'].translate((0,-3,0))^p['lock-back']).volume())
 result=dict(operating_poses=len(operating),checks=len(rows),maximum_overlap_mm3=max(r['mm3'] for r in rows),wrong_gear_phase_mm3=wrong,locked_key_withdrawal_mm3=blocked,failed=[r for r in rows if r['mm3']>1e-4],scope='Native generated gear/shaft/case meshes, straight-key surface-start interface. Prescribed rigid paths only; force-driven torque and axial-release evidence are recorded in separate contact-bench and release-bench files. Print fit, strength and physical launch remain unqualified.')
 (P/'paths.json').write_text(json.dumps(rows,indent=2));(P/'verification.json').write_text(json.dumps(result,indent=2))
 print(json.dumps({k:v for k,v in result.items() if k!='failed'},indent=2),flush=True)
 if result['failed']:print(json.dumps(result['failed'][:20],indent=2),flush=True)
 return result
if __name__=='__main__':run()
