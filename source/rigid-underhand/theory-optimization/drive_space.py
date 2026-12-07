"""CAD-inertia drive comparison under explicit common hand-input envelopes.
Not a measured human model, strength certification, or proof of a global optimum.
"""
from pathlib import Path
import importlib.util, math, json, itertools, hashlib
import numpy as np
from scipy.optimize import brentq
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
P=Path(__file__).resolve().parent
B=P.parent/'printed-platform'
spec=importlib.util.spec_from_file_location('baseline_model',B/'model.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
cq=m.cq
DENSITY=1240.;MOD=m.MODULE;ALPHA=math.radians(20)
CACHE=P/'cad-inertias-root-v2.json'
cache=json.loads(CACHE.read_text()) if CACHE.exists() else {}
def gear(n,z,h):
 r=MOD*n/2;rb=r*math.cos(ALPHA);ra=r+MOD;rf=r-1.25*MOD;start=max(rb,rf)
 def inv(q):
  t=math.sqrt(max(0,(q/rb)**2-1));return t-math.atan(t)
 def half(q):return math.pi/(2*n)-.20/(2*r)+inv(r)-inv(max(q,rb))
 pts=[]
 def add(rr,a):
  point=(rr*math.cos(a),rr*math.sin(a))
  if not pts or math.dist(point,pts[-1])>1e-9:pts.append(point)
 for k in range(n):
  a=2*math.pi*k/n;v=half(start);add(rf,a-v)
  for j in range(21):
   q=start+(ra-start)*j/20;add(q,a-half(q))
  for j in range(1,7):add(ra,a-half(ra)+2*half(ra)*j/6)
  for j in range(19,-1,-1):
   q=start+(ra-start)*j/20;add(q,a+half(q))
  add(rf,a+v)
  for j in range(1,7):add(rf,a+v+(2*math.pi/n-2*v)*j/7)
 return cq.Workplane('XY',origin=(0,0,z)).polyline(pts).close().extrude(h).val()
def props(s):
 p=GProp_GProps();BRepGProp.VolumeProperties_s(s.wrapped,p)
 return dict(mass_kg=p.Mass()*1.24e-6,I_kgm2=p.MatrixOfInertia().Value(3,3)*1.24e-12)
def save():CACHE.write_text(json.dumps(cache,indent=2))
def webbed(n,z=14):
 s=gear(n,z,8);inner=MOD*n/2-(m.R*2-18.8)
 if inner>8:
  cut=m.cyl(inner,z-.01,5.61).cut(m.cyl(7,z-.1,5.8))
  for k in range(6):cut=cut.cut(m.box(6.8,inner+.2,-2,2,z-.2,z+5.8).rotate((0,0,0),(0,0,1),60*k))
  s=s.cut(cut)
 return s

def compound(n):
 key=f'compound18-{n}'
 if key not in cache:
  s=gear(18,4,8).fuse(m.cyl(7,11.98,2.04),webbed(n)).cut(m.hexagon(4.99,3.9,18.2)).cut(m.cyl(7,3.9,1.0))
  assert s.isValid() and len(s.Solids())==1
  shaft=m.hexagon(4.8,3.98,18.04).fuse(m.cyl(4,0,4.02),m.cyl(4,21.98,4.02),m.cyl(6.8,3.98,.8))
  cache[key]=props(s.fuse(shaft));cache[key]['outside_diameter_mm']=MOD*(n+2);save()
 return cache[key]['I_kgm2']
def pinion(n):
 key=f'pinion-{n}'
 if key not in cache:
  s=(webbed(n,0) if n>=30 else gear(n,0,8)).cut(m.hexagon(4.99,-.1,8.2));assert s.isValid() and len(s.Solids())==1
  cache[key]=props(s);save()
 return cache[key]['I_kgm2']
base=json.loads((B/'contact-bench/input.json').read_text())['properties']
IR=base['top']['inertia_kg_m2'][2][2];MR=base['rack']['mass_kg'];R0=m.R*.001
Iout18=pinion(18)+(base['output']['inertia_kg_m2'][2][2]-pinion(16))
assert Iout18>0

def architectures():
 rows=[dict(name='baseline-16-32-16',kind='rack',rin=R0,ratios=[2.],radii=[m.MODULE*16/2*.001],inertias=[base['input']['inertia_kg_m2'][2][2],base['output']['inertia_kg_m2'][2][2]],big_teeth=[32],input_teeth=16)]
 for n in [18,24,30]:
  rows.append(dict(name=f'direct-{n}',kind='rack',rin=MOD*n/2*.001,ratios=[],radii=[],inertias=[pinion(n)+base['output']['inertia_kg_m2'][2][2]-pinion(16)],big_teeth=[],input_teeth=n))
 for n in [24,30,36,42,48,54,60,72]:
  rows.append(dict(name=f'one-{n}-18',kind='rack',rin=MOD*18/2*.001,ratios=[n/18],radii=[MOD*18/2*.001],inertias=[compound(n),Iout18],big_teeth=[n],input_teeth=18))
 for a,b in itertools.product([30,36,42,48,54],repeat=2):
  rows.append(dict(name=f'two-{a}-{b}-18',kind='rack',rin=MOD*18/2*.001,ratios=[a/18,b/18],radii=[MOD*18/2*.001]*2,inertias=[compound(a),compound(b),Iout18],big_teeth=[a,b],input_teeth=18))
 # A range selector moves the rack guide between rigid pinion tracks. All
 # pinions rotate: their actual CAD inertia is INCLUDED, not assumed free.
 fixed=list(rows)
 for parent in fixed:
  if parent['name'] not in ['one-54-18','one-72-18','two-36-54-18','two-54-54-18']:continue
  for teeth in ([18,24,36],[18,30,54]):
   group=parent['name']+'-selector-'+','.join(map(str,teeth))
   extra=sum(pinion(n) for n in teeth if n!=18)
   for n in teeth:
    d=json.loads(json.dumps(parent));d.update(name=group+f'-track-{n}',selector=group,input_teeth=n,rin=MOD*n/2*.001)
    d['inertias'][0]+=extra;rows.append(d)
 return rows

LOSS=[dict(name='optimistic',mu=.03,eta=.98,guide_mu=.03,tau0=2e-5),dict(name='nominal',mu=.10,eta=.95,guide_mu=.10,tau0=1e-4),dict(name='pessimistic',mu=.20,eta=.90,guide_mu=.20,tau0=3e-4)]
def mechanics(d,ir,loss):
 rin=d['rin'];g=[1.]
 for x in d['ratios']:g.append(g[-1]*x)
 c=np.asarray(g)/rin;J=np.asarray(d['inertias']).copy();J[-1]+=ir
 # Backward torque balance. Bearing reaction uses the conservative SUM
 # of incoming/outgoing normal contact forces (no invented unloaded drag).
 # F_prev(a)=A*a+B. eta is imposed per receiving mesh, incl. rack.
 A=B0=0.;mu=loss['mu'];eta=loss['eta'];jr=.004
 for i in range(len(J)-1,-1,-1):
  rp=rin if i==0 else d['radii'][i-1]
  rd=d['ratios'][i]*d['radii'][i] if i<len(J)-1 else 0.
  receiving_eta=d.get('entry_eta',eta) if i==0 else eta
  den=receiving_eta*rp-mu*jr/math.cos(ALPHA)
  if den<=0:raise ValueError('self-locking loss model')
  factor=rd+mu*jr/math.cos(ALPHA) if rd else 0.
  A=(J[i]*c[i]+A*factor)/den;B0=(B0*factor+loss['tau0'])/den
 guide=1+loss['guide_mu']*math.tan(ALPHA)
 return dict(loss_mass=MR+A*guide,constant_force=B0*guide,physical_mass=MR+float(sum(J*c*c)),omega_per_v=float(c[-1]),parasitic_output_inertia=float(sum(np.asarray(d['inertias'])*(np.asarray(g)/g[-1])**2)),ratio=g[-1])

def launch(d,ir,loss,F,V,T,L,mode='rolloff'):
 k=mechanics(d,ir,loss);M=k['loss_mass'];f0=k['constant_force'];C=k['omega_per_v']
 if F<=f0:return 0.,dict(k,t=0.,x=0.,v=0.)
 if mode=='rolloff':
  vs=V*(1-f0/F);tau=M*V/F
  def vt(t):return vs*(-math.expm1(-t/tau))
  def xt(t):return vs*(t+tau*math.expm1(-t/tau))
  t=T if xt(T)<=L else brentq(lambda x:xt(x)-L,1e-12,T)
  vel=vt(t);x=xt(t)
 else:
  acc=(F-f0)/M;ta=V/acc;xa=.5*acc*ta*ta
  finish=math.sqrt(2*L/acc) if L<=xa else ta+(L-xa)/V
  t=min(T,finish)
  if t<=ta:vel=acc*t;x=.5*acc*t*t
  else:vel=V;x=xa+V*(t-ta)
 # Stored rotation before rack departure is NOT a delivered launch.
 E=.5*ir*(C*vel)**2
 assert E<=F*L*(1+1e-9) and E<=F*max(x,1e-14)*(1+1e-8),(d['name'],E,F*x)
 completed=bool(x>=L-1e-9)
 return (E if completed else 0.),dict(k,t=t,x=x,v=vel,stroke_completed=completed,stored_rotor_energy_J=E)


def run():
 ds=architectures();(P/'architectures.json').write_text(json.dumps(ds,indent=2));scenarios=[]
 for ir,F,V,T,loss in itertools.product([4e-6,IR,2e-5,4e-5],[10.,25.,50.],[2.,4.,6.],[.15,.30,.50],LOSS):
  scenarios.append(dict(ir=ir,F=F,V=V,T=T,loss=loss,L=.216))
 E=np.zeros((len(ds),len(scenarios)));upper=np.zeros_like(E)
 for j,s in enumerate(scenarios):
  for i,d in enumerate(ds):
   E[i,j]=launch(d,**s)[0];upper[i,j]=launch(d,**s,mode='bounded')[0]
 candidates={d['name']:[i] for i,d in enumerate(ds) if 'selector' not in d}
 for i,d in enumerate(ds):
  if 'selector' in d:candidates.setdefault(d['selector'],[]).append(i)
 scores={name:E[index].max(axis=0) for name,index in candidates.items()}
 best=np.maximum.reduce(list(scores.values()));records=[]
 nominal=dict(ir=IR,F=25.,V=4.,T=.30,loss=LOSS[1],L=.216)
 for name,indices in candidates.items():
  a=scores[name]/np.maximum(best,1e-30);options=[(launch(ds[i],**nominal)[0],i) for i in indices];e,chosen=max(options)
  allsingle=(E[indices]/np.maximum(best,1e-30)).min(axis=1)
  records.append(dict(name=name,nominal_energy_J=e,nominal_option=ds[chosen]['name'],completed_scenarios=int((scores[name]>0).sum()),worst_fraction_of_scenario_best=float(a.min()),geometric_mean_fraction=float(np.exp(np.log(np.maximum(a,1e-12)).mean())),best_fixed_track_worst_fraction=float(allsingle.max()),selector_tracks=len(indices)))
 records.sort(key=lambda r:r['worst_fraction_of_scenario_best'],reverse=True)
 np.savez_compressed(P/'sweeps.npz',energies=E,bounded_upper_energies=upper)
 (P/'scenarios.json').write_text(json.dumps(scenarios,indent=2))
 summary=dict(architectures=len(ds),candidate_platforms=len(candidates),scenarios=len(scenarios),scope='A comparative reduced-order THEORY model, not calibrated human input or material strength. CAD-derived drivetrain inertias; reflected inertia and load-dependent Coulomb bearing/rack losses; imposed mesh efficiency. Same 216mm stroke, force/free-speed/time limits in each paired comparison. Rolloff force is Fstall*(1-v/Vfree); independent bang-bang force/speed bound is also calculated. No synthetic prediction is labeled measured.',nominal=nominal,ranking=records,nominal_best=max(records,key=lambda r:r['nominal_energy_J']))
 (P/'result.json').write_text(json.dumps(summary,indent=2));print(json.dumps({k:v for k,v in summary.items() if k!='ranking'},indent=2));print('ROBUST TOP',json.dumps(records[:6],indent=2));return summary
if __name__=='__main__':run()
