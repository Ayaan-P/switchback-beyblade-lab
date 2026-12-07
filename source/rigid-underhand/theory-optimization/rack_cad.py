"""Editable matched two-stage contender: not a complete print kit.
Actual new gear stacks, shafts, retained fork/socket and extended monolithic
rack. Housing and the physical end-of-pull brake cam remain separate work.
"""
from pathlib import Path
import importlib.util,math,json,itertools
import numpy as np
P=Path(__file__).resolve().parent
s=importlib.util.spec_from_file_location('d',P/'drive_space.py');d=importlib.util.module_from_spec(s);s.loader.exec_module(d)
s=importlib.util.spec_from_file_location('v',P.parent/'printed-platform/verify.py');v=importlib.util.module_from_spec(s);s.loader.exec_module(v)
m=d.m;cq=d.cq
config=json.loads((P/'brake-candidate-input.json').read_text());n1,n2=config['chosen']['big_teeth'];small=18
C1=(n1+small)*d.MOD/2;C2=(n2+small)*d.MOD/2;END=C1+C2
OUT=P/'rack-contender';OUT.mkdir(exist_ok=True)
def stack(n,small_bottom=True):
 a=d.gear(18,4 if small_bottom else 14,8)
 b=d.webbed(n,14 if small_bottom else 4)
 return a.fuse(m.cyl(7,11.98,2.04),b).cut(m.hexagon(4.99,3.9,18.2)).cut(m.cyl(7,3.9,1.0))
def shaft():return m.hexagon(4.8,3.98,18.04).fuse(m.cyl(4,0,4.02),m.cyl(4,21.98,4.02),m.cyl(6.8,3.98,.8))
def rack():
 pitch=4.5;rp=d.MOD*18/2;root=-rp-1.25*d.MOD;tip=-rp+d.MOD;half=pitch/4-.1;t=math.tan(d.ALPHA)
 pts=[(-24,root),(-4,root)]
 for k in range(48):
  x=(k+.5)*pitch;pts.extend([(x-half-1.25*d.MOD*t,root),(x-half+d.MOD*t,tip),(x+half-d.MOD*t,tip),(x+half+1.25*d.MOD*t,root)])
 e=48*pitch;neck=35
 pts.extend([(e+4,root),(e+4+neck,root),(e+11+neck,0),(e+32+neck,0),(e+36+neck,-4),(e+36+neck,-24),(e+32+neck,-28),(e+11+neck,-28),(e+4+neck,-rp-6),(-24,-rp-6)])
 return cq.Workplane('XY',origin=(0,0,4)).polyline(pts).close().extrude(8).val().mirror('YZ')
def parts():
 old=P.parent/'printed-platform/fork-overrun-rejected/cad'
 raw=cq.importers.importStep(str(old/'output-shaft.step')).val().translate((0,-m.C,0))
 fork=raw.intersect(m.box(-30,30,-30,30,-40,-4))
 outshaft=m.cyl(4,-7.05,11.1).fuse(m.hexagon(4.8,3.98,8.04),m.cyl(4,11.98,14.04),m.cyl(6.8,3.98,.8),fork)
 top=cq.importers.importStep(str(old/'matched-top.step')).val()
 return {'input-gear':stack(n1),'input-shaft':shaft(),'middle-gear':stack(n2,False),'middle-shaft':shaft(),'output-gear':d.gear(18,4,8).cut(m.hexagon(4.99,3.9,8.2)).cut(m.cyl(7,3.9,1.0)),'output-shaft':outshaft,'matched-top':top,'rack':rack()}

def run():
 raw=parts();native={};mesh={}
 for name,shape in raw.items():
  assert shape.isValid() and len(shape.Solids())==1,name
  p=OUT/(name+'.step');cq.exporters.export(shape,str(p));back=cq.importers.importStep(str(p)).val();assert back.isValid() and len(back.Solids())==1,name
  native[name]=back;mesh[name]=v.mesh(back)
  exported=mesh[name].to_mesh();t=v.trimesh.Trimesh(np.asarray(exported.vert_properties)[:,:3].copy(),np.asarray(exported.tri_verts).copy(),process=True);assert t.is_volume;t.export(OUT/(name+'.stl'))
 actual=[sum(d.props(native[n])['I_kgm2'] for n in group) for group in [('input-gear','input-shaft'),('middle-gear','middle-shaft'),('output-gear','output-shaft')]]
 expected=config['chosen']['inertias'];assert max(abs(a-b) for a,b in zip(actual,expected))<3e-9,(actual,expected)
 angle=180/18;mid=-n1/18*angle;out=n1*n2/(18*18)*angle
 def pose(s):
  a=angle+s/(d.MOD*18/2)*180/math.pi;b=mid-n1/18*(a-angle);c=out+n1*n2/(18*18)*(a-angle)
  result={}
  for name,t in mesh.items():
   if name.startswith('input'):result[name]=t.rotate((0,0,a))
   elif name.startswith('middle'):result[name]=t.rotate((0,0,b)).translate((0,C1,0))
   elif name.startswith('output'):result[name]=t.rotate((0,0,c)).translate((0,END,0))
   elif name=='matched-top':result[name]=t.rotate((0,0,c+30)).translate((0,END,0))
   else:result[name]=t.translate((s,0,0))
  return result
 checks=[]
 for x in np.linspace(216,-24,97):
  placed=pose(float(x))
  for a,b in itertools.combinations(placed,2):
   # AABB exclusion is exact for these enclosed meshes.
   aa=placed[a].bounding_box();bb=placed[b].bounding_box()
   overlap=0.
   if all(aa[i+3]>=bb[i] and bb[i+3]>=aa[i] for i in range(3)):overlap=abs((placed[a]^placed[b]).volume())
   checks.append(dict(stroke_mm=float(x),a=a,b=b,mm3=overlap))
  (OUT/'partial-checks.json').write_text(json.dumps(checks,indent=2))
 assembled=[]
 for name,shape in native.items():
  if name.startswith('input'):shape=shape.rotate((0,0,0),(0,0,1),angle)
  elif name.startswith('middle'):shape=shape.rotate((0,0,0),(0,0,1),mid).translate((0,C1,0))
  elif name.startswith('output'):shape=shape.rotate((0,0,0),(0,0,1),out).translate((0,END,0))
  elif name=='matched-top':shape=shape.rotate((0,0,0),(0,0,1),out+30).translate((0,END,0))
  assembled.append(shape)
 cq.exporters.export(cq.Compound.makeCompound(assembled),str(OUT/'mesh-assembly.step'))
 r=raw['rack'].rotate((0,0,0),(0,0,1),45).BoundingBox();foot=[r.xlen,r.ylen];assert max(foot)<248
 zero=pose(0);badmid=zero['middle-gear'].translate((0,-C1,0)).rotate((0,0,180/18)).translate((0,C1,0));wrong=abs((zero['input-gear']^badmid).volume());assert wrong>1
 report=dict(wrong_clock_control_mm3=wrong,candidate=config['chosen']['name'],ratio=config['meta']['ratio'],actual_inertias_kgm2=actual,model_inertias_kgm2=expected,centers_mm=[0,C1,END],rack_footprint_mm=foot,checks=len(checks),max_overlap_mm3=max(q['mm3'] for q in checks),failed=[q for q in checks if q['mm3']>1e-4],scope='Native candidate gear/shaft/top/rack solids and sampled rigid operating path. Mirrored rack preserves the archived retained fork chirality through two gear meshes. Extended neck and toothless lead provide planned 216mm powered stroke plus brake runway on one bed-sized rack. No housing or physical brake cam has been qualified; not a full print recommendation.')
 (OUT/'verification.json').write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items() if k!='failed'},indent=2));print('FAILURES',report['failed'][:5]);assert not report['failed']
if __name__=='__main__':run()
