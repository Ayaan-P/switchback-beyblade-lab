from pathlib import Path
import ast,runpy,math
import numpy as np,trimesh
from PIL import Image,ImageDraw,ImageFont
P=Path(__file__).resolve().parent;c=runpy.run_path(str(P/'clamp_revision.py'));h=runpy.run_path(str(P/'coupling_revision.py'));BASE=P.parent/'integrated-launcher';O=P/'clamp-candidate'
tree=ast.parse((P.parent.parent/'printed-platform/render.py').read_text());func=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='panel'];exec(compile(ast.Module(body=func,type_ignores=[]),'<depth-renderer>','exec'))
parts={};COL={}
def add(n,t,col):parts[n]=t;COL[n]=col
frame=trimesh.load_mesh(O/'end-frame.stl');f=frame.copy();f.apply_translation((0,c['FRONT'],0));add('front-frame',f,(68,153,170));b=frame.copy();b.apply_transform(np.diag([1.,-1.,1.,1.]));b.apply_translation((0,c['BACK'],0));add('back-frame',b,(68,153,170))
for i,(x,z) in enumerate(c['RODS']):
 r=trimesh.load_mesh(O/'tension-rod.stl');r.apply_translation((x,0,z));add(f'rod{i}',r,(166,202,205))
 n=trimesh.load_mesh(O/'printed-nut.stl');n.apply_transform(trimesh.transformations.rotation_matrix(-math.pi/2,(1,0,0)));n.apply_translation((x,c['B'],z));add(f'nut{i}',n,(166,202,205))
for n in ['case-left','case-right','case-brake-cover','brake-shoe','brake-cam']:add(n,trimesh.load_mesh(BASE/(n+'.stl')),(49,62,78) if n.startswith('case') else (179,137,175))
a=10.;out=48*36/324*a;end=c['g'].r.END
for n in ['input-gear','input-shaft','middle-gear','middle-shaft','output-gear']:
 angle=a if n.startswith('input') else -48/18*a if n.startswith('middle') else out;y=0 if n.startswith('input') else c['g'].r.C1 if n.startswith('middle') else end
 t=trimesh.load_mesh(BASE/(n+'.stl'));t.apply_transform(trimesh.transformations.rotation_matrix(math.radians(angle),(0,0,1)));t.apply_translation((0,y,0));add(n,t,(227,172,72))
for n in ['output-shaft-detent','spring-finger','printed-coarse-screw']:
 for i,ang in enumerate([0.] if n.startswith('output') else [h['ANG'],h['ANG']+180]):
  t=trimesh.load_mesh(P/'detent-candidate'/(n+'.stl'));t.apply_transform(trimesh.transformations.rotation_matrix(math.radians(ang+out),(0,0,1)));t.apply_translation((0,end,0));add(f'{n}{i}',t,(55,212,204))
t=trimesh.load_mesh(BASE/'matched-top.stl');t.apply_transform(trimesh.transformations.rotation_matrix(math.radians(out+30),(0,0,1)));t.apply_translation((0,end,-h['FORK_DROP']));add('Bey',t,(194,99,110))
im=Image.new('RGB',(1500,870),(12,17,24));d=ImageDraw.Draw(im);d.text((28,20),'SWITCHBACK REPAIR | actual exported meshes; physical performance unverified',fill='white')
panel(im,(20,60,930,730),parts,'Original housing and drivetrain retained | rack omitted for visibility','Blue end frames; pale tension rods/nuts. All fasteners PRINTED.',az=-120,el=30)
detail={n:t.copy() for n,t in parts.items() if n in ['back-frame','nut0','nut1','nut2']}
for n in ['rod0','rod1','rod2']:detail[n]=parts[n].slice_plane((0,c['BACK']-9,0),(0,1,0))
panel(im,(970,60,510,730),detail,'Rear clamp and continuous adjustment','Three printed ties support both casing edges and centre.',az=70,el=30)
d.text((28,825),'Mesh fit and service paths checked separately from loaded pulling, printability, fatigue and physical performance.',fill=(195,205,214));im.save(O/'assembly-inspection.png');print(O/'assembly-inspection.png')
