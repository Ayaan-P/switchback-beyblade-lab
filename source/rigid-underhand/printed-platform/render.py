"""Render reopened manufacturing meshes; no imaginary geometry."""
from pathlib import Path
import json,math
import numpy as np
import trimesh
from PIL import Image,ImageDraw,ImageFont
P=Path(__file__).resolve().parent
C=3*4.5/math.pi*8
COL={'case-left':(37,55,73),'case-right':(46,68,89),'lock-front':(86,129,147),'lock-back':(86,129,147),'lock-key':(167,205,202),'compound':(239,180,72),'output':(235,140,58),'input-shaft':(199,204,210),'output-shaft':(190,199,207),'rack':(207,100,60),'matched-top':(173,62,73)}

def posed():
 out={}
 for n in COL:
  t=trimesh.load_mesh(P/'cad'/(n+'.stl'))
  if n in ['output','output-shaft']:
   T=trimesh.transformations.rotation_matrix(math.radians(11.25),(0,0,1),point=(0,C,0));t.apply_transform(T)
  if n=='matched-top':
   t.apply_transform(trimesh.transformations.rotation_matrix(math.radians(11.25),(0,0,1)));t.apply_translation((0,C,0))
  if n=='rack':t.apply_translation((-180,0,0))
  out[n]=t
 return out

def panel(image,rect,parts,title,note,az=-60,el=30):
 d=ImageDraw.Draw(image);x0,y0,w,h=rect
 d.rounded_rectangle((x0,y0,x0+w,y0+h),radius=15,fill=(21,27,35),outline=(60,70,80),width=2)
 d.text((x0+18,y0+14),title,fill=(240,244,248));d.text((x0+18,y0+h-30),note,fill=(165,180,194))
 az=math.radians(az);el=math.radians(el);right=np.array([-math.sin(az),math.cos(az),0]);cam=np.array([math.cos(el)*math.cos(az),math.cos(el)*math.sin(az),math.sin(el)]);up=np.cross(cam,right);R=np.stack([right,up,cam],axis=1)
 projected=np.concatenate([t.vertices@R for t in parts.values()]);lo=projected.min(0);hi=projected.max(0);scale=min((w-40)/(hi[0]-lo[0]),(h-100)/(hi[1]-lo[1]));center=(lo+hi)/2
 polygons=[];light=np.array([.3,-.4,.85]);light/=np.linalg.norm(light)
 for n,t in parts.items():
  q=t.vertices@R;xy=(q[:,:2]-center[:2])*scale;xy[:,0]+=x0+w/2;xy[:,1]=y0+h/2-xy[:,1]
  triangles=xy[t.faces];depth=q[t.faces,2].mean(1);shade=.40+.60*np.abs(t.face_normals@light)
  colors=np.clip(np.asarray(COL[n])*shade[:,None],0,255).astype(np.uint8)
  polygons.extend((float(z),p,tuple(int(v) for v in c),zz) for z,p,c,zz in zip(depth,triangles,colors,q[t.faces,2]))
 # Per-pixel interpolated depth, not centroid painter order. A large case
 # face can span near AND far teeth; sorting whole triangles leaked them.
 canvas=np.asarray(image).copy();depthbuf=np.full((image.height,image.width),-np.inf)
 for depth,poly,color,zv in polygons:
  xlo=max(x0,int(np.floor(poly[:,0].min())));xhi=min(x0+w,int(np.ceil(poly[:,0].max())))
  ylo=max(y0+45,int(np.floor(poly[:,1].min())));yhi=min(y0+h-40,int(np.ceil(poly[:,1].max())))
  if xhi<xlo or yhi<ylo:continue
  a,b,c=poly;den=(b[1]-c[1])*(a[0]-c[0])+(c[0]-b[0])*(a[1]-c[1])
  if abs(den)<1e-10:continue
  xx,yy=np.meshgrid(np.arange(xlo,xhi+1)+.5,np.arange(ylo,yhi+1)+.5)
  u=((b[1]-c[1])*(xx-c[0])+(c[0]-b[0])*(yy-c[1]))/den
  q=((c[1]-a[1])*(xx-c[0])+(a[0]-c[0])*(yy-c[1]))/den;r=1-u-q
  zz=u*zv[0]+q*zv[1]+r*zv[2]
  zb=depthbuf[ylo:yhi+1,xlo:xhi+1];mask=(u>=-1e-8)&(q>=-1e-8)&(r>=-1e-8)&(zz>zb)
  zb[mask]=zz[mask];canvas[ylo:yhi+1,xlo:xhi+1][mask]=color
 image.paste(Image.fromarray(canvas))

p=posed();im=Image.new('RGB',(1400,1170),(12,17,24));d=ImageDraw.Draw(im)
d.text((30,20),'PRINT-ONLY LAUNCHER PLATFORM | actual reopened CAD / mesh views',fill=(245,245,245))
panel(im,(20,60,1360,470),p,'Assembled: separate rack; launcher remains built; matched top below','No screws, purchased axles, bearings, cord or glue. Manufacturing prototype, not physical proof.',az=-115,el=25)
cut={n:t.copy() for n,t in p.items() if n not in ['case-left','rack','lock-front','lock-back','lock-key']}
panel(im,(20,550,670,580),cut,'Cutaway: housing half, rack and collars hidden','Matched 4.5 mm pitch; 16/32 compound to 16-tooth output.',az=-140,el=32)
couple={n:t.copy() for n,t in p.items() if n in ['output','output-shaft','matched-top']}
couple['matched-top'].apply_translation((0,0,-12));panel(im,(710,550,670,580),couple,'Rounded-square output key / matching top','Surface-start: support the top on its tip while spinning it up.',az=-60,el=35)
im.save(P/'platform-actual.png');print(P/'platform-actual.png')
