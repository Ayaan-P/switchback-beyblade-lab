"""Print-only modular launcher: researched two-shaft speed-up topology.
Not a claim of a global optimum or a physically tested mechanism. Units mm.
The housing separates through both journal axes: no shaft has to pass through
an impossible bearing hole, and no metal screws/axles are required.
"""
from pathlib import Path
import math
import cadquery as cq
import numpy as np
import trimesh
P=Path(__file__).resolve().parent
EXTERNAL_HARDWARE=[]
MODULE=4.5/math.pi  # matched to measured 4.5 mm source-rack pitch
N=16
R=MODULE*N/2
C=3*R
BACK=C+19
FRONT=-28
ZTOP=28

def box(x0,x1,y0,y1,z0,z1):return cq.Solid.makeBox(x1-x0,y1-y0,z1-z0,cq.Vector(x0,y0,z0))
def cyl(r,z,h,x=0,y=0):return cq.Solid.makeCylinder(r,h,cq.Vector(x,y,z))
def hexagon(r,z,h,y=0):
 pts=[(r*math.cos(i*math.pi/3),y+r*math.sin(i*math.pi/3)) for i in range(6)]
 return cq.Workplane('XY',origin=(0,0,z)).polyline(pts).close().extrude(h).val()
def rounded_square(w,r,z,h,y=0):
 return cq.Workplane('XY',origin=(0,y,z)).rect(w,w).extrude(h).edges('|Z').fillet(r).val()

def gear(n,z,h,y=0):
 r=MODULE*n/2;rb=r*math.cos(math.radians(20));ra=r+MODULE;rf=r-1.25*MODULE
 def inv(q):
  t=math.sqrt(max(0,(q/rb)**2-1));return t-math.atan(t)
 def half(q):return math.pi/(2*n)-.20/(2*r)+inv(r)-inv(max(q,rb))
 def xy(rr,a):return rr*math.cos(a),y+rr*math.sin(a)
 pts=[]
 for k in range(n):
  a=2*math.pi*k/n;v=half(rb);pts.append(xy(rf,a-v))
  for j in range(21):
   q=rb+(ra-rb)*j/20;pts.append(xy(q,a-half(q)))
  for j in range(1,7):pts.append(xy(ra,a-half(ra)+2*half(ra)*j/6))
  for j in range(19,-1,-1):
   q=rb+(ra-rb)*j/20;pts.append(xy(q,a+half(q)))
  pts.append(xy(rf,a+v))
  for j in range(1,7):pts.append(xy(rf,a+v+(2*math.pi/n-2*v)*j/7))
 return cq.Workplane('XY',origin=(0,0,z)).polyline(pts).close().extrude(h).val()
def rack():
 pitch=math.pi*MODULE;rp=R;root=-rp-1.25*MODULE;tip=-rp+MODULE
 half=pitch/4-.10;tan=math.tan(math.radians(20));pts=[(-4,root)]
 for k in range(48):
  x=(k+.5)*pitch
  pts.extend([(x-half-1.25*MODULE*tan,root),(x-half+MODULE*tan,tip),(x+half-MODULE*tan,tip),(x+half+1.25*MODULE*tan,root)])
 end=48*pitch
 pts.extend([(end+4,root),(end+11,0),(end+32,0),(end+36,-4),(end+36,-24),(end+32,-28),(end+11,-28),(end+4,-rp-6),(-4,-rp-6)])
 return cq.Workplane('XY',origin=(0,0,4)).polyline(pts).close().extrude(8).val()

def full_case():
 s=cyl(2*R+MODULE+3,11.4,ZTOP-11.4)
 s=s.fuse(cyl(R+MODULE+3,-3,17),cyl(R+MODULE+3,-3,31,y=C),box(-11,11,0,C,-3,ZTOP))
 s=s.fuse(box(-30,30,FRONT,FRONT+9.4,-3,ZTOP),box(-30,30,BACK-9.4,BACK,-3,ZTOP))
 s=s.fuse(box(-30,30,-R-8.5,-R-3,-3,13.5))
 # Running gear and separate connected bearing zones; clearance is explicit.
 s=s.cut(cyl(2*R+MODULE+.45,13.65,8.7))
 s=s.cut(cyl(R+MODULE+.45,3.65,10.1))
 s=s.cut(cyl(7.5,11.7,2.6))
 s=s.cut(cyl(R+MODULE+.45,13.65,8.7,y=C))
 for y in [0,C]:
  s=s.cut(cyl(4.30,-.35 if y==0 else -3.1,26.7 if y==0 else 29.45,y=y))
 # Guide on the rack's non-toothed back; open ends allow rack insertion/reset.
 s=s.cut(box(-31,31,-R-6.35,-R+MODULE+.35,3.65,12.35))
 # Stop shoulders keep the external hoops from sliding into the rack zone.
 for y in [FRONT+7.3,BACK-9.3]:
  for x0,x1 in [(-33.5,-29.9),(29.9,33.5)]:
   s=s.fuse(box(x0,x1,y,y+2,-3,28))
 return s

def hoop(y):
 ring=box(-33.5,33.5,y,y+6,-6.5,31.5).cut(box(-30.30,30.30,y-.1,y+6.1,-3.30,28.30))
 boss=cq.Solid.makeCylinder(7,6,cq.Vector(38,y,25),cq.Vector(0,1,0))
 ring=ring.fuse(boss).cut(box(-30.30,30.30,y-.1,y+6.1,-3.30,28.30))
 # Clear the outlet/rotor-hub envelope beneath the housing.
 ring=ring.cut(cyl(16.5,-18,14.7,y=C))
 # Flat slot admits the T end only in its unlocked orientation.
 return ring.cut(box(33.8,42.2,y-.1,y+6.1,22.8,27.2))

def lock_key():
 y0=FRONT-.7;y1=BACK+.7
 s=cq.Solid.makeCylinder(1.95,y1-y0,cq.Vector(38,y0,25),cq.Vector(0,1,0))
 s=s.fuse(box(36.05,39.95,y0-2.5,y0+.02,19,31))
 # Locked orientation is vertical; rotate -90 about the Y centreline to feed.
 s=s.fuse(box(36.05,39.95,y1-.02,y1+2,21.05,28.95))
 return s

def static_check():
 import itertools,json
 p=parts();phase=180/N
 for n in ['output','output-shaft']:p[n]=p[n].rotate((0,C,0),(0,C,1),phase)
 p['rack']=p['rack'].translate((-180,0,0))
 rows=[]
 for a,b in itertools.combinations(p,2):
  aa=p[a].BoundingBox();bb=p[b].BoundingBox()
  if aa.xmax<bb.xmin or bb.xmax<aa.xmin or aa.ymax<bb.ymin or bb.ymax<aa.ymin or aa.zmax<bb.zmin or bb.zmax<aa.zmin:v=0.
  else:v=p[a].intersect(p[b]).Volume()
  rows.append(dict(a=a,b=b,mm3=v))
  (P/'static-check.json').write_text(json.dumps(rows,indent=2))
 return rows

def parts():
 compound=gear(16,4,8).fuse(cyl(7,11.98,2.04),gear(32,14,8)).cut(hexagon(4.99,3.9,18.2))
 # Full-depth tooth ring and hub; 2.4mm web plus six full-depth spokes.
 # Pockets face away from the flat print-start face after inversion.
 cut=cyl(18.8,13.99,5.61).cut(cyl(7,13.9,5.8))
 for k in range(6):
  spoke=box(6.8,19,-2,2,13.8,19.8).rotate((0,0,0),(0,0,1),60*k)
  cut=cut.cut(spoke)
 compound=compound.cut(cut).cut(cyl(7,3.9,1.0))
 output=gear(16,14,8,C).cut(hexagon(4.99,13.9,8.2,C)).cut(cyl(7,13.9,1.0,y=C))
 input_shaft=hexagon(4.8,3.98,18.04).fuse(cyl(4,0,4.02),cyl(4,21.98,4.02),cyl(6.8,3.98,.8))
 output_shaft=cyl(4,-4,18.05,y=C).fuse(hexagon(4.8,13.98,8.04,C),cyl(4,21.98,4.02,y=C),cyl(6.8,13.98,.8,y=C),rounded_square(9,.8,-9,5.2,C))
 casing=full_case()
 left=casing.intersect(box(-50,-.15,FRONT-1,BACK+1,-10,40))
 right=casing.intersect(box(.15,50,FRONT-1,BACK+1,-10,40))
 return {'case-left':left,'case-right':right,'lock-front':hoop(FRONT+.35),'lock-back':hoop(BACK-6.35),'lock-key':lock_key(),'compound':compound,'output':output,'input-shaft':input_shaft,'output-shaft':output_shaft,'rack':rack()}
