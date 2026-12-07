"""Small angular-detent retrofit candidate; NOT a released print kit.
Reuses Bey and original hook toes. Two removable side-loaded spring fingers;
PRINTED coarse screws enter from below, avoiding the central spindle.
"""
from pathlib import Path
import math,json,sys
import numpy as np
import cadquery as cq
import trimesh
import manifold3d as mf
P=Path(__file__).resolve().parent;BASE=P.parent/'integrated-launcher';O=P/'detent-candidate';O.mkdir(exist_ok=True)
C=json.loads((P/'interface-investigation/wedge-location.json').read_text());ANG=C['candidate']['toe_angle_deg'];RAD=C['candidate']['radius_mm']
FORK_DROP=1.8;LEAF_BOTTOM=-5.;LEAF_T=.60;LEAF_ROOT=-5.5;WIDTH=3.2;LEAF_Y=5.4;CAM_HEIGHT=.85
LEG_BOTTOM=-8.-FORK_DROP+.15
ROOT_BOTTOM=-7.;SCREW_BOTTOM=-8.9;SCREW_LENGTH=4.
def box(x0,x1,y0,y1,z0,z1):return cq.Solid.makeBox(x1-x0,y1-y0,z1-z0,cq.Vector(x0,y0,z0))
def cyl(r,z,h,x=0,y=0):return cq.Solid.makeCylinder(r,h,cq.Vector(x,y,z))
def clock(s,a=ANG):return s.rotate((0,0,0),(0,0,1),a)
def M(s):
    vv,ff=s.tessellate(.01,.06);t=trimesh.Trimesh([v.toTuple() for v in vv],ff,process=True)
    t.update_faces(t.nondegenerate_faces());t.remove_unreferenced_vertices();assert t.is_volume
    return mf.Manifold(mf.Mesh(np.ascontiguousarray(t.vertices,dtype=np.float32),np.ascontiguousarray(t.faces,dtype=np.uint32)))
def solid(m):
    assert m.status()==mf.Error.NoError
    data=m.to_mesh();vv=np.asarray(data.vert_properties)[:,:3];ff=np.asarray(data.tri_verts)
    faces=[cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(*map(float,vv[j])) for j in list(f)+[f[0]]])) for f in ff]
    s=cq.Solid.makeSolid(cq.Shell.makeShell(faces));assert s.isValid() and len(s.Solids())==1
    return s

def thread(height=SCREW_LENGTH,clearance=0.):
    # Explicit ruled helical sections: same angular frames for male/female.
    # 36 sections/turn bounds chord error below .007 mm at male crest.
    n=round(height*36);wires=[]
    for j in range(n+1):
        z=height*j/n;a=2*math.pi*z;c=clearance
        coords=[(1.22-c,-.31-c),(1.7+c,0),(1.22-c,.31+c)]
        pts=[cq.Vector(r*math.cos(a),r*math.sin(a),z+dz) for r,dz in coords]
        wires.append(cq.Wire.makePolygon(pts+[pts[0]]))
    ridge=cq.Solid.makeLoft(wires,ruled=True)
    return cyl(1.25+clearance,0,height).fuse(ridge).intersect(box(-5,5,-5,5,0,height)).clean()
def spring():
    # Root/pillar has a 45-degree side-print chamfer. A separate lower
    # cross-arm reaches behind the spindle without shortening the free leaf.
    prof=[(-3.,ROOT_BOTTOM),(-3.,LEAF_BOTTOM+LEAF_T),(1.8,LEAF_BOTTOM+LEAF_T),(3.,-5.6),(7.,-5.6),(7.,ROOT_BOTTOM)]
    root=cq.Workplane('YZ',origin=(.4,0,0)).polyline(prof).close().extrude(5.1).val()
    anchor=box(-6.7,LEAF_ROOT+.05,3.8,7.,ROOT_BOTTOM,LEAF_BOTTOM+LEAF_T)
    bridge=box(-6.7,1.8,3.8,7.,ROOT_BOTTOM,-5.6)
    leaf=box(LEAF_ROOT-.05,RAD+.2,3.8,7.,LEAF_BOTTOM,LEAF_BOTTOM+LEAF_T)
    leg=box(RAD-.6,RAD+.6,-3.,7.,LEG_BOTTOM,LEAF_BOTTOM+LEAF_T)
    toe=cq.Workplane('YZ',origin=(RAD-.6,0,0)).polyline([(-1.,LEG_BOTTOM),(0,LEG_BOTTOM-CAM_HEIGHT),(1.,LEG_BOTTOM)]).close().extrude(1.2).val()
    body=root.fuse(anchor,bridge,leaf,leg,toe).clean()
    candidates=[e for e in body.Edges() if abs(e.Center().x-(LEAF_ROOT+.05))<1e-4 and (abs(e.Center().z-LEAF_BOTTOM)<1e-4 or abs(e.Center().z+5.6)<1e-4) and e.Length()>2.5]
    if candidates:body=body.fillet(.25,candidates)
    tap=thread(clearance=.20).translate((2.8,0,SCREW_BOTTOM))
    return body.cut(tap).clean()
def screw():
    shaft=thread().translate((2.8,0,SCREW_BOTTOM))
    head=cyl(2.5,SCREW_BOTTOM-.8,.8,x=2.8).cut(box(.1,5.5,-.55,.55,SCREW_BOTTOM-.9,SCREW_BOTTOM-.25))
    return shaft.fuse(head).clean()
def output():
    old=cq.importers.importStep(str(BASE/'output-shaft.step')).val()
    fork=old.intersect(box(-30,30,-30,30,-40,-4)).translate((0,0,-FORK_DROP))
    upper=old.intersect(box(-30,30,-30,30,-3.9,40))
    body=fork.fuse(upper,cyl(4,-7.85,4.0),cyl(11,-7.05,3.70))
    for a in [ANG,ANG+180]:
        body=body.cut(clock(box(.2,18.,-3.25,3.25,ROOT_BOTTOM,-3.35),a))
        # Solved fields need 0.017mm below the nominal wing floor.
        # 0.25mm relief also reserves two 0.10mm print-error allowances.
        # The bolted main root datum remains at ROOT_BOTTOM, unchanged.
        wing=box(-6.9,18.,3.55,7.25,ROOT_BOTTOM-.25,-4.1)
        under=box(.2,18.,2.95,7.25,ROOT_BOTTOM-.25,-5.5)
        upper_clear=box(-6.9,18.,3.55,7.25,-4.1,-3.35).cut(cyl(4.25,-4.2,1.0))
        body=body.cut(clock(wing.fuse(under,upper_clear),a))
        body=body.cut(clock(cyl(1.9,-10.,4.,x=2.8),a))
        body=body.cut(clock(box(RAD-.9,18.,-3.65,7.65,-12.,-4.),a))
    return body.clean()
def parts():return {'output-shaft-detent':output(),'spring-finger':spring(),'printed-coarse-screw':screw()}
if __name__=='__main__':
    import hashlib
    source_hash=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    shapes=parts();rows=[]
    for n,s in shapes.items():
        assert s.isValid() and len(s.Solids())==1,(n,s.isValid(),len(s.Solids()))
        cq.exporters.export(s,str(O/(n+'.step')));cq.exporters.export(s,str(O/(n+'.stl')))
        back=cq.importers.importStep(str(O/(n+'.step'))).val();assert back.isValid() and len(back.Solids())==1
        rows.append(dict(name=n,quantity=1 if n.startswith('output') else 2,volume_mm3=s.Volume(),bounding_box_mm=[s.BoundingBox().xlen,s.BoundingBox().ylen,s.BoundingBox().zlen]))
    assert source_hash==hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),'Source changed during build'
    q=dict(source_SHA256=source_hash,index_angle_deg=ANG,leaf_thickness_mm=LEAF_T,cam_height_mm=CAM_HEIGHT,parts=rows,assembly_parts=5,CAD_mass_g_assuming_density_1p27=sum(r['quantity']*r['volume_mm3']*.00127 for r in rows),scope='Investigational side-insert/bottom-screw candidate; CAD mass not sliced consumption. Existing Bey shifts down 1.8mm. No print authorization or physical qualification.')
    (O/'parts.json').write_text(json.dumps(q,indent=2));print(json.dumps(q,indent=2),flush=True)
