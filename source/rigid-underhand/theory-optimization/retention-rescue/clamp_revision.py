"""Continuous-adjustment casing retrofit: 2 end frames, 3 rods, 3 nuts.
All hardware PRINTED. Preserves housing/gears/rack. Not physically qualified.
Deep open-channel end frames register actual casing end faces; two-sided
continuous tension avoids the loose rotating key and coarse ratchet slack.
"""
from pathlib import Path
import importlib.util,math,json
import cadquery as cq
P=Path(__file__).resolve().parent;O=P/'clamp-candidate';O.mkdir(exist_ok=True)
spec=importlib.util.spec_from_file_location('g',P.parent/'integrated.py');g=importlib.util.module_from_spec(spec);spec.loader.exec_module(g)
FRONT=g.FRONT;BACK=g.BACK;DEPTH=16.;A=FRONT-14.;B=BACK+DEPTH
PITCH=2.;MAJOR=7.8;MINOR=6.;TH=16.
RODS=[(-46.,25.),(0.,48.),(46.,25.)]
def box(x0,x1,y0,y1,z0,z1):return cq.Solid.makeBox(x1-x0,y1-y0,z1-z0,cq.Vector(x0,y0,z0))
def cylY(rad,y0,h,x=0,z=0):return cq.Solid.makeCylinder(rad,h,cq.Vector(x,y0,z),cq.Vector(0,1,0))
def thread(clearance=0.):
    wires=[];n=int(TH/PITCH*36)
    for i in range(n+1):
        z=TH*i/n;a=2*math.pi*z/PITCH;c=clearance
        pts=[cq.Vector(r*math.cos(a),r*math.sin(a),z+dz) for r,dz in [(2.95-c,-.62-c),(3.9+c,0),(2.95-c,.62+c)]]
        wires.append(cq.Wire.makePolygon(pts+[pts[0]]))
    ridge=cq.Solid.makeLoft(wires,ruled=True)
    return cq.Solid.makeCylinder(3.+clearance,TH).fuse(ridge).intersect(box(-10,10,-10,10,0,TH)).clean()
def axialY(s):return s.rotate((0,0,0),(1,0,0),-90)
def end_frame():
    # Local casing end is Y=0; socket reaches inward to +3.35. Print from
    # outer Y=-16 face: open grids support the shallow face web in <=20mm spans.
    s=g.hoop(.35).intersect(box(-60,60,-.1,3.35,-7,33))
    rim=box(-41.5,41.5,0,.45,-6.5,32.5).cut(box(-38.3,38.3,-.1,.55,-3.3,29.3))
    face=box(-41.5,41.5,-2,0,-6.5,32.5).cut(box(-34,34,-2.1,.1,1,25))
    s=s.fuse(rim,face,box(-41.5,41.5,-16,0,-6.5,-4.5),box(-41.5,41.5,-16,0,30.5,32.5))
    for x in [-20,0,20]:s=s.fuse(box(x-.8,x+.8,-16,0,-6.5,32.5))
    # Elevated centre tie clears the full brake-cam sweep and supports the
    # middle shell instead of relying on a 92mm unsupported end-face span.
    s=s.fuse(box(-7,7,-16,0,30.5,48.5))
    for x,z in RODS:
        s=s.fuse(cylY(7,-16,19.35,x,z))
        s=s.cut(cylY(4.3,-16.1,19.55,x,z))
        # Recessed rectangular rod head prevents co-rotation during tightening.
        s=s.cut(box(x-7.2,x+7.2,-16.1,-14,z-4.1,z+4.1))
    return s.clean()
def rod():
    core=cylY(3.,A-.05,B-2.-A+.15)
    threaded=axialY(thread()).translate((0,B-2.,0))
    head=box(-7,7,A-3,A,-3.9,3.9)
    return core.fuse(threaded,head).clean()
def nut():
    # Local axis Z; mount by axialY and translate to Y=B.
    s=cq.Solid.makeCylinder(7.5,8)
    # Flats make a finger-grip hex, without new purchased tools.
    pts=[(8.*math.cos(k*math.pi/3),8.*math.sin(k*math.pi/3)) for k in range(6)]
    hexbody=cq.Workplane('XY').polyline(pts).close().extrude(8).val()
    return hexbody.cut(thread(clearance=.20).translate((0,0,-2))).clean()
def parts():return {'end-frame':end_frame(),'tension-rod':rod(),'printed-nut':nut()}
def placed(p):
    out={'front-frame':p['end-frame'].translate((0,FRONT,0)),'back-frame':p['end-frame'].mirror('XZ').translate((0,BACK,0))}
    for i,(x,z) in enumerate(RODS):out[f'rod{i}']=p['tension-rod'].translate((x,0,z));out[f'nut{i}']=axialY(p['printed-nut']).translate((x,B,z))
    return out
if __name__=='__main__':
    shapes=parts();rows=[]
    for n,s in shapes.items():
        assert s.isValid() and len(s.Solids())==1,(n,s.isValid(),len(s.Solids()))
        cq.exporters.export(s,str(O/(n+'.step')));cq.exporters.export(s,str(O/(n+'.stl')))
        back=cq.importers.importStep(str(O/(n+'.step'))).val();assert back.isValid() and len(back.Solids())==1
        rows.append(dict(name=n,quantity=2 if n=='end-frame' else 3,volume_mm3=s.Volume()))
    # Explicit two L-channel sections. Ideal symmetric supports at rod axes;
    # worst point load, not uniformly distributed contact or equal part sharing.
    rect=[(32.,-8.,32*16**2/12),(15.,-1.,15*2**2/12),(-4.,-1.,-4*2**2/12)]
    area=sum(a for a,y,I in rect);cy=sum(a*y for a,y,I in rect)/area;I=2*sum(ii+a*(y-cy)**2 for a,y,ii in rect)
    load=50.;span=46.;c=max(abs(cy),abs(-16-cy));stress=load*span/4*c/I*1.5
    report=dict(parts=rows,total_parts=sum(r['quantity'] for r in rows),CAD_mass_g_at_assumed_density_1p27=sum(r['quantity']*r['volume_mm3']*.00127 for r in rows),frame_bound=dict(axial_point_load_N=load,rod_span_mm=span,channel_I_mm4=I,root_stress_MPa_including_K1p5=stress,midspan_deflection_mm_at_E1000=load*span**3/(48*1000*I),scope='Linear open-channel beam bound, not whole-frame FEA or tested force. Connection/joint compliance and unequal rod preload still require checking.'),scope='Experimental three-tie restraint/registration candidate. Eight printed parts, no purchased hardware. Not a print-ready or loaded-rack qualification claim.')
    (O/'parts.json').write_text(json.dumps(report,indent=2));cq.exporters.export(cq.Compound.makeCompound(list(placed(shapes).values())),str(O/'assembly.step'));print(json.dumps(report,indent=2),flush=True)
