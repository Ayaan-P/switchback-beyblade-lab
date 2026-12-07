"""Integrated 5.33:1 print-only rack launcher. Dimensions millimetres.
Split-axis casing captures three printed shafts. Reusable gear pack; exchanged
retained-hook rotor. A MANUAL sliding wedge applies the axial input brake;
there is no claim that the earlier torque experiment modeled this actuator.
"""
from pathlib import Path
import importlib.util, math, json
P=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('rack_candidate',P/'rack_cad.py');r=importlib.util.module_from_spec(spec);spec.loader.exec_module(r)
m=r.m;cq=m.cq
FRONT=-44.;BACK=r.END+24.;WIDTH=38.;TOP=29.
OUT=P/'integrated-launcher';OUT.mkdir(exist_ok=True)

def casing():
    a=m.cyl(r.n1*r.d.MOD/2+r.d.MOD+3,11.4,TOP-11.4)
    a=a.fuse(m.cyl(18,-3,17),m.cyl(r.n2*r.d.MOD/2+r.d.MOD+3,-3,17,y=r.C1),m.cyl(18,11.4,TOP-11.4,y=r.C1),m.cyl(18,-3,TOP+3,y=r.END),m.box(-11,11,0,r.END,-3,TOP))
    for y in (FRONT,BACK-9.4):a=a.fuse(m.box(-WIDTH,WIDTH,y,y+9.4,-3,TOP))
    a=a.fuse(m.box(-18,18,FRONT+9,0,11.4,TOP),m.box(-18,18,r.END,BACK-9,-3,TOP),m.box(35,38,FRONT,BACK,-3,0),m.box(36.8,38,-3,3,-3,14),m.box(25,38,r.C1-3,r.C1+3,-3,0))
    rp=r.d.MOD*18/2
    a=a.fuse(m.box(-38,38,-rp-8.5,-rp-3,-3,13.5))
    for y,n,z in ((0,18,4),(0,r.n1,14),(r.C1,r.n2,4),(r.C1,18,14),(r.END,18,4)):
        a=a.cut(m.cyl(n*r.d.MOD/2+r.d.MOD+.45,z-.35,8.7,y=y))
    for y in (0,r.C1):a=a.cut(m.cyl(7.5,11.7,2.6,y=y))
    for y in (0,r.C1,r.END):
        a=a.cut(m.cyl(4.30,-3.1,29.45,y=y))
        # Collar/gear hard shoulder receives axial load without trapping a hex.
        a=a.cut(m.cyl(7.2,3.45,1.45,y=y))
    # Positive annular thrust lands support the gear undersides at z=3.98.
    # Without these, 0.35 mm axial running clearance would consume nearly all
    # of the brake's 0.4 mm spring deflection. They clear the shaft collars.
    for y in (0,r.C1,r.END):
        land=m.cyl(10,3.4,.58,y=y).cut(m.cyl(7.25,3.3,.8,y=y))
        a=a.fuse(land)
    a=a.cut(m.box(-39,39,-rp-6.35,-rp+r.d.MOD+.35,3.65,12.35))
    # Brake shoe cavity over the continuous TOP face of the 48T input web.
    a=a.cut(m.box(11.65,38.35,-5.35,5.35,21.65,27.35))
    a=a.cut(m.box(22.65,27.35,-3.35,3.35,25.4,29.1))
    # Open-ended, captive wedge guide. Shoe inserts before wedge, no screws.
    for y0,y1 in ((-11,-7.85),(7.85,11)):
        a=a.fuse(m.box(19,37,y0,y1,27.5,43.3))
    a=a.fuse(m.box(19,37,-11,11,40.35,43.3))
    # Hoop end shoulders; two collars plus a quarter-turn printed tie key.
    for y in (FRONT+7.3,BACK-9.3):
        for x0,x1 in ((-41.5,-37.9),(37.9,41.5)):
            a=a.fuse(m.box(x0,x1,y,y+2,-3,TOP))
    return a

def hoop(y):
    a=m.box(-41.5,41.5,y,y+6,-6.5,32.5).cut(m.box(-38.3,38.3,y-.1,y+6.1,-3.3,29.3))
    boss=cq.Solid.makeCylinder(7,6,cq.Vector(46,y,25),cq.Vector(0,1,0))
    a=a.fuse(boss).cut(m.box(-38.3,38.3,y-.1,y+6.1,-3.3,29.3))
    a=a.cut(m.cyl(16.5,-18,14.7,y=r.END))
    return a.cut(m.box(41.8,50.2,y-.1,y+6.1,22.8,27.2))

def tie_key():
    y0=FRONT-.7;y1=BACK+.7
    a=cq.Solid.makeCylinder(1.95,y1-y0,cq.Vector(46,y0,25),cq.Vector(0,1,0))
    return a.fuse(m.box(44.05,47.95,y0-2.5,y0+.02,19,31),m.box(44.05,47.95,y1-.02,y1+2,21.05,28.95))

def spring_specs(E_MPa=2000.):
    # Fixed-fixed beam, central load. Nominal bending axis parallel to layers.
    span=23.6;thickness=1.;width=9.;delta=.4
    upper=192*E_MPa*(width*thickness**3/12)/span**3
    lower=192*E_MPa*(width*1.6**3/12)/span**3
    k=1/(1/upper+1/lower)
    return dict(E_MPa=E_MPa,span_mm=span,width_mm=width,thickness_mm=thickness,lower_beam_thickness_mm=1.6,deflection_mm=delta,upper_stiffness_N_per_mm=upper,lower_stiffness_N_per_mm=lower,stiffness_N_per_mm=k,normal_force_N_at_stop=k*delta,max_surface_strain=12*thickness*(k*delta/upper)/span**2,scope='Two fixed-end beams in series; Euler-Bernoulli estimate. Printed modulus, joint/post compliance, fatigue and creep are not measured.')

def brake_foot():
    # Only this central sole contacts the continuous gear face. The relieved
    # ends cannot catch the rotating tooth tips at the outside of the gear.
    return m.box(12,38,-4.5,4.5,23.15,24.75).fuse(m.box(21,29,-5,5,22.65,23.25),m.box(12,13.2,-4.5,4.5,24.65,27),m.box(36.8,38,-4.5,4.5,24.65,27))

def brake_shoe():
    # Two printed beams provide 0.4 mm series compliance at the 21 mm stop.
    a=brake_foot().fuse(m.box(12,38,-4.5,4.5,26,27),m.box(23,27,-3,3,26.9,32.7))
    head=cq.Workplane('XZ',origin=(0,5,0)).polyline([(20,32.6),(30,32.6),(30,35.6),(20,34.6)]).close().extrude(10).val()
    return a.fuse(head)

def brake_cam():
    # +17 mm translation closes 1.05 mm free ramp gap and 0.65 mm pad gap.
    a=cq.Workplane('XZ',origin=(0,7.5,0)).polyline([(-5,33.15),(45,38.15),(45,40),(-5,40)]).close().extrude(15).val()
    # Grip tab stays outside the guide throughout actuation.
    return a.fuse(m.box(-14,-2,-12,12,33.2,43))

def structural_parts():
    a=casing()
    return {'case-left':a.intersect(m.box(-60,-.15,FRONT-1,BACK+1,-20,50)),
            'case-right':a.intersect(m.box(.15,24.85,FRONT-1,BACK+1,-20,50)),
            # Split at the shoe axis too: the double-ended shoe can be fitted
            # laterally before this side cover is captured by both hoops.
            'case-brake-cover':a.intersect(m.box(25.15,80,FRONT-1,BACK+1,-20,50)),
            'lock-front':hoop(FRONT+.35),'lock-back':hoop(BACK-6.35),
            'lock-key':tie_key(),'brake-shoe':brake_shoe(),'brake-cam':brake_cam()}

if __name__=='__main__':
    parts=structural_parts()
    for name,s in parts.items():
        print(name,s.isValid(),len(s.Solids()),s.Volume(),flush=True)
        assert s.isValid() and len(s.Solids())==1,name
        cq.exporters.export(s,str(OUT/(name+'.step')))
