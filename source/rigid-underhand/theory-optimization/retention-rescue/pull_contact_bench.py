"""Planar ACTUAL-profile contact-driven pull bench; ratios NOT imposed.
XY tooth/guide/journal contacts. No axial face contact, case flexibility,
shaft tilt, 3D hook release or physical validation claim.
SI internally; source profiles mm. Pure pull test adds Bey inertia at outlet.
"""
from pathlib import Path
import sys,runpy,json,math,argparse,time,hashlib
import numpy as np
import trimesh,shapely
from shapely.affinity import translate
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P/'contact-vendor'))
import pymunk
D=runpy.run_path(str(P/'diagnose_interfaces.py'));BASE=P.parent/'integrated-launcher';O=P/'pull-contact-bench';O.mkdir(exist_ok=True)
CFG=json.loads((P.parent/'brake-candidate-input.json').read_text());N1,N2=CFG['chosen']['big_teeth'];MOD=4.5/math.pi;RP=MOD*9*.001;C1=(N1+18)*MOD/2;END=C1+(N2+18)*MOD/2;G=N1*N2/324
CASES={
 'ideal-old':dict(new=False,growth=0.,mu=0.,shift=0.,drag=0.),
 'nominal-old':dict(new=False,growth=0.,mu=.15,shift=0.,drag=.0003),
 'nominal-new':dict(new=True,growth=0.,mu=.15,shift=0.,drag=.0003),
 'grown-old':dict(new=False,growth=.10,mu=.15,shift=0.,drag=.0003),
 'grown-new':dict(new=True,growth=.10,mu=.15,shift=0.,drag=.0003),
 'misregistered-new':dict(new=True,growth=0.,mu=.15,shift=.75,drag=.0003),
}
def mesh(n):return trimesh.load_mesh(BASE/(n+'.stl'))
def profile(t,z,growth=0.):
    raw=D['section'](t,z)
    if growth:raw=raw.buffer(growth,join_style='mitre')
    tol=.015
    for _ in range(8):
        simple=raw.simplify(tol,preserve_topology=True)
        if raw.hausdorff_distance(simple)<.01501:break
        tol*=.5
    else:simple=raw
    assert raw.hausdorff_distance(simple)<.01501
    return simple

def run(case,duration=.35,dt=2e-5,force=20.,mode='rack',direction='pull',label=None):
 p=CASES[case];start=time.monotonic();space=pymunk.Space();space.gravity=(0,0);space.iterations=60;space.collision_slop=2e-6;space.collision_bias=0.;space.damping=.999
 names=['input','middle','output'];centers=[0,C1,END];bodies=[];shapes_count={};contacts={'peak_normal_impulse_Ns':0.,'max_penetration_m':0.,'contacts':0}
 def hit(arb,s,data):
    contacts['contacts']+=1;contacts['peak_normal_impulse_Ns']=max(contacts['peak_normal_impulse_Ns'],arb.total_impulse.length)
    for q in arb.contact_point_set.points:contacts['max_penetration_m']=max(contacts['max_penetration_m'],-q.distance)
 space.on_collision(None,None,post_solve=hit)
 def physical(shape,cat,label):
    shape.friction=math.sqrt(p['mu']);shape.elasticity=0;shape.filter=pymunk.ShapeFilter(categories=cat,mask=cat);space.add(shape);shapes_count[label]=shapes_count.get(label,0)+1
 def polys(body,poly,cat,label,com=(0,0)):
    tris=shapely.constrained_delaunay_triangles(poly)
    assert abs(sum(q.area for q in tris.geoms)-poly.area)<1e-6
    for t in tris.geoms:
      pts=[((x-com[0])*.001,(y-com[1])*.001) for x,y in list(t.exterior.coords)[:-1]]
      if t.area>1e-7:physical(pymunk.Poly(body,pts),cat,label)
 initial_stroke=.216 if direction=='pull' else 0.;sgn=-1 if direction=='pull' else 1
 a=math.radians(10)+initial_stroke/RP
 top=mesh('matched-top');Irotor=top.moment_inertia[2,2]*1.27e-12;Mrotor=top.volume*1.27e-6
 for i,n in enumerate(names):
    gear=mesh(n+'-gear');shaft=mesh(n+'-shaft');mass=(gear.volume+shaft.volume)*1.27e-6;I=(gear.moment_inertia[2,2]+shaft.moment_inertia[2,2])*1.27e-12
    if i==2:mass+=Mrotor;I+=Irotor
    b=pymunk.Body(mass,I);b.position=(0,centers[i]*.001);b.angle=[a,-N1/18*a,G*a][i];space.add(b);bodies.append(b)
    polys(b,profile(gear,8,p['growth']),1,n+' lower gear')
    if i<2:polys(b,profile(gear,18,p['growth']),2,n+' upper gear')
    physical(pymunk.Circle(b,.004),4,n+' journal')
 rackmesh=trimesh.load_mesh(P/'rack-candidate/rack-relieved.stl') if p['new'] else mesh('rack')
 cm=rackmesh.center_mass[:2];R=pymunk.Body(rackmesh.volume*1.27e-6,rackmesh.moment_inertia[2,2]*1.27e-12);R.position=(initial_stroke+cm[0]*.001,cm[1]*.001);space.add(R);polys(R,profile(rackmesh,8,p['growth']),1,'rack',cm)
 for name in ['case-left','case-right','case-brake-cover']:
    b=pymunk.Body(body_type=pymunk.Body.STATIC);b.position=(0,(p['shift'] if name=='case-right' else 0)*.001);space.add(b)
    t=mesh(name)
    for z,cat in [(1,4),(8,1),(18,2)]:
      poly=profile(t,z);geoms=[poly] if poly.geom_type=='Polygon' else list(poly.geoms)
      for g in geoms:
       for ring in [g.exterior]+list(g.interiors):
        coords=list(ring.coords)
        for q1,q2 in zip(coords,coords[1:]):
         if math.dist(q1,q2)>1e-5:physical(pymunk.Segment(b,(q1[0]*.001,q1[1]*.001),(q2[0]*.001,q2[1]*.001),1e-6),cat,name+f' plane{z}')
 samples=[];failure=None;maxerr=0.;max_mesh_violation=0.;end=0.;pulled=0.
 alpha0=math.radians(20);inv0=math.tan(alpha0)-alpha0
 def mesh_violation():
    values=[]
    for j,(big,nominal) in enumerate([(N1,C1*.001),(N2,(END-C1)*.001)]):
        u=bodies[j];v=bodies[j+1];dx=v.position.x-u.position.x;dy=v.position.y-u.position.y;dist=math.hypot(dx,dy)
        alpha=math.acos(min(1.,nominal*math.cos(alpha0)/dist));coeff=(big+18)/18
        corrected=v.angle+big/18*u.angle-coeff*(math.atan2(dy,dx)-math.pi/2)
        allowance=.00020/RP+coeff*((math.tan(alpha)-alpha)-inv0)
        values.append(dict(corrected_phase_rad=corrected,geometric_half_backlash_rad=allowance,violation_rad=max(0.,abs(corrected)-max(0.,allowance))))
    return values
 handle_local=((-271-cm[0])*.001,(-14-cm[1])*.001)
 for step in range(round(duration/dt)):
    t=step*dt
    # Ramp input and roll force off at 3 m/s; not an infinite speed servo.
    F=force*min(1.,t/.02)*max(0.,1-max(0.,sgn*R.velocity.x)/3.)
    if mode=='rack':R.apply_force_at_world_point((sgn*F,0),R.local_to_world(handle_local))
    else:bodies[2].torque+=sgn*F*RP/G
    for b in bodies:b.torque-=p['drag']*math.tanh(b.angular_velocity/.2)
    space.step(dt)
    origin=R.local_to_world((-cm[0]*.001,-cm[1]*.001));pulled=sgn*(origin.x-initial_stroke)*1000;end=t+dt
    err=max(abs(bodies[1].angle+N1/18*bodies[0].angle),abs(bodies[2].angle-G*bodies[0].angle));maxerr=max(err,maxerr)
    mv=mesh_violation();max_mesh_violation=max(max_mesh_violation,max(q['violation_rad'] for q in mv))
    values=[pulled,R.angle,err]+[b.angular_velocity for b in bodies]
    if not all(math.isfinite(x) for x in values):failure='nonfinite';break
    if max(abs(b.angular_velocity) for b in bodies)>1e5:failure='unbounded velocity';break
    if step%100==0:samples.append(dict(t_s=end,pull_mm=pulled,rack_angle_deg=math.degrees(R.angle),input_omega=bodies[0].angular_velocity,output_omega=bodies[2].angular_velocity,ratio_error_rad=err,mesh_phase_controls=mv,hand_force_N=F))
    if pulled>=216:break
 report=dict(case=case,drive_mode=mode,direction=direction,source_SHA256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),parameters=p,elapsed_sim_s=end,wall_seconds=time.monotonic()-start,pull_mm=float(pulled),completed_stroke=pulled>=216,max_ratio_error_rad=maxerr,max_involute_phase_violation_rad=max_mesh_violation,numerical_failure=failure,contact_summary=contacts,shape_counts=shapes_count,dt_s=dt,input_force_N=force,samples=samples,scope='Planar actual-profile contacts; gear rotation ratios NOT constrained. Journal clearance and rack/gear translation/rotation free. Rigid Bey inertia added to output for pull-only test. No axial face contact, shaft tilt, flexible casing, 3D release, physical print friction or measured human force. Profile simplification bounded .015 mm.')
 (O/((label or case)+'.json')).write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items() if k not in ['samples','shape_counts']},indent=2),flush=True)
 assert failure is None,'Contact integration failed'
 return report
if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('--case',choices=list(CASES),default='ideal-old');parser.add_argument('--dt',type=float,default=2e-5);parser.add_argument('--duration',type=float,default=.35);parser.add_argument('--mode',choices=['rack','hooks'],default='rack');parser.add_argument('--direction',choices=['pull','push'],default='pull');parser.add_argument('--label');args=parser.parse_args();r=run(args.case,args.duration,args.dt,mode=args.mode,direction=args.direction,label=args.label)
 if args.case=='ideal-old':assert r['completed_stroke'] and r['max_involute_phase_violation_rad']<.005,'Ideal contact calibration failed; do not use other cases as design evidence'
