"""3-D quadratic-tetra elasticity with analytic beam control.
mm, N, MPa. Root bonded fixture, finite toe load patch. Not contact/creep FEA.
"""
from pathlib import Path
import sys,json,argparse,time,resource,hashlib,os
# Bound this solver's native thread pools before importing NumPy/SciPy.
for key in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS']:os.environ[key]='1'
import numpy as np
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P/'fem-vendor'))
import gmsh,skfem,pyamg
from skfem import MeshTet,Basis,FacetBasis,ElementTetP2,ElementVector,asm,LinearForm,Functional
from skfem.models.elasticity import linear_elasticity
from scipy.sparse.linalg import cg
resource.setrlimit(resource.RLIMIT_AS,(4*1024**3,4*1024**3))

def run(control=False,h=.7):
 out=P/'spring-fem'/('beam-control' if control else 'actual-spring')/str(h);out.mkdir(parents=True,exist_ok=True);start=time.monotonic()
 gmsh.initialize();gmsh.option.setNumber('General.Terminal',0)
 if control:gmsh.model.occ.addBox(0,0,0,20,4,2)
 else:
    import cadquery as cq
    src=P/'detent-candidate/spring-finger.step';s=cq.importers.importStep(str(src)).val()
    # Only fill the threaded void INSIDE the completely clamped root region.
    # No change to free beam, bridge, leg or cam. Record the fixture explicitly.
    fill=cq.Solid.makeCylinder(1.95,2.60,cq.Vector(2.8,0,-7.0))
    fixture=s.fuse(fill).clean();cq.exporters.export(fixture,str(out/'bonded-root-fixture.step'))
    gmsh.model.occ.importShapes(str(out/'bonded-root-fixture.step'))
 gmsh.model.occ.synchronize();gmsh.option.setNumber('Mesh.MeshSizeMin',min(.18,h));gmsh.option.setNumber('Mesh.MeshSizeMax',h);gmsh.option.setNumber('Mesh.MeshSizeFromPoints',0);gmsh.option.setNumber('Mesh.MeshSizeFromCurvature',0);gmsh.option.setNumber('Mesh.MeshSizeExtendFromBoundary',0);gmsh.model.mesh.setSize(gmsh.model.getEntities(0),h);gmsh.option.setNumber('Mesh.Algorithm3D',1);gmsh.model.mesh.generate(3)
 tags,xyz,_=gmsh.model.mesh.getNodes();typ,et,conn=gmsh.model.mesh.getElements(3);idx=list(typ).index(4);t=np.asarray(conn[idx]).reshape(-1,4);lut=np.full(int(max(tags))+1,-1,dtype=int);lut[tags]=np.arange(len(tags));tet=lut[t].T;pts=np.asarray(xyz).reshape(-1,3).T
 gmsh.write(str(out/'mesh.msh'));gmsh.finalize();assert len(tags)<30000,'Mesh node cap: refine or reduce fixture complexity first'
 mesh=MeshTet(pts,tet);basis=Basis(mesh,ElementVector(ElementTetP2()),intorder=4);assert basis.N<300000,'DOF safety cap'
 nu=.30 if control else .38;mu=1/(2*(1+nu));lam=nu/((1+nu)*(1-2*nu));K=asm(linear_elasticity(lam,mu),basis).tocsr();loc=basis.doflocs
 fixed=np.flatnonzero(loc[0]<1e-7) if control else np.flatnonzero((loc[0]>=.4-1e-7)&(loc[0]<=5.5+1e-7)&(loc[1]>=-3-1e-7)&(loc[1]<=3+1e-7))
 free=np.setdiff1d(np.arange(basis.N),fixed);A=K[free][:,free].tocsr();components=basis.split_indices();rigid=np.zeros((basis.N,6))
 for i,ix in enumerate(components):
    rigid[ix,i]=1
    x,y,z=loc[:,ix]
    if i==0:rigid[ix,4]=z;rigid[ix,5]=-y
    if i==1:rigid[ix,3]=-z;rigid[ix,5]=x
    if i==2:rigid[ix,3]=y;rigid[ix,4]=-x
 ml=pyamg.smoothed_aggregation_solver(A,B=rigid[free],symmetry='symmetric',max_coarse=300);pre=ml.aspreconditioner(cycle='V')
 mid=mesh.p[:,mesh.facets].mean(axis=1);boundary=mesh.boundary_facets()
 select=(mid[0]>19.999) if control else ((mid[0]>13.85)&(mid[0]<15.15)&(mid[2]<-10.15)&(np.abs(mid[1])<.6))
 facets=boundary[select[boundary]];assert len(facets)>0,'No finite load patch selected'
 fb=FacetBasis(mesh,ElementVector(ElementTetP2()),facets=facets,intorder=4)
 @Functional
 def area_fn(w):return np.ones_like(w.x[0])
 area=float(asm(area_fn,fb));assert area>0
 result={};solutions={};forces={};sigmas={};reaction_data={}
 for axis in ([2] if control else [1,2]):
    @LinearForm
    def traction(v,w):return v[axis]
    f=asm(traction,fb)/area;iterations=[0]
    def cb(x):iterations[0]+=1
    x,info=cg(A,f[free],M=pre,rtol=1e-9,atol=0,maxiter=1800,callback=cb);assert info==0,('CG did not converge',info)
    u=np.zeros(basis.N);u[free]=x;r=K@u-f;rel=float(np.linalg.norm(r[free])/np.linalg.norm(f[free]));assert rel<1e-7
    reaction=[float(r[np.intersect1d(fixed,ix)].sum()) for ix in components];applied=[float(f[ix].sum()) for ix in components];assert np.linalg.norm(np.array(reaction)+applied)<1e-6
    grad=basis.interpolate(u).grad;eps=(grad+grad.swapaxes(0,1))/2;tr=np.trace(eps,axis1=0,axis2=1);sigma=2*mu*eps
    for j in range(3):sigma[j,j]+=lam*tr
    sigmas[axis]=sigma;solutions[axis]=u;forces[axis]=f;reaction_data[axis]=dict(iterations=iterations[0],relative_residual=rel,reaction_N=reaction,applied_N=applied)
 report=dict(control=control,h_mm=h,vertices=int(mesh.nvertices),elements=int(mesh.nelements),DOFs=int(basis.N),finite_load_patch_mm2=area,unit_modulus_MPa=1.,nu=nu,reactions=reaction_data,wall_seconds=time.monotonic()-start,scope='Linear homogeneous 3D elasticity, quadratic tetrahedra. Whole root bonded ideal fixture, not a bolt/thread contact model. Actual free geometry; only constrained thread void filled. Not anisotropic PETG, contact release, fatigue, creep or physical validation.')
 if control:
    measured=float(forces[2]@solutions[2])/1000;eb=20**3/(3*1000*(4*2**3/12));report.update(deflection_mm_at_E1000=measured,Euler_Bernoulli_mm=eb,relative_error_vs_EB=abs(measured-eb)/eb);assert abs(measured-eb)/eb<.035,'Analytic beam displacement control failed'
 else:
    C=np.array([[forces[i]@solutions[j] for j in [1,2]] for i in [1,2]]);assert np.allclose(C,C.T,rtol=1e-5,atol=1e-6),'Reciprocity failed';assert np.linalg.eigvalsh(C).min()>0
    rows=[]
    for E in [1000.,1500.,2500.]:
     for delta in [.45,.70,.90]:
      for slope in [-1.2,-.85,0.,.85,1.2]:
        comp=C[1,1]+slope*C[1,0];assert comp>0,'Toe axial response reversed under cam load';q=delta/comp;s=q*E*(sigmas[2]+slope*sigmas[1]);dev=s.copy();trace=np.trace(s,axis1=0,axis2=1)/3
        for j in range(3):dev[j,j]-=trace
        vm=np.sqrt(1.5*np.sum(dev*dev,axis=(0,1)));rows.append(dict(E_MPa=E,required_toe_lift_mm=delta,tangent_over_axial_force=slope,axial_force_N=q*E,tangent_force_N=q*E*slope,max_vonMises_MPa=float(vm.max()),p99p9_vonMises_MPa=float(np.quantile(vm,.999))))
    report.update(toe_compliance_mm_per_N_at_E1=C.tolist(),load_cases=rows,source_SHA256=hashlib.sha256((P/'detent-candidate/spring-finger.step').read_bytes()).hexdigest())
    np.savez_compressed(out/'unit-solutions.npz',mesh_p=mesh.p,mesh_t=mesh.t,u_y=solutions[1],u_z=solutions[2],doflocs=basis.doflocs,component0=components[0],component1=components[1],component2=components[2])
 (out/'report.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),flush=True)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--control',action='store_true');p.add_argument('--h',type=float,default=.7);a=p.parse_args();run(a.control,a.h)
