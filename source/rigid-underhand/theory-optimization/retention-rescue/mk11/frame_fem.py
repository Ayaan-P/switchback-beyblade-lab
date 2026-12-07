"""Matched-fixture 3D frame stiffness comparison, actual exported STEP.
Linear homogeneous P2 tetrahedra; bonded rod-head seats; shell end patches.
Not printed-thread/preload/contact/fatigue or physical qualification.
"""
from pathlib import Path
import os,sys,json,argparse,time,hashlib,resource
for k in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS']:os.environ[k]='1'
P=Path(__file__).resolve().parent;ROOT=P.parent;sys.path.insert(0,str(ROOT/'fem-vendor'))
import numpy as np,gmsh,pyamg
from skfem import MeshTet,Basis,FacetBasis,ElementTetP2,ElementVector,asm,LinearForm,Functional
from skfem.models.elasticity import linear_elasticity
from scipy.sparse.linalg import cg,splu
resource.setrlimit(resource.RLIMIT_AS,(8*1024**3,8*1024**3))
def run(name,h=2.5):
 start=time.monotonic();src=P/'upper-rail-candidate/end-frame.step' if name=='upper-end-frame' else P/'balanced-candidate/end-frame.step' if name=='balanced-end-frame' else P/'frame-candidate'/(name+'.step');out=P/'frame-fem'/name/str(h);out.mkdir(parents=True,exist_ok=True)
 source_hash=hashlib.sha256(src.read_bytes()).hexdigest()
 gmsh.initialize();gmsh.option.setNumber('General.Terminal',0);gmsh.model.occ.importShapes(str(src));gmsh.model.occ.synchronize()
 gmsh.option.setNumber('Mesh.MeshSizeMin',.6);gmsh.option.setNumber('Mesh.MeshSizeMax',h);gmsh.option.setNumber('Mesh.MeshSizeFromPoints',0);gmsh.option.setNumber('Mesh.MeshSizeFromCurvature',0);gmsh.option.setNumber('Mesh.MeshSizeExtendFromBoundary',0);gmsh.model.mesh.setSize(gmsh.model.getEntities(0),h);gmsh.model.mesh.generate(3)
 tags,xyz,_=gmsh.model.mesh.getNodes();types,_,conn=gmsh.model.mesh.getElements(3);tt=np.asarray(conn[list(types).index(4)]).reshape(-1,4);lut=np.full(int(max(tags))+1,-1,dtype=int);lut[tags]=np.arange(len(tags));pts=np.asarray(xyz).reshape(-1,3).T;tet=lut[tt].T;gmsh.write(str(out/'mesh.msh'));gmsh.finalize()
 assert len(tags)<35000,('Mesh safety cap',len(tags));mesh=MeshTet(pts,tet);basis=Basis(mesh,ElementVector(ElementTetP2()),intorder=4);assert basis.N<350000,('DOF safety cap',basis.N)
 nu=.38;mu=1/(2*(1+nu));lam=nu/((1+nu)*(1-2*nu));K=asm(linear_elasticity(lam,mu),basis).tocsr();loc=basis.doflocs
 fixture=np.zeros(basis.N,dtype=bool)
 for x,z in ([(-46,16),(0,48),(46,16)] if name in ['balanced-end-frame','upper-end-frame'] else [(-46,25),(0,48),(46,25)]):fixture|=(abs(loc[1]+14)<1e-6)&(abs(loc[0]-x)<7.201)&(abs(loc[2]-z)<4.101)
 print('Mesh/DOF',name,h,int(mesh.nvertices),int(mesh.nelements),basis.N,flush=True)
 fixed=np.flatnonzero(fixture);assert len(fixed)>30,'Head-seat fixture missing';free=np.setdiff1d(np.arange(basis.N),fixed);A=K[free][:,free].tocsr();comp=basis.split_indices();rigid=np.zeros((basis.N,6))
 for i,ix in enumerate(comp):
  rigid[ix,i]=1;x,y,z=loc[:,ix]
  if i==0:rigid[ix,4]=z;rigid[ix,5]=-y
  if i==1:rigid[ix,3]=-z;rigid[ix,5]=x
  if i==2:rigid[ix,3]=y;rigid[ix,4]=-x
 pre=pyamg.smoothed_aggregation_solver(A,B=rigid[free],symmetry='symmetric',max_coarse=300).aspreconditioner(cycle='V')
 mid=mesh.p[:,mesh.facets].mean(axis=1);boundary=mesh.boundary_facets();rows=[];direct=None
 for shell,x0,x1 in [('left',-38,-.15),('middle',.15,24.85),('cover',25.15,38)]:
  for rail,z0,z1 in [('lower',-3,0),('upper',26,29)]:
   mask=(abs(mid[1])<1e-6)&(mid[0]>x0)&(mid[0]<x1)&(mid[2]>z0)&(mid[2]<z1);facets=boundary[mask[boundary]];assert len(facets)>0,('Missing actual casing contact patch',shell,rail)
   fb=FacetBasis(mesh,ElementVector(ElementTetP2()),facets=facets,intorder=4)
   @Functional
   def patch_area(w):return np.ones_like(w.x[0])
   area=float(asm(patch_area,fb))
   @LinearForm
   def traction(v,w):return v[1]
   f=asm(traction,fb)/area;iterations=[0]
   def cb(x):iterations[0]+=1
   solver='CG/AMG'
   if direct is None:
    x,info=cg(A,f[free],M=pre,rtol=1e-9,atol=0,maxiter=500,callback=cb)
    if info!=0:
     assert A.shape[0]<150000,'Direct factorization safety cap'
     print('CG did not converge; checking with sparse direct solve',name,h,flush=True);direct=splu(A.tocsc(),permc_spec='MMD_AT_PLUS_A',options={'SymmetricMode':True});x=direct.solve(f[free]);solver='SuperLU after CG nonconvergence'
   else:x=direct.solve(f[free]);solver='SuperLU reused'
   u=np.zeros(basis.N);u[free]=x;r=K@u-f;rel=float(np.linalg.norm(r[free])/np.linalg.norm(f[free]));assert rel<1e-7
   applied=np.array([f[ix].sum() for ix in comp]);reaction=np.array([r[np.intersect1d(fixed,ix)].sum() for ix in comp]);assert np.linalg.norm(applied+reaction)<1e-5
   # 50N total on one rail of one shell; all other rails unloaded.
   scale=50/1000;uu=u*scale;grad=basis.interpolate(u).grad;eps=(grad+grad.swapaxes(0,1))/2;tr=np.trace(eps,axis1=0,axis2=1);sigma=2*mu*eps
   for j in range(3):sigma[j,j]+=lam*tr
   sigma*=50;dev=sigma.copy();trace=np.trace(sigma,axis1=0,axis2=1)/3
   for j in range(3):dev[j,j]-=trace
   vm=np.sqrt(1.5*np.sum(dev*dev,axis=(0,1)));norm=np.linalg.norm(np.array([uu[ix] for ix in comp]),axis=0)
   rows.append(dict(shell=shell,rail=rail,load_N=50,E_MPa=1000,patch_area_mm2=area,mean_loaded_patch_deflection_mm=float(f@uu),maximum_displacement_mm=float(norm.max()),peak_vonMises_MPa=float(vm.max()),p99p9_vonMises_MPa=float(np.quantile(vm,.999)),relative_residual=rel,force_balance_error_N=float(np.linalg.norm(applied+reaction)),iterations=iterations[0],solver=solver))
   print(name,h,shell,rail,rows[-1]['mean_loaded_patch_deflection_mm'],flush=True)
 assert hashlib.sha256(src.read_bytes()).hexdigest()==source_hash,'Geometry changed during solve'
 report=dict(source_SHA256=source_hash,h_mm=h,nodes=int(mesh.nvertices),elements=int(mesh.nelements),DOFs=int(basis.N),fixture_DOFs=len(fixed),cases=rows,wall_seconds=time.monotonic()-start,scope='Comparative linear isotropic P2 elasticity; fully bonded ideal rod-head seats, distributed 50N one-shell/one-rail patch loads, E1000MPa, nu.38. No preload/contact/threads, material allowable, creep, fatigue or physical acceptance. Stress peaks at ideal fixture edges not design allowables.')
 (out/'report.json').write_text(json.dumps(report,indent=2));return report
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--name',choices=['end-frame','baseline-end-frame','balanced-end-frame','upper-end-frame'],required=True);p.add_argument('--h',type=float,default=2.5);a=p.parse_args();run(a.name,a.h)
