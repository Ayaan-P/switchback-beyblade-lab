"""Balanced tie locations + full-depth side webs, retained original drivetrain.
Candidate under structural/contact evaluation; no print dispatch.
"""
from pathlib import Path
import runpy,types,json,hashlib
P=Path(__file__).resolve().parent;ROOT=P.parent;c=runpy.run_path(str(ROOT/'clamp_revision.py'));cq=c['cq'];O=P/'balanced-candidate';O.mkdir(exist_ok=True)
RODS=[(-46.,16.),(0.,48.),(46.,16.)]
def end_frame():
 # Evaluate the original source-defined frame with relocated tie bosses.
 f=c['end_frame'];relocated=types.FunctionType(f.__code__,dict(f.__globals__,RODS=RODS),f.__name__,f.__defaults__,f.__closure__)
 s=relocated();box=c['box'];cy=c['cylY']
 for x,z in RODS:
  s=s.cut(cy(7.01,-14,12,x,z).cut(cy(6.,-14.01,12.02,x,z)))
 for x in [-40.3,40.3]:s=s.fuse(box(x-1.2,x+1.2,-16,0,-6.5,32.5))
 # Webs must not refill the original rod-head insertion recesses.
 for x,z in RODS:s=s.cut(box(x-7.2,x+7.2,-16.1,-14,z-4.1,z+4.1))
 pocket=cq.Workplane('XZ',origin=(0,-2,0)).center(0,39.05).rect(9.6,12.9).extrude(12).edges('|Y').fillet(1.2).val()
 return s.cut(pocket).clean()
def build():
 old=c['end_frame']();new=end_frame();assert new.isValid() and len(new.Solids())==1
 for ext in ['step','stl']:cq.exporters.export(new,str(O/('end-frame.'+ext)))
 q=cq.importers.importStep(str(O/'end-frame.step')).val();assert q.isValid() and len(q.Solids())==1
 import shutil
 for n in ['tension-rod','printed-nut']:
  for ext in ['step','stl']:shutil.copy2(ROOT/'clamp-candidate'/(n+'.'+ext),O/(n+'.'+ext))
 (O/'geometry.json').write_text(json.dumps(dict(rod_axes_xz_mm=RODS,baseline_volume_mm3=old.Volume(),volume_mm3=new.Volume(),two_frame_CAD_mass_change_g=2*(new.Volume()-old.Volume())*.00127,source_SHA256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),scope='Load-path revision candidate; existing rods/nuts/housing/gears/rack and bey-r1 unchanged, not fabrication acceptance.'),indent=2));print((O/'geometry.json').read_text(),flush=True)
if __name__=='__main__':build()
