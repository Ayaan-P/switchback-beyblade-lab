"""Restore upper-rail stiffness without touching casing/drive/Bey geometry."""
from pathlib import Path
import runpy,shutil,json,hashlib
P=Path(__file__).resolve().parent;m=runpy.run_path(str(P/'balanced_frame.py'));c=m['c'];cq=c['cq'];O=P/'upper-rail-candidate';O.mkdir(exist_ok=True)
def end_frame():
 s=m['end_frame']()
 # Original casing top is Z29.0. This addition is outside the end face,
 # below the original Z30.5 rail; its lower edge is Z29.4.
 return s.fuse(c['box'](-41.5,41.5,-16,0,29.4,30.5)).clean()
def build():
 s=end_frame();assert s.isValid() and len(s.Solids())==1
 for ext in ['step','stl']:cq.exporters.export(s,str(O/('end-frame.'+ext)))
 q=cq.importers.importStep(str(O/'end-frame.step')).val();assert q.isValid() and len(q.Solids())==1
 for n in ['tension-rod','printed-nut']:
  for ext in ['step','stl']:shutil.copy2(P/'balanced-candidate'/(n+'.'+ext),O/(n+'.'+ext))
 (O/'geometry.json').write_text(json.dumps(dict(volume_mm3=s.Volume(),rod_axes_xz_mm=m['RODS'],source_SHA256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),scope='Upper-rail reinforcement candidate, not selected or physically qualified.'),indent=2))
if __name__=='__main__':build()
