"""Refresh only the relieved shaft; retain exact solved spring files."""
from pathlib import Path
import runpy,json,hashlib
P=Path(__file__).resolve().parent;c=runpy.run_path(str(P/'coupling_revision.py'));O=P/'detent-candidate';cq=c['cq'];s=c['output']();assert s.isValid() and len(s.Solids())==1
cq.exporters.export(s,str(O/'output-shaft-detent.step'));cq.exporters.export(s,str(O/'output-shaft-detent.stl'));back=cq.importers.importStep(str(O/'output-shaft-detent.step')).val();assert back.isValid() and len(back.Solids())==1
r=json.loads((O/'parts.json').read_text());r['source_SHA256']=hashlib.sha256((P/'coupling_revision.py').read_bytes()).hexdigest();r['underside_wing_relief_mm']=.25
for row in r['parts']:
 if row['name']=='output-shaft-detent':row['volume_mm3']=s.Volume();b=s.BoundingBox();row['bounding_box_mm']=[b.xlen,b.ylen,b.zlen]
r['CAD_mass_g_assuming_density_1p27']=sum(a['quantity']*a['volume_mm3']*.00127 for a in r['parts']);(O/'parts.json').write_text(json.dumps(r,indent=2));print('Refreshed shaft; preserved exact solved spring and screw; CAD mass',r['CAD_mass_g_assuming_density_1p27'])
