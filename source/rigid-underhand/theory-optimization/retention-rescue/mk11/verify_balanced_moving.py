"""Exercise whole-retrofit moving clearances with the balanced frame/tie axes.
Original modeled beam bounds are deliberately NOT copied onto changed geometry.
"""
from pathlib import Path
import json,hashlib
P=Path(__file__).resolve().parent;ROOT=P.parent;O=P/'balanced-candidate'
src=ROOT/'check_complete_repair.py';text=src.read_text();needle="c=runpy.run_path(str(P/'clamp_revision.py'))";assert text.count(needle)==1;text=text.replace(needle,needle+";c['RODS']=[(-46.,16.),(0.,48.),(46.,16.)]")
text=text.replace("'clamp-candidate'","'mk11/balanced-candidate'").replace("'clamp-candidate/end-frame.step'","'mk11/balanced-candidate/end-frame.step'")
text=text.split('# Engineering bounds, explicitly NOT')[0]
ns={'__file__':str(src),'__name__':'mk11_collision_check'};exec(compile(text,str(src),'exec'),ns)
rows=ns['rows'];fail=[r for r in rows if r['overlap_mm3']>1e-4];report=dict(checks=len(rows),failures=fail,native_end_face_contacts=ns['native'],source_verifier_SHA256=hashlib.sha256(src.read_bytes()).hexdigest(),frame_STL_SHA256=hashlib.sha256((O/'end-frame.stl').read_bytes()).hexdigest(),scope='Actual moving-part checks with new frame/tie axes; baseline beam approximations excluded. Not contact release dynamics or loaded journal alignment qualification.')
(O/'moving-checks.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2));assert not fail
