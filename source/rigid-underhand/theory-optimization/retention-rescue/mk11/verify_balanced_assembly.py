"""Run unchanged geometry thresholds on relocated-tie frame, then render it."""
from pathlib import Path
import hashlib,json
P=Path(__file__).resolve().parent;ROOT=P.parent;O=P/'balanced-candidate';axes=[(-46.,16.),(0.,48.),(46.,16.)]
for filename in ['verify_clamp_revision.py','render_clamp_candidate.py']:
 src=ROOT/filename;text=src.read_text();old="c=runpy.run_path(str(P/'clamp_revision.py'))";assert text.count(old)==1;text=text.replace(old,old+";c['RODS']="+repr(axes))
 old="O=P/'clamp-candidate'";assert text.count(old)==1;text=text.replace(old,"O=P/'mk11/balanced-candidate'");text=text.replace('SWITCHBACK REPAIR |','MK1.1 BALANCED LOAD-PATH CANDIDATE |')
 (O/(filename+'.provenance.json')).write_text(json.dumps(dict(original_source_SHA256=hashlib.sha256(src.read_bytes()).hexdigest(),new_rod_axes=axes,frame_STL_SHA256=hashlib.sha256((O/'end-frame.stl').read_bytes()).hexdigest(),changes='Only candidate mesh folder, tie-axis positions and render title. Geometry thresholds and service paths unchanged.'),indent=2))
 exec(compile(text,str(src),'exec'),{'__file__':str(src),'__name__':'__main__'})
