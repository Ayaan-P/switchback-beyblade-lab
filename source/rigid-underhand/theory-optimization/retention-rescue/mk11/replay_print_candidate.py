"""Replay solved fingers against this revision, without changing old reports."""
from pathlib import Path
P=Path(__file__).resolve().parent;ROOT=P.parent;DEST=P/'upper-rail-candidate';src=ROOT/'replay_elastic_release.py';text=src.read_text()
old="cl=runpy.run_path(str(P/'clamp_revision.py'))";assert text.count(old)==1;text=text.replace(old,old+";cl['RODS']=[(-46.,16.),(0.,48.),(46.,16.)]")
text=text.replace("P/'clamp-candidate'","P/'mk11/upper-rail-candidate'")
text=text.replace("str(O/f'deformed-","str(DEST/f'deformed-")
old="P/'detent-candidate/elastic-replay.json'";assert text.count(old)==1;text=text.replace(old,"P/'mk11/upper-rail-candidate/elastic-replay.json'")
exec(compile(text,str(src),'exec'),{'__file__':str(src),'__name__':'__main__','DEST':DEST})
