"""Offline P2S PETG slicing for the upper-rail revision; no dispatch path."""
from pathlib import Path
import sys
P=Path(__file__).resolve().parent;ROOT=P.parent;src=ROOT/'fabricate_rescue.py';text=src.read_text().replace('Switchback-Rescue-','Switchback-Mk11-PrintCandidate-')
ns={'__file__':str(src),'__name__':'mk11_offline_manufacturing'};exec(compile(text,str(src),'exec'),ns)
O=P/'print-candidate';O.mkdir(exist_ok=True);ns['O']=O;ns['s'].P=O;ns['FILES']['end-frame']=P/'upper-rail-candidate/end-frame.stl'
ns['prepare']()
if '--slice' in sys.argv:
 ns['slices']()
 src=ROOT/'audit_spring_beads.py';text=src.read_text();assert text.count("O=P/'manufacturing-candidate'")==1;text=text.replace("O=P/'manufacturing-candidate'","O=P/'mk11/print-candidate'");exec(compile(text,str(src),'exec'),{'__file__':str(src),'__name__':'__main__'})
