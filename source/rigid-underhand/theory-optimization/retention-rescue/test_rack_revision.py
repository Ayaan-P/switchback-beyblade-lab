"""Same real-mesh test on old and candidate racks; --original must fail."""
from pathlib import Path
import sys,runpy,json,math
import numpy as np
import trimesh
from shapely.affinity import rotate
P=Path(__file__).resolve().parent
probe=runpy.run_path(str(P/'diagnose_interfaces.py'));section=probe['section']
base=P.parent/'integrated-launcher';original='--original' in sys.argv
file=base/'rack.stl' if original else P/'rack-candidate/rack-relieved.stl'
rack=section(trimesh.load_mesh(file),8).buffer(.15,join_style='mitre');gear=section(trimesh.load_mesh(base/'input-gear.stl'),8).buffer(.15,join_style='mitre')
rp=4.5/math.pi*9;rows=[]
from shapely.affinity import translate
for phase in np.linspace(0,4.5,19):
    R=translate(rack,xoff=float(phase));nominal=10+phase/rp*180/math.pi
    free=[a for a in np.linspace(-4,4,321) if R.intersection(rotate(gear,nominal+float(a),origin=(0,0))).area<1e-5]
    rows.append(dict(phase_mm=float(phase),free=bool(free),backlash_mm=(float(max(free)-min(free))*math.pi/180*rp if free else 0.)))
report=dict(original=original,source=str(file),growth_each_mm=.15,rows=rows)
(P/'interface-investigation'/('rack-original-regression.json' if original else 'rack-candidate-regression.json')).write_text(json.dumps(report,indent=2))
assert all(r['free'] and r['backlash_mm']>.05 for r in rows), 'Profile-growth tolerance fails'
assert all(r['backlash_mm']<1.2 for r in rows),'Excessive backlash; no loose/freewheeling repair'
print('PASS',len(rows),'phases, 0.15mm growth EACH; minimum backlash',min(r['backlash_mm'] for r in rows))
