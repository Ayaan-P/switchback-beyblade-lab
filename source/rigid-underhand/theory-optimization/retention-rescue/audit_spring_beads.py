"""Inspect emitted model beads at the actual spring beam and cam nose.
This checks slicer omission/rounding, NOT printed bead quality or fit.
"""
from pathlib import Path
import json,zipfile,re,math
from shapely.geometry import LineString,box
from shapely import union_all
P=Path(__file__).resolve().parent;O=P/'manufacturing-candidate';r=json.loads((O/'slices.json').read_text());plate=next(x for x in r if x['plate']=='02-retention-springs');z=zipfile.ZipFile(O/plate['path']);lines=z.read('Metadata/plate_1.gcode').decode().splitlines();pos={'X':0.,'Y':0.,'Z':0.,'E':0.};absolute=True;feature='Custom';width=.4;low=[];tip=[];features={};models=0
for raw in lines:
 if raw.startswith('; FEATURE:'):feature=raw.split(':',1)[1].strip()
 if raw.startswith('; LINE_WIDTH:'):width=float(raw.split(':',1)[1])
 s=raw.split(';',1)[0].strip();p=s.split()
 if not p:continue
 cmd=p[0]
 if cmd=='M82':absolute=True;continue
 if cmd=='M83':absolute=False;continue
 vals={m.group(1):float(m.group(2)) for m in re.finditer(r'([XYZE])([-+]?(?:\d*\.\d+|\d+)(?:[eE][-+]?\d+)?)',s)}
 if cmd=='G92':pos.update(vals);continue
 if cmd not in ['G0','G1']:continue
 old=pos.copy();pos.update({k:v for k,v in vals.items() if k!='E'});de=0.
 if 'E' in vals:
  de=vals['E']-old['E'] if absolute else vals['E'];pos['E']=vals['E'] if absolute else old['E']+vals['E']
 if de<=0 or math.hypot(pos['X']-old['X'],pos['Y']-old['Y'])<1e-7:continue
 if any(q in feature.lower() for q in ['support','brim','skirt','custom','wipe']):continue
 features[feature]=features.get(feature,0)+1;models+=1
 seg=LineString([(old['X'],old['Y']),(pos['X'],pos['Y'])]).buffer(width/2)
 if .19<=pos['Z']<=3.15:low.append(seg)
 if 6.0<=pos['Z']<=8.05:tip.append(seg)
L=union_all(low);T=union_all(tip);rows=[]
for y in [95.,112.]:
 line=LineString([(96.3,y+5.8),(116.1,y+5.8)]);missing=line.difference(L).length;probe=T.intersection(box(115.4,y-1,117.1,y+2));assert not probe.is_empty,'Cam nose not deposited';loss=probe.bounds[1]-y
 rows.append(dict(instance_y=y,critical_beam_missing_length_mm=missing,cam_tip_loss_mm=loss));assert missing<.1 and -.2<loss<.2,rows[-1]
out=dict(model_extrusion_segments=models,features=features,actual_spring_checks=rows,printer_submitted=False,scope='Native Gcode centreline/nominal width reconstruction, not measured extrusion dimensions. Critical free beam deposited continuously; cam tip truncation bounded relative to CAD.')
(O/'critical-bead-audit.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))
