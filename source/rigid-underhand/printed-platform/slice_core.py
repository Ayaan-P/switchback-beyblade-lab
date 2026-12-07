"""Explicit P2S offline V1 plate preparation, slicing and native reopen.
No printer/network I/O. Full inherited presets resolved and read back.
"""
from pathlib import Path
import sys,json,hashlib,subprocess,tempfile,zipfile,xml.etree.ElementTree as ET,importlib.util,os,math
import numpy as np
import trimesh as tr
P=Path(__file__).resolve().parent
ENG=P  # bundled resolver; no dependency on another project's source tree
spec=importlib.util.spec_from_file_location('v1_preset_resolver',ENG/'platform_presets.py');pr=importlib.util.module_from_spec(spec);spec.loader.exec_module(pr)
# name, material, infill, layer height, support, (part,x,y,extra rotation)
LAYOUT=[
 ('01-case','PLA',25,.20,True,[('base',10,10,None),('cover',140,10,('Z',90)),('pin-guard',210,150,None)]),
 ('02-structure','PLA',35,.16,True,[('frame',10,10,None),('sequence',10,135,None),('sequence-retainer',155,10,None),('guide-back',185,10,None)]),
 ('03-drive-release','PLA',100,.12,True,[('compound',10,10,None),('compound-middle',70,10,None),('wheel',130,10,None),('shaft-driver',215,10,None),('cam-left',10,80,None),('cam-right',40,80,None),('jaw',90,80,None),('jaw',110,80,None),('jaw',130,80,None),('pusher',10,145,None),('rack-handle',150,145,None)]),
 ('04-rack','PLA',100,.16,False,[('rack',4,4,None)]),
 ('05-flexure-fork','PETG',100,.16,True,[('fork',20,20,('X',90)),('carrier',125,20,None)])]

def prepare():
 manifest=json.loads((P/'manufacturing-manifest.json').read_text());parts={p['name']:p for p in manifest['parts']};reports=[]
 for tag,mat,infill,layer,support,items in LAYOUT:
  O=P/'plates'/tag;O.mkdir(parents=True,exist_ok=True);scene=tr.Scene();instances=[]
  for i,(n,x,y,rotation) in enumerate(items):
   row=parts[n];src=P/row['print_STL'];assert hashlib.sha256(src.read_bytes()).hexdigest()==row['print_SHA256'],('stale source',n)
   mesh=tr.load_mesh(src);T=np.eye(4)
   if rotation:
    a,deg=rotation;T=tr.transformations.rotation_matrix(math.radians(deg),dict(X=(1,0,0),Y=(0,1,0),Z=(0,0,1))[a]);mesh.apply_transform(T)
   shift=np.array([x,y,0])-mesh.bounds[0];T[:3,3]+=shift;mesh.apply_translation(shift)
   assert np.all(mesh.bounds[0]>=-1e-4) and np.all(mesh.bounds[1,:2]<252.5),(tag,n,mesh.bounds.tolist())
   name=f'{i+1:02d}-{n}';mesh.export(O/(name+'.stl'));back=tr.load_mesh(O/(name+'.stl'))
   assert back.is_volume and back.body_count==1,(tag,n)
   scene.add_geometry(back,node_name=name,geom_name=name)
   instances.append(dict(id=name,part=n,source_SHA256=row['print_SHA256'],canonical_print_to_plate=T.tolist(),plate_to_assembly=(np.array(row['print_to_assembly'])@np.linalg.inv(T)).tolist(),bounds=back.bounds.tolist()))
  (O/'input.3mf').write_bytes(scene.export(file_type='3mf'))
  profiles={k:pr.compose(k,n) for k,n in [('machine','Bambu Lab P2S 0.4 nozzle'),('process','0.16mm High Quality @BBL P2S'),('filament',f'Generic {mat} @BBL P2S')]}
  profiles['process'].update(curr_bed_type='Textured PEI Plate',layer_height=str(layer),wall_loops='5' if infill==100 else '4',wall_generator='arachne',sparse_infill_density=f'{infill}%',sparse_infill_pattern='zig-zag' if infill==100 else 'gyroid',enable_support='1' if support else '0',support_type='tree(auto)',support_on_build_plate_only='0',support_top_z_distance='0.24' if layer==.12 else '0.32',enable_arc_fitting='0',brim_type='outer_only' if support else 'no_brim',brim_width='4',xy_hole_compensation='0.05',xy_contour_compensation='0',elefant_foot_compensation='0.15')
  for key,d in profiles.items():(O/(key+'.json')).write_text(json.dumps(d,indent=2))
  row=dict(plate=tag,material=mat,infill=infill,layer_height=layer,instances=instances,input_3mf_SHA256=hashlib.sha256((O/'input.3mf').read_bytes()).hexdigest(),profile_assumption='Offline P2S 0.4mm / textured PEI; generic formulation. Live nozzle/plate/spool not queried; must match before submission.',xy_hole_radius_compensation_mm=.05)
  (O/'layout.json').write_text(json.dumps(row,indent=2));reports.append(row)
 names=[r['part'] for p in reports for r in p['instances']]
 for n,row in parts.items():assert names.count(n)==row['quantity'],(n,names.count(n),row['quantity'])
 (P/'plate-inputs.json').write_text(json.dumps(reports,indent=2));return reports

def slice_one(tag,plate_root=None):
 O=(P/'plates' if plate_root is None else Path(plate_root))/tag;layout=json.loads((O/'layout.json').read_text());profiles={k:json.loads((O/(k+'.json')).read_text()) for k in ('machine','process','filament')}
 outname=f'Launcher-V1-{tag}.3mf'
 env=os.environ.copy()
 for key in ('XDG_CONFIG_HOME','XDG_DATA_HOME','XDG_CACHE_HOME','XDG_STATE_HOME'):env.pop(key,None)
 with tempfile.TemporaryDirectory() as td:
  cmd=['nice','-n','10','flatpak','run','--unshare=network','com.bambulab.BambuStudio','--datadir',td,'--arrange','0','--orient','0','--load-settings',str(O/'machine.json')+';'+str(O/'process.json'),'--load-filaments',str(O/'filament.json'),'--slice','1','--outputdir',str(O),'--export-3mf',outname,str(O/'input.3mf')]
  (O/'command.json').write_text(json.dumps(cmd,indent=2))
  with (O/'slice.log').open('w') as log:result=subprocess.run(cmd,env=env,stdout=log,stderr=subprocess.STDOUT)
  if result.returncode:raise RuntimeError(f'{tag} slicing failed code{result.returncode}; inspect {O}/slice.log and result.json')
 path=O/outname
 with zipfile.ZipFile(path) as z:
  assert z.testzip() is None
  settings=json.loads(z.read('Metadata/project_settings.config'));g=z.read('Metadata/plate_1.gcode')
  assert hashlib.md5(g).hexdigest()==z.read('Metadata/plate_1.gcode.md5').decode().strip().lower()
  for key in ('machine_start_gcode','machine_end_gcode','nozzle_diameter'):
   assert settings[key]==profiles['machine'][key],(tag,key)
  for key in ('sparse_infill_pattern','sparse_infill_density','wall_loops','layer_height','wall_generator','support_type','enable_support','brim_type','xy_hole_compensation'):
   assert str(settings[key])==str(profiles['process'][key]),(tag,key,settings[key],profiles['process'][key])
  assert float(settings['filament_density'][0])>1
  root=ET.fromstring(z.read('Metadata/slice_info.config'));meta={t.attrib['key']:t.attrib['value'] for t in root.iter('metadata') if 'key' in t.attrib and 'value' in t.attrib}
  assert meta.get('outside')=='false',(tag,meta)
  (O/'slice-metadata.json').write_text(json.dumps(meta,indent=2))
  (O/'verified-settings.json').write_text(json.dumps({k:settings.get(k) for k in ('printer_model','nozzle_diameter','filament_type','filament_density','nozzle_temperature','layer_height','wall_loops','wall_generator','sparse_infill_density','sparse_infill_pattern','enable_support','support_type','support_top_z_distance','brim_type','brim_width','xy_hole_compensation')},indent=2))
 with tempfile.TemporaryDirectory() as td:
  with (O/'reopen.log').open('w') as log:subprocess.run(['flatpak','run','--unshare=network','com.bambulab.BambuStudio','--datadir',td,'--info',str(path)],stdout=log,stderr=subprocess.STDOUT,env=env,check=True)
 report=dict(plate=tag,path=str(path.relative_to(P)),SHA256=hashlib.sha256(path.read_bytes()).hexdigest(),Gcode_SHA256=hashlib.sha256(g).hexdigest(),instances=len(layout['instances']),material=layout['material'],grams=float(meta['weight']),estimated_seconds=float(meta['prediction']),slice_return_code=0,native_reopen_return_code=0,printer_submitted=False)
 (O/'verified-slice.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True);return report

if __name__=='__main__':
 if len(sys.argv)==1 or sys.argv[1]=='prepare':prepare()
 else:
  for tag in sys.argv[1:]:slice_one(tag)
