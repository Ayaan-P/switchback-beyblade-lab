"""Offline P2S PETG manufacturing inspection; NEVER submits a print.
Two real replacement-parts plates, not fit coupons. Protect runtime tmpfs.
"""
from pathlib import Path
import os,tempfile,importlib.util,json,math,hashlib,sys
import numpy as np,trimesh
from shapely.geometry import Polygon,box as rect
import shapely
P=Path(__file__).resolve().parent;O=P/'manufacturing-candidate';O.mkdir(exist_ok=True)
BASE=P.parent.parent/'printed-platform';spec=importlib.util.spec_from_file_location('slicer',BASE/'slice_core.py');s=importlib.util.module_from_spec(spec);spec.loader.exec_module(s);s.P=O
FILES={n:P/d/f for n,d,f in [('end-frame','clamp-candidate','end-frame.stl'),('tension-rod','clamp-candidate','tension-rod.stl'),('printed-nut','clamp-candidate','printed-nut.stl'),('output-shaft-detent','detent-candidate','output-shaft-detent.stl'),('spring-finger','detent-candidate','spring-finger.stl'),('printed-coarse-screw','detent-candidate','printed-coarse-screw.stl')]}
ORIENT={'end-frame':('X',90),'tension-rod':('Z',0),'printed-nut':('Z',0),'output-shaft-detent':('X',180),'spring-finger':('X',-90),'printed-coarse-screw':('Z',0)}
LAYOUT=[('01-clamp-and-outlet',True,[('tension-rod',8,8),('tension-rod',31,8),('tension-rod',54,8),('end-frame',79,8),('end-frame',79,82),('printed-nut',79,160),('printed-nut',105,160),('printed-nut',79,187),('output-shaft-detent',134,160)]),('02-retention-springs',False,[('spring-finger',95,95),('spring-finger',95,112),('printed-coarse-screw',130,95),('printed-coarse-screw',147,95)])]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def footprint(t):
    polys=[]
    for q in t.triangles[:,:,:2]:
        poly=Polygon(q)
        if poly.area>1e-8:polys.append(poly)
    return shapely.union_all(polys)
def prepare():
    (O/'print').mkdir(exist_ok=True);oriented={};meta=[];counts={n:0 for n in FILES}
    for n,src in FILES.items():
        t=trimesh.load_mesh(src);assert t.is_volume,n;axis,deg=ORIENT[n];T=trimesh.transformations.rotation_matrix(math.radians(deg),dict(X=(1,0,0),Y=(0,1,0),Z=(0,0,1))[axis]);t.apply_transform(T);shift=-t.bounds[0];t.apply_translation(shift);T[:3,3]+=shift
        path=O/'print'/(n+'.stl');t.export(path);back=trimesh.load_mesh(path);assert back.is_volume
        oriented[n]=back;meta.append(dict(name=n,source=str(src.relative_to(P)),source_SHA256=sha(src),print_SHA256=sha(path),source_to_print=T.tolist(),print_extents_mm=back.extents.tolist(),CAD_mass_g_assuming_density_1p27=float(back.volume*.00127)))
    for tag,support,items in LAYOUT:
        dest=O/'plates'/tag;dest.mkdir(parents=True,exist_ok=True);scene=trimesh.Scene();instances=[];foot=[]
        for i,(n,x,y) in enumerate(items):
            t=oriented[n].copy();t.apply_translation((x,y,0));assert min(t.bounds[0,:2])>=4 and max(t.bounds[1,:2])<252,(tag,n,t.bounds.tolist())
            fp=footprint(t)
            for old,poly in zip(instances,foot):assert fp.distance(poly)>7.9,(tag,n,old['part'],'less than 8mm model separation',fp.distance(poly))
            name=f'{i+1:02d}-{n}';scene.add_geometry(t,node_name=name,geom_name=name);instances.append(dict(id=name,part=n,bounds=t.bounds.tolist(),print_to_plate_translation=[x,y,0]));foot.append(fp);counts[n]+=1
        (dest/'input.3mf').write_bytes(scene.export(file_type='3mf'));(dest/'layout.json').write_text(json.dumps(dict(material='PETG',instances=instances,printer_submitted=False),indent=2))
        profiles={k:s.pr.compose(k,n) for k,n in [('machine','Bambu Lab P2S 0.4 nozzle'),('process','0.16mm High Quality @BBL P2S'),('filament','Generic PETG @BBL P2S')]}
        label=f'Switchback-Rescue-{tag}-PETG-P2S'
        profiles['process'].update(print_settings_id=label,name=label,curr_bed_type='Textured PEI Plate',layer_height='0.16',wall_loops='5',wall_generator='arachne',sparse_infill_density='100%',sparse_infill_pattern='zig-zag',enable_support='1' if support else '0',support_type='tree(auto)',support_on_build_plate_only='1',support_top_z_distance='0.32',enable_arc_fitting='0',brim_type='outer_only',brim_width='4',xy_hole_compensation='0.05',xy_contour_compensation='0',elefant_foot_compensation='0.15')
        profiles['filament'].update(filament_settings_id=['PlastKyro-Transparent-PETG-P2S-255C'],name='PlastKyro-Transparent-PETG-P2S-255C',filament_type=['PETG'],filament_colour=['#FFFFFF00'],filament_density=['1.27'],filament_max_volumetric_speed=['8'],nozzle_temperature=['255'],nozzle_temperature_initial_layer=['255'],nozzle_temperature_range_low=['230'],nozzle_temperature_range_high=['270'],textured_plate_temp=['75'],textured_plate_temp_initial_layer=['75'])
        for k,v in profiles.items():(dest/(k+'.json')).write_text(json.dumps(v,indent=2))
    assert counts=={'end-frame':2,'tension-rod':3,'printed-nut':3,'output-shaft-detent':1,'spring-finger':2,'printed-coarse-screw':2},counts
    (O/'manufacturing.json').write_text(json.dumps(dict(parts=meta,counts=counts,assembly_parts=sum(counts.values()),note='All replacement parts; not test coupons. Structural/contact/physical acceptance incomplete. No printer dispatch.'),indent=2));print('PREPARED',sum(counts.values()),'parts on',len(LAYOUT),'plates',flush=True)
def slices():
    # New short, task-owned disk directory, not /run/user/$UID. Leave the
    # user's active Studio, desktop runtime files, and credentials untouched.
    dbus=os.environ.get('DBUS_SESSION_BUS_ADDRESS',f'unix:path=/run/user/{os.getuid()}/bus');reports=[]
    with tempfile.TemporaryDirectory(prefix='bb-rescue-') as runtime:
        os.chmod(runtime,0o700)
        os.environ['XDG_RUNTIME_DIR']=runtime;os.environ['DBUS_SESSION_BUS_ADDRESS']=dbus
        for tag,_,_ in LAYOUT:reports.append(s.slice_one(tag))
    (O/'slices.json').write_text(json.dumps(reports,indent=2));print('ACTUAL_SLICED_GRAMS',sum(r['grams'] for r in reports),'SECONDS',sum(r['estimated_seconds'] for r in reports),flush=True)
if __name__=='__main__':
    prepare()
    if '--slice' in sys.argv:slices()
