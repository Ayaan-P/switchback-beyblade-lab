"""Finite sequential contact comparison; saves every case as it finishes."""
from pathlib import Path
import subprocess,json,sys,hashlib
P=Path(__file__).resolve().parent;O=P/'pull-contact-bench';O.mkdir(exist_ok=True)
JOBS=[('calibration-coarse','ideal-old',2e-5,'rack','pull'),('calibration-fine','ideal-old',1e-5,'rack','pull'),('old-pull','nominal-old',2e-5,'rack','pull'),('old-push','nominal-old',2e-5,'rack','push'),('old-hook-drive','nominal-old',2e-5,'hooks','pull'),('new-pull','nominal-new',2e-5,'rack','pull'),('grown-old-pull','grown-old',2e-5,'rack','pull'),('grown-new-pull','grown-new',2e-5,'rack','pull'),('shifted-new-pull','misregistered-new',2e-5,'rack','pull'),('shifted-new-hook-drive','misregistered-new',2e-5,'hooks','pull')]
rows=[];expected_hash=hashlib.sha256((P/'pull_contact_bench.py').read_bytes()).hexdigest()
for label,case,dt,mode,direction in JOBS:
    cmd=[sys.executable,'-I','-W','ignore','-B',str(P/'pull_contact_bench.py'),'--case',case,'--dt',str(dt),'--mode',mode,'--direction',direction,'--label',label]
    with (O/(label+'.log')).open('w') as f:r=subprocess.run(cmd,cwd=P,stdout=f,stderr=subprocess.STDOUT,timeout=240)
    data=json.loads((O/(label+'.json')).read_text()) if (O/(label+'.json')).exists() else {}
    row=dict(label=label,returncode=r.returncode,case=case,mode=mode,direction=direction,dt=dt,pull_mm=data.get('pull_mm'),completed_stroke=data.get('completed_stroke'),elapsed_sim_s=data.get('elapsed_sim_s'),max_mesh_phase_violation_rad=data.get('max_involute_phase_violation_rad'),max_penetration_m=data.get('contact_summary',{}).get('max_penetration_m'),source_hash_matches=data.get('source_SHA256')==expected_hash)
    rows.append(row);(O/'comparison-progress.json').write_text(json.dumps(dict(expected=len(JOBS),completed=len(rows),rows=rows),indent=2));print(json.dumps(row),flush=True)
    assert r.returncode==0 and row['source_hash_matches'],'Case failed or source drifted; inspect exact log'
    if label=='calibration-fine':
        coarse=json.loads((O/'calibration-coarse.json').read_text());fine=data
        rel=abs(fine['elapsed_sim_s']-coarse['elapsed_sim_s'])/coarse['elapsed_sim_s']
        assert coarse['completed_stroke'] and fine['completed_stroke'] and rel<.05,'Ideal half-step calibration diverged; stop comparison'
assert len(rows)==len(JOBS)
(O/'comparison.json').write_text(json.dumps(dict(expected=len(JOBS),completed=len(rows),all_executed=True,rows=rows,scope='Conditional planar pull investigation, not a tested launcher or a root-cause assertion about the physical print.'),indent=2));print('COMPARISON_FINISHED',len(rows),'cases',flush=True)
