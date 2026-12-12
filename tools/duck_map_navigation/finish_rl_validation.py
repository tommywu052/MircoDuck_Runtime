"""Wait for the running ssh-cam job, fetch its export, then run local validation.

Immediate pipeline continuation, not a scheduled automation. Bounded to two
hours waiting. Never connects to Duck, deploys, or marks a model hardware-ready.
"""
import argparse
import hashlib
import json
import os
import re
from pathlib import Path
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
REMOTE = '/home/tommywu/duck_rl_navigation_20261125'


def remote(script):
    # Only fixed, application-owned paths/commands are passed by this module.
    result = subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=10','cam',
                             "wsl -- bash -lc '"+script+"'"],capture_output=True,text=True,timeout=45)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or result.stdout.strip())
    return result.stdout


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--detach',action='store_true')
    p.add_argument('--model-dir',type=Path,help='Validate an existing local export without waiting for training')
    p.add_argument('--tag',default='r2')
    args = p.parse_args()
    if not re.fullmatch(r'r[0-9]+',args.tag):
        raise ValueError('Training tag must be r followed by digits')
    out = args.out.resolve()
    out.mkdir(parents=True,exist_ok=True)
    state_file = out/'pipeline.json'
    if args.detach:
        if state_file.exists():
            raise RuntimeError('Existing pipeline output; inspect it before starting another worker')
        with (out/'pipeline.log').open('w') as log:
            argv = [sys.executable,str(Path(__file__).resolve()),'--out',str(out),'--tag',args.tag]
            if args.model_dir:
                argv += ['--model-dir',str(args.model_dir.resolve())]
            child = subprocess.Popen(argv,
                                     stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,
                                     creationflags=subprocess.CREATE_NO_WINDOW if os.name=='nt' else 0,
                                     start_new_session=os.name!='nt',cwd=ROOT)
        print(json.dumps(dict(pid=child.pid,status_file=str(state_file))))
        return
    state = dict(pid=os.getpid(),started_unix=time.time(),deployment_ready=False,robot_commands_sent=0)
    def save(phase,**kw):
        state.update(phase=phase,updated_unix=time.time(),**kw)
        tmp = state_file.with_suffix('.tmp')
        tmp.write_text(json.dumps(state,indent=2),encoding='utf-8')
        tmp.replace(state_file)
    try:
        save('preparing')
        deadline = time.monotonic()+7200
        while not args.model_dir and time.monotonic()<deadline:
            try:
                job_name = 'training-job.json' if args.tag=='r2' else 'training-job-'+args.tag+'.json'
                job = json.loads(remote('cat '+REMOTE+'/'+job_name))
                save('waiting_for_training',remote_status=job['status'],remote_pid=job['pid'])
                if job['status']=='failed':
                    raise ValueError('Training/export failed; inspect remote job log')
                if job['status']=='trained_not_qualified':
                    break
            except (RuntimeError,subprocess.TimeoutExpired) as e:
                save('waiting_for_training',connection_problem=str(e))
            time.sleep(30)
        if not args.model_dir and time.monotonic() >= deadline:
            raise TimeoutError('Training did not finish within the two-hour observation window')
        model = args.model_dir.resolve() if args.model_dir else out/'model'
        if not args.model_dir:
            save('fetching_trained_model')
            export = REMOTE+'/trained-'+args.tag+'-export'
            remote('cp '+export+'/policy.onnx /mnt/c/Users/camkey/duck_rl_'+args.tag+'.onnx; '
                   'cp '+export+'/manifest.json /mnt/c/Users/camkey/duck_rl_'+args.tag+'.json')
            model.mkdir(exist_ok=False)
            for source,target in [('duck_rl_'+args.tag+'.onnx','policy.onnx'),('duck_rl_'+args.tag+'.json','manifest.json')]:
                subprocess.run(['scp','-o','BatchMode=yes','cam:'+source,str(model/target)],check=True,timeout=120)
        manifest = json.loads((model/'manifest.json').read_text())
        if hashlib.sha256((model/'policy.onnx').read_bytes()).hexdigest()!=manifest['navigation_sha256']:
            raise ValueError('Downloaded model checksum mismatch')
        sources = {p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in HERE.glob('*rl*.py')}
        (out/'source-hashes.json').write_text(json.dumps(sources,indent=2))
        results = []
        for routing in ('direct','astar'):
            for case in ('straight','route','detour','noise','restrained5','turn_translation','pc_faults',
                         'tof_delay','sudden_obstacle'):
                name = routing+'-'+case
                folder = out/name
                save('simulating',case=name,completed_cases=len(results),model_sha256=manifest['navigation_sha256'])
                argv = [sys.executable,str(HERE/'sim_rl_navigation.py'),'--model',str(model/'policy.onnx'),
                        '--manifest',str(model/'manifest.json'),'--routing',routing,'--scenario',case,
                        '--slow-distance','.08','--out',str(folder),'--seconds','150']
                if case in ('route','detour','pc_faults','sudden_obstacle'):
                    argv.append('--video')
                with (out/(name+'.log')).open('w') as log:
                    code = subprocess.run(argv,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=900).returncode
                report = json.loads((folder/'navigation.json').read_text()) if (folder/'navigation.json').exists() else {}
                summary = dict(case=name,returncode=code,completed=report.get('completed',False),
                               failure=report.get('failure'),contacts=report.get('contacts'),
                               true_errors_m=[v['truth_error_m'] for v in report.get('arrivals',[])],
                               fault_checks=report.get('fault_checks',{}),
                               report=str(folder/'navigation.json'))
                results.append(summary)
                (out/'results.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
        passed = all(r['returncode']==0 and r['completed'] and r['contacts']==0 and not r['failure']
                     and all(v for v in r['fault_checks'].values() if isinstance(v,bool)) for r in results)
        save('simulation_review_required' if passed else 'behavior_failed',results=results,completed_cases=len(results),
             note='All true-position errors and videos still require review. No automatic deployment approval.')
    except Exception as e:
        save('failed',error=str(e))
        raise


if __name__ == '__main__':
    main()
