"""Serialize official-field evaluation and fresh official-field training.

This is an immediate bounded job continuation, not a recurring automation.
Only this task's files/processes are used; no physical robot connection.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

p = argparse.ArgumentParser()
p.add_argument('--root',type=Path,required=True)
args = p.parse_args()
root = args.root.resolve()
state = dict(pid=os.getpid(),phase='waiting_for_official_evaluation',
             deployment_ready=False,robot_commands_sent=0)
def save(phase,**kw):
    state.update(phase=phase,updated_unix=time.time(),**kw)
    (root/'official-continuation.json').write_text(json.dumps(state,indent=2))

save('waiting_for_official_evaluation')
try:
    deadline = time.monotonic()+3600
    while time.monotonic()<deadline:
        report = json.loads((root/'official-field-r3-diagnostic/pipeline.json').read_text())
        if report['phase'] == 'failed':
            raise RuntimeError('Official field evaluator failed; inspect before training')
        if report['phase'] == 'diagnostic_complete_not_qualified':
            break
        time.sleep(15)
    else:
        raise TimeoutError('Official evaluation did not finish in one hour')
    metrics = [r.get('report') for r in report['results'] if r['case'] in ('mixed','barrier')]
    if len(metrics)!=2 or any(r is None for r in metrics):
        raise RuntimeError('Missing official evaluation metrics')
    if any(r['returncode'] != 0 for r in report['results']):
        raise RuntimeError('Repair the failed evaluation/video stage before training')
    save('training_official_field_from_scratch',evaluation=report)
    command = [sys.executable,str(root/'run_rl_training_job.py'),
               '--root',str(root),'--official-field','--tag','r4',
               '--iterations','1500','--num-envs','256']
    result = subprocess.run(command,timeout=12*3600)
    save('finished_review_required',returncode=result.returncode)
except Exception as exc:
    save('failed',error=repr(exc))
    raise
