"""Command-mean tracking errors on fresh disturbed probe replicas."""
import argparse,json
from pathlib import Path
import numpy as np
from analyze_navigation_response import summarize


def metrics(report):
    s=summarize(report);commands=[];actual=[]
    for row in s['rows']:
        for twist in row.get('actual_twist',[]):commands.append(row['command']);actual.append(twist)
    c=np.array(commands);a=np.array(actual);active=np.any(c!=0,axis=1);e=a-c
    forward=c[:,0]>=.015;yaw=np.abs(c[:,2])>=.15
    return dict(task=s['task'],seed=s['seed'],falls=s['falls'],resets=sum(r['resets'] for r in s['rows']),
        command_mean_mae=np.abs(e[active]).mean(axis=0).tolist(),
        normalized_tracking_error=float(np.mean((e[active,0]/.025)**2+(e[active,2]/.15)**2)),
        forward_stalled_replicas=int((forward & (a[:,0]<.005)).sum()),forward_replicas=int(forward.sum()),
        yaw_stalled_replicas=int((yaw & (np.abs(a[:,2])<.03)).sum()),yaw_replicas=int(yaw.sum()),
        yaw_wrong_sign_replicas=int((yaw & (a[:,2]*np.sign(c[:,2])<-.03)).sum()),
        forward_overshoot_replicas=int((active & (a[:,0]>c[:,0]+.04)).sum()),summary=s)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('folder',type=Path);a=parser.parse_args();out={}
    for label in ['baseline','calibrated','yaw']:
        f=a.folder/('verify-'+label)/'report.json'
        if f.exists():out[label]=metrics(json.loads(f.read_text()))
    (a.folder/'response-comparison.json').write_text(json.dumps(out,indent=2))
    print(json.dumps({k:{key:val for key,val in v.items() if key!='summary'} for k,v in out.items()},indent=2))
