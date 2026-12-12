"""Fit a bounded inverse response surface from isolated native command probes."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from analyze_navigation_response import summarize


def interpolate(xs, ys, values, x, y):
    i=np.clip(np.searchsorted(xs,x,side='right')-1,0,len(xs)-2)
    j=np.clip(np.searchsorted(ys,y,side='right')-1,0,len(ys)-2)
    a=((x-xs[i])/(xs[i+1]-xs[i]))[:,None]
    b=((y-ys[j])/(ys[j+1]-ys[j]))[:,None]
    return (1-a)*((1-b)*values[i,j]+b*values[i,j+1])+a*((1-b)*values[i+1,j]+b*values[i+1,j+1])


def fit(report):
    summary=summarize(report)
    if summary['falls'] or any(row['resets'] for row in summary['rows']):
        raise ValueError('Response identification contains falls/resets')
    xs=np.unique([r['command'][0] for r in summary['rows']])
    ys=np.unique([r['command'][2] for r in summary['rows']])
    if len(xs)*len(ys)!=len(summary['rows']):raise ValueError('Incomplete command grid')
    mean=np.zeros((len(xs),len(ys),3));spread=np.zeros_like(mean)
    samples=report['response_probe']['samples'];times=np.array([s['t'] for s in samples])
    native=np.array([s['native'] for s in samples]);twist=np.array([s['twist'] for s in samples])
    for index,row in enumerate(summary['rows']):
        i=np.searchsorted(xs,row['command'][0]);j=np.searchsorted(ys,row['command'][2])
        count=report['response_probe']['replicas'];start=index*count
        replicas=[];valid_counts=[]
        for env_id in range(start,start+count):
            stable=np.all(np.abs(native[:,env_id]-np.array(row['command']))<np.array([.003,.003,.015]),axis=1)
            # Dropout braking and its recovery transient are not gait dead zones.
            # Require 0.5 s of settled delivered native input before identifying.
            settled=np.convolve(stable.astype(int),np.ones(5,dtype=int),'full')[:len(stable)]==5
            mask=settled & (times>=4.) & (times<9.5)
            valid_counts.append(int(mask.sum()))
            if mask.sum()>=20:replicas.append(twist[mask,env_id].mean(axis=0))
        if len(replicas)<3:raise ValueError('Insufficient settled native samples: '+str(row['command']))
        replicas=np.array(replicas)
        row['identification_actual_twist']=replicas.tolist();row['settled_samples_per_replica']=valid_counts
        mean[i,j]=np.median(replicas,axis=0)
        spread[i,j]=np.std(replicas,axis=0)
    native_v,native_w=np.meshgrid(np.linspace(0,.30,151),np.linspace(-1.5,1.5,301),indexing='ij')
    uv,uw=native_v.ravel(),native_w.ravel()
    pred=interpolate(xs,ys,mean,uv,uw);uncertainty=interpolate(xs,ys,spread,uv,uw)
    desired_v=np.array([0.,.005,.01,.02,.03,.04,.05,.075,.10,.125,.15])
    desired_w=np.array([-.75,-.60,-.45,-.30,-.20,-.10,-.05,0.,.05,.10,.20,.30,.45,.60,.75])
    table=np.zeros((len(desired_v),len(desired_w),2));predicted=np.zeros((*table.shape[:2],3))
    for i,v in enumerate(desired_v):
        for j,w in enumerate(desired_w):
            if v==0 and w==0:continue
            cost=((pred[:,0]-v)/.025)**2+((pred[:,2]-w)/.15)**2
            cost+=.05*(pred[:,1]/.04)**2
            cost+=.05*((uncertainty[:,0]/.025)**2+(uncertainty[:,2]/.20)**2)
            # Weak regularization avoids needlessly large native commands and
            # resolves ties. Measured tracking errors dominate this term.
            cost+=.005*((uv/.30)**2+(uw/1.5)**2)
            if v==0:cost[uv>0]=np.inf
            k=int(cost.argmin());table[i,j]=[uv[k],uw[k]];predicted[i,j]=pred[k]
    return dict(schema=1,desired_forward=desired_v.tolist(),desired_yaw=desired_w.tolist(),
        native_table=table.tolist(),native_cap=[.30,.05,1.5],predicted_twist=predicted.tolist(),
        native_forward_grid=xs.tolist(),native_yaw_grid=ys.tolist(),measured_twist=mean.tolist(),
        measured_replica_std=spread.tolist(),source_seed=report['seed'],replicas=report['response_probe']['replicas'],
        runtime_inputs=['requested forward velocity','requested lateral velocity','requested yaw velocity'],
        calibration_only='Simulator twist is used offline for identification; runtime uses no simulator truth.',
        selection='Minimize normalized forward/yaw error with weak lateral, uncertainty and native-input penalties.'),summary


def main():
    parser=argparse.ArgumentParser();parser.add_argument('report',type=Path);parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args();r=json.loads(args.report.read_text());table,summary=fit(r)
    table['source_report_sha256']=hashlib.sha256(args.report.read_bytes()).hexdigest()
    args.out.write_text(json.dumps(table,indent=2))
    args.out.with_name('native-curve-summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(dict(source_commands=len(summary['rows']),replicas=table['replicas'],falls=summary['falls'],
                         table_shape=np.array(table['native_table']).shape)))


if __name__=='__main__':main()
