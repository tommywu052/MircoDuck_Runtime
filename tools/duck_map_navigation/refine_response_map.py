"""Reduce inverse-map interpolation error without changing measured data or fit weights."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from fit_native_response_curve import interpolate


def refine(source):
    xs=np.array(source['native_forward_grid']);ys=np.array(source['native_yaw_grid'])
    mean=np.array(source['measured_twist']);spread=np.array(source['measured_replica_std'])
    uv,uw=np.meshgrid(np.linspace(0,.3,151),np.linspace(-1.5,1.5,301),indexing='ij');uv=uv.ravel();uw=uw.ravel()
    pred=interpolate(xs,ys,mean,uv,uw);uncertainty=interpolate(xs,ys,spread,uv,uw)
    penalty=.05*(pred[:,1]/.04)**2+.05*((uncertainty[:,0]/.025)**2+(uncertainty[:,2]/.20)**2)
    penalty+=.005*((uv/.30)**2+(uw/1.5)**2)
    vs=np.linspace(0.,.15,61);ws=np.linspace(-.75,.75,121)
    table=np.zeros((len(vs),len(ws),2));predicted=np.zeros((len(vs),len(ws),3))
    for i,v in enumerate(vs):
        base=((pred[:,0]-v)/.025)**2+penalty
        if v==0:base=np.where(uv==0,base,np.inf)
        for j,w in enumerate(ws):
            if v==0 and abs(w)<1e-12:continue
            cost=base+((pred[:,2]-w)/.15)**2;k=int(cost.argmin())
            table[i,j]=[uv[k],uw[k]];predicted[i,j]=pred[k]
    result=dict(source,desired_forward=vs.tolist(),desired_yaw=ws.tolist(),native_table=table.tolist(),predicted_twist=predicted.tolist())
    result['refinement']='Same measured surface, search bounds and objective; denser inverse lookup to avoid blending separated native yaw solutions.'
    return result


def inversion_audit(source,refined):
    rng=np.random.default_rng(82103);v=rng.uniform(0,.15,2000);w=rng.uniform(-.75,.75,2000)
    out={}
    for label,m in [('original',source),('refined',refined)]:
        native=interpolate(np.array(m['desired_forward']),np.array(m['desired_yaw']),np.array(m['native_table']),v,w)
        pred=interpolate(np.array(m['native_forward_grid']),np.array(m['native_yaw_grid']),np.array(m['measured_twist']),native[:,0],native[:,1])
        out[label]={'predicted_forward_mae':float(np.abs(pred[:,0]-v).mean()),'predicted_yaw_mae':float(np.abs(pred[:,2]-w).mean()),
                    'yaw_wrong_sign':int(((np.abs(w)>=.05)&(pred[:,2]*w<0)).sum())}
    out['scope']='Numerical inversion check against the fitted surface, NOT independent simulated navigation or sensor evidence.'
    return out


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('source',type=Path);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    source=json.loads(a.source.read_text());result=refine(source);result['parent_map_sha256']=hashlib.sha256(a.source.read_bytes()).hexdigest()
    a.out.write_text(json.dumps(result,indent=2));audit=inversion_audit(source,result)
    a.out.with_suffix('.audit.json').write_text(json.dumps(audit,indent=2));print(json.dumps(audit,indent=2))
