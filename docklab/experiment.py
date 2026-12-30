"""Headless independent trials. qpos is written only at reset. Metrics do not feed plan()."""
import argparse
import json
import hashlib
import time
from pathlib import Path
from math import degrees
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import mujoco as mj
import scene,policy


def observe(seed,stress):
    r=np.random.default_rng([seed,74231])
    buds,case,_=scene.layout(seed,stress)
    # Calibrated pose estimator surrogate. Identity of each bud is supplied.
    poses=np.vstack((buds,case))
    return poses+r.uniform(-1,1,(3,3))*[.004,.004,.043]


def reset(m):
    d=mj.MjData(m)
    d.qpos[:6]=d.ctrl[:]=policy.ik(*policy.HOME,policy.OPEN)
    mj.mj_forward(m,d)
    return d


def trial(version,seed,stress=False,save=None,debug=False):
    m=scene.model(seed,stress)
    d=reset(m)
    eye=observe(seed,stress)
    goals=scene.seats(scene.layout(seed,stress)[1])
    data=[]
    names=[]
    owners=[]
    actions=[]
    touch=[]
    ids=m.geom_bodyid
    buds=np.array([m.body(k).id for k in scene.BODY])
    pads=np.array([m.geom('pad'+k).id for k in 'AB'])
    dock=m.geom('floor').id
    idx=m.site('tool').id
    tool=[]
    for i,name,u in policy.plan(eye.copy(),version,lambda: float(d.qpos[2]),lambda: tuple(d.qpos[4:6])):
        d.ctrl[:]=u
        mj.mj_step(m,d,nstep=10)
        mj.mj_forward(m,d)  # sample contacts and sites at the end of the same tick
        contacts=d.contact.geom
        # At each controller sample, log contact of each bud with both jaws and floor.
        row=[]
        for body in buds:
            pair=contacts[(ids[contacts]==body).any(axis=1)]
            row.append([int(pad in pair) for pad in (*pads,dock)])
        touch.append(row)
        data.append(d.qpos.copy())
        actions.append(u)
        tool.append(d.site_xpos[idx].copy())
        names.append(name)
        owners.append(i)
        if debug and len(names)%20==0:
            print(len(names),i,name,'tool',np.round(tool[-1]*1000,1),'gap',round(sum(d.qpos[4:6])*1000,1),'bud',np.round(d.qpos[6+i*7:9+i*7]*1000,1),row[i])
    q,mask,c=np.array(data),np.array(names),np.array(touch,dtype=np.uint8)
    results=[]
    for i in range(2):
        b=q[:,6+i*7:13+i*7]
        tilt=np.degrees(np.arccos(np.clip(1-2*(b[:,4]**2+b[:,5]**2),-1,1)))
        w,x,y,r=b[:,3:7].T
        yaw=np.arctan2(2*(w*r+x*y),1-2*(y*y+r*r))-goals[i,2]
        yaw=np.abs(np.degrees(np.arctan2(np.sin(yaw),np.cos(yaw))))
        dx=np.linalg.norm((b[:,:2]-goals[i,:2]),axis=1)*1000
        z=b[:,2]*1000
        t=np.array(owners)==i
        gripped=(c[:,i,:2].all(axis=1)&t)
        lifted=int(np.count_nonzero(gripped & (z>75)))
        stable=slice(-50,None)
        speed=np.max(np.linalg.norm(np.diff(b[stable,:3],axis=0),axis=1))*100
        floor_contact=c[stable,i,2].mean()
        # Require bilateral lift, physical contact with the seat, stable for 0.5 s
        # and full tool withdrawal. A warning anywhere invalidates both scores.
        passed=bool(lifted>=10 and np.max(dx[stable])<5 and
            np.max(abs(z[stable]-scene.FLOOR*1000))<1.5 and tilt[stable].max()<6 and yaw[stable].max()<12 and
            floor_contact>.8 and not c[stable,i,:2].any() and
            speed<.015 and np.min(np.array(tool)[stable,2])>.15 and
            np.isfinite(q).all() and not d.warning.number.any())
        reason=('ok' if passed else 'warning' if d.warning.number.any() else
                'aborted' if (t&(mask=='abort')).any() else
                'miss' if lifted<10 else 'drop' if dx[-1]>25 else
                'rim' if z[-1]>scene.FLOOR*1000+3 else 'pose')
        above=np.flatnonzero(t&np.isin(mask,['probe','insert','approach'])&(z>=scene.RIM*1000+1))
        start=np.flatnonzero(t&np.isin(mask,['probe','insert']))
        results.append(dict(ok=passed,reason=reason,max_z_mm=round(float(z[t].max(initial=0)),3),
            lift_ticks=lifted,pre_mm=round(float(dx[above[-1]]),3) if above.size else None,
            initial_xy_mm=round(float(dx[start[0]]),3) if start.size else None,
            retries=int(np.count_nonzero(t&(mask=='offset')&np.r_[True,mask[:-1]!='offset'])),
            yaw_error_deg=round(float(yaw[-1]),2),
            final_xy_mm=round(float(dx[-1]),3),final_z_mm=round(float(z[-1]),3),
            tilt_deg=round(float(tilt[-1]),2),floor_fraction=float(floor_contact),
            max_speed_mm_s=round(float(speed*1000),3)))
    if save:
        Path(save).parent.mkdir(parents=True,exist_ok=True)
        np.savez_compressed(save,seed=seed,version=version,stress=stress,qpos=q,tool=tool,
            phase=mask,owner=owners,ctrl=actions,contacts=c,eye=eye,seats=goals)
    return dict(seed=seed,version=version,stress=stress,ok=all(r['ok'] for r in results),
                earbuds=results,steps=len(q)*10,warnings=d.warning.number.tolist())


def invoke(args):
    return trial(*args)


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--versions',type=int,nargs='+',required=True)
    p.add_argument('--seed',type=int,default=0)
    p.add_argument('--trials',type=int,default=1)
    p.add_argument('--jobs',type=int,default=6)
    p.add_argument('--stress',action='store_true')
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--trace',action='store_true')
    p.add_argument('--debug',action='store_true')
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=True)
    start=time.monotonic()
    for version in a.versions:
        dest=a.out/f'v{version}'
        dest.mkdir(exist_ok=True)
        todo=[(version,s,a.stress,str(dest/f'{s}.npz') if a.trace else None,a.debug)
              for s in range(a.seed,a.seed+a.trials)]
        with ProcessPoolExecutor(max_workers=min(a.jobs,len(todo))) as pool:
            rows=list(pool.map(invoke,todo))
        with open(dest/'trials.jsonl','w') as f:
            for row in rows: print(json.dumps(row,allow_nan=False),file=f)
        report=dict(version=version,seed=a.seed,stress=a.stress,trials=len(rows),
            pairs=sum(r['ok'] for r in rows),ears=Counter(b['reason'] for r in rows for b in r['earbuds']),
            steps=sum(r['steps'] for r in rows),mujoco=mj.mj_versionString(),numpy=np.__version__,
            files={f:hashlib.sha256(Path(__file__).with_name(f).read_bytes()).hexdigest()
                   for f in ['scene.py','experiment.py','policy.py']})
        print(json.dumps(report),round(time.monotonic()-start,2),'s',flush=True)
        (dest/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
        if len(rows)==1: print(rows[0])
if __name__=='__main__': main()
