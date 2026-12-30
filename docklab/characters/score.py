"""Run a character policy against the unchanged docklab experiment.trial.

Only the copied initial estimate and the lift encoder are passed to play().
The stage name is optional logging information, read AFTER each action.
"""
from pathlib import Path
import sys, json, hashlib, argparse, time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from runpy import run_path
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
import experiment,policy,scene

def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()

def measure(args):
    src,seed,stress,save,version=args
    if version==8:
        return experiment.trial(8,seed,stress,save)
    controller=run_path(str(src))['play']
    limit=4000
    stages='align descend pinch lift transfer approach offset probe insert release clear'.split()
    def drive(eye,version,z,gap):
        gen=controller(eye,z)
        for k,(ear,u) in enumerate(gen):
            if k>=limit:break
            assert ear in (0,1) and len(u)==6 and np.isfinite(u).all()
            # This label is never used to generate or change a command.
            stage=stages[gen.gi_frame.f_locals['j']]
            yield ear,stage,u
    original=policy.plan
    try:
        policy.plan=drive
        row=experiment.trial(499,seed,stress,save)
    finally:
        policy.plan=original
    row['timeout']=row['steps']>=limit*10
    if row['timeout']:row['ok']=False
    return row

def main():
    p=argparse.ArgumentParser()
    p.add_argument('split',choices=['dev','test','stress','demo'])
    p.add_argument('--baseline',action='store_true')
    p.add_argument('--jobs',type=int,default=6)
    p.add_argument('--out',type=Path,default=HERE/'rerun')
    a=p.parse_args()
    manifest=json.loads((HERE/'locked.json').read_text())
    for f,digest in manifest['files'].items():
        assert sha(HERE/f)==digest,f
    first,n,hard=manifest[a.split]
    src=HERE/'policy499.py'
    version=8 if a.baseline else 499
    d=a.out/a.split/str(version)
    d.mkdir(parents=True,exist_ok=True)
    todo=[(src,j,hard,d/f'{j}.npz' if a.split=='demo' else None,version)
          for j in range(first,first+n)]
    with ProcessPoolExecutor(max_workers=min(n,a.jobs)) as pool:
        rows=list(pool.map(measure,todo))
    (d/'trials.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in rows))
    summary=dict(split=a.split,version=version,n=n,start=first,stress=hard,
        pairs=sum(r['ok'] for r in rows),
        ears=Counter(b['reason'] for r in rows for b in r['earbuds']),
        timeouts=sum(r['steps']>=40000 for r in rows),
        warnings=sum(any(r['warnings']) for r in rows),
        mean_seconds=round(np.mean([r['steps'] for r in rows])*.001,3),
        numpy=np.__version__,mujoco=experiment.mj.mj_versionString(),files=manifest['files'])
    print(json.dumps(summary,ensure_ascii=False),flush=True)
    (d/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')

if __name__=='__main__':main()
