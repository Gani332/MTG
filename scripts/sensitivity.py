"""Re-score the archived poses with alternate CAD offsets. Do not change solver inputs."""
import csv
import json
import sys
import zipfile
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'publication'))
from pipeline.evaluate import associate as near

ALTERNATIVE = {'agv100':(.0456,.0063),'agv103':(.0492,-.0045)}


def rmse(a,b):
    a=a-a.mean(axis=0)
    b=b-b.mean(axis=0)
    u,_,vh=np.linalg.svd(a.T@b)
    rotation=u@np.diag([1,np.linalg.det(u@vh)])@vh
    return np.sqrt(((a@rotation-b)**2).sum(axis=1).mean())


def reference(g,indices,offset):
    x,y=offset
    yaw=g[indices,3]
    c,s=np.cos(yaw),np.sin(yaw)
    return g[indices,1:3]+np.c_[x*c-y*s,x*s+y*c]


def assess(z,r):
    p='results_final/'+r['recording']+'/'
    gaps=json.loads(z.read(p+'truth/gt_outages.json'))
    groups={robot:[] for robot in r['roster'].split()}
    with z.open(p+'truth/truth_floor.csv') as stream:
        next(stream)
        for line in stream:
            t,_,robot,x,y,a=line.split(b',')
            groups[robot.decode()].append((float(t),float(x),float(y),float(a)))
    groups={k:np.array(sorted(v)) for k,v in groups.items()}
    for solver in ['gtsam','admm','mesa','gbp']:
        if r[solver+'_status'] not in ['converged','unconverged']:
            continue
        base=p+'fleet/'+solver+'/'
        team=json.loads(z.read(base+'team_'+'_'.join(sorted(groups))+'/team_result.json'))
        triples=[]
        for robot,g in groups.items():
            path=base+robot+'/'
            report=json.loads(z.read(path+'eval/result.json'))
            t0,t1=report['window_epoch_s']
            grid=np.arange(0,t1-t0,.1)+t0
            i,mask=near(grid,g[:,0],.25)
            for lo,hi in gaps['per_robot_gaps_epoch_s'][robot]+gaps['fleet_windows_epoch_s']:
                mask &= (grid<lo)|(grid>hi)
            est=np.loadtxt(z.open(path+'trajectory.tum'),usecols=(0,1,2))
            j,ok=near(grid,est[:,0],.25)
            mask &= ok
            arm=report['lever_arm_m']
            assert mask.sum()==team['per_robot'][robot]['matched']
            triples.append((est[j[mask],1:], reference(g,i[mask],arm),
                            reference(g,i[mask],ALTERNATIVE.get(robot,arm))))
        a,b,c=map(np.vstack,zip(*triples))
        before,after=rmse(a,b),rmse(a,c)
        assert abs(before-team['team_score']['planar_ate_rmse_m']) < 1e-5
        yield [r['recording_id'], solver, len(a), before*100, after*100, (after-before)*1000]


if __name__ == '__main__':
    w=csv.writer(sys.stdout)
    w.writerow(['recording_id','method','samples','registered_cm','alternate_cm','change_mm'])
    with zipfile.ZipFile(sys.argv[1]) as z, (ROOT/'catalogue/recordings.csv').open() as f:
        for r in csv.DictReader(f):
            if r['date']>='2026-12-10' and set(r['roster'].split()).intersection(ALTERNATIVE):
                w.writerows(assess(z,r))
