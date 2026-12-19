"""Run one MTG Dataset graph, preserving variable IDs and timestamps. Score separately."""
import hashlib, importlib.metadata, json, sys
from pathlib import Path
import numpy as np
import gtsam as gt

def tag_position(a,b,offset,z,jac):
    # Measured point in observer frame. GTSAM retracts poses in body coordinates.
    p = a.transformTo(b.transformFrom(offset))
    if jac is not None:
        jac[0] = np.array([[-1.,0.,p[1]],[0.,-1.,-p[0]]],order='F')
        R = a.between(b).rotation().matrix()
        jac[1] = np.asfortranarray(R @ np.array([[1.,0.,-offset[1]],[0.,1.,offset[0]]]))
    return p-z

def heading(a,b,offset,z,jac):
    if jac is not None:
        jac[0] = np.array([[0.,0.,-1.]])
        jac[1] = np.array([[0.,0.,1.]])
    return np.array([gt.Rot2(float(z[0])).between(a.between(b).rotation()).theta()])

def custom(fn,k,l,offset,z):
    def evaluate(f,values,jac):
        return fn(values.atPose2(k),values.atPose2(l),offset,z,jac)
    return evaluate

def check_derivatives():
    rng=np.random.default_rng(101)
    delta=1e-6
    worst=0.
    for _ in range(100):
        a,b=(gt.Pose2(*r) for r in rng.normal(size=(2,3)))
        for fn,n in ((tag_position,2),(heading,1)):
            offset=rng.normal(size=2)
            z=rng.normal(size=n)
            jac=[None,None]
            fn(a,b,offset,z,jac)
            for ix in (0,1):
                for j,e in enumerate(np.eye(3)*delta):
                    def at(sign):
                        poses=[a,b]
                        poses[ix]=poses[ix].retract(sign*e)
                        return fn(*poses,offset,z,None)
                    num=(at(1)-at(-1))/(2*delta)
                    worst=max(worst,np.max(abs(jac[ix][:,j]-num)))
    assert worst<1e-7,worst
    return worst

def make_graph(g):
    graph=gt.NonlinearFactorGraph()
    ids=[tuple(v['id']) for v in g['variables']]
    key={r:k for k,r in enumerate(ids)}
    assert len(key)==len(ids)
    start=gt.Values()
    # Isotropic Pose2 prior is equivalent to planar (x,y,yaw) cost within one angular branch.
    weak=gt.noiseModel.Isotropic.Sigma(3,g['weak_prior_sigma'])
    for k,v in enumerate(g['variables']):
        start.insert(k,gt.Pose2(*v['init']))
        graph.add(gt.PriorFactorPose2(k,gt.Pose2(*v['init']),weak))
    for f in g['factors']:
        ks=[key[tuple(r)] for r in f['vars']]
        z=np.array(f['z'])
        W=np.array(f['W'])
        assert np.array_equal(np.diag(np.diag(W)),W) and np.all(W.diagonal()>0)
        noise=gt.noiseModel.Diagonal.Sigmas(1./np.sqrt(W.diagonal()))
        if f['robust_k'] is not None:
            noise=gt.noiseModel.Robust.Create(gt.noiseModel.mEstimator.Huber.Create(f['robust_k']),noise)
        kind=f['type']
        if kind=='Prior':
            assert W[0,0]==W[1,1]
            factor=gt.PriorFactorPose2(ks[0],gt.Pose2(*z),noise)
        elif kind=='Between':
            assert W[0,0]==W[1,1] and 'offset_in_second' not in f
            factor=gt.BetweenFactorPose2(*ks,gt.Pose2(*z),noise)
        else:
            assert kind!='PointInFrame' or 'offset_in_second' in f
            fn={'PointInFrame':tag_position,'YawBetween':heading}[kind]
            factor=gt.CustomFactor(noise,ks,custom(fn,*ks,np.array(f.get('offset_in_second',[0.,0.])),z))
        graph.add(factor)
    assert graph.size()==len(g['variables'])+len(g['factors'])
    return graph,start,ids

def unpack(values,ids,initial):
    X=np.array([[p.x(),p.y(),p.theta()] for p in (values.atPose2(k) for k in range(len(ids)))])
    X[:,2]+=2*np.pi*np.rint((initial[:,2]-X[:,2])/(2*np.pi))
    return X

def solve(graph,start):
    params=gt.LevenbergMarquardtParams()
    params.setRelativeErrorTol(1e-10)
    params.setAbsoluteErrorTol(1e-10)
    params.setMaxIterations(150)
    opt=gt.LevenbergMarquardtOptimizer(graph,start,params)
    vals=opt.optimize()
    return vals,opt.iterations()

if __name__ == '__main__':
    if not __debug__ or len(sys.argv)!=3:
        sys.exit("Use python gtsam_replay.py fleet/admm/graph.json output.json with assertions enabled")
    src,dst=map(Path,sys.argv[1:])
    if dst.exists():
        sys.exit("Please choose a new output path")
    raw=src.read_bytes()
    g=json.loads(raw)
    derivative_error=check_derivatives()
    graph,start,ids=make_graph(g)
    vals,n=solve(graph,start)
    init=np.array([v['init'] for v in g['variables']])
    X=unpack(vals,ids,init)
    meta=dict(solver='GTSAM LM',version=importlib.metadata.version('gtsam'),
              sha256=hashlib.sha256(raw).hexdigest(),iterations=n,hit_limit=n>=150,
              error_before=graph.error(start),error_after=graph.error(vals),
              derivative_check=float(derivative_error),factors=len(g['factors']))
    assert np.isfinite(X).all() and meta['error_after']<=meta['error_before']
    rows=[dict(id=v['id'],t_ns=v.get('t_ns'),pose=x.tolist())
          for v,x in zip(g['variables'],X)]
    with dst.open('x') as file:
        json.dump(dict(metadata=meta,variables=rows),file,allow_nan=False)
    print(meta)
