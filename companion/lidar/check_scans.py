"""Check a CAD scanner placement against local scan pairs and chassis odometry."""
import json
from pathlib import Path

import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

CAD = json.loads(Path(__file__).with_name("original_mount.json").read_text())
PRIOR = np.array([*CAD["rotor_xy_m"], 0.0])
CAP = .12  # metres; a non-return or a disappearing object cannot dominate the score


def extract(folder, release):
    odom, scans, stamps = [], [], []
    last = -np.inf
    with AnyReader([folder], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        connections = [c for c in reader.connections if c.topic in ("/odom", "/scan")]
        for conn, logged, raw in reader.messages(connections=connections,
                start=int((release-1)*1e9), stop=int((release+361)*1e9)):
            if conn.topic == "/scan" and logged*1e-9-last < .45:
                continue
            msg = reader.deserialize(raw, conn.msgtype)
            ts = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
            if conn.topic == "/odom":
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                yaw = np.arctan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                odom.append((ts,p.x,p.y,yaw))
            else:
                last = logged*1e-9
                z = np.asarray(msg.ranges)
                a = msg.angle_min + np.arange(len(z))*msg.angle_increment
                good = np.isfinite(z) & (z >= max(.35,msg.range_min)) & (z <= min(6,msg.range_max))
                scans.append(np.c_[z[good]*np.cos(a[good]),z[good]*np.sin(a[good])])
                stamps.append(ts)
    return dict(od=odom,scans=np.concatenate(scans),lens=[len(p) for p in scans],ts=stamps,go=release)


def rot(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c,-s],[s,c]])


def pair_sets(data, max_gap=.25):
    times, od = data["ts"], data["od"].copy()
    od = od[np.r_[True,np.diff(od[:,0])>0]]
    od[:,3] = np.unwrap(od[:,3])
    nearby = np.searchsorted(od[:,0],times)
    valid = (nearby>0) & (nearby<len(od))
    nearby = np.clip(nearby,1,len(od)-1)
    valid &= (od[nearby,0]-od[nearby-1,0]) < max_gap
    poses = np.column_stack([np.interp(times,od[:,0],od[:,k]) for k in (1,2,3)])
    clouds = np.split(data["scans"],np.cumsum(data["lens"])[:-1])
    sets = [[],[]]
    for i in range(0,len(times)-4,5):
        j=i+4
        begin,end=times[[i,j]]-data["go"]
        if not (0<=begin<end<=360 and valid[i] and valid[j]) or begin<180<=end:
            continue
        d=rot(-poses[i,2]) @ (poses[j,:2]-poses[i,:2])
        turn=poses[j,2]-poses[i,2]
        if np.linalg.norm(d)<.045 and abs(turn)<.12:
            continue
        # Join neighbouring angular returns only when they form a short surface.
        a,b=clouds[i][:-1],clouds[i][1:]
        v=b-a
        length=np.linalg.norm(v,axis=1)
        bearing_gap=np.abs(np.arctan2(a[:,0]*b[:,1]-a[:,1]*b[:,0],(a*b).sum(axis=1)))
        usable=(length>.002)&(length<.35)&(bearing_gap<np.deg2rad(6))
        a,v=a[usable],v[usable]
        if len(a)<8 or len(clouds[j])<12:
            continue
        r=rot(turn)
        sets[int(begin>=180)].append((cKDTree(a+v/2),a,v,(v*v).sum(axis=1),
            clouds[j]@r.T,d,r-np.eye(2)))
    return sets


def error(x, pairs):
    # X^-1 A X transfers the later laser scan to the earlier laser frame.
    rt=rot(-x[2])
    scores=[]
    for tree,a,v,vv,points,d,dr in pairs:
        q=points+rt@(d+dr@x[:2])
        _,k=tree.query(q,k=3)
        separation=q[:,None,:]-a[k]
        fraction=np.clip((separation*v[k]).sum(axis=2)/vv[k],0,1)
        dist=np.linalg.norm(separation-fraction[:,:,None]*v[k],axis=2).min(axis=1)
        scores.append(np.minimum(dist,CAP).mean())
    return float(np.mean(scores))


def fit(pairs):
    # Both yaw branches are tested on training data alone. Allow translation to
    # move around the nominal rotor axis; an optimum on a bound is diagnostic.
    trials=[]
    for angle in (0,np.pi):
        init=PRIOR.copy()
        init[2]=angle
        bounds=[(init[0]-.12,init[0]+.12),(-.12,.12),(angle-.7,angle+.7)]
        result=minimize(error,init,args=(pairs,),method="Powell",bounds=bounds,
                        options={"xtol":.0005,"ftol":.00001})
        trials.append((result.fun,result.x))
    return min(trials,key=lambda v:v[0])[1]


def summary(pairs, x):
    return {"scan_pairs":len(pairs),"bag_mm":1000*error(np.zeros(3),pairs),
            "cad_mm":1000*error(PRIOR,pairs),"fit_mm":1000*error(x,pairs)}
