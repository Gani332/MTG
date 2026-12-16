"""Evaluate the fixed CAD translation using separate fit and scoring intervals."""
import argparse
import json
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
from scipy.spatial.transform import Rotation

from check_scans import PRIOR, error, extract, fit, pair_sets, summary


def optical_reference(source, robot, heading):
    track = []
    with AnyReader([source], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        topics = [c for c in reader.connections if c.topic.endswith("/orkar_"+robot)]
        if not topics:
            raise ValueError("Missing rigid body for "+robot)
        for c, _, raw in reader.messages(connections=topics):
            msg = reader.deserialize(raw,c.msgtype)
            t = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
            if track and t <= track[-1][0]:
                continue
            p, q = msg.pose.position, msg.pose.orientation
            yaw = np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            track.append((t,p.x,p.y,yaw+np.deg2rad(heading)))
    return np.array(track)


def camera_transform(bag, yaw):
    edges = {}
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        for c,_,raw in reader.messages(connections=[c for c in reader.connections if c.topic=="/tf_static"]):
            for tr in reader.deserialize(raw,c.msgtype).transforms:
                a,b=tr.header.frame_id,tr.child_frame_id
                q,p=tr.transform.rotation,tr.transform.translation
                t=np.eye(4)
                t[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
                t[:3,3]=[p.x,p.y,p.z]
                if (a,b) in edges and not np.allclose(t,edges[a,b]):
                    raise ValueError("Static transform changed in this run")
                edges[a,b]=t
    cam=edges["base_footprint","camera_link"] @ edges["camera_link","camera_color_frame"] @ edges["camera_color_frame","camera_color_optical_frame"]
    laser=edges["base_footprint","laser_frame"].copy()
    if not (np.allclose(laser[:3,:3],np.eye(3)) and np.allclose(laser[:3,3],[0,0,.1])):
        raise ValueError("Unexpected recorded base-to-laser transform; check the baseline first")
    laser[:2,3]=PRIOR[:2]
    laser[:3,:3]=Rotation.from_euler("z",yaw).as_matrix() @ laser[:3,:3]
    return {"base_from_laser_nominal":laser.tolist(),
            "color_optical_from_laser_nominal":(np.linalg.inv(cam)@laser).tolist()}


def run(bag, run_root, independent=None):
    manifest=json.loads((run_root/"manifest.json").read_text())
    robot=bag.parent.name
    data=extract(bag,manifest["record_release_epoch"])
    data={k:np.asarray(v) for k,v in data.items()}
    train,test=pair_sets(data)
    if min(len(train),len(test))<12:
        raise ValueError("Insufficient moving scan pairs")
    nominal=PRIOR.copy()
    candidates=[nominal.copy(),nominal+np.array([0,0,np.pi])]
    chosen=min(candidates,key=lambda t:error(t,train))
    continuous=fit(train)
    mo=optical_reference(run_root/"source.mcap",robot,manifest["offset_deg"][robot])
    # During nearly straight travel the marker/base lever-arm contribution is
    # small. This checks heading with an independent motion source.
    _,motest=pair_sets(dict(data,od=mo),max_gap=.13)
    straight=[p for p in motest if np.max(np.abs(p[-1]))<.075]
    if not straight:
        raise ValueError("No held-out nearly straight optical pairs")
    result=dict(robot=robot,run=run_root.name,score="per-pair mean nearest-segment distance, capped at 120 mm; equal pair weights",
                chosen_xy_m_yaw_rad=chosen.tolist(),training=summary(train,chosen),
                held_out=summary(test,chosen),independent_mocap_straights=summary(straight,chosen),
                exploratory_free_xy_yaw=continuous.tolist(),exploratory_held_out=summary(test,continuous),
                nominal_frame_chain=camera_transform(bag,chosen[2]))
    if independent:
        if independent["robot"]!=robot or independent["run"]==run_root.name:
            raise ValueError("Expected a different run of the same physical robot")
        result["frozen_from"]=independent["run"]
        result["independent_run"]=summary(train+test,np.array(independent["chosen_xy_m_yaw_rad"]))
    return result


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("bag",type=Path)
    parser.add_argument("run_root",type=Path)
    parser.add_argument("--independent",type=Path)
    args=parser.parse_args()
    independent=json.loads(args.independent.read_text()) if args.independent else None
    print(json.dumps(run(args.bag,args.run_root,independent),indent=2))
