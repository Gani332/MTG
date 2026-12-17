"""Check projected marker positions against the 18 mm CAD hole pattern. Coordinates in mm."""
import csv
import json
import math
from pathlib import Path
import struct
import sys

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
HOLES = np.array([(0,90),(0,-90),(-90,0),(90,0)]
                 + [(x,y) for y in (72,-72) for x in range(-54,55,18)]
                 + [(x,y) for y in (54,-54) for x in (-72,72)]
                 + [(x,y) for y in (36,18,0,-18,-36) for x in (-72,-36,-18,0,18,36,72)],float)


def bodies(path):
    raw = path.read_bytes()
    if raw[:2]==b'\x05\x00':
        raw=raw[4:]
    pos = 4
    for _ in range(struct.unpack_from('<i',raw)[0]):
        kind, size = struct.unpack_from('<ii',raw,pos)
        pos += 8
        if kind==1:
            end = raw.index(b'\0',pos)
            name = raw[pos:end].decode().removeprefix('orkar_')
            mid = struct.unpack_from('<i', raw, end+1)[0]
            n = struct.unpack_from('<i', raw, end+21)[0]
            xyz = np.frombuffer(raw, '<f4', count=3*n, offset=end+25).reshape(n,3)*1000
            yield name, mid, xyz[:,[0,2]]
        pos += size


def candidates(points, heading, cutoff=2.0):
    # Test every translation, retaining all fits within the cutoff (2 mm acceptance), not just the nearest offset.
    angle = np.radians(np.arange(heading-5, heading+5.01, .1))
    c,s = np.cos(angle),np.sin(angle)
    rot = np.array([[c,-s],[-s,-c]]).transpose(2,0,1)
    oriented = points @ rot
    trial = (oriented - oriented[:,:1])[:,None] + HOLES[None,:,None]
    _,idx = cKDTree(HOLES).query(trial)
    shift = (HOLES[idx]-oriented[:,None]).mean(axis=2)
    gap = np.linalg.norm(HOLES[idx]-oriented[:,None]-shift[:,:,None],axis=-1).max(axis=2)
    best = {}
    for a,b in zip(*np.where(gap<cutoff)):
        key = tuple(idx[a,b])
        if len(set(key)) < len(points):
            continue
        if key not in best or best[key][0] > gap[a,b]:
            best[key] = gap[a,b], math.degrees(angle[a])-heading, np.array([42.,-.9])-shift[a,b]
    return list(best.values())


if __name__=='__main__':
    # Acceptance is 2 mm. --diagnostic-cutoff MM lists looser candidates for inspection only; they are not accepted fits.
    args = sys.argv[1:]
    cutoff = 2.0
    if '--diagnostic-cutoff' in args:
        i = args.index('--diagnostic-cutoff')
        cutoff = float(args[i+1])
        del args[i:i+2]
    registry = json.loads((ROOT/'publication/pipeline/robots.json').read_text())['robots']
    for r,mid,points in bodies(Path(args[0])):
        if r not in registry or r not in ('agv100','agv103','agv101','agv105','agv111','agv112','agv114','agv106','agv109'):
            continue
        rec = registry[r]
        heading = rec['mocap_assets'][-1]['forward_yaw_offset_deg'] if 'mocap_assets' in rec else rec['mocap_forward_yaw_offset_deg']
        ref = np.array(rec['lever_arm_from_pivot_m']['camera'])*1000
        fits = candidates(points,heading,cutoff)
        print(r,mid,'registered',ref,'fits',[(round(g,2),round(d,2),np.round(v,2).tolist(),round(np.linalg.norm(v-ref),2)) for g,d,v in fits])
