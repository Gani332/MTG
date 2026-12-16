"""Run distributed optimisers from the same graph used for the GTSAM comparison."""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from pipeline import admm_core, comm, gbp_core as G, gbp_fast, mesa_core


def restore(data):
    graph = G.Graph()
    for vertex in data['variables']:
        key = tuple(vertex['id'])
        graph.add_var(key, np.array(vertex['init'], float))
    classes = {cls.__name__: cls for cls in (G.Between, G.Prior, G.PointInFrame, G.YawBetween)}
    for item in data['factors']:
        args = dict(kind=item['kind'], robust_k=item['robust_k'])
        if item['type'] == 'PointInFrame':
            args['offset_j'] = np.array(item['offset_in_second'])
        graph.add(classes[item['type']]([tuple(x) for x in item['vars']], np.array(item['z']),
                                        np.array(item['W']), **args))
    for key, value in graph.mu.items():
        graph.add(G.Prior([key], value.copy(), np.eye(3)/data['weak_prior_sigma']**2, kind='weak'))
    return graph


def replay(source, method, dest, profile, recording):
    raw = source.read_bytes()
    data = json.loads(raw)
    graph = restore(data)
    channel = None
    if profile:
        with (Path(__file__).resolve().parents[1]/'catalogue/caps.csv').open() as f:
            cap = next(int(row[recording]) for row in csv.DictReader(f)
                       if row['mode']=='batch' and row['method']==method)
        channel = comm.Channel.from_profile(profile, c0_median_bytes=cap*2, seed=0)
    if method == 'gbp':
        stats = gbp_fast.solve(graph, max_iters=400, beta=.05, loading=.1, outer_iters=400,
                               outer_tol=1e-4, channel=channel, agents=data["robots"])
    elif method == 'admm':
        stats = admm_core.solve(graph, data['robots'], channel=channel)
    else:
        stats = mesa_core.solve(graph, data['robots'], max_rounds=300, local_solver='lm',
                                max_step=None, channel=channel)
    if channel:
        stats['comm'] = channel.stats()
    meta = dict(stats, solver=method, profile=profile, sha256=hashlib.sha256(raw).hexdigest())
    rows = [dict(id=v['id'], t_ns=v.get('t_ns'), pose=graph.mu[tuple(v['id'])].tolist()) for v in data['variables']]
    content = json.dumps(dict(metadata=meta, variables=rows), allow_nan=False,
                         default=lambda x:x.item() if isinstance(x,np.generic) else x.tolist())
    with dest.open('x') as f:
        f.write(content+'\n')
    print(method, 'converged:', stats['converged'], 'output:', dest)
