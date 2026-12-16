"""Centralised GTSAM reference on the exact fleet graph (the graph GBP, ADMM and MESA solve), scored exactly as they are.

Why: separates what the recorded measurements support (one centralised optimum of the fixed graph) from how well each
distributed solver reaches it. Requested by Riyaadh 12 Dec (issue #3); his runner is kept below almost verbatim.

Two steps, because GTSAM 4.2 wheels need numpy 1.x while the frozen pipeline env (final-v1) uses numpy 2:

  1. solve  (GTSAM env: Python 3.9, gtsam==4.2, numpy 1.26)
       python gtsam_reference.py solve GRAPH_JSON SOLUTION_JSON
     GRAPH_JSON: a fleet output's graph.json (pipeline.fleet.gbp.export_graph: every non-weak factor with its
     measurement, information, Huber threshold; initial values; keyframe stamps). The weak priors are rebuilt from
     weak_prior_sigma. Levenberg-Marquardt from the graph's own initial values, rel/abs error tol 1e-10, at most
     150 iterations. Writes keyframe poses + diagnostics (graph sha256, iterations, hit_limit, error before/after).

  2. write  (frozen pipeline env, PUB=<code_final>/publication on PYTHONPATH)
       python gtsam_reference.py write SRC_METHOD_DIR SOLUTION_JSON OUT_DIR TRUTH_DIR REGISTRY
     SRC_METHOD_DIR: the fleet output the graph came from (e.g. out_admm/admm_lidar_lidarloops); its graph.json
     must be the one solved. Every front-end pose is carried from its keyframe exactly as gbp._solve_and_write does
     (nearest keyframe by front-end index, compose(kf_pose, relative(front-end kf pose, front-end pose))). The
     front-end relative motion is recovered from the source output: relative(src_kf_final, src_pose_i) equals
     relative(front-end kf pose, front-end pose i) by construction. Shared-frame groups use the same rule as the
     batch methods (sighting/lidar/landmark links with Huber weight > 0.5), with weights evaluated at the GTSAM
     solution by pipeline.gbp_core's own factors. Then evaluate.main per robot and evaluate.team per group, as
     pipeline.run does. Writes OUT_DIR/gtsam_lidar_lidarloops/{<robot>/, fleet.json, team_*/}, OUT_DIR/summary.json.
"""
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np


# ----------------------------------------------------------------------------------------------- 1. solve (GTSAM env)
def _solve_main(src, dst):
    import importlib.metadata
    import gtsam as gt

    def tag_position(a, b, offset, z, jac):
        # Measured point in observer frame. GTSAM retracts poses in body coordinates.
        p = a.transformTo(b.transformFrom(offset))
        if jac is not None:
            jac[0] = np.array([[-1., 0., p[1]], [0., -1., -p[0]]], order='F')
            R = a.between(b).rotation().matrix()
            jac[1] = np.asfortranarray(R @ np.array([[1., 0., -offset[1]], [0., 1., offset[0]]]))
        return p - z

    def heading(a, b, offset, z, jac):
        if jac is not None:
            jac[0] = np.array([[0., 0., -1.]])
            jac[1] = np.array([[0., 0., 1.]])
        return np.array([gt.Rot2(float(z[0])).between(a.between(b).rotation()).theta()])

    def custom(fn, k, l, offset, z):
        def evaluate(f, values, jac):
            return fn(values.atPose2(k), values.atPose2(l), offset, z, jac)
        return evaluate

    def check_derivatives():
        rng = np.random.default_rng(101)
        delta = 1e-6
        worst = 0.
        for _ in range(100):
            a, b = (gt.Pose2(*r) for r in rng.normal(size=(2, 3)))
            for fn, n in ((tag_position, 2), (heading, 1)):
                offset = rng.normal(size=2)
                z = rng.normal(size=n)
                jac = [None, None]
                fn(a, b, offset, z, jac)
                for ix in (0, 1):
                    for j, e in enumerate(np.eye(3) * delta):
                        def at(sign):
                            poses = [a, b]
                            poses[ix] = poses[ix].retract(sign * e)
                            return fn(*poses, offset, z, None)
                        num = (at(1) - at(-1)) / (2 * delta)
                        worst = max(worst, np.max(abs(jac[ix][:, j] - num)))
        assert worst < 1e-7, worst
        return worst

    def make_graph(g):
        graph = gt.NonlinearFactorGraph()
        ids = [tuple(v['id']) for v in g['variables']]
        key = {r: k for k, r in enumerate(ids)}
        assert len(key) == len(ids)
        start = gt.Values()
        # Isotropic Pose2 prior is equivalent to planar (x,y,yaw) cost within one angular branch.
        weak = gt.noiseModel.Isotropic.Sigma(3, g['weak_prior_sigma'])
        for k, v in enumerate(g['variables']):
            start.insert(k, gt.Pose2(*v['init']))
            graph.add(gt.PriorFactorPose2(k, gt.Pose2(*v['init']), weak))
        for f in g['factors']:
            ks = [key[tuple(r)] for r in f['vars']]
            z = np.array(f['z'])
            W = np.array(f['W'])
            assert np.array_equal(np.diag(np.diag(W)), W) and np.all(W.diagonal() > 0)
            noise = gt.noiseModel.Diagonal.Sigmas(1. / np.sqrt(W.diagonal()))
            if f['robust_k'] is not None:
                noise = gt.noiseModel.Robust.Create(gt.noiseModel.mEstimator.Huber.Create(f['robust_k']), noise)
            kind = f['type']
            if kind == 'Prior':
                assert W[0, 0] == W[1, 1]
                factor = gt.PriorFactorPose2(ks[0], gt.Pose2(*z), noise)
            elif kind == 'Between':
                assert W[0, 0] == W[1, 1] and 'offset_in_second' not in f
                factor = gt.BetweenFactorPose2(*ks, gt.Pose2(*z), noise)
            else:
                assert kind != 'PointInFrame' or 'offset_in_second' in f
                fn = {'PointInFrame': tag_position, 'YawBetween': heading}[kind]
                factor = gt.CustomFactor(noise, ks, custom(fn, *ks, np.array(f.get('offset_in_second', [0., 0.])), z))
            graph.add(factor)
        assert graph.size() == len(g['variables']) + len(g['factors'])
        return graph, start, ids

    def unpack(values, ids, initial):
        X = np.array([[p.x(), p.y(), p.theta()] for p in (values.atPose2(k) for k in range(len(ids)))])
        X[:, 2] += 2 * np.pi * np.rint((initial[:, 2] - X[:, 2]) / (2 * np.pi))
        return X

    def solve(graph, start):
        params = gt.LevenbergMarquardtParams()
        params.setRelativeErrorTol(1e-10)
        params.setAbsoluteErrorTol(1e-10)
        params.setMaxIterations(150)
        opt = gt.LevenbergMarquardtOptimizer(graph, start, params)
        vals = opt.optimize()
        return vals, opt.iterations()

    if not __debug__:
        sys.exit("run with assertions enabled")
    src, dst = Path(src), Path(dst)
    if dst.exists():
        sys.exit(f"{dst} exists; choose a new output path")
    raw = src.read_bytes()
    g = json.loads(raw)
    derivative_error = check_derivatives()
    graph, start, ids = make_graph(g)
    import time
    t0 = time.perf_counter()
    vals, n = solve(graph, start)
    wall = time.perf_counter() - t0
    init = np.array([v['init'] for v in g['variables']])
    X = unpack(vals, ids, init)
    meta = dict(solver='GTSAM LM', version=importlib.metadata.version('gtsam'),
                numpy=np.__version__, python=sys.version.split()[0],
                sha256=hashlib.sha256(raw).hexdigest(), graph=str(src), iterations=n, hit_limit=n >= 150,
                error_before=graph.error(start), error_after=graph.error(vals), solve_wall_s=round(wall, 3),
                derivative_check=float(derivative_error), factors=len(g['factors']), variables=len(ids),
                params=dict(relative_error_tol=1e-10, absolute_error_tol=1e-10, max_iterations=150))
    assert np.isfinite(X).all() and meta['error_after'] <= meta['error_before']
    rows = [dict(id=v['id'], t_ns=v.get('t_ns'), pose=x.tolist()) for v, x in zip(g['variables'], X)]
    dst.parent.mkdir(parents=True, exist_ok=True)
    with dst.open('x') as file:
        json.dump(dict(metadata=meta, variables=rows), file, allow_nan=False)
    print(json.dumps(meta))


# -------------------------------------------------------------------------------- 2. write + score (frozen pipeline)
def _write_main(src_dir, sol_path, out_dir, truth, registry):
    from collections import defaultdict
    from pipeline import evaluate, gbp_core as G, tum
    from pipeline.fleet.gbp import compose, relative

    src_dir, out_dir = Path(src_dir), Path(out_dir)
    sol = json.loads(Path(sol_path).read_text())
    graph_raw = (src_dir / "graph.json").read_bytes()
    if hashlib.sha256(graph_raw).hexdigest() != sol["metadata"]["sha256"]:
        sys.exit("solution was not computed from this source's graph.json")
    g = json.loads(graph_raw)
    src_fleet = json.loads((src_dir / "fleet.json").read_text())
    names = g["robots"]
    X = {tuple(r["id"]): np.array(r["pose"], float) for r in sol["variables"]}
    src_final = {tuple(v["id"]): np.array(v["final"], float) for v in g["variables"]}
    kf_t = defaultdict(dict)
    for v in g["variables"]:
        if v.get("t_ns") is not None:
            kf_t[v["id"][0]][int(v["t_ns"])] = v["id"][1]

    name = "gtsam" + ("_lidar" if "_lidar" in src_dir.name else "") + ("_lidarloops" if src_dir.name.endswith("_lidarloops") else "")
    out = out_dir / name
    out.mkdir(parents=True, exist_ok=False)
    carried = {}
    for r in names:
        meta_src = json.loads((src_dir / r / "trajectory.json").read_text())
        rows_src = [l.split() for l in (src_dir / r / "trajectory.tum").read_text().splitlines()
                    if l.strip() and not l.startswith("#")]
        t = [int(x[0].split(".")[0]) * 10**9 + int(x[0].split(".")[1].ljust(9, "0")) for x in rows_src]   # exact ns
        P = np.array([[float(x[1]), float(x[2]), 2 * math.atan2(float(x[6]), float(x[7]))] for x in rows_src])
        # keyframe front-end indices: the rows whose stamp is a keyframe stamp of this robot
        kf_idx = {}
        for i, ti in enumerate(t):
            if ti in kf_t[r]:
                kf_idx[kf_t[r][ti]] = i
        ks = sorted(kf_idx)
        assert ks == list(range(len(ks))) and len(ks) == len(kf_t[r]), f"{r}: keyframe stamps not all found"
        kf = np.array([kf_idx[k] for k in ks])
        rows = []
        for i in range(len(t)):
            k = int(np.clip(np.searchsorted(kf, i), 0, len(kf) - 1))      # gbp Robot.kf_of
            if k > 0 and abs(kf[k - 1] - i) <= abs(kf[k] - i):
                k -= 1
            rel = relative(src_final[(r, k)], P[i])
            p = compose(X[(r, k)], rel)
            rows.append((t[i], p[0], p[1], 0.0, 0.0, 0.0, math.sin(p[2] / 2), math.cos(p[2] / 2)))
        carried[r] = len(rows)
        tum.write(out / r, rows, {**{k: meta_src[k] for k in ("robot", "frame", "up_axis", "forward_axis", "metric",
                                                             "planar", "front_end") if k in meta_src},
                                  "algorithm": out.name,
                                  "source": "centralised GTSAM LM reference on the exported fleet graph "
                                            "(scripts/data/gtsam_reference.py), keyframe poses carried to front-end rate"})

    # shared-frame groups: gbp._solve_and_write's rule, Huber weights evaluated at the GTSAM solution
    cls = {"Prior": G.Prior, "Between": G.Between, "PointInFrame": G.PointInFrame, "YawBetween": G.YawBetween}
    links = defaultdict(set); lm_link = defaultdict(set); downweighted = defaultdict(int); kinds = defaultdict(int)
    for f in g["factors"]:
        vs = [tuple(v) if isinstance(v, list) else v for v in f["vars"]]
        args = (vs, f["z"], np.array(f["W"]))
        fo = cls[f["type"]](*args, f["offset_in_second"], robust_k=f["robust_k"], kind=f["kind"]) \
            if f["type"] == "PointInFrame" else cls[f["type"]](*args, robust_k=f["robust_k"], kind=f["kind"])
        x = np.concatenate([X[v] for v in vs])
        w = 1.0
        if fo.k is not None:
            r_ = fo.residual(x)
            m = math.sqrt(max(float(r_ @ fo.W @ r_), 0.0))
            w = 1.0 if m <= fo.k else fo.k / m
        kinds[f["kind"]] += 1
        if w < 1.0:
            downweighted[f["kind"]] += 1
        if f["kind"] in ("sighting", "lidar") and w > 0.5:
            links[vs[0][0]].add(vs[1][0]); links[vs[1][0]].add(vs[0][0])
        if f["kind"] == "landmark" and w > 0.5:
            lm_link[vs[1][1]].add(vs[0][0])
    for rs in lm_link.values():
        for x in rs:
            links[x] |= rs - {x}
    comps, seen = [], set()
    for r in names:
        if r in seen:
            continue
        comp, stack = [], [r]
        while stack:
            x = stack.pop()
            if x in seen:
                continue
            seen.add(x); comp.append(x); stack.extend(links[x])
        comps.append(sorted(comp, key=names.index))
    groups = [c for c in comps if len(c) > 1]
    fleet = {"solver": {"name": "GTSAM LM (centralised reference)", **sol["metadata"],
                        "converged": not sol["metadata"]["hit_limit"]},
             "robots": names, "front_end_poses": carried, "factors": dict(kinds), "huber_downweighted": dict(downweighted),
             "shared_frame_groups": groups, "components": comps,
             "source_method": str(src_dir), "source_shared_frame_groups": src_fleet.get("shared_frame_groups"),
             "inter_robot_loops": src_fleet.get("inter_robot_loops")}
    (out / "fleet.json").write_text(json.dumps(fleet, indent=1, default=float) + "\n")

    rows = []
    for r in names:
        rr = {"algorithm": out.name, "robot": r}
        try:
            res = evaluate.main([str(out / r), str(truth), str(registry)])
            rr.update(status="ok", headline=res["headline"])
        except Exception as e:  # noqa: BLE001
            rr.update(status="FAILED", error=f"{type(e).__name__}: {e}")
        rows.append(rr)
    for grp in groups:
        tr = {"algorithm": out.name, "robot": "team:" + "+".join(grp)}
        try:
            res = evaluate.team([out / x for x in grp], truth, registry, out / ("team_" + "_".join(grp)))
            ts = res["team_score"]
            tr.update(status="ok", headline={"ate_rmse_m": ts.get("planar_ate_rmse_m"), "coverage": ts.get("sample_coverage")})
        except Exception as e:  # noqa: BLE001
            tr.update(status="FAILED", error=f"{type(e).__name__}: {e}")
        rows.append(tr)
    (out_dir / "summary.json").write_text(json.dumps({"results": rows, "solver": fleet["solver"]}, indent=1, default=float) + "\n")
    for row in rows:
        print(row["robot"], row["status"], json.dumps(row.get("headline", row.get("error")), default=float)[:200])


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "solve":
        _solve_main(*sys.argv[2:4])
    elif len(sys.argv) == 7 and sys.argv[1] == "write":
        _write_main(*sys.argv[2:7])
    else:
        sys.exit(__doc__)
