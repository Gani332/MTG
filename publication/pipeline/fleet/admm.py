"""Consensus ADMM collaborative SLAM: the GBP adapter's factor graph and initial values, solved by distributed
consensus ADMM (pipeline.admm_core) instead of Gaussian Belief Propagation.

KIND "fleet". Everything up to the solver is pipeline.fleet.gbp (front end, keyframes, sightings, landmarks, lidar
factors and loops, robust kernel, initialisation), so GBP and ADMM results differ only by the back end. Writes
out_root/admm[_lidar][_lidarloops]/. cfg: the gbp DEFAULTS, plus admm_rho, admm_max_iters, admm_tol,
admm_local_steps, admm_adapt (see pipeline.admm_core).
"""
from pipeline.fleet import gbp

NAME = "admm"
KIND = "fleet"
REQUIRES = gbp.REQUIRES
INPUTS = gbp.INPUTS
RUNTIME = gbp.RUNTIME


def run(package, robots, out_root, cfg):
    return gbp.run(package, robots, out_root, {**(cfg or {}), "solver": "admm"})
