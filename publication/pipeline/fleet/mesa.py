"""MESA collaborative SLAM (McGann, Lassak, Kaess, ICRA 2024): the GBP adapter's factor graph and initial values, solved by
edge-based on-manifold consensus ADMM (pipeline.mesa_core) instead of Gaussian Belief Propagation.

KIND "fleet". Everything up to the solver is pipeline.fleet.gbp (front end, keyframes, sightings, landmarks, lidar
factors and loops, robust kernel, initialisation), so GBP, ADMM and MESA results differ only by the back end. Writes
out_root/mesa[_lidar][_lidarloops]/. cfg: the gbp DEFAULTS, plus mesa_beta0, mesa_alpha, mesa_max_rounds, mesa_tol,
mesa_local_steps, mesa_seed (see pipeline.mesa_core).
"""
from pipeline.fleet import gbp

NAME = "mesa"
KIND = "fleet"
REQUIRES = gbp.REQUIRES
INPUTS = gbp.INPUTS
RUNTIME = gbp.RUNTIME


def run(package, robots, out_root, cfg):
    return gbp.run(package, robots, out_root, {**(cfg or {}), "solver": "mesa"})
