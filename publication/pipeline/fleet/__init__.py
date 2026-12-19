"""Fleet (collaborative) adapters: each receives ALL robots of a run at once.

  NAME      registry name used in run configs ("fleet_algorithms")
  KIND      "fleet"
  REQUIRES  per-robot adapters whose outputs it consumes (run first, e.g. ("rtabmap_vo",))
  RUNTIME   "local" or "container"
  run(package, robots, out_root, cfg) -> dict
            writes out_root/<NAME>_<condition>/<robot>/trajectory.{tum,json} and out_root/<NAME>_<condition>/fleet.json
            with "shared_frame_groups": lists of robots whose trajectories are in ONE map frame (scored as a team)
"""
import importlib


def load(name: str):
    mod = importlib.import_module(f"pipeline.fleet.{name}")
    for attr in ("NAME", "KIND", "REQUIRES", "RUNTIME", "run"):
        if not hasattr(mod, attr):
            raise TypeError(f"fleet adapter {name} lacks {attr}")
    return mod
