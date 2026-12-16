"""Wheel odometry baseline, re-integrated from the /odom twist (shared input pipeline.inputs: odom_reint.tum).

The fleet's recorded /odom pose doubles yaw (S4: total-yaw ratio 1.75-2.1 against MoCap); its twist is right, so the
recorded pose is never consumed. This is the only wheel-odometry baseline, and the odometry any adapter that fuses
wheels must use. (A former "wheel_odom" adapter read the same file and duplicated this one; it was removed.)
"""
from pathlib import Path

from pipeline import inputs as shared
from pipeline import tum

NAME = "wheel_odom_reint"
INPUTS = ("odom",)
RUNTIME = "local"


def run(robot_dir: Path, robot: str, out: Path, cfg: dict):
    inp = Path(out).parents[1] / "inputs" / robot
    shared.build(robot_dir, robot, inp, cfg.get("preprocessing"))
    rows = []
    for line in (inp / "odom_reint.tum").read_text().splitlines():
        if line.strip():
            stamp, *values = line.split()
            rows.append((shared.parse_stamp_ns(stamp), *map(float, values)))
    tum.write(out, rows, {"algorithm": NAME, "robot": robot, "frame": "base", "up_axis": [0, 0, 1],
                          "forward_axis": [1, 0, 0], "metric": True, "planar": True,
                          "source": "pipeline.inputs odom_reint.tum (/odom twist re-integrated)"})
    return {"poses": len(rows)}
