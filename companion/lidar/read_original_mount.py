"""Run with FreeCAD's Python and its lib directory on PYTHONPATH (millimetres)."""
import hashlib
import json
import sys
from pathlib import Path

import FreeCAD as App
import Import
import Part
import numpy as np


def placed_shape(obj):
    shape = obj.Shape.copy()
    shape.Placement = obj.getGlobalPlacement()
    return shape


def unit(v):
    return v / np.linalg.norm(v)


def main():
    filename = Path(sys.argv[1])
    doc = App.newDocument("OriginalMount")
    Import.insert(str(filename.resolve()), doc.Name)
    wheels = [placed_shape(o) for o in doc.Objects if o.Label.startswith("LUNZI_")]
    assert len(wheels) == 4
    centers = np.array([tuple(s.BoundBox.Center) for s in wheels])
    origin = centers.mean(axis=0)
    camera = placed_shape(doc.getObjectsByLabel("Intel Realsense D455 v2")[0])
    camera_origin = np.array(tuple(camera.Placement.Base))
    near = np.argsort(np.linalg.norm(centers - camera_origin, axis=1))[:2]
    # The recorded original-mount camera_link is on the negative base-x side.
    x = unit(origin - centers[near].mean(axis=0))
    axle = centers[near[0]] - centers[near[1]]
    up = unit(np.cross(x, axle))
    if up @ (camera_origin - origin) < 0:
        up = -up
    y = unit(np.cross(up, x))
    axes = np.array([x, y, up])
    scanner = placed_shape(doc.getObjectsByLabel("X2L_ASM_1_ASM")[0])
    # The concentric 23 and 23.8 mm rotor surfaces identify the spin axis.
    locs = []
    for face in scanner.Faces:
        cyl = face.Surface
        if isinstance(cyl, Part.Cylinder) and min(abs(cyl.Radius-r) for r in (23.,23.8)) < .05:
            if abs(up @ np.array(tuple(cyl.Axis))) < .99:
                raise ValueError("Unexpected rotor tilt")
            locs.append((axes @ (np.array(tuple(cyl.Center)) - origin))[:2])
    locs = np.array(locs)
    assert len(locs) >= 4 and np.ptp(locs, axis=0).max() < .1
    print(json.dumps(dict(source=filename.name, sha256=hashlib.sha256(filename.read_bytes()).hexdigest(),
        freecad_version=App.Version()[:3], wheel_centres_step_mm=centers.tolist(),
        wheel_midpoint_step_mm=origin.tolist(), chassis_axes_rows_in_step=axes.tolist(),
        scanner_rotor_surface_count=len(locs), rotor_xy_m=(locs.mean(axis=0)/1000).tolist(),
        camera_product_origin_xy_m=((axes @ (camera_origin-origin))[:2]/1000).tolist(),
        convention="Origin at four wheel centres in plan; camera side is negative x as in original mount configuration. Height and optical angle zero are not set by the rotor axis."),indent=2))


if __name__ == "__main__":
    main()
