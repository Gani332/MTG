#!/usr/bin/env python3
"""mount_flip.py <rgbd_dir>: undo an upside-down (roll pi) camera mount for an upright-camera estimator.
Rotates every rgb/ and depth/ PNG by 180 deg and maps the principal point to (w-1-cx, h-1-cy); fx, fy unchanged.
Equivalent to giving the estimator the roll-pi camera transform. Writes mount_flip.json; refuses to run twice."""
import json, sys
from pathlib import Path
from PIL import Image
d = Path(sys.argv[1])
if (d / "mount_flip.json").exists():
    sys.exit(f"{d} already flipped")
fx, fy, cx, cy, w, h = (float(v) for v in (d / "calibration.txt").read_text().split())
n = 0
for sub in ("rgb", "depth"):
    for p in sorted((d / sub).glob("*.png")):
        im = Image.open(p); im.load()
        im.transpose(Image.Transpose.ROTATE_180).save(p, compress_level=1); n += 1
new = (fx, fy, w - 1 - cx, h - 1 - cy, int(w), int(h))
(d / "calibration.original.txt").write_text((d / "calibration.txt").read_text())
(d / "calibration.txt").write_text(" ".join(map(str, new)) + "\n")
(d / "mount_flip.json").write_text(json.dumps({"rotated_images": n, "calibration_before": [fx, fy, cx, cy, w, h],
                                               "calibration_after": list(new)}, indent=1) + "\n")
print(f"{d.name}: flipped {n} images; cx,cy {cx:.2f},{cy:.2f} -> {new[2]:.2f},{new[3]:.2f}")
