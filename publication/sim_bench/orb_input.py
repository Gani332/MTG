"""Prepare the official ORB-SLAM3 RGB-D example's settings and associations."""
import argparse
from pathlib import Path


def prepare(rgbd,out):
    fx,fy,cx,cy,width,height=(rgbd/"calibration.txt").read_text().split()
    out.mkdir(parents=True)
    (out/"settings.yaml").write_text(f'''%YAML:1.0
File.version: "1.0"
Camera.type: "PinHole"
Camera1.fx: {float(fx)}
Camera1.fy: {float(fy)}
Camera1.cx: {float(cx)}
Camera1.cy: {float(cy)}
Camera1.k1: 0.0
Camera1.k2: 0.0
Camera1.p1: 0.0
Camera1.p2: 0.0
Camera.width: {int(width)}
Camera.height: {int(height)}
Camera.fps: 15
Camera.RGB: 0
Stereo.ThDepth: 40.0
Stereo.b: 0.095
RGBD.DepthMapFactor: 1000.0
ORBextractor.nFeatures: 1000
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
ORBextractor.iniThFAST: 20
ORBextractor.minThFAST: 7
Viewer.KeyFrameSize: 0.05
Viewer.KeyFrameLineWidth: 1.0
Viewer.GraphLineWidth: 0.9
Viewer.PointSize: 2.0
Viewer.CameraSize: 0.08
Viewer.CameraLineWidth: 3.0
Viewer.ViewpointX: 0.0
Viewer.ViewpointY: -0.7
Viewer.ViewpointZ: -1.8
Viewer.ViewpointF: 500.0
''')
    with (out/"associations.txt").open("w") as f:
        for line in (rgbd/"pairs.txt").read_text().splitlines():
            t,rgb,depth=line.split()
            f.write(f"{t} {rgb} {t} {depth}\n")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("rgbd",type=Path)
    cli.add_argument("out",type=Path)
    args=cli.parse_args()
    prepare(args.rgbd,args.out)
