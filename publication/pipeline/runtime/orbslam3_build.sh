#!/usr/bin/env bash
# Build ORB-SLAM3 (upstream 4452a3c) + Pangolin v0.6 inside swarmslam.sif (Ubuntu 22.04, OpenCV 4.5, gcc 11).
# Usage: singularity exec -B /scratch0 ~/orkar/sif/swarmslam.sif bash orbslam3_build.sh [BUILD_DIR]
# Only build fixes and two example edits (viewer off; also save SaveTrajectoryEuRoC = largest map), plus the offline
# RGB-D-inertial runner (orbslam3_rgbd_inertial_offline.cc next to this script). No change to the library.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
B=${1:-${SCR:-/scratch0/NOT_BACKED_UP/tmp/$USER/orkar}/orbslam3}; mkdir -p "$B"; cd "$B"
[ -d Pangolin ] || git clone -q https://github.com/stevenlovegrove/Pangolin.git && (cd Pangolin && git checkout -q v0.6)
# Pangolin v0.6 + gcc 11: missing <limits> include
grep -q "<limits>" Pangolin/include/pangolin/gl/colour.h || sed -i 's/#include <stdexcept>/#include <stdexcept>\n#include <limits>/' Pangolin/include/pangolin/gl/colour.h
mkdir -p Pangolin/build && cd Pangolin/build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$B/install -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF -DBUILD_PANGOLIN_PYTHON=OFF -DBUILD_PANGOLIN_FFMPEG=OFF > ../cmake.log 2>&1
make -j16 install > ../make.log 2>&1; cd $B
[ -d ORB_SLAM3 ] || git clone -q https://github.com/UZ-SLAMLab/ORB_SLAM3.git
cd ORB_SLAM3 && git checkout -q 4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4
# Ubuntu 22.04 / OpenCV 4.5 / gcc 11 build fixes only (no algorithm change): C++14
sed -i 's/-std=c++11/-std=c++14/; s/CXX11/CXX14/g; s/std=c++0x/std=c++14/' CMakeLists.txt
sed -i 's/find_package(OpenCV 4.4)/find_package(OpenCV 4.2)/' CMakeLists.txt
# -march=native mismatch between the library and its Thirdparty builds -> Eigen alignment 'double free' at map init
sed -i 's/ -march=native//g; s/-march=native//g' CMakeLists.txt Thirdparty/DBoW2/CMakeLists.txt Thirdparty/g2o/CMakeLists.txt
for d in Thirdparty/DBoW2 Thirdparty/g2o Thirdparty/Sophus; do mkdir -p $d/build; (cd $d/build && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF > cmake.log 2>&1 && make -j16 > make.log 2>&1); done
(cd Vocabulary && [ -f ORBvoc.txt ] || tar -xf ORBvoc.txt.tar.gz)
F=Examples/RGB-D/rgbd_tum.cc
grep -q ORKAR $F || {
  sed -i 's/ORB_SLAM3::System::RGBD,true);/ORB_SLAM3::System::RGBD,false);  \/\/ ORKAR: viewer off (headless)/' $F
  sed -i 's|    SLAM.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");|&\n    SLAM.SaveTrajectoryEuRoC("CameraTrajectoryEuRoC.txt");  // ORKAR: largest map only|' $F; }
python3 - "$F" <<'PY'
import sys
from pathlib import Path

path = Path(sys.argv[1])
source = path.read_text()
if "ORKAR_MAP_EXPORT" not in source:
    source = source.replace(
        "#include<opencv2/core/core.hpp>",
        "#include<opencv2/core/core.hpp>\n#include<unordered_set>\n#include<Map.h>\n#include<MapPoint.h>",
        1,
    )
    source = source.replace(
        "    // Main loop\n",
        "    std::unordered_set<ORB_SLAM3::Map*> observedMaps;\n\n    // Main loop\n",
        1,
    )
    source = source.replace(
        "        SLAM.TrackRGBD(imRGB,imD,tframe);",
        """        SLAM.TrackRGBD(imRGB,imD,tframe);
        for(ORB_SLAM3::MapPoint* point : SLAM.GetTrackedMapPoints())
        {
            if(point && !point->isBad() && point->GetMap())
                observedMaps.insert(point->GetMap());
        }""",
        1,
    )
    export = """    // ORKAR_MAP_EXPORT: sparse landmarks from the same largest map as the scored trajectory.
    ORB_SLAM3::Map* largestMap = nullptr;
    size_t largestKeyFrameCount = 0;
    for(ORB_SLAM3::Map* map : observedMaps)
    {
        if(map && !map->IsBad() && map->KeyFramesInMap() > largestKeyFrameCount)
        {
            largestMap = map;
            largestKeyFrameCount = map->KeyFramesInMap();
        }
    }
    vector<Eigen::Vector3f> points;
    if(largestMap)
    {
        for(ORB_SLAM3::MapPoint* point : largestMap->GetAllMapPoints())
        {
            if(point && !point->isBad() && point->Observations() >= 2)
                points.push_back(point->GetWorldPos());
        }
    }
    ofstream cloud("MapPoints.ply");
    cloud << "ply\\nformat ascii 1.0\\nelement vertex " << points.size()
          << "\\nproperty float x\\nproperty float y\\nproperty float z\\nend_header\\n";
    cloud << fixed;
    for(const Eigen::Vector3f& point : points)
        cloud << point.x() << " " << point.y() << " " << point.z() << "\\n";
    cloud.close();
    cout << "Saved " << points.size() << " sparse map points to MapPoints.ply" << endl;

"""
    source = source.replace("    return 0;\n}", export + "    return 0;\n}", 1)
    if "ORKAR_MAP_EXPORT" not in source or "observedMaps.insert" not in source:
        raise SystemExit(f"could not apply sparse map export to {path}")
    path.write_text(source)
PY
cp "$HERE/orbslam3_rgbd_inertial_offline.cc" Examples/RGB-D-Inertial/rgbd_inertial_offline.cc
grep -q rgbd_inertial_offline CMakeLists.txt || cat >> CMakeLists.txt <<'X'

# ORKAR: offline RGB-D-inertial runner (no RealSense SDK needed)
add_executable(rgbd_inertial_offline Examples/RGB-D-Inertial/rgbd_inertial_offline.cc)
target_link_libraries(rgbd_inertial_offline ${PROJECT_NAME})
set_target_properties(rgbd_inertial_offline PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples/RGB-D-Inertial)
X
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DPangolin_DIR=$B/install/lib/cmake/Pangolin > cmake.log 2>&1
make -j16 ORB_SLAM3 rgbd_tum rgbd_inertial_offline > make.log 2>&1
ls -la "$B"/ORB_SLAM3/Examples/RGB-D/rgbd_tum "$B"/ORB_SLAM3/Examples/RGB-D-Inertial/rgbd_inertial_offline && echo BUILD_OK
