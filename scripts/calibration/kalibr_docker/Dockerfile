# Kalibr (ethz-asl) for workstation use, ROS1 noetic. Same as Kalibr's Dockerfile_ros1_20_04 but on the smaller
# ros:noetic-perception base (has cv_bridge/image_transport), build/ and apt lists removed afterwards. Built and used
# on an Apple-silicon Mac (arm64) on 2026-11-23 with Kalibr commit 1f60227442d25e36365ef5f72cd80b9666d73467.
#
#   git clone https://github.com/ethz-asl/kalibr.git && cd kalibr && git checkout 1f60227442d25e36365ef5f72cd80b9666d73467
#   docker build -f <this repo>/scripts/calibration/kalibr_docker/Dockerfile -t kalibr:slim .
#
# arm64 only: cv_bridge_boost fails to initialise ("SystemError: initialization of cv_bridge_boost raised unreported
# exception") unless cv2 is imported first. Mount sitecustomize.py (next to this file) and put its folder first on
# PYTHONPATH after sourcing the workspace; see calibration/ext_imu/kalibr.md.
FROM ros:noetic-perception

RUN apt-get update && DEBIAN_FRONTEND=noninteractive \
	apt-get install -y \
	git wget autoconf automake nano \
	python3-dev python3-pip python3-scipy python3-matplotlib \
	ipython3 python3-wxgtk4.0 python3-tk python3-igraph python3-pyx \
	libeigen3-dev libboost-all-dev libsuitesparse-dev \
	doxygen \
	libopencv-dev \
	libpoco-dev libtbb-dev libblas-dev liblapack-dev libv4l-dev \
	python3-catkin-tools python3-osrf-pycommon

ENV WORKSPACE=/catkin_ws

RUN mkdir -p $WORKSPACE/src && \
	cd $WORKSPACE && \
	catkin init && \
	catkin config --extend /opt/ros/noetic && \
	catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release

ADD . $WORKSPACE/src/kalibr

RUN cd $WORKSPACE && \
	catkin build -j4 && rm -rf build logs /var/lib/apt/lists/*

ENTRYPOINT export KALIBR_MANUAL_FOCAL_LENGTH_INIT=1 && \
	cd $WORKSPACE && \
	/bin/bash
