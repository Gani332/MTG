/**
 * ORKAR: offline RGB-D-inertial runner for upstream ORB-SLAM3 (4452a3c).
 * Upstream ships RGB-D-inertial only as a live RealSense example; this is Examples/RGB-D/rgbd_tum.cc with the IMU
 * feeding of Examples/Monocular-Inertial/mono_inertial_euroc.cc (all IMU samples up to each frame time are passed to
 * TrackRGBD). No change to the library. Viewer off.
 *
 * Usage: rgbd_inertial_offline VOCAB SETTINGS SEQUENCE_DIR ASSOCIATIONS IMU_CSV
 *   ASSOCIATIONS: "t_s rgb_path t_s depth_path" per line, t on the IMU clock (seconds)
 *   IMU_CSV:      "t_s,gx,gy,gz,ax,ay,az" per line (rad/s, m/s^2), IMU clock
 * Writes CameraTrajectoryEuRoC.txt (IMU body poses of the largest map; ORB-SLAM3 saves Twb for inertial sensors).
 */
#include <algorithm>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include <opencv2/core/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <System.h>
#include <ImuTypes.h>

using namespace std;

int main(int argc, char **argv) {
    if (argc != 6) {
        cerr << "usage: rgbd_inertial_offline VOCAB SETTINGS SEQUENCE_DIR ASSOCIATIONS IMU_CSV" << endl;
        return 1;
    }
    vector<string> rgb, depth; vector<double> tf;
    {
        ifstream f(argv[4]); string line;
        while (getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            stringstream ss(line); double t, t2; string r, d;
            ss >> t >> r >> t2 >> d; tf.push_back(t); rgb.push_back(r); depth.push_back(d);
        }
    }
    vector<double> ti; vector<cv::Point3f> acc, gyr;
    {
        ifstream f(argv[5]); string line;
        while (getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            replace(line.begin(), line.end(), ',', ' ');
            stringstream ss(line); double t, gx, gy, gz, ax, ay, az;
            ss >> t >> gx >> gy >> gz >> ax >> ay >> az;
            ti.push_back(t); gyr.emplace_back(gx, gy, gz); acc.emplace_back(ax, ay, az);
        }
    }
    if (tf.empty() || ti.empty()) { cerr << "no frames or no IMU samples" << endl; return 1; }
    size_t k = 0;
    while (k < ti.size() && ti[k] <= tf[0]) k++;           // IMU before the first frame is not used
    if (k > 0) k--;

    ORB_SLAM3::System SLAM(argv[1], argv[2], ORB_SLAM3::System::IMU_RGBD, false);
    const string dir = argv[3];
    for (size_t i = 0; i < tf.size(); i++) {
        cv::Mat im = cv::imread(dir + "/" + rgb[i], cv::IMREAD_UNCHANGED);
        cv::Mat dp = cv::imread(dir + "/" + depth[i], cv::IMREAD_UNCHANGED);
        if (im.empty() || dp.empty()) { cerr << "failed to load frame " << i << endl; return 1; }
        vector<ORB_SLAM3::IMU::Point> meas;
        if (i > 0)
            while (k < ti.size() && ti[k] <= tf[i]) {
                meas.emplace_back(acc[k].x, acc[k].y, acc[k].z, gyr[k].x, gyr[k].y, gyr[k].z, ti[k]);
                k++;
            }
        SLAM.TrackRGBD(im, dp, tf[i], meas);
    }
    SLAM.Shutdown();
    SLAM.SaveTrajectoryEuRoC("CameraTrajectoryEuRoC.txt");
    return 0;
}
