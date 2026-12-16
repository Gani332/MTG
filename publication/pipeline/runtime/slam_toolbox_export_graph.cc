// slam_toolbox_export_graph <graph.posegraph> <out.csv>
// Reads a pose graph saved by SLAM Toolbox (/slam_toolbox/serialize_map) and writes one row per processed scan:
//   unique_id, time_s, corrected x y heading (map frame, final optimised), odometric x y heading (odom frame)
// Poses are of the robot base frame (karto robot pose), not the laser. Built by slam_toolbox_run.sh against the
// karto_sdk shipped with ros-humble-slam-toolbox in swarmslam.sif.
#include <cstdio>
#include <string>
#include "karto_sdk/Mapper.h"

int main(int argc, char ** argv)
{
  if (argc != 3) {
    std::fprintf(stderr, "usage: %s <graph.posegraph> <out.csv>\n", argv[0]);
    return 2;
  }
  karto::Mapper mapper;
  mapper.LoadFromFile(argv[1]);
  const karto::LocalizedRangeScanVector scans = mapper.GetAllProcessedScans();
  std::FILE * out = std::fopen(argv[2], "w");
  if (!out) {
    std::fprintf(stderr, "cannot write %s\n", argv[2]);
    return 1;
  }
  std::fprintf(out, "id,time_s,x,y,heading,odom_x,odom_y,odom_heading\n");
  for (const karto::LocalizedRangeScan * s : scans) {
    const karto::Pose2 & c = s->GetCorrectedPose();
    const karto::Pose2 & o = s->GetOdometricPose();
    std::fprintf(out, "%d,%.9f,%.9f,%.9f,%.12f,%.9f,%.9f,%.12f\n", s->GetUniqueId(), s->GetTime(),
      c.GetX(), c.GetY(), c.GetHeading(), o.GetX(), o.GetY(), o.GetHeading());
  }
  std::fclose(out);
  std::printf("exported %zu scans\n", scans.size());
  return scans.empty() ? 1 : 0;
}
