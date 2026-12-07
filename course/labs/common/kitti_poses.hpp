#pragma once
// Read a KITTI poses file (12 numbers per line: a 3x4 [R | t]). An optional leading frame
// index (twin_vo's trajectory files) is skipped.

#include <gtsam/geometry/Pose3.h>

#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace lab {

inline std::vector<gtsam::Pose3> loadKittiPoses(const std::string& path, size_t max_poses = SIZE_MAX) {
    std::vector<gtsam::Pose3> poses;
    std::ifstream file(path);
    std::string line;
    while (poses.size() < max_poses && std::getline(file, line)) {
        std::istringstream iss(line);
        std::vector<double> v;
        double x;
        while (iss >> x) v.push_back(x);
        if (v.size() == 13) v.erase(v.begin());
        if (v.size() != 12) continue;
        gtsam::Matrix3 R;
        R << v[0], v[1], v[2], v[4], v[5], v[6], v[8], v[9], v[10];
        // The file keeps 9 digits, so R is not exactly a rotation: snap it to the nearest one
        poses.emplace_back(gtsam::Rot3::ClosestTo(R), gtsam::Point3(v[3], v[7], v[11]));
    }
    return poses;
}

}  // namespace lab
