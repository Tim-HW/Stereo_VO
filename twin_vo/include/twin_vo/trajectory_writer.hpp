#pragma once

#include <gtsam/geometry/Pose3.h>

#include <fstream>
#include <string>

namespace twin_vo {

// Writes one pose per line: "frame r00 r01 r02 tx r10 r11 r12 ty r20 r21 r22 tz"
// (KITTI's 3x4 format with the frame index in front), as read by evaluate_kitti.py.
class TrajectoryWriter {
public:
    // Creates the parent folders. Throws std::runtime_error if the file cannot be opened.
    explicit TrajectoryWriter(const std::string& path);

    void write(int frame, const gtsam::Pose3& pose);

private:
    std::ofstream out_;
};

}  // namespace twin_vo
