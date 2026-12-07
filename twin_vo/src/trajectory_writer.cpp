#include "twin_vo/trajectory_writer.hpp"

#include <filesystem>
#include <iomanip>
#include <stdexcept>

namespace twin_vo {

TrajectoryWriter::TrajectoryWriter(const std::string& path) {
    const std::filesystem::path parent = std::filesystem::path(path).parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent);
    out_.open(path, std::ios::out | std::ios::trunc);
    if (!out_.is_open()) throw std::runtime_error("cannot write trajectory to " + path);
    out_ << std::setprecision(9);
}

void TrajectoryWriter::write(int frame, const gtsam::Pose3& pose) {
    const gtsam::Matrix3 R = pose.rotation().matrix();
    const gtsam::Point3 t = pose.translation();
    out_ << frame;
    for (int r = 0; r < 3; ++r) out_ << ' ' << R(r, 0) << ' ' << R(r, 1) << ' ' << R(r, 2) << ' ' << t(r);
    out_ << '\n';
    out_.flush();
}

}  // namespace twin_vo
