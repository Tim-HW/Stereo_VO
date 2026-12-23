// Offline stereo VO on a KITTI sequence, without ROS.
//
// Reads image_0/ (left) and image_1/ (right) straight from disk, processes every frame as
// fast as the CPU allows, and writes the trajectory for evaluate_kitti.py. Results are
// reproducible: no playback clock, no dropped frames, lossless images.

#include "twin_vo/stereo_odometry.hpp"
#include "twin_vo/trajectory_view.hpp"
#include "twin_vo/trajectory_writer.hpp"

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

constexpr const char* kUsage =
    "Usage: kitti_runner --sequence DIR --calib FILE --output FILE [options]\n"
    "  --sequence      KITTI sequence folder containing image_0/ and image_1/\n"
    "  --calib         camera config (config/kitti.yaml)\n"
    "  --output        trajectory file: frame index + 3x4 pose per line\n"
    "Options:\n"
    "  --gt FILE       ground-truth poses, only drawn in the trajectory view\n"
    "  --display       show the Features and Trajectory windows\n"
    "  --record DIR    save the two views as PNG files (works without a display)\n"
    "  --record-every N  save every Nth frame (default 1)\n"
    "  --max-frames N  stop after N frames\n"
    "  --no-ba         PnP motion only, without bundle adjustment (for comparison)\n"
    "If the sequence folder has KITTI's calib.txt, its P0 and P1 replace the intrinsics and\n"
    "baseline of --calib: KITTI's sequences were recorded with three different calibrations.\n";

struct Options {
    std::string sequence, calib, output, gt, record;
    bool display = false;
    bool no_ba = false;
    int record_every = 1;
    long max_frames = 0;
};

Options parse(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto value = [&]() -> std::string {
            if (i + 1 >= argc) throw std::invalid_argument(arg + " needs a value");
            return argv[++i];
        };
        if (arg == "--sequence") o.sequence = value();
        else if (arg == "--calib") o.calib = value();
        else if (arg == "--output") o.output = value();
        else if (arg == "--gt") o.gt = value();
        else if (arg == "--display") o.display = true;
        else if (arg == "--record") o.record = value();
        else if (arg == "--record-every") o.record_every = std::max(1, std::stoi(value()));
        else if (arg == "--max-frames") o.max_frames = std::stol(value());
        else if (arg == "--no-ba") o.no_ba = true;
        else if (arg == "-h" || arg == "--help") { std::cout << kUsage; std::exit(0); }
        else throw std::invalid_argument("unknown argument " + arg);
    }
    if (o.sequence.empty() || o.calib.empty() || o.output.empty()) {
        throw std::invalid_argument("--sequence, --calib and --output are required");
    }
    return o;
}

std::vector<std::string> listImages(const std::string& dir) {
    std::vector<std::string> files;
    if (!fs::is_directory(dir)) return files;
    for (const auto& entry : fs::directory_iterator(dir)) {
        const std::string ext = entry.path().extension().string();
        if (entry.is_regular_file() && (ext == ".png" || ext == ".jpg")) {
            files.push_back(entry.path().filename().string());
        }
    }
    std::sort(files.begin(), files.end());  // KITTI names are zero-padded
    return files;
}

// Camera positions from a KITTI poses file (3x4 per line)
std::vector<cv::Point3d> loadGroundTruth(const std::string& path) {
    std::vector<cv::Point3d> positions;
    std::ifstream file(path);
    std::string line;
    while (std::getline(file, line)) {
        std::istringstream iss(line);
        double m[12];
        int k = 0;
        while (k < 12 && iss >> m[k]) ++k;
        if (k == 12) positions.emplace_back(m[3], m[7], m[11]);
    }
    return positions;
}

}  // namespace

int main(int argc, char** argv) {
    Options opt;
    try {
        opt = parse(argc, argv);
    } catch (const std::exception& e) {
        std::cerr << "kitti_runner: " << e.what() << "\n\n" << kUsage;
        return 2;
    }

    const std::vector<std::string> left = listImages(opt.sequence + "/image_0");
    const std::vector<std::string> right = listImages(opt.sequence + "/image_1");
    size_t n = std::min(left.size(), right.size());
    if (opt.max_frames > 0) n = std::min(n, static_cast<size_t>(opt.max_frames));
    if (n == 0) {
        std::cerr << "No stereo images in " << opt.sequence << "/image_0 and image_1\n";
        return 1;
    }
    const std::vector<cv::Point3d> gt = opt.gt.empty() ? std::vector<cv::Point3d>{}
                                                       : loadGroundTruth(opt.gt);

    try {
        twin_vo::StereoConfig config = twin_vo::StereoConfig::load(opt.calib);
        if (opt.no_ba) config.bundle_adjustment = false;
        config.matchBackgroundTo(opt.sequence);
        const std::string kitti_calib = opt.sequence + "/calib.txt";
        if (fs::exists(kitti_calib)) {
            config.applyKittiCalib(kitti_calib);
            std::printf("Camera from %s: fx %.4f, cx %.4f, cy %.4f, baseline %.6f m\n", kitti_calib.c_str(),
                        config.fx, config.cx, config.cy, config.baseline);
        }
        twin_vo::StereoOdometry vo(config);
        twin_vo::TrajectoryWriter writer(opt.output);
        std::unique_ptr<twin_vo::TrajectoryView> view;
        if (opt.display || !opt.record.empty()) {
            view = std::make_unique<twin_vo::TrajectoryView>(config.trajectory_background);
            if (!opt.record.empty()) fs::create_directories(opt.record);
        }

        std::cout << "Processing " << n << " stereo frames from " << opt.sequence << std::endl;
        const auto t0 = std::chrono::steady_clock::now();
        for (size_t i = 0; i < n; ++i) {
            const int frame = static_cast<int>(i);
            const cv::Mat l = cv::imread(opt.sequence + "/image_0/" + left[i], cv::IMREAD_GRAYSCALE);
            const cv::Mat r = cv::imread(opt.sequence + "/image_1/" + right[i], cv::IMREAD_GRAYSCALE);
            const twin_vo::FrameResult result = vo.process(l, r);
            writer.write(frame, result.pose);

            if (result.pnp_failed) {
                std::cerr << "  frame " << frame << ": PnP failed, using constant velocity\n";
            }
            if (!result.smoother_error.empty()) {
                std::cerr << "  frame " << frame << ": bundle adjustment restarted ("
                          << result.smoother_error.substr(0, result.smoother_error.find('\n'))
                          << ")\n";
            }

            if (view) {
                view->update(l, result, frame,
                             i < gt.size() ? std::optional<cv::Point3d>(gt[i]) : std::nullopt);
                if (opt.display) view->show();
                if (!opt.record.empty() && frame % opt.record_every == 0) {
                    char name[32];
                    std::snprintf(name, sizeof(name), "%06d", frame);
                    cv::imwrite(opt.record + "/features_" + name + ".png", view->featuresImage());
                    cv::imwrite(opt.record + "/trajectory_" + name + ".png", view->trajectoryImage());
                }
            }

            if ((i + 1) % 500 == 0 || i + 1 == n) {
                const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
                const gtsam::Point3 p = vo.pose().translation();
                std::printf("  %5zu/%zu frames  %.1f fps  position (%.1f, %.1f, %.1f) m", i + 1, n,
                            (i + 1) / s, p.x(), p.y(), p.z());
                // 1-sigma position uncertainty: sqrt of the trace of the translation block
                if (result.covariance)
                    std::printf(" +- %.2f m", std::sqrt(result.covariance->block<3, 3>(3, 3).trace()));
                std::printf("\n");
                std::fflush(stdout);
            }
        }
        const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::printf("Done: %zu frames in %.1f s (%.1f fps). Trajectory: %s\n", n, s, n / s,
                    opt.output.c_str());
    } catch (const std::exception& e) {
        std::cerr << "kitti_runner: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
