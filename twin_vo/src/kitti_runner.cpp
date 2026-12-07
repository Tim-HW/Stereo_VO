// Offline stereo VO on a KITTI sequence, without ROS.
//
// Reads image_0/ (left) and image_1/ (right) straight from disk, processes every frame
// as fast as the CPU allows, and writes the trajectory for evaluate_kitti.py. Results are
// reproducible: no playback clock, no dropped frames, lossless images.
//
// Usage:
//   kitti_runner --sequence <.../sequences/00> --calib <kitti.yaml> --output <stereo_00.txt>
//                [--gt <.../poses/00.txt>] [--display] [--max-frames N]

#include "twin_vo/visual_odometry.hpp"

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

void usage() {
    std::cerr << "Usage: kitti_runner --sequence DIR --calib FILE --output FILE\n"
                 "                    [--gt POSES_FILE] [--display] [--max-frames N]\n"
                 "  --sequence    KITTI sequence folder containing image_0/ and image_1/\n"
                 "  --calib       camera config (config/kitti.yaml)\n"
                 "  --output      trajectory file: frame index + 3x4 pose per line\n"
                 "  --gt          ground-truth poses, only drawn in the trajectory window\n"
                 "  --display     show the Features and Trajectory windows\n"
                 "  --max-frames  stop after N frames\n";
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

std::vector<Pose> loadGroundTruth(const std::string& path) {
    std::vector<Pose> poses;
    std::ifstream file(path);
    std::string line;
    while (std::getline(file, line)) {
        std::istringstream iss(line);
        double m[12];
        int k = 0;
        while (k < 12 && iss >> m[k]) ++k;
        if (k < 12) continue;
        // Only the position is drawn; the orientation is not needed here.
        poses.emplace_back(m[3], m[7], m[11], 1.0f, 0.0f, 0.0f, 0.0f);
    }
    return poses;
}

}  // namespace

int main(int argc, char** argv) {
    std::string sequence, calib, output, gt_path;
    bool display = false;
    long max_frames = 0;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) { usage(); std::exit(2); }
            return argv[++i];
        };
        if (arg == "--sequence") sequence = next();
        else if (arg == "--calib") calib = next();
        else if (arg == "--output") output = next();
        else if (arg == "--gt") gt_path = next();
        else if (arg == "--display") display = true;
        else if (arg == "--max-frames") max_frames = std::stol(next());
        else if (arg == "-h" || arg == "--help") { usage(); return 0; }
        else { std::cerr << "Unknown argument: " << arg << "\n"; usage(); return 2; }
    }
    if (sequence.empty() || calib.empty() || output.empty()) {
        usage();
        return 2;
    }

    const std::vector<std::string> left = listImages(sequence + "/image_0");
    const std::vector<std::string> right = listImages(sequence + "/image_1");
    size_t n = std::min(left.size(), right.size());
    if (max_frames > 0) n = std::min(n, static_cast<size_t>(max_frames));
    if (n == 0) {
        std::cerr << "No stereo images in " << sequence << "/image_0 and image_1\n";
        return 1;
    }
    std::vector<Pose> gt;
    if (!gt_path.empty()) gt = loadGroundTruth(gt_path);

    FeatureExtractor vo("", false, "./", TrackingMethod::FAST_OPTICAL_FLOW, calib);
    if (!vo.is_initialized()) {
        std::cerr << "VO initialization failed: " << vo.get_error_message() << "\n";
        return 1;
    }
    vo.setDisplay(display);
    vo.setVerbose(false);
    vo.setTrajectoryOutput(output);

    std::cout << "Processing " << n << " stereo frames from " << sequence << std::endl;
    const auto t0 = std::chrono::steady_clock::now();
    size_t failed = 0;
    for (size_t i = 0; i < n; ++i) {
        const cv::Mat l = cv::imread(sequence + "/image_0/" + left[i], cv::IMREAD_GRAYSCALE);
        const cv::Mat r = cv::imread(sequence + "/image_1/" + right[i], cv::IMREAD_GRAYSCALE);
        const Pose* g = (i < gt.size()) ? &gt[i] : nullptr;
        if (vo.runStereo(l, r, g, static_cast<int>(i)) != 0) ++failed;

        if ((i + 1) % 500 == 0 || i + 1 == n) {
            const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            const gtsam::Point3 p = vo.currentPose().translation();
            std::printf("  %5zu/%zu frames  %.1f fps  position (%.1f, %.1f, %.1f) m\n",
                        i + 1, n, (i + 1) / s, p.x(), p.y(), p.z());
            std::fflush(stdout);
        }
    }
    const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::cout << "Done: " << n << " frames in " << s << " s (" << n / s << " fps), "
              << failed << " failed. Trajectory: " << output << std::endl;
    return failed == n ? 1 : 0;
}
