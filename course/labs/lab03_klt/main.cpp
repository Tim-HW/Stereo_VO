// Lab 3 harness: do not edit. Edit exercise.cpp, rebuild, and run:
//   ros2 run twin_vo_labs lab03_klt
//
// The harness builds a full pyramidal KLT tracker around your solveFlow(): image pyramids,
// sub-pixel sampling, iterations. Part 1 checks it on synthetic shifts and on the aperture
// problem. Part 2 compares it with OpenCV's tracker on two KITTI frames. Part 3 runs the
// forward-backward check that twin_vo uses.

#include "exercise.hpp"
#include "lab.hpp"

#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <algorithm>
#include <cmath>
#include <random>

namespace {
constexpr int kHalf = 10;            // 21 x 21 window, as twin_vo
constexpr int kLevels = 3;           // pyramid levels above the image, as twin_vo
constexpr double kMinEigen = 1.0;    // intensity^2 per pixel

std::vector<cv::Mat> pyramid(const cv::Mat& image) {
    cv::Mat f;
    image.convertTo(f, CV_32F);
    std::vector<cv::Mat> pyr;
    cv::buildPyramid(f, pyr, kLevels);
    return pyr;
}

// Pyramidal Lucas-Kanade (Bouguet) around the student's solveFlow()
bool track(const std::vector<cv::Mat>& I, const std::vector<cv::Mat>& J, cv::Point2f p, cv::Point2f& out,
           int top_level = kLevels) {
    const int size = 2 * kHalf + 1;
    cv::Point2f guess(0, 0);
    for (int level = top_level; level >= 0; --level) {
        const float s = 1.0f / (1 << level);
        const cv::Point2f pl = p * s;
        cv::Mat patch;  // template with a 1 px margin for the gradients
        cv::getRectSubPix(I[level], cv::Size(size + 2, size + 2), pl, patch, CV_32F);
        Window w;
        w.Ix.resize(size * size);
        w.Iy.resize(size * size);
        w.It.resize(size * size);
        for (int y = 0; y < size; ++y)
            for (int x = 0; x < size; ++x) {
                w.Ix[y * size + x] = 0.5f * (patch.at<float>(y + 1, x + 2) - patch.at<float>(y + 1, x));
                w.Iy[y * size + x] = 0.5f * (patch.at<float>(y + 2, x + 1) - patch.at<float>(y, x + 1));
            }
        cv::Point2f d(0, 0);
        for (int it = 0; it < 30; ++it) {
            cv::Mat moved;
            cv::getRectSubPix(J[level], cv::Size(size, size), pl + guess + d, moved, CV_32F);
            for (int y = 0; y < size; ++y)
                for (int x = 0; x < size; ++x)
                    w.It[y * size + x] = moved.at<float>(y, x) - patch.at<float>(y + 1, x + 1);
            cv::Point2f delta(0, 0);
            if (!solveFlow(w, kMinEigen, delta)) return false;
            d += delta;
            if (cv::norm(delta) < 0.01) break;
        }
        guess = level > 0 ? 2 * (guess + d) : guess + d;
    }
    out = p + guess;
    return true;
}

cv::Mat texture(int w, int h, int seed) {
    cv::theRNG().state = seed;
    cv::Mat noise(h, w, CV_32F);
    cv::randn(noise, 0, 1);
    cv::GaussianBlur(noise, noise, cv::Size(0, 0), 2.5);
    cv::normalize(noise, noise, 0, 255, cv::NORM_MINMAX);
    cv::Mat out;
    noise.convertTo(out, CV_8U);
    return out;
}
}  // namespace

int main() {
    char buf[200];

    // ------------------------------------------------------------------ part 1
    lab::section("Part 1: synthetic images");
    const cv::Mat tex = texture(400, 300, 3);
    for (const cv::Point2f shift : {cv::Point2f(2.3f, -1.7f), cv::Point2f(11.6f, 7.2f)}) {
        cv::Mat moved;
        const cv::Mat M = (cv::Mat_<double>(2, 3) << 1, 0, shift.x, 0, 1, shift.y);
        cv::warpAffine(tex, moved, M, tex.size(), cv::INTER_LINEAR, cv::BORDER_REFLECT);
        const auto I = pyramid(tex), J = pyramid(moved);
        double worst = 0;
        int lost = 0;
        for (int y = 80; y <= 220; y += 20)
            for (int x = 80; x <= 320; x += 20) {
                cv::Point2f q;
                if (!track(I, J, cv::Point2f(x, y), q)) { ++lost; continue; }
                worst = std::max(worst, cv::norm(q - cv::Point2f(x, y) - shift));
            }
        std::snprintf(buf, sizeof(buf), "worst error %.3f px, %d lost", worst, lost);
        lab::check(lost == 0 && worst < 0.1,
                   "recovers a shift of (" + std::to_string(shift.x).substr(0, 4) + ", " +
                       std::to_string(shift.y).substr(0, 4) + ") px",
                   buf);
    }
    {
        cv::Mat edge(100, 100, CV_8UC1, cv::Scalar(50));
        edge(cv::Rect(50, 0, 50, 100)).setTo(200);
        cv::GaussianBlur(edge, edge, cv::Size(0, 0), 1.5);
        cv::Mat flat(100, 100, CV_8UC1, cv::Scalar(120));
        cv::Point2f q;
        lab::check(!track(pyramid(edge), pyramid(edge), {50, 50}, q, 0),
                   "refuses a straight edge (the aperture problem)");
        lab::check(!track(pyramid(flat), pyramid(flat), {50, 50}, q, 0), "refuses a flat patch");
    }
    if (lab::failures() > 0) return lab::finish();

    // ------------------------------------------------------------------ part 2
    lab::section("Part 2: KITTI 00, frame 0 -> 1, against OpenCV's calcOpticalFlowPyrLK");
    const std::string seq = lab::kittiSequence("00");
    const cv::Mat a = cv::imread(seq + "/image_0/000000.png", cv::IMREAD_GRAYSCALE);
    const cv::Mat b = cv::imread(seq + "/image_0/000001.png", cv::IMREAD_GRAYSCALE);
    if (a.empty() || b.empty()) {
        std::printf("Cannot read KITTI sequence 00\n");
        return 2;
    }
    std::vector<cv::KeyPoint> kps;
    cv::FAST(a, kps, 20, true);
    std::sort(kps.begin(), kps.end(), [](auto& p, auto& q) { return p.response > q.response; });
    std::vector<cv::Point2f> pts;
    for (const auto& k : kps)
        if (k.pt.x > 30 && k.pt.y > 30 && k.pt.x < a.cols - 30 && k.pt.y < a.rows - 30 && pts.size() < 300)
            pts.push_back(k.pt);

    std::vector<cv::Point2f> cv_out;
    std::vector<uchar> status;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(a, b, pts, cv_out, status, err, cv::Size(21, 21), kLevels);

    const auto I = pyramid(a), J = pyramid(b);
    std::vector<double> diffs;
    std::vector<cv::Point2f> yours(pts.size());
    std::vector<bool> ok(pts.size());
    for (size_t i = 0; i < pts.size(); ++i) {
        ok[i] = track(I, J, pts[i], yours[i]);
        if (ok[i] && status[i]) diffs.push_back(cv::norm(yours[i] - cv_out[i]));
    }
    std::sort(diffs.begin(), diffs.end());
    const double median = diffs.empty() ? 1e9 : diffs[diffs.size() / 2];
    const double close = std::count_if(diffs.begin(), diffs.end(), [](double d) { return d < 0.5; });
    std::snprintf(buf, sizeof(buf), "%zu points tracked by both; median difference %.3f px, %.0f %% within 0.5 px",
                  diffs.size(), median, 100 * close / std::max<size_t>(1, diffs.size()));
    lab::record("lab03.median_px", median);
    lab::check(diffs.size() > 250 && median < 0.1 && close > 0.9 * diffs.size(),
               "your tracker agrees with OpenCV's", buf);

    // ------------------------------------------------------------------ part 3
    lab::section("Part 3: the forward-backward check (track 1 -> 0 and compare with the start)");
    int round_trip_bad = 0, tracked = 0;
    cv::Mat view;
    cv::cvtColor(b, view, cv::COLOR_GRAY2BGR);
    for (size_t i = 0; i < pts.size(); ++i) {
        if (!ok[i]) continue;
        cv::Point2f back;
        const bool good = track(J, I, yours[i], back) && cv::norm(back - pts[i]) <= 1.0;
        ++tracked;
        round_trip_bad += good ? 0 : 1;
        cv::line(view, pts[i], yours[i], good ? cv::Scalar(0, 200, 0) : cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
        cv::circle(view, yours[i], 2, good ? cv::Scalar(0, 200, 0) : cv::Scalar(0, 0, 255), -1);
    }
    lab::record("lab03.round_trip_bad", round_trip_bad);
    std::printf("  %d of %d tracks do not come back within 1 px: twin_vo would drop them.\n", round_trip_bad,
                tracked);
    cv::imwrite("lab03_flow.png", view);
    std::printf("  Flow vectors written to lab03_flow.png (green kept, red dropped)\n");
    return lab::finish();
}
