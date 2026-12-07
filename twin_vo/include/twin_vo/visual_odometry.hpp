#ifndef VISUAL_ODOMETRY_HPP
#define VISUAL_ODOMETRY_HPP

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/video/tracking.hpp>
#include <pybind11/embed.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

// GTSAM includes
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/PinholeCamera.h>
#include <gtsam/geometry/triangulation.h>
#include <gtsam/geometry/CameraSet.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/ProjectionFactor.h>
#include <gtsam/slam/GeneralSFMFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/geometry/Cal3_S2Stereo.h>
#include <gtsam/geometry/StereoPoint2.h>
#include <gtsam/slam/StereoFactor.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>

#include <memory>
#include <string>
#include <vector>
#include <atomic>
#include <fstream>
#include <map>
#include <set>

namespace py = pybind11;

struct Pose {
    float x, y, z;        // Position
    float qw, qx, qy, qz; // Rotation quaternion

    Pose(float x_, float y_, float z_,
         float qw_, float qx_, float qy_, float qz_)
        : x(x_), y(y_), z(z_),
          qw(qw_), qx(qx_), qy(qy_), qz(qz_) {}
};

enum class TrackingMethod {
    FAST_OPTICAL_FLOW,      // FAST features + optical flow tracking
    LIGHTGLUE_OPTICAL_FLOW  // LightGlue matching + optical flow tracking
};

// Structure to track feature correspondences across frames
struct FeatureTrack {
    int landmark_id;                    // Associated 3D landmark ID (-1 if not triangulated)
    std::vector<cv::Point2f> pixels;    // Pixel observations across frames
    std::vector<int> frame_ids;         // Frame IDs where observed
    bool is_triangulated;               // Has 3D point been computed?
    gtsam::Point3 point_3d;            // 3D position (if triangulated)
    int last_seen_frame;                // Last frame where this track was visible
    
    FeatureTrack() 
        : landmark_id(-1), is_triangulated(false), last_seen_frame(-1) {}
};

class FeatureExtractor {
public:
    explicit FeatureExtractor(const std::string& model_path,
                             bool use_gpu = true,
                             const std::string& python_path = "./",
                             TrackingMethod method = TrackingMethod::FAST_OPTICAL_FLOW,
                             std::string calib_path = " ");
    ~FeatureExtractor();

    int run(const cv::Mat& image, const Pose& pose);

    // Stereo pipeline: metric scale from the stereo baseline, no ground truth needed.
    // gt (may be null) is only drawn for comparison.
    // frame_index (optional) is written as the first column of the trajectory file.
    int runStereo(const cv::Mat& left, const cv::Mat& right, const Pose* gt, int frame_index = -1);
    // Write estimated poses: "frame_index r00 r01 r02 tx r10 ... tz" per line (KITTI 3x4 + index)
    void setTrajectoryOutput(const std::string& path);
    // OpenCV windows ("Features", "Trajectory"); off for headless runs
    void setDisplay(bool enabled) { display_enabled_ = enabled; }
    // One log line per frame (stereo); off for batch runs
    void setVerbose(bool enabled) { verbose_ = enabled; }
    // Latest estimated camera pose (camera-to-world; world = first camera frame)
    gtsam::Pose3 currentPose() const { return last_pose_; }
    int frameCount() const { return frame_count_; }
    int initializeFirstFrame(const cv::Mat& image, const Pose& pose);
    
    // Switch tracking method at runtime
    void setTrackingMethod(TrackingMethod method);
    TrackingMethod getTrackingMethod() const { return tracking_method_; }
    
    bool is_initialized() const;
    std::string get_device() const;
    std::string get_error_message() const;

    int MIN_FEATURES = 100;
    int MAX_FEATURES = 1000;

private:
    // ========== Initialization ==========
    void initializeDetectors();
    void getCalibrationData();
    void initialize_python(const std::string& python_path);
    void initialize_model();
    void initializeGTSAM();
    void setupNoiseModels();
    
    // ========== Feature Detection & Tracking ==========
    void detectFASTFeatures(const cv::Mat& image, std::vector<cv::Point2f>& keypoints);
    std::pair<std::vector<cv::Point2f>, std::vector<cv::Point2f>>
        detectLightGlueFeatures(const cv::Mat& img0, const cv::Mat& img1);
    std::pair<std::vector<cv::Point2f>, std::vector<cv::Point2f>>
        trackFeatures(const cv::Mat& prev_frame, const cv::Mat& curr_frame, 
                      const std::vector<cv::Point2f>& prev_keypoints);
    
    // ========== Feature Track Management ==========
    void updateFeatureTracks(const std::vector<cv::Point2f>& prev_points,
                            const std::vector<cv::Point2f>& curr_points,
                            const std::vector<int>& prev_track_ids);
    std::vector<int> initializeNewTracks(const std::vector<cv::Point2f>& points);
    void pruneOldTracks();
    void bridgeFeatures(const std::vector<cv::Point2f>& tracked_prev,
                       const std::vector<cv::Point2f>& tracked_curr,
                       const std::vector<int>& tracked_ids,
                       const std::vector<cv::Point2f>& detected_prev,
                       const std::vector<cv::Point2f>& detected_curr,
                       std::vector<cv::Point2f>& bridged_prev,
                       std::vector<cv::Point2f>& bridged_curr,
                       std::vector<int>& bridged_ids);
    
    // ========== Pose Estimation ==========
    bool estimateRelativePose(const std::vector<cv::Point2f>& prev_points,
                             const std::vector<cv::Point2f>& curr_points,
                             cv::Mat& R, cv::Mat& t,
                             std::vector<uchar>& inlier_mask);
    double estimateScale(const Pose& prev_pose, const Pose& curr_pose);
    gtsam::Pose3 cvToGTSAMPose(const cv::Mat& R, const cv::Mat& t, double scale);
    gtsam::Pose3 poseStructToGTSAM(const Pose& pose);
    
    // ========== GTSAM Factor Graph Operations ==========
    void addPriorFactor(int pose_id, const gtsam::Pose3& pose);
    void addOdometryFactor(int from_pose_id, int to_pose_id,
                          const gtsam::Pose3& relative_pose);
    void addProjectionFactors(int pose_id,
                             const std::vector<cv::Point2f>& pixels,
                             const std::vector<int>& track_ids);
    void triangulateNewLandmarks();
    bool triangulatePoint(const gtsam::Pose3& pose1, const gtsam::Pose3& pose2,
                         const cv::Point2f& pixel1, const cv::Point2f& pixel2,
                         gtsam::Point3& point3d);
    bool checkParallax(const gtsam::Pose3& pose1, const gtsam::Pose3& pose2,
                      const cv::Point2f& pixel1, const cv::Point2f& pixel2);
    
    // ========== Optimization ==========
    void optimizeGraph();
    void performBatchOptimization();
    void performIncrementalOptimization();
    gtsam::Pose3 getOptimizedPose(int pose_id) const;
    gtsam::Point3 getOptimizedLandmark(int landmark_id) const;
    void extractOptimizedTrajectory();
    
    // ========== Sliding Window Management ==========
    void manageSlidingWindow();
    void removeOldPosesAndLandmarks();
    
    // ========== Stereo ==========
    void initializeStereoBackend();
    void resetSmoother(int pose_id, const gtsam::Pose3& pose);
    void stereoMatch(const cv::Mat& left, const cv::Mat& right,
                     const std::vector<cv::Point2f>& pts,
                     std::vector<float>& right_u, std::vector<cv::Point3f>& points_cam);
    bool estimateMotionPnP(const std::vector<cv::Point3f>& prev_points_cam,
                           const std::vector<cv::Point2f>& curr_pixels,
                           gtsam::Pose3& T_prev_curr, std::vector<int>& inliers);
    void initTrajectoryWindow();
    void drawStereoFeatures(const cv::Mat& left, const std::vector<cv::Point2f>& pts,
                            const std::vector<float>& right_u, int pnp_inliers);

    // ========== Utilities ==========
    py::array_t<float> mat_to_numpy(const cv::Mat& mat);
    void drawTrajectory();
    void drawFeatures(const cv::Mat& image, 
                     const std::vector<cv::Point2f>& keypoints,
                     const std::vector<int>& track_ids);
    void printOptimizationStats();
    
    // ========== Core Components ==========
    cv::Mat camera_matrix_;
    cv::Mat prev_frame_;
    cv::Mat dist_coeffs_;
    Pose prev_pose_;
    std::vector<cv::Point2f> prev_keypoints_;
    std::vector<int> prev_track_ids_;
    
    // Trajectory tracking
    std::vector<cv::Point3f> gt_trajectory;
    std::vector<cv::Point3f> estimated_trajectory;
    cv::Mat traj;                       // persistent layer: background + drawn paths
    cv::Mat traj_background_;           // optional map (see python/build_osm_background.py)
    std::string traj_background_path_;  // yaml describing the background, from the config
    double traj_ppm_ = 1.0;             // pixels per meter in the trajectory window
    cv::Point2d traj_origin_px_{500.0, 750.0};  // pixel of odometry (x=0, z=0)
    void loadTrajectoryBackground();
    cv::Point toTrajPixel(const cv::Point3f& p) const;
    
    // State
    int frame_count_;
    std::atomic<bool> initialized_;
    std::string error_message_;
    std::string model_path_;
    std::string calib_path_;
    bool use_gpu_;
    std::string device_type_;
    TrackingMethod tracking_method_;
    
    // OpenCV components
    cv::Ptr<cv::FastFeatureDetector> fast_detector_;
    int fast_threshold_;
    cv::TermCriteria lk_criteria_;
    
    // Python components (for LightGlue)
    std::unique_ptr<py::scoped_interpreter> python_guard_;
    py::object extractor_instance_;
    bool lightglue_initialized_;
    
    // ========== Feature Tracking ==========
    std::map<int, FeatureTrack> feature_tracks_;  // track_id -> FeatureTrack
    int next_track_id_;
    int next_landmark_id_;
    std::set<int> active_landmark_ids_;
    const int MAX_TRACK_AGE = 10;  // Remove tracks not seen in 10 frames
    
    // ========== GTSAM Components ==========
    std::shared_ptr<gtsam::Cal3_S2> K_;
    gtsam::NonlinearFactorGraph graph_;
    gtsam::Values initial_estimate_;
    gtsam::Values optimized_values_;
    std::unique_ptr<gtsam::ISAM2> isam_;
    
    // Noise models
    gtsam::noiseModel::Diagonal::shared_ptr prior_noise_;
    gtsam::noiseModel::Diagonal::shared_ptr odometry_noise_;
    gtsam::noiseModel::Isotropic::shared_ptr measurement_noise_;
    gtsam::noiseModel::Robust::shared_ptr robust_measurement_noise_;
    
    // GTSAM parameters
    const int WINDOW_SIZE = 15;
    const int OPTIMIZATION_FREQUENCY = 5;
    const int MIN_OBSERVATIONS_FOR_TRIANGULATION = 2;
    const double MIN_PARALLAX_DEGREES = 1.0;
    const double MAX_REPROJECTION_ERROR = 3.0;
    const double MIN_DEPTH = 0.1;
    const double MAX_DEPTH = 100.0;
    bool use_isam_;
    bool optimization_enabled_;
    
    // ========== Stereo state ==========
    double stereo_baseline_ = 0.0;      // metres; > 0 enables the stereo pipeline
    double stereo_max_depth_ = 80.0;    // metres
    int smoother_lag_frames_ = 20;      // fixed-lag window, in frames
    int pnp_min_inliers_ = 30;
    int max_stereo_factors_ = 200;     // per frame; bounds the smoother's cost
    gtsam::Cal3_S2Stereo::shared_ptr K_stereo_;
    std::unique_ptr<gtsam::IncrementalFixedLagSmoother> smoother_;
    gtsam::noiseModel::Base::shared_ptr stereo_noise_;
    gtsam::noiseModel::Diagonal::shared_ptr motion_noise_;
    gtsam::Pose3 last_pose_;            // smoothed pose of the previous frame
    gtsam::Pose3 last_motion_;          // previous frame-to-frame motion (constant-velocity fallback)
    cv::Mat st_prev_left_;
    std::vector<cv::Point2f> st_prev_pts_;
    std::vector<int> st_prev_ids_;
    std::vector<cv::Point3f> st_prev_3d_;      // in the previous camera frame; z <= 0 = no depth
    std::map<int, int> st_track_landmark_;     // track id -> landmark id
    struct StereoObservation { int frame; float uL, uR, v; cv::Point3f point_cam; };
    std::map<int, StereoObservation> st_pending_;  // first stereo sighting, waiting for a second
    int st_next_track_id_ = 0;
    std::ofstream traj_out_;
    bool display_enabled_ = true;
    bool verbose_ = true;

    // Track which poses/landmarks are in the graph
    std::set<int> poses_in_graph_;
    std::set<int> landmarks_in_graph_;
};

#endif // VISUAL_ODOMETRY_HPP