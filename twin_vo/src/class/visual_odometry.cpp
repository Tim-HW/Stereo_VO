#include "twin_vo/visual_odometry.hpp"
#include <chrono>
#include <iostream>
#include <algorithm>
#include <cmath>

using gtsam::symbol_shorthand::X; // Pose3
using gtsam::symbol_shorthand::L; // Point3 (landmark)

// ============================================================================
// Constructor & Destructor
// ============================================================================

FeatureExtractor::FeatureExtractor(const std::string& model_path,
                                 bool use_gpu,
                                 const std::string& python_path,
                                 TrackingMethod method,
                                 std::string calib_path)
    : model_path_(model_path)
    , calib_path_(calib_path)
    , use_gpu_(use_gpu)
    , frame_count_(0)            // Fixed order
    , initialized_(false)         // Fixed order
    , tracking_method_(method)    // Fixed order
    , device_type_("CPU")         // Fixed order
    , lightglue_initialized_(false) // Fixed order
    , next_track_id_(0)
    , next_landmark_id_(0)
    , fast_threshold_(20)
    , use_isam_(true)
    , optimization_enabled_(true)
    , prev_pose_(0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f) // Fixed order - last
{
    try {
        initializeDetectors();
        getCalibrationData();
        initializeGTSAM();
        
        // Initialize LightGlue if requested
        if (tracking_method_ == TrackingMethod::LIGHTGLUE_OPTICAL_FLOW && !model_path.empty()) {
            initialize_python(python_path);
            initialize_model();
            lightglue_initialized_ = true;
        }
        
        initialized_ = true;
        
        std::string method_name = (tracking_method_ == TrackingMethod::FAST_OPTICAL_FLOW)
            ? "FAST + OpticalFlow" : "LightGlue + OpticalFlow";
        std::cout << "\n=== Visual Odometry Initialized ===" << std::endl;
        std::cout << "Tracking: " << method_name << std::endl;
        std::cout << "Optimization: " << (use_isam_ ? "iSAM2 (Incremental)" : "Batch") << std::endl;
        std::cout << "Calibration: " << calib_path_ << std::endl;
        std::cout << "===================================\n" << std::endl;

    } catch (const std::exception& e) {
        error_message_ = std::string("Initialization failed: ") + e.what();
        initialized_ = false;
        std::cerr << error_message_ << std::endl;
    }
}

FeatureExtractor::~FeatureExtractor() {
    if (display_enabled_) cv::destroyAllWindows();
}

// ============================================================================
// Initialization Functions
// ============================================================================

void FeatureExtractor::initializeDetectors() {
    fast_detector_ = cv::FastFeatureDetector::create(fast_threshold_, true);
    lk_criteria_ = cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30, 0.01);
    std::cout << "OpenCV detectors initialized" << std::endl;
}

void FeatureExtractor::getCalibrationData() {
    cv::FileStorage fs(calib_path_, cv::FileStorage::READ);
    
    if (fs.isOpened()) {
        std::cout << "Loading camera calibration from: " << calib_path_ << std::endl;
        
        int image_width = fs["image_width"];
        int image_height = fs["image_height"];
        
        double k1 = fs["distortion_parameters"]["k1"];
        double k2 = fs["distortion_parameters"]["k2"];
        double p1 = fs["distortion_parameters"]["p1"];
        double p2 = fs["distortion_parameters"]["p2"];
        
        double fx = fs["projection_parameters"]["fx"];
        double fy = fs["projection_parameters"]["fy"];
        double cx = fs["projection_parameters"]["cx"];
        double cy = fs["projection_parameters"]["cy"];

        MIN_FEATURES = fs["features_min"];
        MAX_FEATURES = fs["features_max"];

        // Stereo (optional): baseline > 0 enables runStereo()
        auto read_num = [&fs](const char* key, double fallback) {
            cv::FileNode n = fs[key];
            return n.empty() ? fallback : (double)n;
        };
        stereo_baseline_ = read_num("stereo_baseline", 0.0);
        stereo_max_depth_ = read_num("stereo_max_depth", stereo_max_depth_);
        smoother_lag_frames_ = (int)read_num("smoother_lag_frames", smoother_lag_frames_);
        pnp_min_inliers_ = (int)read_num("pnp_min_inliers", pnp_min_inliers_);
        max_stereo_factors_ = (int)read_num("max_stereo_factors", max_stereo_factors_);

        // Optional map background for the trajectory window, relative to this file
        cv::FileNode bg = fs["trajectory_background"];
        if (!bg.empty()) {
            std::string bg_path = (std::string)bg;
            if (!bg_path.empty() && bg_path[0] != '/') {
                size_t slash = calib_path_.find_last_of('/');
                if (slash != std::string::npos) {
                    bg_path = calib_path_.substr(0, slash + 1) + bg_path;
                }
            }
            traj_background_path_ = bg_path;
        }
        
        fs.release();
        
        // FIX: Add << operator
        camera_matrix_ = (cv::Mat_<double>(3, 3) <<
            fx, 0, cx,
            0, fy, cy,
            0, 0, 1);
        
        dist_coeffs_ = (cv::Mat_<double>(5, 1) << k1, k2, p1, p2, 0.0);
        
        std::cout << "Camera calibration loaded:" << std::endl;
        std::cout << "  Intrinsics: fx=" << fx << ", fy=" << fy 
                  << ", cx=" << cx << ", cy=" << cy << std::endl;
        std::cout << "  Feature range: [" << MIN_FEATURES << "-" << MAX_FEATURES << "]" << std::endl;
        
    } else {
        std::cout << "Using default KITTI calibration" << std::endl;
        
        double focal = 718.8560;
        cv::Point2d pp(607.1928, 185.2157);
        
        // FIX: Add << operator
        camera_matrix_ = (cv::Mat_<double>(3, 3),
            focal, 0, pp.x,
            0, focal, pp.y,
            0, 0, 1);
        
        dist_coeffs_ = cv::Mat::zeros(5, 1, CV_64F);
        MIN_FEATURES = 100;
        MAX_FEATURES = 500;
    }
}

void FeatureExtractor::initialize_python(const std::string& python_path) {
    if (python_path.empty()) return;
    
    python_guard_ = std::make_unique<py::scoped_interpreter>();
    py::module sys = py::module::import("sys");
    sys.attr("path").attr("insert")(0, python_path);
    std::cout << "Python environment initialized" << std::endl;
}

void FeatureExtractor::initialize_model() {
    if (model_path_.empty()) return;
    
    py::module feature_module = py::module::import("feature_extractor");
    py::object FeatureExtractorClass = feature_module.attr("FeatureExtractor");
    extractor_instance_ = FeatureExtractorClass(model_path_, use_gpu_);
    device_type_ = use_gpu_ ? "GPU" : "CPU";
    std::cout << "LightGlue model loaded on " << device_type_ << std::endl;
}

void FeatureExtractor::initializeGTSAM() {
    double fx = camera_matrix_.at<double>(0, 0);
    double fy = camera_matrix_.at<double>(1, 1);
    double cx = camera_matrix_.at<double>(0, 2);
    double cy = camera_matrix_.at<double>(1, 2);
    double s = 0.0;
    
    // FIX: Use std::make_shared instead of boost::make_shared
    K_ = std::make_shared<gtsam::Cal3_S2>(fx, fy, s, cx, cy);
    
    setupNoiseModels();
    
    if (use_isam_) {
        gtsam::ISAM2Params parameters;
        parameters.relinearizeThreshold = 0.01;
        parameters.relinearizeSkip = 1;
        parameters.cacheLinearizedFactors = false;
        parameters.enableDetailedResults = false;
        parameters.factorization = gtsam::ISAM2Params::QR;
        
        isam_ = std::make_unique<gtsam::ISAM2>(parameters);
    }
    
    if (stereo_baseline_ > 0.0) {
        initializeStereoBackend();
    }

    std::cout << "GTSAM initialized:" << std::endl;
    std::cout << "  Camera: fx=" << fx << ", fy=" << fy << ", cx=" << cx << ", cy=" << cy << std::endl;
    std::cout << "  Optimization: " << (use_isam_ ? "iSAM2" : "Batch LM") << std::endl;
}

void FeatureExtractor::setupNoiseModels() {
    // Prior noise: Very certain about first pose
    gtsam::Vector6 prior_sigmas;
    prior_sigmas << 0.001, 0.001, 0.001,  // rotation (rad)
                    0.001, 0.001, 0.001;   // translation (m)
    prior_noise_ = gtsam::noiseModel::Diagonal::Sigmas(prior_sigmas);
    
    // Odometry noise: Moderate uncertainty in relative pose
    gtsam::Vector6 odom_sigmas;
    odom_sigmas << 0.05, 0.05, 0.05,  // rotation (rad) ~3 degrees
                   0.2, 0.2, 0.2;      // translation (m)
    odometry_noise_ = gtsam::noiseModel::Diagonal::Sigmas(odom_sigmas);
    
    // Measurement noise: Pixel uncertainty
    measurement_noise_ = gtsam::noiseModel::Isotropic::Sigma(2, 1.0); // 1 pixel std
    
    // Robust measurement noise: Handle outliers with Huber kernel
    auto huber = gtsam::noiseModel::mEstimator::Huber::Create(1.345);
    robust_measurement_noise_ = gtsam::noiseModel::Robust::Create(
        huber, measurement_noise_);
    
    std::cout << "Noise models configured" << std::endl;
}

// ============================================================================
// Feature Detection & Tracking
// ============================================================================

void FeatureExtractor::detectFASTFeatures(const cv::Mat& image, 
                                         std::vector<cv::Point2f>& keypoints) {
    keypoints.clear();
    std::vector<cv::KeyPoint> kps;
    
    fast_detector_->detect(image, kps);
    
    if (kps.empty()) {
        return;
    }
    
    // Sort by response and take best features
    std::sort(kps.begin(), kps.end(),
              [](const cv::KeyPoint& a, const cv::KeyPoint& b) {
                  return a.response > b.response;
              });
    
    int max_features = std::min((int)kps.size(), MAX_FEATURES);
    keypoints.reserve(max_features);
    
    for (int i = 0; i < max_features; ++i) {
        keypoints.push_back(kps[i].pt);
    }
}

py::array_t<float> FeatureExtractor::mat_to_numpy(const cv::Mat& mat) {
    cv::Mat gray_mat;
    if (mat.channels() == 3) {
        cv::cvtColor(mat, gray_mat, cv::COLOR_BGR2GRAY);
    } else {
        gray_mat = mat;
    }
    
    cv::Mat float_mat;
    gray_mat.convertTo(float_mat, CV_32F, 1.0/255.0);
    
    int h = float_mat.rows;
    int w = float_mat.cols;
    
    auto result = py::array_t<float>({h, w});
    auto buf = result.request();
    float* ptr = static_cast<float*>(buf.ptr);
    
    for (int i = 0; i < h; ++i) {
        memcpy(ptr + i * w, float_mat.ptr<float>(i), w * sizeof(float));
    }
    
    return result;
}

std::pair<std::vector<cv::Point2f>, std::vector<cv::Point2f>>
FeatureExtractor::detectLightGlueFeatures(const cv::Mat& img0, const cv::Mat& img1) {
    std::vector<cv::Point2f> keypoints0, keypoints1;
    
    if (!lightglue_initialized_ || extractor_instance_.is_none()) {
        return std::make_pair(keypoints0, keypoints1);
    }
    
    try {
        py::array_t<float> img0_np = mat_to_numpy(img0);
        py::array_t<float> img1_np = mat_to_numpy(img1);
        
        py::object result = extractor_instance_.attr("extract_and_match_features")(img0_np, img1_np);
        
        auto result_tuple = result.cast<std::tuple<py::array_t<float>, py::array_t<int>, py::array_t<float>>>();
        py::array_t<float> keypoints0_array = std::get<0>(result_tuple);
        py::array_t<int> matches_array = std::get<1>(result_tuple);
        py::array_t<float> keypoints1_array = std::get<2>(result_tuple);
        
        // Convert keypoints0
        auto buf0 = keypoints0_array.request();
        float* ptr0 = static_cast<float*>(buf0.ptr);
        size_t num_keypoints0 = buf0.shape[0];
        
        std::vector<cv::Point2f> all_keypoints0;
        for (size_t i = 0; i < num_keypoints0; ++i) {
            float x = ptr0[i * 2];
            float y = ptr0[i * 2 + 1];
            all_keypoints0.emplace_back(x, y);
        }
        
        // Convert keypoints1
        auto buf1 = keypoints1_array.request();
        float* ptr1 = static_cast<float*>(buf1.ptr);
        size_t num_keypoints1 = buf1.shape[0];
        
        std::vector<cv::Point2f> all_keypoints1;
        for (size_t i = 0; i < num_keypoints1; ++i) {
            float x = ptr1[i * 2];
            float y = ptr1[i * 2 + 1];
            all_keypoints1.emplace_back(x, y);
        }
        
        // Check if coordinates are normalized
        bool coords_normalized = false;
        if (!all_keypoints0.empty()) {
            float max_x = 0, max_y = 0;
            for (const auto& kp : all_keypoints0) {
                max_x = std::max(max_x, kp.x);
                max_y = std::max(max_y, kp.y);
            }
            coords_normalized = (max_x <= 1.1f && max_y <= 1.1f);
            
            if (coords_normalized) {
                for (auto& kp : all_keypoints0) {
                    kp.x *= img0.cols;
                    kp.y *= img0.rows;
                }
                for (auto& kp : all_keypoints1) {
                    kp.x *= img1.cols;
                    kp.y *= img1.rows;
                }
            }
        }
        
        // Extract matches
        auto matches_buf = matches_array.request();
        int* matches_ptr = static_cast<int*>(matches_buf.ptr);
        size_t num_matches = matches_buf.shape[0];
        
        size_t max_matches = std::min(num_matches, size_t(MAX_FEATURES));
        
        for (size_t i = 0; i < max_matches; ++i) {
            int idx0 = matches_ptr[i * 2];
            int idx1 = matches_ptr[i * 2 + 1];
            
            if (idx0 >= 0 && idx0 < all_keypoints0.size() && 
                idx1 >= 0 && idx1 < all_keypoints1.size()) {
                
                cv::Point2f kp0 = all_keypoints0[idx0];
                cv::Point2f kp1 = all_keypoints1[idx1];
                
                if (kp0.x >= 0 && kp0.y >= 0 && kp0.x < img0.cols && kp0.y < img0.rows &&
                    kp1.x >= 0 && kp1.y >= 0 && kp1.x < img1.cols && kp1.y < img1.rows) {
                    
                    keypoints0.push_back(kp0);
                    keypoints1.push_back(kp1);
                }
            }
        }
        
    } catch (const std::exception& e) {
        std::cerr << "LightGlue error: " << e.what() << std::endl;
    }
    
    return std::make_pair(keypoints0, keypoints1);
}

std::pair<std::vector<cv::Point2f>, std::vector<cv::Point2f>>
FeatureExtractor::trackFeatures(const cv::Mat& prev_frame, 
                               const cv::Mat& curr_frame,
                               const std::vector<cv::Point2f>& prev_keypoints) {
    std::vector<cv::Point2f> prev_good, curr_good;
    
    if (prev_keypoints.empty()) {
        return std::make_pair(prev_good, curr_good);
    }
    
    std::vector<cv::Point2f> tracked_points;
    std::vector<unsigned char> status;
    std::vector<float> err;
    
    cv::calcOpticalFlowPyrLK(prev_frame, curr_frame, prev_keypoints, tracked_points,
                           status, err, cv::Size(21, 21), 3, lk_criteria_);
    
    const float MAX_ERROR = 20.0f;
    const int BORDER_MARGIN = 5;
    
    for (size_t i = 0; i < prev_keypoints.size(); i++) {
        if (i < status.size() && i < tracked_points.size() && 
            status[i] && err[i] < MAX_ERROR) {
            
            cv::Point2f tracked_pt = tracked_points[i];
            
            if (tracked_pt.x >= BORDER_MARGIN && tracked_pt.y >= BORDER_MARGIN && 
                tracked_pt.x < curr_frame.cols - BORDER_MARGIN && 
                tracked_pt.y < curr_frame.rows - BORDER_MARGIN) {
                
                prev_good.push_back(prev_keypoints[i]);
                curr_good.push_back(tracked_pt);
            }
        }
    }
    
    return std::make_pair(prev_good, curr_good);
}

// ============================================================================
// Feature Track Management
// ============================================================================

void FeatureExtractor::updateFeatureTracks(const std::vector<cv::Point2f>& prev_points,
                                          const std::vector<cv::Point2f>& curr_points,
                                          const std::vector<int>& prev_track_ids) {
    if (prev_points.size() != curr_points.size() || 
        prev_points.size() != prev_track_ids.size()) {
        return;
    }
    
    for (size_t i = 0; i < prev_track_ids.size(); ++i) {
        int track_id = prev_track_ids[i];
        
        if (feature_tracks_.find(track_id) != feature_tracks_.end()) {
            feature_tracks_[track_id].pixels.push_back(curr_points[i]);
            feature_tracks_[track_id].frame_ids.push_back(frame_count_);
            feature_tracks_[track_id].last_seen_frame = frame_count_;
        }
    }
}

std::vector<int> FeatureExtractor::initializeNewTracks(const std::vector<cv::Point2f>& points) {
    std::vector<int> track_ids;
    track_ids.reserve(points.size());
    
    for (const auto& point : points) {
        int track_id = next_track_id_++;
        
        FeatureTrack track;
        track.landmark_id = -1;
        track.pixels.push_back(point);
        track.frame_ids.push_back(frame_count_);
        track.is_triangulated = false;
        track.last_seen_frame = frame_count_;
        
        feature_tracks_[track_id] = track;
        track_ids.push_back(track_id);
    }
    
    return track_ids;
}

void FeatureExtractor::pruneOldTracks() {
    auto it = feature_tracks_.begin();
    while (it != feature_tracks_.end()) {
        int age = frame_count_ - it->second.last_seen_frame;
        
        if (age > MAX_TRACK_AGE) {
            it = feature_tracks_.erase(it);
        } else {
            ++it;
        }
    }
}

void FeatureExtractor::bridgeFeatures(const std::vector<cv::Point2f>& tracked_prev,
                                     const std::vector<cv::Point2f>& tracked_curr,
                                     const std::vector<int>& tracked_ids,
                                     const std::vector<cv::Point2f>& detected_prev,
                                     const std::vector<cv::Point2f>& detected_curr,
                                     std::vector<cv::Point2f>& bridged_prev,
                                     std::vector<cv::Point2f>& bridged_curr,
                                     std::vector<int>& bridged_ids) {
    bridged_prev.clear();
    bridged_curr.clear();
    bridged_ids.clear();
    
    // Add all tracked features first
    bridged_prev.insert(bridged_prev.end(), tracked_prev.begin(), tracked_prev.end());
    bridged_curr.insert(bridged_curr.end(), tracked_curr.begin(), tracked_curr.end());
    bridged_ids.insert(bridged_ids.end(), tracked_ids.begin(), tracked_ids.end());
    
    // Add non-overlapping detected features
    const float MIN_DISTANCE = 20.0f;
    
    for (size_t i = 0; i < detected_curr.size() && bridged_curr.size() < MAX_FEATURES; ++i) {
        cv::Point2f new_point = detected_curr[i];
        
        bool too_close = false;
        for (const auto& existing : bridged_curr) {
            if (cv::norm(new_point - existing) < MIN_DISTANCE) {
                too_close = true;
                break;
            }
        }
        
        if (!too_close && i < detected_prev.size()) {
            bridged_prev.push_back(detected_prev[i]);
            bridged_curr.push_back(detected_curr[i]);
            
            // Create new track for this feature
            int new_track_id = next_track_id_++;
            FeatureTrack track;
            track.landmark_id = -1;
            track.pixels.push_back(detected_curr[i]);
            track.frame_ids.push_back(frame_count_);
            track.is_triangulated = false;
            track.last_seen_frame = frame_count_;
            feature_tracks_[new_track_id] = track;
            
            bridged_ids.push_back(new_track_id);
        }
    }
}

// ============================================================================
// Pose Estimation
// ============================================================================

bool FeatureExtractor::estimateRelativePose(const std::vector<cv::Point2f>& prev_points,
                                            const std::vector<cv::Point2f>& curr_points,
                                            cv::Mat& R, cv::Mat& t,
                                            std::vector<uchar>& inlier_mask) {
    if (prev_points.size() != curr_points.size() || prev_points.size() < 8) {
        return false;
    }
    
    try {
        cv::Mat E, mask;
        E = cv::findEssentialMat(prev_points, curr_points, camera_matrix_,
                               cv::RANSAC, 0.999, 1.0, mask);
        
        if (E.empty()) return false;
        
        int inliers = cv::recoverPose(E, prev_points, curr_points,
                                     camera_matrix_, R, t, mask);
        
        inlier_mask = mask;
        
        double inlier_ratio = static_cast<double>(inliers) / prev_points.size();
        
        return inlier_ratio > 0.3; // At least 30% inliers
        
    } catch (const cv::Exception& e) {
        std::cerr << "Pose estimation error: " << e.what() << std::endl;
        return false;
    }
}

double FeatureExtractor::estimateScale(const Pose& prev_pose, const Pose& curr_pose) {
    double dx = curr_pose.x - prev_pose.x;
    double dy = curr_pose.y - prev_pose.y;
    double dz = curr_pose.z - prev_pose.z;
    double scale = std::sqrt(dx*dx + dy*dy + dz*dz);
    
    // Clamp scale to reasonable values
    scale = std::max(0.01, std::min(10.0, scale));
    
    return scale;
}

gtsam::Pose3 FeatureExtractor::cvToGTSAMPose(const cv::Mat& R, const cv::Mat& t, double scale) {
    // Convert OpenCV rotation matrix to GTSAM Rot3
    gtsam::Matrix3 R_gtsam;
    R_gtsam << R.at<double>(0,0), R.at<double>(0,1), R.at<double>(0,2),
               R.at<double>(1,0), R.at<double>(1,1), R.at<double>(1,2),
               R.at<double>(2,0), R.at<double>(2,1), R.at<double>(2,2);
    
    gtsam::Rot3 rotation(R_gtsam);
    
    // Convert translation with scale
    gtsam::Point3 translation(
        scale * t.at<double>(0),
        scale * t.at<double>(1),
        scale * t.at<double>(2)
    );
    
    return gtsam::Pose3(rotation, translation);
}

gtsam::Pose3 FeatureExtractor::poseStructToGTSAM(const Pose& pose) {
    // Normalize quaternion
    double qw = pose.qw, qx = pose.qx, qy = pose.qy, qz = pose.qz;
    double norm = std::sqrt(qw*qw + qx*qx + qy*qy + qz*qz);
    
    if (norm < 1e-6) {
        return gtsam::Pose3(); // Return identity if invalid
    }
    
    qw /= norm; qx /= norm; qy /= norm; qz /= norm;
    
    // Convert quaternion to rotation matrix
    gtsam::Matrix3 R;
    R << 1 - 2*(qy*qy + qz*qz),     2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw),
             2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz),     2*(qy*qz - qx*qw),
             2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw), 1 - 2*(qx*qx + qy*qy);
    
    gtsam::Rot3 rotation(R);
    gtsam::Point3 translation(pose.x, pose.y, pose.z);
    
    return gtsam::Pose3(rotation, translation);
}

// ============================================================================
// GTSAM Factor Graph Operations
// ============================================================================

void FeatureExtractor::addPriorFactor(int pose_id, const gtsam::Pose3& pose) {
    graph_.add(gtsam::PriorFactor<gtsam::Pose3>(X(pose_id), pose, prior_noise_));
    poses_in_graph_.insert(pose_id);
}

void FeatureExtractor::addOdometryFactor(int from_pose_id, int to_pose_id,
                                        const gtsam::Pose3& relative_pose) {
    graph_.add(gtsam::BetweenFactor<gtsam::Pose3>(
        X(from_pose_id), X(to_pose_id), relative_pose, odometry_noise_));
    
    poses_in_graph_.insert(from_pose_id);
    poses_in_graph_.insert(to_pose_id);
}

void FeatureExtractor::addProjectionFactors(int pose_id,
                                           const std::vector<cv::Point2f>& pixels,
                                           const std::vector<int>& track_ids) {
    if (pixels.size() != track_ids.size()) {
        return;
    }
    
    for (size_t i = 0; i < track_ids.size(); ++i) {
        int track_id = track_ids[i];
        
        // Check if this track has a triangulated landmark
        if (feature_tracks_.find(track_id) != feature_tracks_.end()) {
            FeatureTrack& track = feature_tracks_[track_id];
            
            if (track.is_triangulated && track.landmark_id >= 0) {
                // Add projection factor
                gtsam::Point2 measured(pixels[i].x, pixels[i].y);
                
                graph_.add(gtsam::GenericProjectionFactor<gtsam::Pose3, gtsam::Point3, gtsam::Cal3_S2>(
                    measured, robust_measurement_noise_, X(pose_id), L(track.landmark_id), K_));
                
                landmarks_in_graph_.insert(track.landmark_id);
            }
        }
    }
}

bool FeatureExtractor::checkParallax(const gtsam::Pose3& pose1, const gtsam::Pose3& pose2,
                                     const cv::Point2f& pixel1, const cv::Point2f& pixel2) {
    // Get camera centers
    gtsam::Point3 C1 = pose1.translation();
    gtsam::Point3 C2 = pose2.translation();
    
    // Compute baseline
    double baseline = (C2 - C1).norm();
    
    if (baseline < 0.01) { // Too small baseline
        return false;
    }
    
    // Compute bearing vectors
    gtsam::PinholeCamera<gtsam::Cal3_S2> cam1(pose1, *K_);
    gtsam::PinholeCamera<gtsam::Cal3_S2> cam2(pose2, *K_);
    
    try {
        gtsam::Point2 p1(pixel1.x, pixel1.y);
        gtsam::Point2 p2(pixel2.x, pixel2.y);
        
        gtsam::Unit3 ray1 = cam1.backprojectPointAtInfinity(p1);
        gtsam::Unit3 ray2 = cam2.backprojectPointAtInfinity(p2);
        
        // Compute angle between rays
        double cos_angle = ray1.dot(ray2);
        double angle_deg = std::acos(std::max(-1.0, std::min(1.0, cos_angle))) * 180.0 / M_PI;
        
        return angle_deg > MIN_PARALLAX_DEGREES;
        
    } catch (...) {
        return false;
    }
}
bool FeatureExtractor::triangulatePoint(const gtsam::Pose3& pose1, const gtsam::Pose3& pose2,
                                       const cv::Point2f& pixel1, const cv::Point2f& pixel2,
                                       gtsam::Point3& point3d) {
    try {
        // Check parallax first
        if (!checkParallax(pose1, pose2, pixel1, pixel2)) {
            return false;
        }
        
        // Create pinhole cameras
        gtsam::PinholeCamera<gtsam::Cal3_S2> cam1(pose1, *K_);
        gtsam::PinholeCamera<gtsam::Cal3_S2> cam2(pose2, *K_);
        
        gtsam::Point2 p1(pixel1.x, pixel1.y);
        gtsam::Point2 p2(pixel2.x, pixel2.y);
        
        // FIX: Use CameraSet for triangulation
        gtsam::CameraSet<gtsam::PinholeCamera<gtsam::Cal3_S2>> cameras;
        cameras.push_back(cam1);
        cameras.push_back(cam2);
        
        gtsam::Point2Vector measurements;
        measurements.push_back(p1);
        measurements.push_back(p2);
        
        // Triangulate
        point3d = gtsam::triangulatePoint3<gtsam::Cal3_S2>(
            cameras, measurements, 1e-4, true);
        
        // Validate depth
        double depth1 = cam1.range(point3d);
        double depth2 = cam2.range(point3d);
        
        if (depth1 < MIN_DEPTH || depth1 > MAX_DEPTH ||
            depth2 < MIN_DEPTH || depth2 > MAX_DEPTH) {
            return false;
        }
        
        // Validate reprojection error
        try {
            gtsam::Point2 reprojected1 = cam1.project(point3d);
            gtsam::Point2 reprojected2 = cam2.project(point3d);
            
            double error1 = (reprojected1 - p1).norm();
            double error2 = (reprojected2 - p2).norm();
            
            if (error1 > MAX_REPROJECTION_ERROR || error2 > MAX_REPROJECTION_ERROR) {
                return false;
            }
        } catch (...) {
            return false;
        }
        
        return true;
        
    } catch (const std::exception& e) {
        return false;
    }
}

void FeatureExtractor::triangulateNewLandmarks() {
    if (frame_count_ < 1) return;
    
    int num_triangulated = 0;
    
    // Get current and previous poses
    gtsam::Pose3 curr_pose = initial_estimate_.at<gtsam::Pose3>(X(frame_count_));
    gtsam::Pose3 prev_pose = initial_estimate_.at<gtsam::Pose3>(X(frame_count_ - 1));
    
    // Iterate through all active tracks
    for (auto& pair : feature_tracks_) {
        int track_id = pair.first;
        FeatureTrack& track = pair.second;
        
        // Skip if already triangulated
        if (track.is_triangulated) {
            continue;
        }
        
        // Check if track has enough observations
        if (track.pixels.size() < MIN_OBSERVATIONS_FOR_TRIANGULATION) {
            continue;
        }
        
        // Try to triangulate using the two most recent observations
        int n = track.pixels.size();
        if (n >= 2) {
            cv::Point2f pixel_prev = track.pixels[n-2];
            cv::Point2f pixel_curr = track.pixels[n-1];
            
            gtsam::Point3 point3d;
            if (triangulatePoint(prev_pose, curr_pose, pixel_prev, pixel_curr, point3d)) {
                // Successfully triangulated
                int landmark_id = next_landmark_id_++;
                
                track.landmark_id = landmark_id;
                track.is_triangulated = true;
                track.point_3d = point3d;
                
                // Add landmark to initial estimate
                initial_estimate_.insert(L(landmark_id), point3d);
                active_landmark_ids_.insert(landmark_id);
                
                // Add projection factors for all observations
                for (size_t i = 0; i < track.pixels.size(); ++i) {
                    int obs_frame_id = track.frame_ids[i];
                    cv::Point2f obs_pixel = track.pixels[i];
                    
                    if (initial_estimate_.exists(X(obs_frame_id))) {
                        gtsam::Point2 measured(obs_pixel.x, obs_pixel.y);
                        
                        graph_.add(gtsam::GenericProjectionFactor<gtsam::Pose3, gtsam::Point3, gtsam::Cal3_S2>(
                            measured, robust_measurement_noise_, X(obs_frame_id), L(landmark_id), K_));
                    }
                }
                
                num_triangulated++;
            }
        }
    }
    
    if (num_triangulated > 0) {
        std::cout << "  Triangulated " << num_triangulated << " new landmarks" << std::endl;
    }
}

// ============================================================================
// Optimization
// ============================================================================

void FeatureExtractor::optimizeGraph() {
    if (use_isam_) {
        performIncrementalOptimization();
    } else {
        performBatchOptimization();
    }
    
    extractOptimizedTrajectory();
}

void FeatureExtractor::performBatchOptimization() {
    try {
        gtsam::LevenbergMarquardtParams params;
        params.setVerbosityLM("SUMMARY");
        params.setMaxIterations(50);
        params.setRelativeErrorTol(1e-5);
        params.setAbsoluteErrorTol(1e-5);
        
        gtsam::LevenbergMarquardtOptimizer optimizer(graph_, initial_estimate_, params);
        optimized_values_ = optimizer.optimize();
        
        std::cout << "  Batch optimization: " << optimizer.iterations() 
                  << " iterations, error: " << optimizer.error() << std::endl;
        
    } catch (const std::exception& e) {
        std::cerr << "Batch optimization failed: " << e.what() << std::endl;
        optimized_values_ = initial_estimate_;
    }
}

void FeatureExtractor::performIncrementalOptimization() {
    if (!isam_) return;
    
    try {
        // Update iSAM2 with new factors and values
        gtsam::ISAM2Result result = isam_->update(graph_, initial_estimate_);
        
        // Get optimized values
        optimized_values_ = isam_->calculateEstimate();
        
        // Clear the graph and initial estimate (they've been added to iSAM2)
        graph_.resize(0);
        initial_estimate_.clear();
        
        std::cout << "  iSAM2 update: " << result.variablesReeliminated 
                  << " variables reeliminated" << std::endl;
        
    } catch (const std::exception& e) {
        std::cerr << "iSAM2 optimization failed: " << e.what() << std::endl;
    }
}

gtsam::Pose3 FeatureExtractor::getOptimizedPose(int pose_id) const {
    if (optimized_values_.exists(X(pose_id))) {
        return optimized_values_.at<gtsam::Pose3>(X(pose_id));
    } else if (initial_estimate_.exists(X(pose_id))) {
        return initial_estimate_.at<gtsam::Pose3>(X(pose_id));
    }
    return gtsam::Pose3(); // Return identity
}

gtsam::Point3 FeatureExtractor::getOptimizedLandmark(int landmark_id) const {
    if (optimized_values_.exists(L(landmark_id))) {
        return optimized_values_.at<gtsam::Point3>(L(landmark_id));
    } else if (initial_estimate_.exists(L(landmark_id))) {
        return initial_estimate_.at<gtsam::Point3>(L(landmark_id));
    }
    return gtsam::Point3(0, 0, 0);
}

void FeatureExtractor::extractOptimizedTrajectory() {
    if (frame_count_ <= 0) return;
    
    gtsam::Pose3 optimized_pose = getOptimizedPose(frame_count_);
    gtsam::Point3 position = optimized_pose.translation();
    
    // Add to trajectory
    if (estimated_trajectory.size() < frame_count_ + 1) {
        estimated_trajectory.emplace_back(position.x(), position.y(), position.z());
    } else {
        estimated_trajectory[frame_count_] = cv::Point3f(position.x(), position.y(), position.z());
    }
}

// ============================================================================
// Sliding Window Management
// ============================================================================

void FeatureExtractor::manageSlidingWindow() {
    if (frame_count_ > WINDOW_SIZE) {
        removeOldPosesAndLandmarks();
    }
}

void FeatureExtractor::removeOldPosesAndLandmarks() {
    // This is a simplified version
    // In a full implementation, you would marginalize out old variables
    // For iSAM2, this is handled internally
    
    pruneOldTracks();
}

// ============================================================================
// Main Processing Loop
// ============================================================================

int FeatureExtractor::initializeFirstFrame(const cv::Mat& image, const Pose& pose) {
    prev_frame_ = image.clone();
    prev_pose_ = pose;
    
    initTrajectoryWindow();
    
    // Initialize GTSAM with first pose
    gtsam::Pose3 first_pose = poseStructToGTSAM(pose);
    initial_estimate_.insert(X(0), first_pose);
    addPriorFactor(0, first_pose);
    
    // Store ground truth
    gt_trajectory.clear();
    estimated_trajectory.clear();
    gt_trajectory.emplace_back(pose.x, pose.y, pose.z);
    estimated_trajectory.emplace_back(pose.x, pose.y, pose.z);
    
    frame_count_++;
    
    std::string method_name = (tracking_method_ == TrackingMethod::FAST_OPTICAL_FLOW)
        ? "FAST + OpticalFlow" : "LightGlue + OpticalFlow";
    std::cout << "\n>>> Frame 0: System initialized with " << method_name << std::endl;
    
    return 0;
}
int FeatureExtractor::run(const cv::Mat& image, const Pose& pose) {
    if (!initialized_ || image.empty()) {
        return -1;
    }
    
    if (frame_count_ == 0) {
        return initializeFirstFrame(image, pose);
    }
    
    std::cout << "\n>>> Frame " << frame_count_ << " processing..." << std::endl;
    
    // ========== STATE VALIDATION ==========
    // Check if this frame was already partially processed
    if (initial_estimate_.exists(X(frame_count_)) || optimized_values_.exists(X(frame_count_))) {
        std::cerr << "  WARNING: Frame " << frame_count_ << " already exists in graph. Skipping to next frame." << std::endl;
        frame_count_++;
        return 0; // Skip this frame
    }
    
    // Verify previous frame exists
    bool prev_in_optimized = optimized_values_.exists(X(frame_count_ - 1));
    bool prev_in_initial = initial_estimate_.exists(X(frame_count_ - 1));
    
    if (!prev_in_optimized && !prev_in_initial) {
        std::cerr << "  ERROR: Previous frame X(" << (frame_count_ - 1) << ") not found in graph!" << std::endl;
        std::cerr << "  Cannot process frame " << frame_count_ << " without previous pose." << std::endl;
        return -1;
    }
    
    // ========== FEATURE DETECTION/TRACKING ==========
    std::vector<cv::Point2f> prev_points, curr_points;
    std::vector<int> curr_track_ids;
    
    if (frame_count_ == 1) {
        // First frame pair: Use selected method for initial matching
        if (tracking_method_ == TrackingMethod::LIGHTGLUE_OPTICAL_FLOW && lightglue_initialized_) {
            std::cout << "  Using LightGlue for initial matching" << std::endl;
            auto [lg_prev, lg_curr] = detectLightGlueFeatures(prev_frame_, image);
            
            if (lg_curr.size() >= MIN_FEATURES) {
                prev_points = lg_prev;
                curr_points = lg_curr;
                prev_keypoints_ = lg_curr;
                prev_track_ids_ = initializeNewTracks(curr_points);
                curr_track_ids = prev_track_ids_;
            } else {
                std::cout << "  LightGlue insufficient, fallback to FAST" << std::endl;
                detectFASTFeatures(prev_frame_, prev_keypoints_);
                auto [tracked_prev, tracked_curr] = trackFeatures(prev_frame_, image, prev_keypoints_);
                prev_points = tracked_prev;
                curr_points = tracked_curr;
                prev_track_ids_ = initializeNewTracks(curr_points);
                curr_track_ids = prev_track_ids_;
            }
        } else {
            std::cout << "  Using FAST for initial detection" << std::endl;
            detectFASTFeatures(prev_frame_, prev_keypoints_);
            auto [tracked_prev, tracked_curr] = trackFeatures(prev_frame_, image, prev_keypoints_);
            prev_points = tracked_prev;
            curr_points = tracked_curr;
            prev_track_ids_ = initializeNewTracks(curr_points);
            curr_track_ids = prev_track_ids_;
        }
    } else {
        // Subsequent frames: Track existing features
        std::cout << "  Tracking features with OpticalFlow" << std::endl;
        auto [tracked_prev, tracked_curr] = trackFeatures(prev_frame_, image, prev_keypoints_);
        
        std::cout << "    Tracked: " << tracked_curr.size() << " features" << std::endl;
        
        if (tracked_curr.size() < MIN_FEATURES) {
            std::cout << "  Insufficient tracks, re-detecting and bridging..." << std::endl;
            
            // Re-detect features
            std::vector<cv::Point2f> detected_prev, detected_curr;
            
            if (tracking_method_ == TrackingMethod::LIGHTGLUE_OPTICAL_FLOW && lightglue_initialized_) {
                auto [lg_prev, lg_curr] = detectLightGlueFeatures(prev_frame_, image);
                if (lg_curr.size() >= MIN_FEATURES) {
                    detected_prev = lg_prev;
                    detected_curr = lg_curr;
                }
            }
            
            if (detected_curr.empty()) {
                // Fallback to FAST
                std::vector<cv::Point2f> new_keypoints;
                detectFASTFeatures(image, new_keypoints);
                auto [fast_prev, fast_curr] = trackFeatures(prev_frame_, image, new_keypoints);
                detected_prev = fast_prev;
                detected_curr = fast_curr;
            }
            
            // Bridge features
            std::vector<cv::Point2f> bridged_prev, bridged_curr;
            std::vector<int> bridged_ids;
            bridgeFeatures(tracked_prev, tracked_curr, prev_track_ids_,
                         detected_prev, detected_curr,
                         bridged_prev, bridged_curr, bridged_ids);
            
            prev_points = bridged_prev;
            curr_points = bridged_curr;
            curr_track_ids = bridged_ids;
            
            std::cout << "    Bridged: " << curr_points.size() << " features total" << std::endl;
        } else {
            prev_points = tracked_prev;
            curr_points = tracked_curr;
            curr_track_ids = prev_track_ids_;
            
            // Update existing tracks
            updateFeatureTracks(prev_points, curr_points, prev_track_ids_);
        }
    }
    
    if (curr_points.size() < 8) {
        std::cerr << "  ERROR: Insufficient correspondences (" << curr_points.size() << ")" << std::endl;
        // Don't increment frame_count_ - allow retry with same frame number
        return -1;
    }
    
    std::cout << "  Final feature count: " << curr_points.size() << std::endl;
    
    // ========== POSE ESTIMATION ==========
    cv::Mat R, t;
    std::vector<uchar> inlier_mask;
    
    if (!estimateRelativePose(prev_points, curr_points, R, t, inlier_mask)) {
        std::cerr << "  ERROR: Pose estimation failed" << std::endl;
        return -1;
    }
    
    // Count inliers
    int num_inliers = std::count(inlier_mask.begin(), inlier_mask.end(), 1);
    std::cout << "  Pose estimation: " << num_inliers << "/" << curr_points.size() 
              << " inliers (" << (100.0 * num_inliers / curr_points.size()) << "%)" << std::endl;
    
    // Estimate scale from ground truth
    double scale = estimateScale(prev_pose_, pose);
    std::cout << "  Scale: " << scale << " meters" << std::endl;
    
    // Convert to GTSAM pose
    // recoverPose gives T_curr_prev (maps prev-camera points into the current camera);
    // the camera motion we compose onto the previous pose is its inverse, T_prev_curr.
    gtsam::Pose3 relative_pose = cvToGTSAMPose(R, t, scale).inverse();
    
    // ========== ADD TO FACTOR GRAPH ==========
    try {
        // Get previous optimized pose
        gtsam::Pose3 prev_optimized;
        if (prev_in_optimized) {
            prev_optimized = optimized_values_.at<gtsam::Pose3>(X(frame_count_ - 1));
        } else {
            prev_optimized = initial_estimate_.at<gtsam::Pose3>(X(frame_count_ - 1));
        }
        
        // Compute new pose estimate
        gtsam::Pose3 new_pose = prev_optimized.compose(relative_pose);
        
        // Add to initial estimate (double-check it doesn't exist)
        if (initial_estimate_.exists(X(frame_count_))) {
            std::cerr << "  ERROR: Pose X(" << frame_count_ << ") unexpectedly exists! Aborting." << std::endl;
            return -1;
        }
        
        initial_estimate_.insert(X(frame_count_), new_pose);
        
        // Add odometry factor
        addOdometryFactor(frame_count_ - 1, frame_count_, relative_pose);
        
        std::cout << "  Added pose X(" << frame_count_ << ") and odometry factor" << std::endl;
        
    } catch (const std::exception& e) {
        std::cerr << "  ERROR adding to graph: " << e.what() << std::endl;
        
        // Try to clean up partial state
        try {
            // Note: Values class doesn't have easy remove, so we just skip this frame
            std::cerr << "  Skipping frame due to graph error" << std::endl;
        } catch (...) {
            // Ignore cleanup errors
        }
        
        return -1;
    }
    
    // ========== TRIANGULATION ==========
    try {
        triangulateNewLandmarks();
    } catch (const std::exception& e) {
        std::cerr << "  WARNING: Triangulation error: " << e.what() << std::endl;
        // Continue anyway - triangulation failure is not fatal
    }
    
    // ========== ADD PROJECTION FACTORS ==========
    try {
        addProjectionFactors(frame_count_, curr_points, curr_track_ids);
    } catch (const std::exception& e) {
        std::cerr << "  WARNING: Projection factor error: " << e.what() << std::endl;
        // Continue anyway
    }
    
    // ========== OPTIMIZATION ==========
    if (optimization_enabled_ && frame_count_ % OPTIMIZATION_FREQUENCY == 0) {
        std::cout << "  Running optimization..." << std::endl;
        try {
            optimizeGraph();
            printOptimizationStats();
        } catch (const std::exception& e) {
            std::cerr << "  WARNING: Optimization failed: " << e.what() << std::endl;
            // Continue anyway - extract non-optimized estimate
            extractOptimizedTrajectory();
        }
    } else {
        // Even without optimization, extract current estimate
        extractOptimizedTrajectory();
    }
    
    // ========== SLIDING WINDOW MANAGEMENT ==========
    try {
        manageSlidingWindow();
    } catch (const std::exception& e) {
        std::cerr << "  WARNING: Sliding window error: " << e.what() << std::endl;
    }
    
    // ========== STORE GROUND TRUTH ==========
    gt_trajectory.emplace_back(pose.x, pose.y, pose.z);
    
    // ========== UPDATE STATE FOR NEXT FRAME ==========
    // Only update state after successful processing
    prev_frame_ = image.clone();
    prev_pose_ = pose;
    prev_keypoints_ = curr_points;
    prev_track_ids_ = curr_track_ids;
    frame_count_++;  // Increment only on success
    
    // ========== VISUALIZATION ==========
    try {
        drawTrajectory();
        drawFeatures(image, curr_points, curr_track_ids);
    } catch (const std::exception& e) {
        std::cerr << "  WARNING: Visualization error: " << e.what() << std::endl;
    }
    
    return 0;
}
// ============================================================================
// Utilities & Visualization
// ============================================================================

void FeatureExtractor::printOptimizationStats() {
    int num_poses = 0;
    int num_landmarks = 0;
    
    for (int i = 0; i <= frame_count_; ++i) {
        if (optimized_values_.exists(X(i)) || initial_estimate_.exists(X(i))) {
            num_poses++;
        }
    }
    
    for (int landmark_id : active_landmark_ids_) {
        if (optimized_values_.exists(L(landmark_id)) || initial_estimate_.exists(L(landmark_id))) {
            num_landmarks++;
        }
    }
    
    std::cout << "  Graph state: " << num_poses << " poses, " 
              << num_landmarks << " landmarks" << std::endl;
}

void FeatureExtractor::loadTrajectoryBackground() {
    if (traj_background_path_.empty()) return;

    cv::FileStorage fs(traj_background_path_, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        std::cerr << "Trajectory background: cannot open " << traj_background_path_ << std::endl;
        return;
    }
    std::string image = (std::string)fs["image"];
    double ppm = (double)fs["pixels_per_meter"];
    double u0 = (double)fs["origin_u"];
    double v0 = (double)fs["origin_v"];
    fs.release();

    if (!image.empty() && image[0] != '/') {
        size_t slash = traj_background_path_.find_last_of('/');
        if (slash != std::string::npos) {
            image = traj_background_path_.substr(0, slash + 1) + image;
        }
    }
    cv::Mat img = cv::imread(image, cv::IMREAD_COLOR);
    if (img.empty() || ppm <= 0.0) {
        std::cerr << "Trajectory background: cannot load " << image << std::endl;
        return;
    }
    traj_background_ = img;
    traj_ppm_ = ppm;
    traj_origin_px_ = cv::Point2d(u0, v0);
    std::cout << "Trajectory background: " << image << " (" << img.cols << "x" << img.rows
              << ", " << ppm << " px/m)" << std::endl;
}

// Top-down view: +x to the right, +z (forward) up.
cv::Point FeatureExtractor::toTrajPixel(const cv::Point3f& p) const {
    return cv::Point(cvRound(traj_origin_px_.x + p.x * traj_ppm_),
                     cvRound(traj_origin_px_.y - p.z * traj_ppm_));
}

void FeatureExtractor::initTrajectoryWindow() {
    loadTrajectoryBackground();
    traj = traj_background_.empty() ? cv::Mat::zeros(1000, 1000, CV_8UC3)
                                    : traj_background_.clone();
    cv::namedWindow("Features", cv::WINDOW_AUTOSIZE);
    cv::namedWindow("Trajectory", cv::WINDOW_AUTOSIZE);
}

void FeatureExtractor::drawTrajectory() {
    if (traj.empty()) return;

    const cv::Scalar gt_colour(0, 170, 0);
    const cv::Scalar est_colour(0, 0, 230);

    // Each line is extended by its newest segment; ground truth may be absent.
    const size_t n_gt = gt_trajectory.size();
    const size_t n_est = estimated_trajectory.size();
    if (n_gt >= 2) {
        cv::line(traj, toTrajPixel(gt_trajectory[n_gt - 2]), toTrajPixel(gt_trajectory[n_gt - 1]),
                 gt_colour, 2, cv::LINE_AA);
    }
    if (n_est >= 2) {
        cv::line(traj, toTrajPixel(estimated_trajectory[n_est - 2]),
                 toTrajPixel(estimated_trajectory[n_est - 1]), est_colour, 2, cv::LINE_AA);
    }

    // Overlays go on a copy so they don't accumulate on the persistent layer
    cv::Mat display = traj.clone();
    if (n_gt >= 1) {
        cv::circle(display, toTrajPixel(gt_trajectory.back()), 5, gt_colour, -1, cv::LINE_AA);
    }
    if (n_est >= 1) {
        cv::circle(display, toTrajPixel(estimated_trajectory.back()), 5, est_colour, -1, cv::LINE_AA);
    }

    const std::string est_label = smoother_ ? "Stereo VO (GTSAM)" : "GTSAM Estimate";
    cv::rectangle(display, cv::Rect(0, 0, 220, 88), cv::Scalar(255, 255, 255), -1);
    cv::putText(display, n_gt > 0 ? "Ground Truth" : "Ground Truth (n/a)", cv::Point(10, 25),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, gt_colour, 2, cv::LINE_AA);
    cv::putText(display, est_label, cv::Point(10, 50),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, est_colour, 2, cv::LINE_AA);
    cv::putText(display, "Frame: " + std::to_string(frame_count_), cv::Point(10, 75),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(40, 40, 40), 2, cv::LINE_AA);

    cv::imshow("Trajectory", display);
}

void FeatureExtractor::drawFeatures(const cv::Mat& image,
                                   const std::vector<cv::Point2f>& keypoints,
                                   const std::vector<int>& track_ids) {
    cv::Mat display;
    
    if (image.channels() == 1) {
        cv::cvtColor(image, display, cv::COLOR_GRAY2BGR);
    } else {
        display = image.clone();
    }
    
    // Calculate scaling factor for display
    double scale_factor = 1.0;
    std::vector<cv::Point2f> scaled_keypoints = keypoints;
    
    if (display.rows > 640) {
        scale_factor = 640.0 / display.rows;
        cv::Mat resized_display;
        cv::resize(display, resized_display, cv::Size(), scale_factor, scale_factor, cv::INTER_LINEAR);
        display = resized_display;
        
        for (auto& kp : scaled_keypoints) {
            kp.x *= scale_factor;
            kp.y *= scale_factor;
        }
    }
    
    // Color code features based on whether they're triangulated
    for (size_t i = 0; i < scaled_keypoints.size(); ++i) {
        cv::Scalar color(0, 255, 0); // Default green
        int radius = 3;
        
        if (i < track_ids.size()) {
            int track_id = track_ids[i];
            
            if (feature_tracks_.find(track_id) != feature_tracks_.end()) {
                const FeatureTrack& track = feature_tracks_[track_id];
                
                if (track.is_triangulated) {
                    color = cv::Scalar(255, 0, 0); // Blue for triangulated
                    radius = 4;
                } else if (track.pixels.size() > 2) {
                    color = cv::Scalar(0, 255, 255); // Yellow for multi-frame tracks
                }
            }
        }
        
        cv::circle(display, scaled_keypoints[i], radius, color, -1);
        
        // Draw small cross for better visibility
        cv::drawMarker(display, scaled_keypoints[i], color, cv::MARKER_CROSS, 8, 1);
    }
    
    // Add info overlay
    std::string method_name = (tracking_method_ == TrackingMethod::FAST_OPTICAL_FLOW)
        ? "FAST+OF" : "LightGlue+OF";
    
    int num_triangulated = 0;
    for (size_t i = 0; i < track_ids.size(); ++i) {
        if (i < track_ids.size()) {
            int track_id = track_ids[i];
            if (feature_tracks_.find(track_id) != feature_tracks_.end()) {
                if (feature_tracks_[track_id].is_triangulated) {
                    num_triangulated++;
                }
            }
        }
    }
    
    std::string info1 = method_name + " | Frame: " + std::to_string(frame_count_);
    std::string info2 = "Features: " + std::to_string(keypoints.size()) + 
                       " | 3D: " + std::to_string(num_triangulated);
    std::string info3 = "Green: New | Yellow: Tracked | Blue: 3D";
    
    cv::putText(display, info1, cv::Point(10, 25),
               cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);
    cv::putText(display, info2, cv::Point(10, 50),
               cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);
    cv::putText(display, info3, cv::Point(10, 75),
               cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
    
    cv::imshow("Features", display);
    cv::waitKey(1);
}

// ============================================================================
// Public Interface Methods
// ============================================================================

void FeatureExtractor::setTrackingMethod(TrackingMethod method) {
    if (method == TrackingMethod::LIGHTGLUE_OPTICAL_FLOW && !lightglue_initialized_) {
        std::cerr << "Warning: LightGlue not initialized, staying with current method" << std::endl;
        return;
    }
    
    tracking_method_ = method;
    std::string method_name = (method == TrackingMethod::FAST_OPTICAL_FLOW)
        ? "FAST + OpticalFlow" : "LightGlue + OpticalFlow";
    std::cout << "Switched to " << method_name << " method" << std::endl;
}

bool FeatureExtractor::is_initialized() const {
    return initialized_;
}

std::string FeatureExtractor::get_device() const {
    return device_type_;
}

std::string FeatureExtractor::get_error_message() const {
    return error_message_;
}