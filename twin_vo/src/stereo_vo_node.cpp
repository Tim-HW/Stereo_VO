// ROS 2 wrapper around the stereo VO core (twin_vo::StereoOdometry).
//
// In:  left/right images (sensor_msgs/Image or CompressedImage), paired by exact stamp
//      optional ground truth (geometry_msgs/PoseStamped), only drawn for comparison
// Out: nav_msgs/Odometry on ~/odometry and TF odom_frame -> camera_frame
//      For RViz, each built only while something subscribes:
//        ~/path, ~/ground_truth_path   nav_msgs/Path of the estimate and of the ground truth
//        ~/landmarks                   sensor_msgs/PointCloud2 of the bundle adjustment window's
//                                      landmarks: blue if seen in this frame, grey otherwise
//        ~/window                      visualization_msgs/MarkerArray: the window's cameras
//        ~/features                    sensor_msgs/Image: the left image, features coloured by depth
//      The pose covariance comes from bundle adjustment (left at zero when it is off);
//      the twist covariance is not filled in.
//
// Frames: the odometry frame is the first camera frame, in the camera's optical
// convention (x right, y down, z forward). Add a static transform to map it to the
// vehicle body frame.

#include "twin_vo/stereo_odometry.hpp"
#include "twin_vo/trajectory_view.hpp"
#include "twin_vo/trajectory_writer.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>

class StereoVoNode : public rclcpp::Node {
public:
    StereoVoNode() : Node("stereo_vo") {
        const auto left_topic = declare_parameter<std::string>("left_topic", "/kitti/camera/image_raw/compressed");
        const auto right_topic = declare_parameter<std::string>("right_topic", "/kitti/camera_right/image_raw/compressed");
        const bool compressed = declare_parameter<bool>("compressed", true);
        const auto gt_topic = declare_parameter<std::string>("ground_truth_topic", "/kitti/pose");  // "" = none
        const auto calib = declare_parameter<std::string>("calibration_path", "");
        // KITTI's calib.txt for the sequence played; its P0/P1 override calibration_path's camera
        const auto kitti_calib = declare_parameter<std::string>("kitti_calib_path", "");
        const auto trajectory_output = declare_parameter<std::string>("trajectory_output", "");
        const bool display = declare_parameter<bool>("display", true);
        odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
        camera_frame_ = declare_parameter<std::string>("camera_frame", "camera_optical");
        publish_tf_ = declare_parameter<bool>("publish_tf", true);
        const int queue_size = declare_parameter<int>("queue_size", 5);
        if (queue_size < 1) throw std::invalid_argument("queue_size must be >= 1");
        max_queue_ = static_cast<size_t>(queue_size);

        auto config = twin_vo::StereoConfig::load(calib);
        if (!kitti_calib.empty()) {
            config.applyKittiCalib(kitti_calib);
            config.matchBackgroundTo(std::filesystem::path(kitti_calib).parent_path().string());
            RCLCPP_INFO(get_logger(), "Camera from %s: fx %.4f, baseline %.6f m", kitti_calib.c_str(), config.fx,
                        config.baseline);
        }
        frustum_half_ = {config.cx / config.fx, config.cy / config.fy};
        fx_baseline_ = config.fx * config.baseline;
        max_depth_ = config.max_depth;
        vo_ = std::make_unique<twin_vo::StereoOdometry>(config);
        if (display) view_ = std::make_unique<twin_vo::TrajectoryView>(config.trajectory_background);
        if (!trajectory_output.empty()) {
            writer_ = std::make_unique<twin_vo::TrajectoryWriter>(trajectory_output);
            RCLCPP_INFO(get_logger(), "Writing the trajectory to %s", trajectory_output.c_str());
        }

        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("~/odometry", 10);
        if (publish_tf_) tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        path_pub_ = create_publisher<nav_msgs::msg::Path>("~/path", 1);
        gt_path_pub_ = create_publisher<nav_msgs::msg::Path>("~/ground_truth_path", 1);
        landmarks_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/landmarks", 1);
        window_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/window", 1);
        features_pub_ = create_publisher<sensor_msgs::msg::Image>("~/features", 1);
        path_.header.frame_id = gt_path_.header.frame_id = odom_frame_;

        const auto qos = rclcpp::SensorDataQoS().keep_last(20);
        if (compressed) {
            using Msg = sensor_msgs::msg::CompressedImage;
            left_c_ = create_subscription<Msg>(left_topic, qos, [this](Msg::ConstSharedPtr m) {
                onImage(m->header, cv::imdecode(m->data, cv::IMREAD_GRAYSCALE), true);
            });
            right_c_ = create_subscription<Msg>(right_topic, qos, [this](Msg::ConstSharedPtr m) {
                onImage(m->header, cv::imdecode(m->data, cv::IMREAD_GRAYSCALE), false);
            });
        } else {
            using Msg = sensor_msgs::msg::Image;
            left_r_ = create_subscription<Msg>(left_topic, qos, [this](Msg::ConstSharedPtr m) {
                onImage(m->header, cv_bridge::toCvShare(m, "mono8")->image.clone(), true);
            });
            right_r_ = create_subscription<Msg>(right_topic, qos, [this](Msg::ConstSharedPtr m) {
                onImage(m->header, cv_bridge::toCvShare(m, "mono8")->image.clone(), false);
            });
        }
        if (!gt_topic.empty()) {
            gt_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
                gt_topic, 50, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) { onGroundTruth(m); });
        }

        worker_ = std::thread(&StereoVoNode::processLoop, this);
        RCLCPP_INFO(get_logger(), "Stereo VO: %s + %s (%s), odometry on %s",
                    left_topic.c_str(), right_topic.c_str(), compressed ? "compressed" : "raw",
                    odom_pub_->get_topic_name());
    }

    ~StereoVoNode() override {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        cv_.notify_all();
        if (worker_.joinable()) worker_.join();
    }

private:
    struct StereoFrame {
        std_msgs::msg::Header header;
        cv::Mat left, right;
    };

    static int64_t key(const std_msgs::msg::Header& h) { return rclcpp::Time(h.stamp).nanoseconds(); }

    void onImage(const std_msgs::msg::Header& header, const cv::Mat& image, bool is_left) {
        if (image.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Could not decode an image");
            return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        StereoFrame& f = pending_[key(header)];
        f.header = header;
        (is_left ? f.left : f.right) = image;
        if (f.left.empty() || f.right.empty()) {
            while (pending_.size() > 50) pending_.erase(pending_.begin());  // unmatched halves
            return;
        }
        ready_.push_back(std::move(f));
        pending_.erase(key(header));
        while (ready_.size() > max_queue_) {
            ready_.pop_front();
            ++dropped_;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "VO is falling behind: %zu frames dropped so far", dropped_);
        }
        cv_.notify_one();
    }

    void onGroundTruth(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& m) {
        std::lock_guard<std::mutex> lock(mutex_);
        ground_truth_[key(m->header)] = m;
        while (ground_truth_.size() > 100) ground_truth_.erase(ground_truth_.begin());
    }

    // Ground truth within 100 ms of the frame, if any (display only)
    std::optional<cv::Point3d> findGroundTruth(int64_t t) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = ground_truth_.lower_bound(t - 100000000);
        if (it == ground_truth_.end() || std::llabs(it->first - t) > 100000000) return std::nullopt;
        const auto& p = it->second->pose.position;
        return cv::Point3d(p.x, p.y, p.z);
    }

    void processLoop() {
        while (true) {
            StereoFrame f;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this] { return stop_ || !ready_.empty(); });
                if (stop_) return;
                f = std::move(ready_.front());
                ready_.pop_front();
            }
            const int64_t t = key(f.header);
            // kitti_reader puts the frame index in frame_id; other cameras get a counter
            const int frame = frameIndex(f.header.frame_id).value_or(vo_->frameCount());

            twin_vo::FrameResult result;
            try {
                result = vo_->process(f.left, f.right);
            } catch (const std::exception& e) {
                RCLCPP_WARN(get_logger(), "Frame %d skipped: %s", frame, e.what());
                continue;
            }
            report(frame, result);
            publish(f.header.stamp, result, t);
            const auto ground_truth = findGroundTruth(t);
            publishForRviz(f.header.stamp, result, ground_truth);
            if (features_pub_->get_subscription_count() > 0) {
                std_msgs::msg::Header h = f.header;
                h.frame_id = camera_frame_;
                features_pub_->publish(*cv_bridge::CvImage(h, "bgr8", drawFeatures(f.left, result)).toImageMsg());
            }
            if (writer_) writer_->write(frame, result.pose);
            if (view_) {
                view_->update(f.left, result, frame, ground_truth);
                view_->show();
            }
        }
    }

    // The frame index in a frame_id made of digits only. Not std::stoi alone: it would read
    // a camera frame name such as "3d_camera" as frame 3.
    static std::optional<int> frameIndex(const std::string& frame_id) {
        const bool digits = !frame_id.empty() && frame_id.size() <= 9 &&
                            std::all_of(frame_id.begin(), frame_id.end(),
                                        [](unsigned char c) { return std::isdigit(c) != 0; });
        if (!digits) return std::nullopt;
        return std::stoi(frame_id);
    }

    void report(int frame, const twin_vo::FrameResult& r) {
        if (r.pnp_failed) RCLCPP_WARN(get_logger(), "Frame %d: PnP failed, using constant velocity", frame);
        if (!r.smoother_error.empty()) {
            RCLCPP_WARN(get_logger(), "Frame %d: bundle adjustment restarted (%s)", frame,
                        r.smoother_error.substr(0, r.smoother_error.find('\n')).c_str());
        }
        RCLCPP_DEBUG(get_logger(), "Frame %d: %zu features, %d stereo factors (%d new landmarks, %d retired), "
                     "%d PnP inliers, step %.2f m, %.1f ms (smoother %.1f)", frame, r.features.size(),
                     r.stereo_factors, r.new_landmarks, r.retired_landmarks, r.pnp_inliers, r.motion.translation().norm(),
                     r.total_ms, r.smoother_ms);
    }

    // ROS pose covariance: row-major 6x6 over (x, y, z, rotation about x, y, z), all about the
    // axes of the parent frame (odom_frame). GTSAM's is over (rotation, translation) in the
    // camera frame: t_true = t + R dt and R_true = Exp(R dtheta) R, so both blocks turn by R.
    static std::array<double, 36> rosPoseCovariance(const gtsam::Pose3& pose, const gtsam::Matrix6& cov) {
        gtsam::Matrix6 A = gtsam::Matrix6::Zero();  // ROS order <- GTSAM order, rotated to odom
        const gtsam::Matrix3 R = pose.rotation().matrix();
        A.block<3, 3>(0, 3) = R;  // position <- translation
        A.block<3, 3>(3, 0) = R;  // rotation <- rotation
        const gtsam::Matrix6 ros = A * cov * A.transpose();
        std::array<double, 36> out;
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j) out[6 * i + j] = 0.5 * (ros(i, j) + ros(j, i));
        return out;
    }

    void publish(const builtin_interfaces::msg::Time& stamp, const twin_vo::FrameResult& result,
                 int64_t t) {
        const gtsam::Pose3& pose = result.pose;
        const gtsam::Point3 p = pose.translation();
        const gtsam::Quaternion q = pose.rotation().toQuaternion();

        nav_msgs::msg::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = odom_frame_;
        odom.child_frame_id = camera_frame_;
        odom.pose.pose.position.x = p.x();
        odom.pose.pose.position.y = p.y();
        odom.pose.pose.position.z = p.z();
        odom.pose.pose.orientation.w = q.w();
        odom.pose.pose.orientation.x = q.x();
        odom.pose.pose.orientation.y = q.y();
        odom.pose.pose.orientation.z = q.z();
        if (result.covariance) odom.pose.covariance = rosPoseCovariance(pose, *result.covariance);

        // Velocity in the camera frame, from the last two poses
        if (have_prev_ && t > prev_t_) {
            const double dt = (t - prev_t_) * 1e-9;
            const gtsam::Pose3 rel = prev_pose_.between(pose);
            const gtsam::Vector3 w = gtsam::Rot3::Logmap(rel.rotation()) / dt;
            const gtsam::Vector3 v = rel.translation() / dt;
            odom.twist.twist.linear.x = v.x();
            odom.twist.twist.linear.y = v.y();
            odom.twist.twist.linear.z = v.z();
            odom.twist.twist.angular.x = w.x();
            odom.twist.twist.angular.y = w.y();
            odom.twist.twist.angular.z = w.z();
        }
        prev_pose_ = pose;
        prev_t_ = t;
        have_prev_ = true;
        odom_pub_->publish(odom);

        if (tf_) {
            geometry_msgs::msg::TransformStamped tf;
            tf.header = odom.header;
            tf.child_frame_id = camera_frame_;
            tf.transform.translation.x = p.x();
            tf.transform.translation.y = p.y();
            tf.transform.translation.z = p.z();
            tf.transform.rotation = odom.pose.pose.orientation;
            tf_->sendTransform(tf);
        }
    }

    static geometry_msgs::msg::Point point(const gtsam::Point3& p) {
        geometry_msgs::msg::Point m;
        m.x = p.x();
        m.y = p.y();
        m.z = p.z();
        return m;
    }

    // Depth -> position on the colour scale, 0 (far) to 1 (near). Logarithmic: KITTI's features
    // lie between about 5 and 60 m, and each doubling of depth gets the same share of colours.
    static constexpr double kNearestDepth = 4.0;  // metres, the red end of the scale
    double depthScale(double z) const {
        return std::clamp(std::log(max_depth_ / z) / std::log(max_depth_ / kNearestDepth), 0.0, 1.0);
    }

    // Near is red, far is blue (turbo, without its darkest end, which vanishes on asphalt)
    cv::Scalar depthColour(double z) const {
        static const cv::Mat lut = [] {
            cv::Mat ramp(1, 256, CV_8UC1), colours;
            for (int i = 0; i < 256; ++i) ramp.at<uchar>(i) = static_cast<uchar>(i);
            cv::applyColorMap(ramp, colours, cv::COLORMAP_TURBO);
            return colours;
        }();
        const cv::Vec3b c = lut.at<cv::Vec3b>(0, 30 + static_cast<int>(depthScale(z) * 225.0));
        return {static_cast<double>(c[0]), static_cast<double>(c[1]), static_cast<double>(c[2])};
    }

    // The left image with its features: filled and coloured by depth when matched in the right
    // image, hollow grey when not. A depth scale on the right.
    cv::Mat drawFeatures(const cv::Mat& left, const twin_vo::FrameResult& r) const {
        cv::Mat img;
        cv::cvtColor(left, img, cv::COLOR_GRAY2BGR);
        for (size_t i = 0; i < r.features.size(); ++i) {
            const float disparity = r.features[i].x - r.right_u[i];
            if (std::isnan(r.right_u[i]) || disparity <= 0.0f) {
                cv::circle(img, r.features[i], 4, cv::Scalar(170, 170, 170), 1, cv::LINE_AA);
                continue;
            }
            cv::circle(img, r.features[i], 4, depthColour(fx_baseline_ / disparity), -1, cv::LINE_AA);
            cv::circle(img, r.features[i], 4, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
        }

        // Depth scale: a vertical bar, near at the top
        const int bar_w = 14, top = 34, bottom = img.rows - 14, x = img.cols - 78;
        cv::Mat panel = img(cv::Rect(x - 10, top - 26, img.cols - x + 10, bottom - top + 36));
        cv::Mat dark(panel.size(), panel.type(), cv::Scalar(30, 24, 17));
        cv::addWeighted(panel, 0.25, dark, 0.75, 0.0, panel);
        cv::putText(img, "depth", {x - 2, top - 10}, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
        auto y_of = [&](double z) { return cvRound(bottom - depthScale(z) * (bottom - top)); };
        for (int y = top; y <= bottom; ++y) {
            const double t = static_cast<double>(bottom - y) / (bottom - top);
            cv::line(img, {x, y}, {x + bar_w, y},
                     depthColour(max_depth_ * std::pow(kNearestDepth / max_depth_, t)));
        }
        for (const double z : {5.0, 10.0, 20.0, 40.0, 80.0}) {
            if (z > max_depth_) continue;
            const int y = y_of(z);
            cv::line(img, {x + bar_w, y}, {x + bar_w + 4, y}, cv::Scalar(255, 255, 255));
            cv::putText(img, std::to_string(static_cast<int>(z)) + " m", {x + bar_w + 7, y + 5},
                        cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
        }
        return img;
    }

    void publishForRviz(const builtin_interfaces::msg::Time& stamp, const twin_vo::FrameResult& result,
                        const std::optional<cv::Point3d>& ground_truth) {
        // Paths: kept always (cheap), sent only to subscribers
        geometry_msgs::msg::PoseStamped p;
        p.header.stamp = stamp;
        p.header.frame_id = odom_frame_;
        p.pose.position = point(result.pose.translation());
        const gtsam::Quaternion q = result.pose.rotation().toQuaternion();
        p.pose.orientation.w = q.w();
        p.pose.orientation.x = q.x();
        p.pose.orientation.y = q.y();
        p.pose.orientation.z = q.z();
        path_.header.stamp = stamp;
        path_.poses.push_back(p);
        if (path_pub_->get_subscription_count() > 0) path_pub_->publish(path_);
        if (ground_truth) {
            p.pose.position = point(gtsam::Point3(ground_truth->x, ground_truth->y, ground_truth->z));
            p.pose.orientation = geometry_msgs::msg::Quaternion();  // position only
            gt_path_.header.stamp = stamp;
            gt_path_.poses.push_back(p);
            if (gt_path_pub_->get_subscription_count() > 0) gt_path_pub_->publish(gt_path_);
        }

        const bool want_landmarks = landmarks_pub_->get_subscription_count() > 0;
        const bool want_window = window_pub_->get_subscription_count() > 0;
        if (!want_landmarks && !want_window) return;
        const twin_vo::WindowState w = vo_->window();

        if (want_landmarks) {
            sensor_msgs::msg::PointCloud2 cloud;
            cloud.header.stamp = stamp;
            cloud.header.frame_id = odom_frame_;
            sensor_msgs::PointCloud2Modifier modifier(cloud);
            modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
            modifier.resize(w.landmarks.size());
            sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
            sensor_msgs::PointCloud2Iterator<uint8_t> r(cloud, "r"), g(cloud, "g"), b(cloud, "b");
            for (size_t i = 0; i < w.landmarks.size(); ++i, ++x, ++y, ++z, ++r, ++g, ++b) {
                *x = static_cast<float>(w.landmarks[i].x());
                *y = static_cast<float>(w.landmarks[i].y());
                *z = static_cast<float>(w.landmarks[i].z());
                const bool now = w.seen_now[i];
                *r = now ? 59 : 150;
                *g = now ? 130 : 150;
                *b = now ? 246 : 150;
            }
            landmarks_pub_->publish(cloud);
        }

        if (want_window) {
            // One frustum per pose of the window; the newest is larger and red
            visualization_msgs::msg::Marker m;
            m.header.stamp = stamp;
            m.header.frame_id = odom_frame_;
            m.ns = "window";
            m.type = visualization_msgs::msg::Marker::LINE_LIST;
            m.pose.orientation.w = 1.0;
            m.scale.x = 0.08;  // line width, metres
            for (size_t k = 0; k < w.poses.size(); ++k) {
                const bool newest = k + 1 == w.poses.size();
                const double d = newest ? 3.0 : 1.5;  // frustum depth, metres
                const gtsam::Point3 apex = w.poses[k].translation();
                std::array<gtsam::Point3, 4> c;
                const double u[4] = {-1, 1, 1, -1}, v[4] = {-1, -1, 1, 1};
                for (int i = 0; i < 4; ++i)
                    c[i] = w.poses[k].transformFrom(
                        gtsam::Point3(u[i] * frustum_half_[0] * d, v[i] * frustum_half_[1] * d, d));
                std_msgs::msg::ColorRGBA colour;
                colour.a = 1.0f;
                colour.r = newest ? 0.9f : 0.95f;
                colour.g = newest ? 0.0f : 0.6f;
                colour.b = newest ? 0.0f : 0.1f;
                for (int i = 0; i < 4; ++i) {
                    for (const auto& e : {std::make_pair(apex, c[i]), std::make_pair(c[i], c[(i + 1) % 4])}) {
                        m.points.push_back(point(e.first));
                        m.points.push_back(point(e.second));
                        m.colors.push_back(colour);
                        m.colors.push_back(colour);
                    }
                }
            }
            visualization_msgs::msg::MarkerArray array;
            array.markers.push_back(m);
            window_pub_->publish(array);
        }
    }

    std::unique_ptr<twin_vo::StereoOdometry> vo_;
    std::unique_ptr<twin_vo::TrajectoryView> view_;
    std::unique_ptr<twin_vo::TrajectoryWriter> writer_;
    std::string odom_frame_, camera_frame_;
    bool publish_tf_ = true;
    size_t max_queue_ = 5;

    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr left_c_, right_c_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr left_r_, right_r_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr gt_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_, gt_path_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr landmarks_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr window_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr features_pub_;
    double fx_baseline_ = 0.0, max_depth_ = 80.0;  // depth = fx_baseline_ / disparity
    nav_msgs::msg::Path path_, gt_path_;
    std::array<double, 2> frustum_half_{};  // image half-width and half-height at 1 m depth

    std::mutex mutex_;
    std::condition_variable cv_;
    std::map<int64_t, StereoFrame> pending_;
    std::deque<StereoFrame> ready_;
    std::map<int64_t, geometry_msgs::msg::PoseStamped::ConstSharedPtr> ground_truth_;
    size_t dropped_ = 0;
    bool stop_ = false;
    std::thread worker_;

    gtsam::Pose3 prev_pose_;
    int64_t prev_t_ = 0;
    bool have_prev_ = false;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
        auto node = std::make_shared<StereoVoNode>();
        executor.add_node(node);
        executor.spin();
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("stereo_vo"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
