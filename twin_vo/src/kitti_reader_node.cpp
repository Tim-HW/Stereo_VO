// Publishes a KITTI odometry sequence as ROS topics:
//   /kitti/camera/image_raw/compressed        left camera  (image_0), grayscale JPEG
//   /kitti/camera_right/image_raw/compressed  right camera (image_1), same stamp as left
//   /kitti/camera/image_raw                   left camera, raw (only when someone subscribes)
//   /kitti/pose                               ground truth (only when the poses file exists)
//
// Frames are encoded once at start-up and kept in memory as JPEG bytes, so both
// cameras of a full sequence fit in a few hundred MB.

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <filesystem>
#include <vector>
#include <string>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <chrono>
#include <memory>
#include <cmath>
#include <array>
#include <stdexcept>

namespace fs = std::filesystem;

class KittiPublisher : public rclcpp::Node
{
public:
    KittiPublisher() : Node("kitti_reader"), index_(0)
    {
        sequence_dir_ = declare_parameter<std::string>(
            "sequence_dir",
            "/root/ros2_ws/src/twin_vo/doc/data/KITTI/data_odometry_gray/dataset/sequences/00");
        pose_file_ = declare_parameter<std::string>(
            "poses_file",
            "/root/ros2_ws/src/twin_vo/doc/data/KITTI/data_odometry_poses/dataset/poses/00.txt");
        fps_ = declare_parameter<double>("fps", 10.0);
        publish_right_ = declare_parameter<bool>("publish_right", true);
        publish_pose_ = declare_parameter<bool>("publish_pose", true);
        max_frames_param_ = declare_parameter<int>("max_frames", 0);  // 0 = whole sequence
        jpeg_quality_ = declare_parameter<int>("jpeg_quality", 95);
        loop_ = declare_parameter<bool>("loop", false);
        start_delay_s_ = declare_parameter<double>("start_delay", 2.0);
        if (!(fps_ > 0.0)) throw std::invalid_argument("fps must be > 0");
        if (jpeg_quality_ < 0 || jpeg_quality_ > 100) {
            throw std::invalid_argument("jpeg_quality must be in 0-100");
        }

        image_pub_ = create_publisher<sensor_msgs::msg::Image>("/kitti/camera/image_raw", 50);
        left_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(
            "/kitti/camera/image_raw/compressed", 50);
        right_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(
            "/kitti/camera_right/image_raw/compressed", 50);
        pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/kitti/pose", 50);

        std::vector<std::string> left_files = listImages(sequence_dir_ + "/image_0");
        std::vector<std::string> right_files;
        if (publish_right_) {
            right_files = listImages(sequence_dir_ + "/image_1");
            if (right_files.empty()) {
                RCLCPP_WARN(get_logger(), "No right images found: publishing left only");
                publish_right_ = false;
            }
        }
        if (publish_pose_) {
            loadPoses();
            if (poses_.empty()) publish_pose_ = false;
        }

        size_t n = left_files.size();
        if (publish_right_) n = std::min(n, right_files.size());
        if (publish_pose_) n = std::min(n, poses_.size());
        if (max_frames_param_ > 0) n = std::min(n, static_cast<size_t>(max_frames_param_));
        if (n == 0) {
            RCLCPP_ERROR(get_logger(), "No frames to publish from %s", sequence_dir_.c_str());
            return;
        }
        left_files.resize(n);
        if (publish_right_) right_files.resize(n);

        RCLCPP_INFO(get_logger(), "Encoding %zu frames (%s) ...", n,
                    publish_right_ ? "left + right" : "left only");
        left_jpeg_ = encodeAll(sequence_dir_ + "/image_0", left_files);
        if (publish_right_) right_jpeg_ = encodeAll(sequence_dir_ + "/image_1", right_files);
        RCLCPP_INFO(get_logger(), "Ready: %zu frames at %.1f fps (ground truth %s)", n, fps_,
                    publish_pose_ ? "on" : "off");

        auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / fps_));
        start_time_ = now() + rclcpp::Duration::from_seconds(start_delay_s_);
        timer_ = create_wall_timer(period, std::bind(&KittiPublisher::timerCallback, this));
    }

private:
    std::vector<std::string> listImages(const std::string& dir)
    {
        std::vector<std::string> files;
        if (!fs::is_directory(dir)) return files;
        for (const auto& entry : fs::directory_iterator(dir)) {
            if (!entry.is_regular_file()) continue;
            std::string ext = entry.path().extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
            if (ext == ".png" || ext == ".jpg" || ext == ".jpeg") {
                files.push_back(entry.path().filename().string());
            }
        }
        std::sort(files.begin(), files.end());  // KITTI names are zero-padded
        return files;
    }

    std::vector<std::vector<uchar>> encodeAll(const std::string& dir,
                                              const std::vector<std::string>& files)
    {
        std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, jpeg_quality_};
        std::vector<std::vector<uchar>> out(files.size());
        for (size_t i = 0; i < files.size(); ++i) {
            cv::Mat img = cv::imread(dir + "/" + files[i], cv::IMREAD_GRAYSCALE);
            if (img.empty() || !cv::imencode(".jpg", img, out[i], params)) {
                RCLCPP_WARN(get_logger(), "Could not load %s/%s", dir.c_str(), files[i].c_str());
                out[i].clear();
            }
        }
        return out;
    }

    void loadPoses()
    {
        std::ifstream file(pose_file_);
        if (!file.is_open()) {
            RCLCPP_WARN(get_logger(), "No poses file (%s): ground truth off", pose_file_.c_str());
            return;
        }
        std::string line;
        while (std::getline(file, line)) {
            std::istringstream iss(line);
            std::array<double, 12> m{};
            size_t k = 0;
            while (k < 12 && iss >> m[k]) ++k;
            if (k == 12) poses_.push_back(m);
        }
        RCLCPP_INFO(get_logger(), "Loaded %zu ground-truth poses", poses_.size());
    }

    static geometry_msgs::msg::Quaternion rotToQuat(const std::array<double, 12>& m)
    {
        // Row-major 3x4 [R|t]
        const double r00 = m[0], r01 = m[1], r02 = m[2];
        const double r10 = m[4], r11 = m[5], r12 = m[6];
        const double r20 = m[8], r21 = m[9], r22 = m[10];
        geometry_msgs::msg::Quaternion q;
        const double tr = r00 + r11 + r22;
        if (tr > 0.0) {
            const double s = 0.5 / std::sqrt(tr + 1.0);
            q.w = 0.25 / s; q.x = (r21 - r12) * s; q.y = (r02 - r20) * s; q.z = (r10 - r01) * s;
        } else if (r00 > r11 && r00 > r22) {
            const double s = 2.0 * std::sqrt(1.0 + r00 - r11 - r22);
            q.w = (r21 - r12) / s; q.x = 0.25 * s; q.y = (r01 + r10) / s; q.z = (r02 + r20) / s;
        } else if (r11 > r22) {
            const double s = 2.0 * std::sqrt(1.0 + r11 - r00 - r22);
            q.w = (r02 - r20) / s; q.x = (r01 + r10) / s; q.y = 0.25 * s; q.z = (r12 + r21) / s;
        } else {
            const double s = 2.0 * std::sqrt(1.0 + r22 - r00 - r11);
            q.w = (r10 - r01) / s; q.x = (r02 + r20) / s; q.y = (r12 + r21) / s; q.z = 0.25 * s;
        }
        return q;
    }

    void publishJpeg(const rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr& pub,
                     const std::vector<uchar>& data, const std_msgs::msg::Header& header)
    {
        if (data.empty()) return;
        auto msg = std::make_unique<sensor_msgs::msg::CompressedImage>();
        msg->header = header;
        msg->format = "jpeg";
        msg->data = data;
        pub->publish(std::move(msg));
    }

    void timerCallback()
    {
        if (now() < start_time_) return;  // give subscribers time to connect
        if (index_ >= left_jpeg_.size()) {
            if (!loop_) {
                if (!finished_) RCLCPP_INFO(get_logger(), "End of sequence (%zu frames)", index_);
                finished_ = true;
                return;
            }
            index_ = 0;
        }

        std_msgs::msg::Header header;
        header.stamp = now();
        header.frame_id = std::to_string(index_);

        publishJpeg(left_pub_, left_jpeg_[index_], header);
        if (publish_right_) publishJpeg(right_pub_, right_jpeg_[index_], header);

        if (image_pub_->get_subscription_count() > 0) {
            cv::Mat img = cv::imdecode(left_jpeg_[index_], cv::IMREAD_GRAYSCALE);
            if (!img.empty()) image_pub_->publish(*cv_bridge::CvImage(header, "mono8", img).toImageMsg());
        }

        if (publish_pose_) {
            const auto& m = poses_[index_];
            geometry_msgs::msg::PoseStamped pose;
            pose.header = header;
            pose.pose.position.x = m[3];
            pose.pose.position.y = m[7];
            pose.pose.position.z = m[11];
            pose.pose.orientation = rotToQuat(m);
            pose_pub_->publish(pose);
        }

        ++index_;
        if (index_ % 100 == 0) {
            RCLCPP_INFO(get_logger(), "Published frame %zu/%zu", index_, left_jpeg_.size());
        }
    }

    std::string sequence_dir_;
    std::string pose_file_;
    double fps_;
    bool publish_right_;
    bool publish_pose_;
    int max_frames_param_;
    int jpeg_quality_;
    bool loop_;
    double start_delay_s_;
    bool finished_ = false;
    size_t index_;
    rclcpp::Time start_time_;

    std::vector<std::vector<uchar>> left_jpeg_;
    std::vector<std::vector<uchar>> right_jpeg_;
    std::vector<std::array<double, 12>> poses_;

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr left_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr right_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<KittiPublisher>());
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("kitti_reader"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
