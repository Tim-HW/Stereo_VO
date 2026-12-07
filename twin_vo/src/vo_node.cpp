#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include "twin_vo/visual_odometry.hpp"
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <mutex>
#include <thread>
#include <atomic>
#include <deque>
#include <csignal>

void signal_handler(int signal) {
    std::cout << "\n*** SIGNAL " << signal << " CAUGHT ***" << std::endl;
    if (signal == SIGSEGV) {
        std::cout << "Segmentation fault occurred!" << std::endl;
    }
    std::exit(1);
}

struct TimeComparator {
    bool operator()(const builtin_interfaces::msg::Time& lhs, const builtin_interfaces::msg::Time& rhs) const {
        if (lhs.sec != rhs.sec) {
            return lhs.sec < rhs.sec;
        }
        return lhs.nanosec < rhs.nanosec;
    }
};

class UnifiedVisualOdometryNode : public rclcpp::Node
{
public:
    UnifiedVisualOdometryNode() : Node("visual_odometry_node")
    {
        std::signal(SIGSEGV, signal_handler);
        
        // Declare parameters
        this->declare_parameter<double>("processing_rate", 15.0);
        this->declare_parameter<std::string>("image_topic", "/kitti/camera/image_raw/compressed");
        this->declare_parameter<std::string>("pose_topic", "/kitti/pose");
        this->declare_parameter<std::string>("calibration_path", "/root/ros2_ws/src/twin_vo/twin_vo/config/kitti.yaml");
        this->declare_parameter<std::string>("tracking_method", "FAST_OPTICAL_FLOW"); // or "LIGHTGLUE_OPTICAL_FLOW"
        this->declare_parameter<bool>("use_gpu", false);
        this->declare_parameter<std::string>("model_path", "/root/ros2_ws/src/twin_vo/twin_vo/onnx/superpoint_lightglue_pipeline.ort.onnx");
        this->declare_parameter<std::string>("python_path", "/root/ros2_ws/src/twin_vo/twin_vo/python");
        
        // Get parameters
        processing_rate_ = this->get_parameter("processing_rate").as_double();
        std::string image_topic = this->get_parameter("image_topic").as_string();
        std::string pose_topic = this->get_parameter("pose_topic").as_string();
        calib_path_ = this->get_parameter("calibration_path").as_string();
        std::string method_str = this->get_parameter("tracking_method").as_string();
        use_gpu_ = this->get_parameter("use_gpu").as_bool();
        model_path_ = this->get_parameter("model_path").as_string();
        python_path_ = this->get_parameter("python_path").as_string();
        
        // Parse tracking method
        if (method_str == "LIGHTGLUE_OPTICAL_FLOW") {
            tracking_method_ = TrackingMethod::LIGHTGLUE_OPTICAL_FLOW;
            use_gpu_ = true; // Force GPU for LightGlue
        } else {
            tracking_method_ = TrackingMethod::FAST_OPTICAL_FLOW;
        }
        
        // Initialize atomic flags
        shutdown_event_ = false;
        new_data_available_ = false;
        feature_extractor_ready_ = false;
        running_ = true;

        // Create separate callback groups for multi-threading
        image_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        pose_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        
        // Image subscriber with its own callback group
        rclcpp::SubscriptionOptions image_opts;
        image_opts.callback_group = image_cb_group_;
        image_sub_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
            image_topic, 50,
            std::bind(&UnifiedVisualOdometryNode::imageCallback, this, std::placeholders::_1),
            image_opts);
        
        // Pose subscriber with its own callback group
        rclcpp::SubscriptionOptions pose_opts;
        pose_opts.callback_group = pose_cb_group_;
        pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            pose_topic, 50,
            std::bind(&UnifiedVisualOdometryNode::poseCallback, this, std::placeholders::_1),
            pose_opts);

        // Start processing thread
        // For GPU methods, initialization happens in the processing thread
        // For CPU methods, we can initialize here or in the thread
        processing_thread_ = std::thread(&UnifiedVisualOdometryNode::processingLoop, this);
        
        // Wait for initialization to complete if using GPU
        if (use_gpu_) {
            std::this_thread::sleep_for(std::chrono::seconds(2));
        }
        
        std::string method_name = (tracking_method_ == TrackingMethod::LIGHTGLUE_OPTICAL_FLOW) ? 
                                 "LightGlue + OpticalFlow" : "FAST + OpticalFlow";
        std::string device_type = use_gpu_ ? "GPU" : "CPU";
        
        RCLCPP_INFO(this->get_logger(), "Unified multi-threaded node initialized");
        RCLCPP_INFO(this->get_logger(), "Config: method=%s, device=%s, rate=%.1fHz", 
                   method_name.c_str(), device_type.c_str(), processing_rate_);
        RCLCPP_INFO(this->get_logger(), "Topics: image=%s, pose=%s", 
                   image_topic.c_str(), pose_topic.c_str());
    }

    ~UnifiedVisualOdometryNode()
    {
        running_ = false;
        shutdown_event_ = true;
        if (processing_thread_.joinable())
            processing_thread_.join();
    }

private:
    // ROS2 components with callback groups
    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr image_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::CallbackGroup::SharedPtr image_cb_group_;
    rclcpp::CallbackGroup::SharedPtr pose_cb_group_;

    
    // Data buffers and synchronization
    std::deque<sensor_msgs::msg::CompressedImage::SharedPtr> image_buffer_;
    std::deque<geometry_msgs::msg::PoseStamped::SharedPtr> pose_buffer_;
    std::set<builtin_interfaces::msg::Time, TimeComparator> processed_stamps_;
    std::mutex mutex_;
    
    // Processing thread
    std::thread processing_thread_;
    std::atomic<bool> running_;
    std::atomic<bool> shutdown_event_;
    std::atomic<bool> new_data_available_;
    std::atomic<bool> feature_extractor_ready_;
    
    // Configuration parameters
    double processing_rate_;
    std::string calib_path_;
    std::string model_path_;
    std::string python_path_;
    TrackingMethod tracking_method_;
    bool use_gpu_;
    
    // Core processing (context depends on GPU/CPU mode)
    std::unique_ptr<FeatureExtractor> feature_extractor_;

    void imageCallback(const sensor_msgs::msg::CompressedImage::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // Check for duplicate timestamps before adding
        for (const auto& existing_img : image_buffer_) {
            if (existing_img->header.stamp.sec == msg->header.stamp.sec && 
                existing_img->header.stamp.nanosec == msg->header.stamp.nanosec) {
                RCLCPP_DEBUG(this->get_logger(), "Ignoring duplicate image timestamp");
                return;
            }
        }
        
        image_buffer_.push_back(msg);
        if (image_buffer_.size() > 20) {
            image_buffer_.pop_front();
        }
        
        new_data_available_ = true;
        RCLCPP_DEBUG(this->get_logger(), "Image received, buffer size: %zu", image_buffer_.size());
    }

    void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // Check for duplicate timestamps before adding
        for (const auto& existing_pose : pose_buffer_) {
            if (existing_pose->header.stamp.sec == msg->header.stamp.sec && 
                existing_pose->header.stamp.nanosec == msg->header.stamp.nanosec) {
                RCLCPP_DEBUG(this->get_logger(), "Ignoring duplicate pose timestamp");
                return;
            }
        }
        
        pose_buffer_.push_back(msg);
        if (pose_buffer_.size() > 20) {
            pose_buffer_.pop_front();
        }
        
        new_data_available_ = true;
        RCLCPP_DEBUG(this->get_logger(), "Pose received, buffer size: %zu", pose_buffer_.size());
    }

    void processingLoop()
    {
        // Set thread name for debugging
        if (use_gpu_) {
            pthread_setname_np(pthread_self(), "gpu_processing");
            RCLCPP_INFO(this->get_logger(), "GPU processing thread started, initializing...");
        } else {
            pthread_setname_np(pthread_self(), "cpu_processing");
            RCLCPP_INFO(this->get_logger(), "CPU processing thread started, initializing...");
        }
        
        // Initialize FeatureExtractor in the processing thread
        // This is critical for GPU methods to maintain consistent GPU context
        try {
            if (tracking_method_ == TrackingMethod::LIGHTGLUE_OPTICAL_FLOW) {
                // LightGlue requires GPU initialization in processing thread
                RCLCPP_INFO(this->get_logger(), "Initializing LightGlue with GPU...");
                feature_extractor_ = std::make_unique<FeatureExtractor>(
                    model_path_, true, python_path_, tracking_method_, calib_path_);
            } else {
                // FAST can be initialized with CPU or GPU
                RCLCPP_INFO(this->get_logger(), "Initializing FAST feature extractor...");
                feature_extractor_ = std::make_unique<FeatureExtractor>(
                    "", use_gpu_, "./", tracking_method_, calib_path_);
            }
            
            if (!feature_extractor_->is_initialized()) {
                RCLCPP_ERROR(this->get_logger(), "Processing thread: FeatureExtractor initialization failed: %s", 
                           feature_extractor_->get_error_message().c_str());
                feature_extractor_ready_ = false;
                return;
            }
            
            feature_extractor_ready_ = true;
            std::string method_name = (tracking_method_ == TrackingMethod::LIGHTGLUE_OPTICAL_FLOW) ? 
                                     "LightGlue + OpticalFlow" : "FAST + OpticalFlow";
            RCLCPP_INFO(this->get_logger(), "Processing thread: FeatureExtractor initialized with %s on %s", 
                       method_name.c_str(), feature_extractor_->get_device().c_str());
                       
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Processing thread: FeatureExtractor creation failed: %s", e.what());
            feature_extractor_ready_ = false;
            return;
        }
        
        // Main processing loop
        rclcpp::Rate rate(processing_rate_);
        RCLCPP_INFO(this->get_logger(), "Processing thread ready at %.1f Hz", processing_rate_);
        
        while (rclcpp::ok() && running_)
        {
            try {
                if (feature_extractor_ready_ && !shutdown_event_) {
                    processNextFrame();
                } else {
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
            } catch (const std::exception& e) {
                RCLCPP_ERROR(this->get_logger(), "Processing thread error: %s", e.what());
                // Don't exit on errors, just log and continue
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
            rate.sleep();
        }
        
        // Cleanup resources in the same thread context
        feature_extractor_.reset();
        RCLCPP_INFO(this->get_logger(), "Processing thread finished, resources cleaned up");
    }

    void processNextFrame()
    {
        // Early exit conditions
        if (!new_data_available_ || shutdown_event_) {
            return;
        }

        if (!feature_extractor_ || !feature_extractor_->is_initialized()) {
            return;
        }

        sensor_msgs::msg::CompressedImage::SharedPtr image_msg;
        geometry_msgs::msg::PoseStamped::SharedPtr pose_msg;
        builtin_interfaces::msg::Time selected_stamp;
        
        // Get synchronized pair with thread safety
        {
            std::lock_guard<std::mutex> lock(mutex_);
            
            if (image_buffer_.empty() || pose_buffer_.empty()) {
                return;
            }
            
            // Find best timestamp match from unprocessed images
            double min_diff = 0.1; // 100ms tolerance
            bool found_match = false;
            
            for (const auto& img : image_buffer_) {
                // Skip already processed images - this ensures no duplicates
                if (processed_stamps_.count(img->header.stamp)) {
                    continue;
                }
                
                for (const auto& pose : pose_buffer_) {
                    double img_time = rclcpp::Time(img->header.stamp).seconds();
                    double pose_time = rclcpp::Time(pose->header.stamp).seconds();
                    double diff = std::abs(img_time - pose_time);
                    
                    if (diff < min_diff) {
                        min_diff = diff;
                        image_msg = img;
                        pose_msg = pose;
                        selected_stamp = img->header.stamp;
                        found_match = true;
                    }
                }
            }
            
            // Check if we found a good match
            if (!found_match || !image_msg || !pose_msg) {
                return;
            }
            
            // CRITICAL: Mark this image as processed BEFORE leaving the lock
            // This prevents race conditions where the same image could be selected
            // by multiple processing cycles
            auto [inserted, success] = processed_stamps_.insert(selected_stamp);
            if (!success) {
                // Already processed by another thread - should not happen but safety check
                RCLCPP_WARN(this->get_logger(), "Image already processed - race condition avoided");
                return;
            }
            
            // Clean up old processed stamps to prevent memory growth
            cleanProcessedStamps(selected_stamp);
        }
        
        // Process the synchronized pair outside the lock
        processImagePosePair(image_msg, pose_msg, selected_stamp);
        new_data_available_ = false;
    }

    void processImagePosePair(const sensor_msgs::msg::CompressedImage::SharedPtr& image_msg,
                             const geometry_msgs::msg::PoseStamped::SharedPtr& pose_msg,
                             const builtin_interfaces::msg::Time& stamp)
    {
        bool processing_successful = false;
        
        try {
            // Decode compressed image
            std::vector<uint8_t> data(image_msg->data.begin(), image_msg->data.end());
            cv::Mat image = cv::imdecode(data, cv::IMREAD_GRAYSCALE);
            
            if (image.empty()) {
                RCLCPP_ERROR(this->get_logger(), "Failed to decode image");
                return;
            }
            
            // Create pose struct
            Pose pose{
                static_cast<float>(pose_msg->pose.position.x),
                static_cast<float>(pose_msg->pose.position.y),
                static_cast<float>(pose_msg->pose.position.z),
                // Pose takes the quaternion as (w, x, y, z)
                static_cast<float>(pose_msg->pose.orientation.w),
                static_cast<float>(pose_msg->pose.orientation.x),
                static_cast<float>(pose_msg->pose.orientation.y),
                static_cast<float>(pose_msg->pose.orientation.z),

            };
            
            // Run visual odometry processing
            // GPU/ONNX operations happen here in the dedicated thread context
            int result = feature_extractor_->run(image, pose);
            
            if (result == 0) {
                processing_successful = true;
                RCLCPP_DEBUG(this->get_logger(), "Successfully processed image at time %d.%09u",
                           stamp.sec, stamp.nanosec);
            } else {
                RCLCPP_WARN(this->get_logger(), "Visual odometry processing failed with code %d", result);
            }
            
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Processing exception: %s", e.what());
        }
        
        // If processing failed, remove from processed set so it can be retried
        // (though this should be rare since we mark it before processing)
        if (!processing_successful) {
            std::lock_guard<std::mutex> lock(mutex_);
            processed_stamps_.erase(stamp);
            RCLCPP_WARN(this->get_logger(), "Removed failed image from processed set for potential retry");
        }
    }

    void cleanProcessedStamps(const builtin_interfaces::msg::Time& current_stamp)
    {
        // Keep only stamps from last 10 seconds to prevent memory growth
        double current_time = rclcpp::Time(current_stamp).seconds();
        auto it = processed_stamps_.begin();
        while (it != processed_stamps_.end()) {
            double stamp_time = rclcpp::Time(*it).seconds();
            if (current_time - stamp_time > 10.0) {
                it = processed_stamps_.erase(it);
            } else {
                ++it;
            }
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    
    try {
        auto node = std::make_shared<UnifiedVisualOdometryNode>();
        
        // Use MultiThreadedExecutor for parallel callback execution
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4); // 4 threads
        executor.add_node(node);
        
        RCLCPP_INFO(rclcpp::get_logger("main"), "Starting unified multi-threaded visual odometry node...");
        executor.spin();
        
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Node execution failed: %s", e.what());
        return 1;
    }
    
    rclcpp::shutdown();
    return 0;
}