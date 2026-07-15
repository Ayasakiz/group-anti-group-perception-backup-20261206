#include <ros/ros.h>
#include <sensor_msgs/image_encodings.h>
#include <geometry_msgs/Point.h>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <vector>
#include <string>
#include <mutex>
#include <thread>
#include <condition_variable>
#include <algorithm>
#include <cmath>
#include <memory>

// [新增] 用于发布框信息和接收开关指令
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int32.h>

// Custom messages & Service
#include <kcf_csrt_track_dual/YoloResult.h>
#include <kcf_csrt_track_dual/YoloDetection.h>
#include <kcf_csrt_track_dual/YoloDetect.h>

// 跟踪算法框架
#include <kcf_csrt_track_dual/tracker_base.hpp>
#include <kcf_csrt_track_dual/tracker_factory.hpp>

// 跟踪器状态机定义
enum class TrackerState {
    INITIALIZING,  // 初始化中：等待 YOLO 首次找到目标
    TRACKING,      // 跟踪中：CSRT + KF 正常运行
    LOST           // 跟丢：CSRT 失败，依赖 YOLO 找回或 KF 惯性滑行
};

struct SingleTracker {
    cv::Rect2d box;
    std::unique_ptr<kcf_csrt_track_dual::TrackerBase> tracker;
    // Nonlinear EKF state:
    // [x, y, log_w, log_h, vx, vy, v_log_w, v_log_h]
    cv::Mat ekf_state_;
    cv::Mat ekf_cov_;
    cv::Mat ekf_Q_;
    cv::Mat ekf_R_;
    cv::Mat ekf_I_;
    
    bool is_initialized;
    int missed_frames;
    std::string class_name;
    float confidence;

    SingleTracker() : is_initialized(false), missed_frames(0), confidence(0.0) {
        initKalmanFilter();
    }

    static inline float safeLog(float v) {
        return std::log(std::max(v, 1e-3f));
    }

    static inline float safeExp(float v) {
        return std::max(1e-3f, std::exp(v));
    }

    cv::Rect2d stateToBox(const cv::Mat& state) const {
        const float x = state.at<float>(0);
        const float y = state.at<float>(1);
        const float w = safeExp(state.at<float>(2));
        const float h = safeExp(state.at<float>(3));
        return cv::Rect2d(x, y, w, h);
    }

    void initKalmanFilter() {
        const int stateNum = 8;
        ekf_state_ = cv::Mat::zeros(stateNum, 1, CV_32F);
        ekf_cov_ = cv::Mat::eye(stateNum, stateNum, CV_32F);
        ekf_Q_ = cv::Mat::eye(stateNum, stateNum, CV_32F);
        ekf_R_ = cv::Mat::eye(4, 4, CV_32F);
        ekf_I_ = cv::Mat::eye(stateNum, stateNum, CV_32F);

        // 过程噪声（状态噪声）
        ekf_Q_.at<float>(0, 0) = 1e-2f;
        ekf_Q_.at<float>(1, 1) = 1e-2f;
        ekf_Q_.at<float>(2, 2) = 5e-3f;
        ekf_Q_.at<float>(3, 3) = 5e-3f;
        ekf_Q_.at<float>(4, 4) = 5e-2f;
        ekf_Q_.at<float>(5, 5) = 5e-2f;
        ekf_Q_.at<float>(6, 6) = 1e-3f;
        ekf_Q_.at<float>(7, 7) = 1e-3f;

        // 测量噪声（观测噪声）
        ekf_R_.at<float>(0, 0) = 1e-2f;
        ekf_R_.at<float>(1, 1) = 1e-2f;
        ekf_R_.at<float>(2, 2) = 2e-2f;
        ekf_R_.at<float>(3, 3) = 2e-2f;
    }
    
    void resetKalman(const cv::Rect2d& init_box) {
        ekf_state_.at<float>(0) = static_cast<float>(init_box.x);
        ekf_state_.at<float>(1) = static_cast<float>(init_box.y);
        ekf_state_.at<float>(2) = safeLog(static_cast<float>(init_box.width));
        ekf_state_.at<float>(3) = safeLog(static_cast<float>(init_box.height));
        ekf_state_.at<float>(4) = 0.0f;
        ekf_state_.at<float>(5) = 0.0f;
        ekf_state_.at<float>(6) = 0.0f;
        ekf_state_.at<float>(7) = 0.0f;
        ekf_cov_ = cv::Mat::eye(8, 8, CV_32F);
    }

    cv::Rect2d predictKF(double dt) {
        // Nonlinear process model (in log-size domain):
        // x += vx*dt, y += vy*dt, log_w += v_log_w*dt, log_h += v_log_h*dt
        ekf_state_.at<float>(0) += ekf_state_.at<float>(4) * static_cast<float>(dt);
        ekf_state_.at<float>(1) += ekf_state_.at<float>(5) * static_cast<float>(dt);
        ekf_state_.at<float>(2) += ekf_state_.at<float>(6) * static_cast<float>(dt);
        ekf_state_.at<float>(3) += ekf_state_.at<float>(7) * static_cast<float>(dt);

        cv::Mat F = cv::Mat::eye(8, 8, CV_32F);
        F.at<float>(0, 4) = static_cast<float>(dt);
        F.at<float>(1, 5) = static_cast<float>(dt);
        F.at<float>(2, 6) = static_cast<float>(dt);
        F.at<float>(3, 7) = static_cast<float>(dt);

        ekf_cov_ = F * ekf_cov_ * F.t() + ekf_Q_;
        return stateToBox(ekf_state_);
    }

    cv::Rect2d correctKF(const cv::Rect2d& meas_box) {
        cv::Mat z = (cv::Mat_<float>(4, 1)
            << static_cast<float>(meas_box.x),
               static_cast<float>(meas_box.y),
               std::max(1e-3f, static_cast<float>(meas_box.width)),
               std::max(1e-3f, static_cast<float>(meas_box.height)));

        // Nonlinear measurement model h(x): [x, y, exp(log_w), exp(log_h)]
        const float ew = safeExp(ekf_state_.at<float>(2));
        const float eh = safeExp(ekf_state_.at<float>(3));
        cv::Mat h = (cv::Mat_<float>(4, 1)
            << ekf_state_.at<float>(0),
               ekf_state_.at<float>(1),
               ew,
               eh);

        cv::Mat H = cv::Mat::zeros(4, 8, CV_32F);
        H.at<float>(0, 0) = 1.0f;
        H.at<float>(1, 1) = 1.0f;
        H.at<float>(2, 2) = ew;  // d(exp(log_w))/d(log_w)
        H.at<float>(3, 3) = eh;  // d(exp(log_h))/d(log_h)

        cv::Mat y = z - h;
        cv::Mat S = H * ekf_cov_ * H.t() + ekf_R_;
        cv::Mat K = ekf_cov_ * H.t() * S.inv(cv::DECOMP_SVD);

        ekf_state_ = ekf_state_ + K * y;
        ekf_cov_ = (ekf_I_ - K * H) * ekf_cov_;

        return stateToBox(ekf_state_);
    }
};

struct CropContext {
    cv::Rect crop_rect;
    double scale;
    bool active;

    CropContext() : scale(1.0), active(false) {}

    cv::Rect2d toCropLocal(const cv::Rect2d& box) const {
        if (!active) return box;
        return cv::Rect2d(
            (box.x - crop_rect.x) * scale,
            (box.y - crop_rect.y) * scale,
            box.width * scale,
            box.height * scale
        );
    }

    cv::Rect2d toGlobal(const cv::Rect2d& box) const {
        if (!active) return box;
        return cv::Rect2d(
            box.x / scale + crop_rect.x,
            box.y / scale + crop_rect.y,
            box.width / scale,
            box.height / scale
        );
    }
};

class CppTrackerNode {
public:
    CppTrackerNode() : processing_frame_count_(0), is_enabled_(true) { // 默认 enable 为 true，但在 launch 中可改
        ros::NodeHandle pnh("~");
        
        // [新增] 读取初始使能状态
        pnh.param<bool>("initial_enable", is_enabled_, true);
        pnh.param<bool>("initial_detection_enable", detection_enabled_, true);
        pnh.param<std::string>("detection_enable_topic", detection_enable_topic_,
                               "/control/detection_enable");

        pnh.param<bool>("use_kalman_filter", use_kalman_filter_, true);
        pnh.param<bool>("use_kf_predict",   use_kf_predict_,   true);
        pnh.param<std::string>("tracker_type", tracker_type_, "csrt");
        pnh.param<int>("processing_width", processing_width_, 640);
        pnh.param<bool>("view_image", view_image_, true);
        pnh.param<bool>("publish_result_image", publish_result_image_, true);
        pnh.param<std::string>("result_image_topic", result_image_topic_, "result_image");
        pnh.param<std::string>("tracking_fps_topic", tracking_fps_topic_, "tracking_fps");
        pnh.param<std::string>("active_route_topic", active_route_topic_,
                               "/control/active_camera_type");
        pnh.param<float>("detection_overlay_max_area_ratio",
                         detection_overlay_max_area_ratio_, 0.65f);
        pnh.param<float>("detection_overlay_max_aspect_ratio",
                         detection_overlay_max_aspect_ratio_, 12.0f);
        pnh.param<float>("detection_overlay_max_width_ratio",
                         detection_overlay_max_width_ratio_, 0.95f);
        pnh.param<float>("detection_overlay_max_height_ratio",
                         detection_overlay_max_height_ratio_, 0.95f);
        pnh.param<bool>("use_gray", use_gray_, true);
        pnh.param<int>("detect_interval", detect_interval_, 30);
        pnh.param<int>("stable_track_frames_threshold", stable_track_frames_threshold_, 10);
        pnh.param<int>("warmup_real_error_frames", warmup_real_error_frames_, 0);
        pnh.param<bool>("publish_error_in_warmup", publish_error_in_warmup_, false);
        pnh.param<int>("yolo_fast_calibration_frames", yolo_fast_calibration_frames_, 12);
        pnh.param<int>("yolo_reinit_cooldown_frames", yolo_reinit_cooldown_frames_, 8);
        pnh.param<float>("error_lpf_alpha", error_lpf_alpha_, 0.25f);
        pnh.param<float>("max_error_step_per_frame", max_error_step_per_frame_, 40.0f);
        pnh.param<float>("iou_threshold", iou_threshold_, 0.5f);
        pnh.param<bool>("enable_diou_fallback", enable_diou_fallback_, true);
        pnh.param<float>("diou_threshold_track", diou_threshold_track_, -0.15f);
        pnh.param<float>("diou_threshold_lost",  diou_threshold_lost_,  -0.30f);
        pnh.param<float>("yolo_soft_correction_iou_threshold",
                         yolo_soft_correction_iou_threshold_, 0.45f);
        pnh.param<float>("yolo_calibration_blend_alpha",
                         yolo_calibration_blend_alpha_, 0.25f);
        // LOST 状态找回条件（基于参考框大小的相对容差 r）
        pnh.param<float>("lost_search_r_initial", lost_search_r_initial_, 0.8f);
        pnh.param<float>("lost_search_r_increment", lost_search_r_increment_, 0.1f);
        pnh.param<float>("lost_search_r_max", lost_search_r_max_, 2.0f);
        pnh.param<int>("max_lost_search_frames", max_lost_search_frames_, 30);
        // 连续 N 次 YOLO 校准均未匹配到目标时，主动判定 LOST（防 CSRT 静默漂移）
        pnh.param<int>("max_missed_calibrations", max_missed_calibrations_, 10);
        // 最大无检测校正帧数：TRACKING 状态下若连续这么多帧未得到 YOLO 确认，强制重检（0=禁用）
        pnh.param<int>("max_frames_without_detection", max_frames_without_detection_, 0);
        pnh.param<std::string>("init_strategy", init_strategy_, "confidence"); // [新增]
        pnh.param<int>("init_confirm_frames", init_confirm_frames_, 3);
        pnh.param<float>("init_assoc_iou_th", init_assoc_iou_th_, 0.05f);
        pnh.param<float>("init_assoc_diou_th", init_assoc_diou_th_, -0.20f);
        pnh.param<int>("init_candidate_max_missed", init_candidate_max_missed_, 0);
        pnh.param<float>("init_candidate_blend_alpha", init_candidate_blend_alpha_, 0.60f);
        init_confirm_frames_ = std::max(1, init_confirm_frames_);
        init_candidate_max_missed_ = std::max(0, init_candidate_max_missed_);
        init_candidate_blend_alpha_ = std::max(0.0f, std::min(1.0f, init_candidate_blend_alpha_));

        // ROI Crop + 自适应缩放：基于预测位置裁剪子图跟踪，大目标自动缩放到固定分辨率
        pnh.param<bool>("enable_crop_track", enable_crop_track_, true);
        pnh.param<float>("crop_search_ratio", crop_search_ratio_, 2.5f);
        pnh.param<int>("crop_min_size", crop_min_size_, 128);
        pnh.param<int>("tracker_input_size", tracker_input_size_, 256);
        pnh.param<bool>("adaptive_crop", adaptive_crop_, true);
        pnh.param<float>("crop_small_target_size", crop_small_target_size_, 24.0f);
        pnh.param<float>("crop_large_target_size", crop_large_target_size_, 96.0f);
        pnh.param<float>("crop_small_target_ratio_boost", crop_small_target_ratio_boost_, 1.35f);
        pnh.param<float>("crop_large_target_ratio_shrink", crop_large_target_ratio_shrink_, 0.65f);
        pnh.param<float>("crop_motion_margin_gain", crop_motion_margin_gain_, 2.0f);
        pnh.param<float>("crop_uncertainty_margin_gain", crop_uncertainty_margin_gain_, 0.5f);
        pnh.param<float>("crop_direction_bias", crop_direction_bias_, 0.35f);
        pnh.param<int>("crop_max_size", crop_max_size_, 0);
        pnh.param<float>("crop_scale_size_trust", crop_scale_size_trust_, 0.3f);
        pnh.param<float>("max_box_scale_change_per_frame", max_box_scale_change_per_frame_, 0.08f);

        // 伺服运动导致图像平面平移时，用上一帧发布的脱靶量（与 error_topic 同量纲）补偿跟踪搜索与 YOLO 参考框
        pnh.param<bool>("servo_search_compensation_enable", servo_search_compensation_enable_, false);
        pnh.param<float>("servo_search_compensation_kx", servo_search_compensation_kx_, 0.0f);
        pnh.param<float>("servo_search_compensation_ky", servo_search_compensation_ky_, 0.0f);
        
        std::string error_topic;
        pnh.param<std::string>("error_topic", error_topic, "/gimbal/target_error");

        std::string input_topic;
        pnh.param<std::string>("input_image_topic", input_topic, "/camera0/camera_node/image_raw");

        // [新增] 自动推断长短焦：camera1 或 tele 为长焦(1)，否则为短焦(0)
        int default_type = 0;
        if (input_topic.find("camera1") != std::string::npos || input_topic.find("tele") != std::string::npos) {
            default_type = 1;
        }
        pnh.param<int>("camera_type", camera_type_, default_type);
        ROS_INFO("Camera Type: %d (0=Short, 1=Long)", camera_type_);

        frames_since_last_successful_calibration_ = 0;

        image_sub_ = nh_.subscribe(input_topic, 1, &CppTrackerNode::imageCallback, this);
        
        detect_client_ = nh_.serviceClient<kcf_csrt_track_dual::YoloDetect>("/yolo/detect_on_demand");
        
        error_pub_ = nh_.advertise<geometry_msgs::Point>(error_topic, 10);
        detections_pub_ = nh_.advertise<kcf_csrt_track_dual::YoloResult>("/tracking_output_boxes", 10);
        tracking_fps_pub_ = nh_.advertise<std_msgs::Float32>(tracking_fps_topic_, 1);

        // [新增] 发布当前跟踪框，供 Manager 决策
        box_info_pub_ = nh_.advertise<std_msgs::Float32MultiArray>("tracking_rect", 10);
        
        // [新增] 接收开启/关闭指令
        enable_sub_ = nh_.subscribe("enable", 1, &CppTrackerNode::enableCallback, this);
        detection_enable_sub_ = nh_.subscribe(
            detection_enable_topic_, 1, &CppTrackerNode::detectionEnableCallback, this);
        active_route_sub_ = nh_.subscribe(
            active_route_topic_, 1, &CppTrackerNode::activeRouteCallback, this);
        // 云台归中指令发布（dimianzhan_gimbal_control 订阅 /gimbal/home 执行归中）
        gimbal_home_pub_ = nh_.advertise<std_msgs::Empty>("/gimbal/home", 1, true);
        sendGimbalHome();

        if (publish_result_image_) {
            result_image_pub_ = nh_.advertise<sensor_msgs::Image>(result_image_topic_, 1);
        }
        
        publish_thread_ = std::thread(&CppTrackerNode::publishThreadFunc, this);

        // 订阅 MobileNet 分类结果，用于守护 LOST 状态切换
        pnh.param<bool>("use_mobilenet", use_mobilenet_, false);
        if (use_mobilenet_) {
            std::string mobilenet_topic;
            pnh.param<std::string>("mobilenet_result_topic", mobilenet_topic, "/drone_classifier/result");
            mobilenet_sub_ = nh_.subscribe(mobilenet_topic, 1, &CppTrackerNode::mobilenetCallback, this);
            roi_image_pub_ = nh_.advertise<sensor_msgs::Image>("tracking_roi_image", 1);
            ROS_INFO("MobileNet guard: ENABLED, topic: %s", mobilenet_topic.c_str());
        } else {
            ROS_INFO("MobileNet guard: DISABLED");
        }

        ROS_INFO("Crop Tracking: %s (ratio=%.1f, min_size=%d, tracker_input=%d)",
                 enable_crop_track_ ? "ON" : "OFF", crop_search_ratio_, crop_min_size_, tracker_input_size_);
        ROS_INFO("Adaptive Crop: %s (small<=%.1fpx x%.2f, large>=%.1fpx x%.2f, motion_gain=%.2f, uncertainty_gain=%.2f, bias=%.2f, max_size=%d)",
                 adaptive_crop_ ? "ON" : "OFF",
                 crop_small_target_size_, crop_small_target_ratio_boost_,
                 crop_large_target_size_, crop_large_target_ratio_shrink_,
                 crop_motion_margin_gain_, crop_uncertainty_margin_gain_,
                 crop_direction_bias_, crop_max_size_);

        pnh.param<bool> ("use_fixed_rate_publish", use_fixed_rate_publish_, false);
        pnh.param<float>("fixed_publish_rate",     fixed_publish_rate_,     30.0f);
        if (use_fixed_rate_publish_) {
            error_pub_timer_ = nh_.createTimer(
                ros::Duration(1.0 / fixed_publish_rate_),
                &CppTrackerNode::errorPublishTimerCallback, this);
            ROS_INFO("Fixed-rate error publish: ENABLED (%.1f Hz)", fixed_publish_rate_);
        } else {
            ROS_INFO("Fixed-rate error publish: DISABLED (publish per frame)");
        }
        ROS_INFO("SINGLE Tracker Initialized. Mode: %s", is_enabled_ ? "ACTIVE" : "STANDBY");
        ROS_INFO("Detection Gate: %s (topic: %s)",
                 detection_enabled_ ? "ENABLED" : "DISABLED", detection_enable_topic_.c_str());
        ROS_INFO("Target Error Topic: %s", error_topic.c_str());
    }

    ~CppTrackerNode() {
        {
            std::lock_guard<std::mutex> lock(publish_mutex_);
            stop_publish_thread_ = true;
        }
        publish_cv_.notify_one();
        if (publish_thread_.joinable()) publish_thread_.join();

        if (view_image_) {
            try { cv::destroyAllWindows(); } catch(...) {}
        }
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber image_sub_;
    ros::Subscriber enable_sub_; // [新增]
    ros::Subscriber detection_enable_sub_;
    ros::Subscriber active_route_sub_;
    ros::ServiceClient detect_client_; 
    ros::Publisher error_pub_;
    ros::Publisher detections_pub_;
    ros::Publisher tracking_fps_pub_;
    ros::Publisher box_info_pub_; // [新增]
    ros::Publisher gimbal_home_pub_; // 云台归中指令
    ros::Publisher result_image_pub_;
    ros::Publisher roi_image_pub_; // 跟踪 ROI 裁剪图像，供 MobileNet 分类

    std::string tracker_type_;
    int processing_width_;
    int camera_type_;
    bool view_image_;
    bool use_gray_;
    int detect_interval_;
    int stable_track_frames_threshold_;
    int warmup_real_error_frames_;
    bool publish_error_in_warmup_;
    int yolo_fast_calibration_frames_;
    int yolo_reinit_cooldown_frames_;
    float error_lpf_alpha_;
    float max_error_step_per_frame_;
    float iou_threshold_;
    bool enable_diou_fallback_;
    float diou_threshold_track_;
    float diou_threshold_lost_;
    float yolo_soft_correction_iou_threshold_;
    float yolo_calibration_blend_alpha_;
    float lost_search_r_initial_;
    float lost_search_r_increment_;
    float lost_search_r_max_;
    float lost_search_r_ = 0.0f;
    int max_lost_search_frames_;
    int max_missed_calibrations_;
    int max_frames_without_detection_;
    int frames_since_last_successful_calibration_;
    std::string init_strategy_;
    int init_confirm_frames_;
    float init_assoc_iou_th_;
    float init_assoc_diou_th_;
    int init_candidate_max_missed_;
    float init_candidate_blend_alpha_;
    bool servo_search_compensation_enable_;
    float servo_search_compensation_kx_;
    float servo_search_compensation_ky_;
    float last_published_cmd_x_ = 0.0f;
    float last_published_cmd_y_ = 0.0f;
    bool use_fixed_rate_publish_ = false;
    float fixed_publish_rate_    = 30.0f;
    ros::Timer error_pub_timer_;
    float cached_error_x_        = 0.0f;
    float cached_error_y_        = 0.0f;
    bool has_valid_cached_error_  = false;
    bool use_kalman_filter_;
    bool use_kf_predict_;
    bool publish_result_image_;
    std::string result_image_topic_;
    std::string tracking_fps_topic_;
    std::string active_route_topic_;
    bool enable_crop_track_;
    float crop_search_ratio_;
    int crop_min_size_;
    int tracker_input_size_;
    bool adaptive_crop_;
    float crop_small_target_size_;
    float crop_large_target_size_;
    float crop_small_target_ratio_boost_;
    float crop_large_target_ratio_shrink_;
    float crop_motion_margin_gain_;
    float crop_uncertainty_margin_gain_;
    float crop_direction_bias_;
    int crop_max_size_;
    
    bool is_enabled_;
    bool detection_enabled_ = true;
    int active_route_camera_type_ = 0;
    bool active_route_valid_ = false;
    float detection_overlay_max_area_ratio_ = 0.65f;
    float detection_overlay_max_aspect_ratio_ = 12.0f;
    float detection_overlay_max_width_ratio_ = 0.95f;
    float detection_overlay_max_height_ratio_ = 0.95f;
    std::string detection_enable_topic_;
    TrackerState current_state_ = TrackerState::INITIALIZING; // 状态机当前状态

    // MobileNet 二分类守护：true=drone，false=non_drone
    // 默认 true：未收到消息时保守处理，不因 mobilenet 未启动而误触发 LOST
    bool use_mobilenet_ = false;
    bool mobilenet_is_drone_ = true;
    ros::Subscriber mobilenet_sub_;

    cv::Mat img_buffer_, gray_buffer_;
    double last_time_ = 0;
    long long processing_frame_count_ = 0;
    long long tracking_fps_window_frames_ = 0;
    double tracking_fps_window_start_ = 0.0;
    float tracking_fps_value_ = 0.0f;
    bool has_prev_tracker_center_ = false;
    int continuous_stable_frames_ = 0;
    int consecutive_missed_calibrations_ = 0; // TRACKING 状态下连续 YOLO 校准失败次数
    double prev_tracker_center_x_ = 0.0;
    double prev_tracker_center_y_ = 0.0;
    double last_track_motion_x_ = 0.0;
    double last_track_motion_y_ = 0.0;
    SingleTracker single_tracker_;

    // 上一次 YOLO 成功确认的框（原始图像坐标系），用于校准失败时作为备选参考
    cv::Rect2d last_yolo_confirmed_box_;
    bool has_yolo_confirmed_box_ = false;
    // INITIALIZING 阶段候选框缓存：需连续多帧通过关联门控才允许真正初始化
    cv::Rect2d init_candidate_box_;
    float init_candidate_conf_ = 0.0f;
    int init_candidate_streak_ = 0;
    int init_candidate_missed_ = 0;
    bool has_init_candidate_ = false;
    // 跟踪生存时间（仅在 INITIALIZING/LOST 成功恢复后清零，不因周期 YOLO 校准重置）
    int tracking_lifetime_frames_ = 0;
    // 距上次任何 reinit 的帧数，用于 reinit 冷却，防止初始化期反复重置
    int frames_since_last_reinit_ = 0;
    bool has_filtered_error_ = false;
    float filtered_error_x_ = 0.0f;
    float filtered_error_y_ = 0.0f;

    // Crop scale 补偿：记住上帧 crop scale，用于补偿 CSRT 因 crop 分辨率变化导致的尺寸漂移
    double prev_crop_scale_ = 0.0;
    float crop_scale_size_trust_;
    float max_box_scale_change_per_frame_;

    // 异步图像发布（mailbox 模式：callback 仅提交最新帧，发布线程负责深拷贝/画框/imshow/publish）
    struct PendingVisualFrame {
        cv::Mat base_img;                          // bgr8: msg 数据的浅拷贝视图；rgb8: 转换后的独立副本
        sensor_msgs::ImageConstPtr msg_keep_alive; // 持有 shared_ptr，防止 msg 数据被提前释放
        std_msgs::Header header;
        bool draw_detections = false;
        std::vector<cv::Rect> detection_boxes;
        bool should_draw = false;
        cv::Rect2d draw_box;
        cv::Scalar draw_color;
        std::string state_str;
    };

    std::thread publish_thread_;
    std::mutex publish_mutex_;
    std::condition_variable publish_cv_;
    PendingVisualFrame pending_frame_;
    bool has_pending_frame_ = false;
    bool stop_publish_thread_ = false;

    // 发布线程：等待 callback 提交帧，异步完成深拷贝/画框/imshow/image_transport 发布
    // mailbox 模式：始终处理最新帧，若发布速度跟不上则丢弃中间帧
    void publishThreadFunc() {
        while (true) {
            PendingVisualFrame pf;

            {
                std::unique_lock<std::mutex> lock(publish_mutex_);
                publish_cv_.wait(lock, [this] {
                    return has_pending_frame_ || stop_publish_thread_;
                });
                if (stop_publish_thread_) break;
                pf = std::move(pending_frame_);
                has_pending_frame_ = false;
            }

            if (pf.base_img.empty()) continue;

            // 深拷贝：base_img 可能是 msg 数据的浅视图，copyTo 产生独立缓冲区后再画图
            cv::Mat visual_img;
            pf.base_img.copyTo(visual_img);

            if (pf.draw_detections) {
                for (const auto& rect : pf.detection_boxes) {
                    cv::rectangle(visual_img, rect, cv::Scalar(0, 200, 255), 2);
                }
                cv::putText(visual_img, "Detections", cv::Point(16, 28),
                            cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 200, 255), 2);
            }

            // 画框与状态文字
            if (pf.should_draw) {
                cv::rectangle(visual_img, pf.draw_box, pf.draw_color, 3);
                cv::putText(visual_img, pf.state_str,
                cv::Point(pf.draw_box.x, pf.draw_box.y - 10),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, pf.draw_color, 2);
                // 自动获取当前显示图像的宽高
                int img_w = visual_img.cols;
                int img_h = visual_img.rows;
                int cx = img_w / 2;
                int cy = img_h / 2;

                // 十字丝：水平线 + 竖直线
                cv::line(visual_img, cv::Point(cx - 10, cy), cv::Point(cx + 10, cy),
                         cv::Scalar(0, 0, 255), 2, cv::LINE_8);
                cv::line(visual_img, cv::Point(cx, cy - 10), cv::Point(cx, cy + 10),
                         cv::Scalar(0, 0, 255), 2, cv::LINE_8);
                            
            }

            if (view_image_) {
                try {
                    cv::namedWindow("Single Tracker KF", cv::WINDOW_NORMAL);
                    cv::imshow("Single Tracker KF", visual_img);
                    cv::waitKey(1);
                } catch (...) {}
            }

            if (publish_result_image_ && result_image_pub_.getNumSubscribers() > 0) {
                sensor_msgs::ImagePtr out_msg(new sensor_msgs::Image);
                out_msg->header   = pf.header;
                out_msg->height   = visual_img.rows;
                out_msg->width    = visual_img.cols;
                out_msg->encoding = "bgr8";
                out_msg->step     = visual_img.cols * 3;
                size_t data_size  = out_msg->step * out_msg->height;
                out_msg->data.resize(data_size);
                memcpy(out_msg->data.data(), visual_img.data, data_size);
                result_image_pub_.publish(out_msg);
            }
        }
    }

    /// 发布云台归中指令：向 /gimbal/home 发送 Empty，由 gimbal 控制节点执行归中
    void sendGimbalHome() {
        std_msgs::Empty msg;
        gimbal_home_pub_.publish(msg);
        ROS_INFO("Gimbal home command sent.");
    }

    // MobileNet 分类结果回调：1=drone，0=non_drone
    void mobilenetCallback(const std_msgs::Int32::ConstPtr& msg) {
        if (use_mobilenet_) {
            mobilenet_is_drone_ = (msg->data == 1);
        }
    }

    // 固定频率脱靶量发布回调：以 fixed_publish_rate_ Hz 发布缓存的误差值
    void errorPublishTimerCallback(const ros::TimerEvent&) {
        if (!is_enabled_) return;
        geometry_msgs::Point err_msg;
        if (has_valid_cached_error_) {
            err_msg.x = cached_error_x_;
            err_msg.y = cached_error_y_;
        } else {
            err_msg.x = 0.0f;
            err_msg.y = 0.0f;
        }
        err_msg.z = static_cast<float>(camera_type_);
        last_published_cmd_x_ = err_msg.x;
        last_published_cmd_y_ = err_msg.y;
        error_pub_.publish(err_msg);
    }

    // [新增] 启用/禁用回调
    void enableCallback(const std_msgs::Bool::ConstPtr& msg) {
        bool new_state = msg->data;
        if (new_state && !is_enabled_) {
            ROS_INFO(">>> Tracker WAKING UP (Search Target) <<<");
            current_state_ = TrackerState::INITIALIZING;
            single_tracker_.is_initialized = false;
            has_prev_tracker_center_ = false;
            last_track_motion_x_ = 0.0;
            last_track_motion_y_ = 0.0;
            has_yolo_confirmed_box_ = false;
            continuous_stable_frames_ = 0;
            consecutive_missed_calibrations_ = 0;
            frames_since_last_successful_calibration_ = 0;
            tracking_lifetime_frames_ = 0;
            frames_since_last_reinit_ = 0;
            has_filtered_error_ = false;
            prev_crop_scale_ = 0.0;
            resetInitCandidate();
            last_time_ = 0;
            last_published_cmd_x_ = 0.0f;
            last_published_cmd_y_ = 0.0f;
        } else if (!new_state && is_enabled_) {
            ROS_INFO("<<< Tracker GOING TO SLEEP <<<");
            current_state_ = TrackerState::INITIALIZING;
            single_tracker_.is_initialized = false;
            has_prev_tracker_center_ = false;
            last_track_motion_x_ = 0.0;
            last_track_motion_y_ = 0.0;
            has_yolo_confirmed_box_ = false;
            continuous_stable_frames_ = 0;
            consecutive_missed_calibrations_ = 0;
            frames_since_last_successful_calibration_ = 0;
            tracking_lifetime_frames_ = 0;
            frames_since_last_reinit_ = 0;
            has_filtered_error_ = false;
            prev_crop_scale_ = 0.0;
            last_published_cmd_x_ = 0.0f;
            last_published_cmd_y_ = 0.0f;
            if (view_image_) {
                try { cv::destroyAllWindows(); } catch(...) {}
            }
            resetInitCandidate();
        }
        is_enabled_ = new_state;
    }

    void detectionEnableCallback(const std_msgs::Bool::ConstPtr& msg) {
        if (detection_enabled_ == msg->data) {
            return;
        }

        detection_enabled_ = msg->data;
        consecutive_missed_calibrations_ = 0;
        frames_since_last_successful_calibration_ = 0;

        if (detection_enabled_) {
            ROS_INFO("YOLO detection gate enabled.");
        } else {
            ROS_WARN("YOLO detection gate disabled. Tracker will stop calling the model.");
            resetInitCandidate();
        }
    }

    void activeRouteCallback(const std_msgs::Int32::ConstPtr& msg) {
        active_route_camera_type_ = msg->data;
        active_route_valid_ = true;
    }

    bool shouldDrawDetectionOverlayForThisRoute() const {
        return (!active_route_valid_) || (active_route_camera_type_ == camera_type_);
    }

    bool isDetectionBoxReasonable(const kcf_csrt_track_dual::YoloDetection& det,
                                  int img_w, int img_h) const {
        if (img_w <= 0 || img_h <= 0) return false;
        if (det.w <= 1 || det.h <= 1) return false;
        const float w = static_cast<float>(det.w);
        const float h = static_cast<float>(det.h);
        const float area_ratio = (w * h) / static_cast<float>(img_w * img_h);
        const float width_ratio = w / static_cast<float>(img_w);
        const float height_ratio = h / static_cast<float>(img_h);
        const float aspect_ratio = std::max(w / std::max(h, 1.0f), h / std::max(w, 1.0f));
        if (area_ratio > detection_overlay_max_area_ratio_) return false;
        if (width_ratio > detection_overlay_max_width_ratio_) return false;
        if (height_ratio > detection_overlay_max_height_ratio_) return false;
        if (aspect_ratio > detection_overlay_max_aspect_ratio_) return false;
        return true;
    }

    std::unique_ptr<kcf_csrt_track_dual::TrackerBase> createTracker() {
        ros::NodeHandle pnh("~");
        auto t = kcf_csrt_track_dual::TrackerFactory::create(tracker_type_, pnh);
        if (!t) {
            ROS_WARN("Unknown tracker type '%s', falling back to csrt", tracker_type_.c_str());
            t = kcf_csrt_track_dual::TrackerFactory::create("csrt", pnh);
        }
        return t;
    }

    // 【修改】增强版 ROI 清洗，防止 0x0 导致的 DFT 崩溃
    cv::Rect2d sanitizeROI(cv::Rect2d box, cv::Size size) {
        // 1. 确保左上角不越界
        if (box.x < 0) box.x = 0;
        if (box.y < 0) box.y = 0;
        
        // 2. 确保不超出右下边界
        if (box.x + box.width > size.width) box.width = size.width - box.x;
        if (box.y + box.height > size.height) box.height = size.height - box.y;
        
        // 3. 【关键修复】确保最小尺寸，防止 DFT 计算断言失败
        if (box.width < 2) box.width = 2;   // 至少给2个像素
        if (box.height < 2) box.height = 2; // 至少给2个像素

        // 4. 极端情况检查
        if (box.x >= size.width - 1) box.x = size.width - 3;
        if (box.y >= size.height - 1) box.y = size.height - 3;

        return box;
    }

    cv::Rect2d blendBoxes(const cv::Rect2d& current_box,
                          const cv::Rect2d& target_box) const {
        const double alpha = std::max(
            0.0, std::min(1.0, static_cast<double>(yolo_calibration_blend_alpha_)));
        return cv::Rect2d(
            current_box.x + (target_box.x - current_box.x) * alpha,
            current_box.y + (target_box.y - current_box.y) * alpha,
            current_box.width + (target_box.width - current_box.width) * alpha,
            current_box.height + (target_box.height - current_box.height) * alpha);
    }

    void updateLastYoloConfirmedBox(const cv::Rect2d& det_rect,
                                    double sx, double sy) {
        last_yolo_confirmed_box_.x      = det_rect.x      / sx;
        last_yolo_confirmed_box_.y      = det_rect.y      / sy;
        last_yolo_confirmed_box_.width  = det_rect.width  / sx;
        last_yolo_confirmed_box_.height = det_rect.height / sy;
        has_yolo_confirmed_box_ = true;
    }

    void resetInitCandidate() {
        has_init_candidate_ = false;
        init_candidate_box_ = cv::Rect2d();
        init_candidate_conf_ = 0.0f;
        init_candidate_streak_ = 0;
        init_candidate_missed_ = 0;
    }

    void resetMotionReference(const cv::Rect2d& box) {
        prev_tracker_center_x_ = box.x + box.width / 2.0;
        prev_tracker_center_y_ = box.y + box.height / 2.0;
        last_track_motion_x_ = 0.0;
        last_track_motion_y_ = 0.0;
        has_prev_tracker_center_ = true;
    }

    void applySoftYoloCalibration(const cv::Rect2d& det_rect, float det_conf,
                                  const cv::Mat& tracker_frame,
                                  double sx, double sy) {
        cv::Rect2d fused_box = blendBoxes(single_tracker_.box, det_rect);
        fused_box = sanitizeROI(fused_box, tracker_frame.size());
        if (use_kalman_filter_) {
            fused_box = sanitizeROI(single_tracker_.correctKF(fused_box), tracker_frame.size());
        }

        single_tracker_.box = fused_box;
        single_tracker_.confidence = det_conf;
        single_tracker_.missed_frames = 0;
        consecutive_missed_calibrations_ = 0;
        frames_since_last_successful_calibration_ = 0;
        lost_search_r_ = lost_search_r_initial_;
        updateLastYoloConfirmedBox(det_rect, sx, sy);
        resetMotionReference(fused_box);
        current_state_ = TrackerState::TRACKING;
    }

    // 伺服补偿：上一帧发布的脱靶量 × k → 原图坐标系下参考框应平移的量（像素）
    void servoCompensationOrig(double& dx_orig, double& dy_orig) const {
        dx_orig = 0.0;
        dy_orig = 0.0;
        if (!servo_search_compensation_enable_) return;
        dx_orig = static_cast<double>(servo_search_compensation_kx_) * static_cast<double>(last_published_cmd_x_);
        dy_orig = static_cast<double>(servo_search_compensation_ky_) * static_cast<double>(last_published_cmd_y_);
    }

    // 同上，换算到 processing 图像（跟踪器输入）像素
    void servoCompensationScaled(double sx, double sy, double& dx_scaled, double& dy_scaled) const {
        dx_scaled = 0.0;
        dy_scaled = 0.0;
        if (!servo_search_compensation_enable_) return;
        dx_scaled = static_cast<double>(servo_search_compensation_kx_) * static_cast<double>(last_published_cmd_x_) * sx;
        dy_scaled = static_cast<double>(servo_search_compensation_ky_) * static_cast<double>(last_published_cmd_y_) * sy;
    }

    double computeAdaptiveCropRatio(double target_long_side) const {
        const double base_ratio = std::max(1.0, static_cast<double>(crop_search_ratio_));
        if (!adaptive_crop_) return base_ratio;

        const double small_thresh = std::max(1.0, static_cast<double>(crop_small_target_size_));
        const double large_thresh = std::max(small_thresh + 1.0, static_cast<double>(crop_large_target_size_));
        const double small_factor = std::max(1.0, static_cast<double>(crop_small_target_ratio_boost_));
        const double large_factor = std::max(0.25, static_cast<double>(crop_large_target_ratio_shrink_));

        if (target_long_side <= small_thresh) return base_ratio * small_factor;
        if (target_long_side >= large_thresh) return base_ratio * large_factor;

        const double t = (target_long_side - small_thresh) / (large_thresh - small_thresh);
        const double factor = small_factor + t * (large_factor - small_factor);
        return base_ratio * factor;
    }

    double computeCropUncertainty() const {
        double uncertainty = 0.0;

        if (max_missed_calibrations_ > 0) {
            uncertainty = std::max(
                uncertainty,
                static_cast<double>(consecutive_missed_calibrations_) /
                static_cast<double>(max_missed_calibrations_));
        }

        if (max_frames_without_detection_ > 0) {
            uncertainty = std::max(
                uncertainty,
                static_cast<double>(frames_since_last_successful_calibration_) /
                static_cast<double>(max_frames_without_detection_));
        }

        if (tracking_lifetime_frames_ > 0 && tracking_lifetime_frames_ < stable_track_frames_threshold_) {
            uncertainty = std::max(uncertainty, 0.15);
        }

        return std::min(1.0, uncertainty);
    }

    CropContext computeCropContext(const cv::Rect2d& ref_box, const cv::Size& frame_size,
                                   double motion_dx = 0.0, double motion_dy = 0.0,
                                   double uncertainty = 0.0) const {
        CropContext ctx;
        if (!enable_crop_track_) return ctx;

        const double target_long_side = std::max(ref_box.width, ref_box.height);
        const double adaptive_ratio = computeAdaptiveCropRatio(target_long_side);
        const double uncertainty_term =
            std::max(0.0, static_cast<double>(crop_uncertainty_margin_gain_)) *
            std::max(0.0, std::min(1.0, uncertainty)) * target_long_side;
        const double motion_margin_x =
            std::max(0.0, static_cast<double>(crop_motion_margin_gain_)) * std::abs(motion_dx);
        const double motion_margin_y =
            std::max(0.0, static_cast<double>(crop_motion_margin_gain_)) * std::abs(motion_dy);

        double search_w = std::max(ref_box.width * adaptive_ratio, static_cast<double>(crop_min_size_));
        double search_h = std::max(ref_box.height * adaptive_ratio, static_cast<double>(crop_min_size_));
        search_w += motion_margin_x + uncertainty_term;
        search_h += motion_margin_y + uncertainty_term;

        if (crop_max_size_ > 0) {
            search_w = std::min(search_w, static_cast<double>(crop_max_size_));
            search_h = std::min(search_h, static_cast<double>(crop_max_size_));
        }

        const double bias_limit_x = search_w * 0.1;
        const double bias_limit_y = search_h * 0.1;
        const double bias_x = std::max(
            -bias_limit_x,
            std::min(bias_limit_x, static_cast<double>(crop_direction_bias_) * motion_dx));
        const double bias_y = std::max(
            -bias_limit_y,
            std::min(bias_limit_y, static_cast<double>(crop_direction_bias_) * motion_dy));

        double cx = ref_box.x + ref_box.width / 2.0 + bias_x;
        double cy = ref_box.y + ref_box.height / 2.0 + bias_y;

        int x = static_cast<int>(std::round(cx - search_w / 2.0));
        int y = static_cast<int>(std::round(cy - search_h / 2.0));
        int w = static_cast<int>(std::round(search_w));
        int h = static_cast<int>(std::round(search_h));

        if (x < 0) { w += x; x = 0; }
        if (y < 0) { h += y; y = 0; }
        if (x + w > frame_size.width) w = frame_size.width - x;
        if (y + h > frame_size.height) h = frame_size.height - y;

        // 靠近边缘时允许使用缩小后的裁剪窗，避免直接退回全图跟踪。
        if (w < 2 || h < 2) return ctx;

        ctx.crop_rect = cv::Rect(x, y, w, h);

        int max_dim = std::max(w, h);
        ctx.scale = (max_dim > tracker_input_size_)
            ? static_cast<double>(tracker_input_size_) / max_dim
            : 1.0;

        ctx.active = true;
        return ctx;
    }

    cv::Mat getCroppedFrame(const cv::Mat& frame, const CropContext& ctx) const {
        if (!ctx.active) return frame;

        cv::Mat crop = frame(ctx.crop_rect);
        if (ctx.scale < 1.0 - 1e-6) {
            cv::Mat scaled;
            cv::resize(crop, scaled, cv::Size(), ctx.scale, ctx.scale, cv::INTER_LINEAR);
            return scaled;
        }
        return crop.clone();
    }

    // [新增] 计算 IoU
    double calculateIoU(const cv::Rect2d& box1, const cv::Rect2d& box2) {
        double x1 = std::max(box1.x, box2.x);
        double y1 = std::max(box1.y, box2.y);
        double x2 = std::min(box1.x + box1.width, box2.x + box2.width);
        double y2 = std::min(box1.y + box1.height, box2.y + box2.height);

        if (x1 >= x2 || y1 >= y2) return 0.0;

        double intersection_area = (x2 - x1) * (y2 - y1);
        double box1_area = box1.width * box1.height;
        double box2_area = box2.width * box2.height;
        
        double union_area = box1_area + box2_area - intersection_area;
        if (union_area <= 0) return 0.0;

        return intersection_area / union_area;
    }

    // [新增] 计算 DIOU：在 IoU 基础上引入中心点距离惩罚
    double calculateDIoU(const cv::Rect2d& box1, const cv::Rect2d& box2) {
        const double iou = calculateIoU(box1, box2);

        const double cx1 = box1.x + box1.width / 2.0;
        const double cy1 = box1.y + box1.height / 2.0;
        const double cx2 = box2.x + box2.width / 2.0;
        const double cy2 = box2.y + box2.height / 2.0;
        const double rho2 = (cx1 - cx2) * (cx1 - cx2) + (cy1 - cy2) * (cy1 - cy2);

        const double ex1 = std::min(box1.x, box2.x);
        const double ey1 = std::min(box1.y, box2.y);
        const double ex2 = std::max(box1.x + box1.width, box2.x + box2.width);
        const double ey2 = std::max(box1.y + box1.height, box2.y + box2.height);
        const double c2 = (ex2 - ex1) * (ex2 - ex1) + (ey2 - ey1) * (ey2 - ey1);

        if (c2 <= 1e-9) return iou;
        return iou - rho2 / c2;
    }

    // 【新增】检查 ROI 是否有效，用于跳过跟踪
    bool isValidBox(const cv::Rect2d& box) {
        return (box.width >= 2 && box.height >= 2 && box.width <= 800 && box.height <= 800);
    }

    // 公共辅助：用一个合法的检测框重新初始化跟踪器和卡尔曼，成功后切换至 INITIALIZED 状态
    bool reinitTrackerFromDetection(const cv::Rect2d& det_rect, float det_conf,
                                     const cv::Mat& tracker_frame,
                                     double sx = 1.0, double sy = 1.0,
                                     bool reset_tracking_lifetime = false) {
        single_tracker_.box = det_rect;
        single_tracker_.tracker = createTracker();
        if (!single_tracker_.tracker) return false;
        try {
            if (enable_crop_track_) {
                CropContext crop_ctx = computeCropContext(det_rect, tracker_frame.size());
                cv::Mat init_img = getCroppedFrame(tracker_frame, crop_ctx);
                cv::Rect2d local_rect = crop_ctx.toCropLocal(det_rect);
                local_rect = sanitizeROI(local_rect, init_img.size());
                single_tracker_.tracker->init(init_img, local_rect);
            } else {
                single_tracker_.tracker->init(tracker_frame, det_rect);
            }
            single_tracker_.resetKalman(det_rect);
            single_tracker_.is_initialized = true;
            single_tracker_.confidence = det_conf;
            single_tracker_.missed_frames = 0;
            consecutive_missed_calibrations_ = 0;
            frames_since_last_successful_calibration_ = 0;
            lost_search_r_ = lost_search_r_initial_;
            prev_tracker_center_x_ = det_rect.x + det_rect.width / 2.0;
            prev_tracker_center_y_ = det_rect.y + det_rect.height / 2.0;
            last_track_motion_x_ = 0.0;
            last_track_motion_y_ = 0.0;
            has_prev_tracker_center_ = true;
            frames_since_last_reinit_ = 0;
            if (reset_tracking_lifetime) {
                tracking_lifetime_frames_ = 0;
            }
            has_filtered_error_ = false;
            prev_crop_scale_ = 0.0;
            resetInitCandidate();

            updateLastYoloConfirmedBox(det_rect, sx, sy);

            current_state_ = TrackerState::TRACKING;
            ROS_INFO("YOLO Success! State -> TRACKING.");
            return true;
        } catch (cv::Exception& e) {
            ROS_ERROR("Tracker Init Error: %s", e.what());
            current_state_ = TrackerState::INITIALIZING;
            single_tracker_.is_initialized = false;
            resetInitCandidate();
            return false;
        }
    }

    // 底层帮助：调用 YOLO 服务并返回全部原始检测结果
    bool getRawDetections(const sensor_msgs::ImageConstPtr& msg,
                          std::vector<kcf_csrt_track_dual::YoloDetection>& out) {
        out.clear();
        if (!detection_enabled_) {
            return false;
        }
        kcf_csrt_track_dual::YoloDetect srv;
        srv.request.image_input = *msg;
        if (detect_client_.call(srv)) {
            out = srv.response.result.detections;
            return !out.empty();
        }
        ROS_WARN_THROTTLE(1, "Failed to call YOLO service.");
        return false;
    }

    // 统一的检测并重初始化函数
    // is_initializing=true  → INITIALIZING 状态：候选框连续确认后再初始化
    // is_initializing=false → LOST 状态：按参考框的距离、面积、IoU 约束匹配
    void tryDetectAndReinit(const sensor_msgs::ImageConstPtr& msg,
                             double sx, double sy, const cv::Mat& tracker_frame,
                             bool is_initializing) {
        if (!detection_enabled_) {
            if (is_initializing && has_init_candidate_) {
                resetInitCandidate();
            }
            return;
        }

        if (is_initializing) {
            std::vector<kcf_csrt_track_dual::YoloDetection> detections;
            if (!getRawDetections(msg, detections)) {
                if (has_init_candidate_) {
                    init_candidate_missed_++;
                    if (init_candidate_missed_ > init_candidate_max_missed_) {
                        ROS_INFO("INIT candidate expired after %d missed frames, reset.",
                                 init_candidate_missed_);
                        resetInitCandidate();
                    }
                }
                return;
            }

            int best_idx = -1;
            double best_iou = -1.0;
            double best_diou = -2.0;

            if (has_init_candidate_) {
                // 已有候选：优先按 IoU 关联，IoU 失败再用 DIOU 兜底
                for (size_t i = 0; i < detections.size(); ++i) {
                    cv::Rect2d det_rect_scaled(detections[i].x * sx, detections[i].y * sy,
                                               detections[i].w * sx, detections[i].h * sy);
                    det_rect_scaled = sanitizeROI(det_rect_scaled, tracker_frame.size());
                    if (!isValidBox(det_rect_scaled)) continue;

                    cv::Rect2d det_rect_orig(detections[i].x, detections[i].y,
                                             detections[i].w, detections[i].h);
                    const double iou = calculateIoU(init_candidate_box_, det_rect_orig);
                    const double diou = calculateDIoU(init_candidate_box_, det_rect_orig);
                    bool matched = (iou >= init_assoc_iou_th_);
                    if (!matched && enable_diou_fallback_) {
                        matched = (diou >= init_assoc_diou_th_);
                    }
                    if (!matched) continue;

                    if (iou > best_iou || (std::abs(iou - best_iou) <= 1e-9 && diou > best_diou)) {
                        best_iou = iou;
                        best_diou = diou;
                        best_idx = static_cast<int>(i);
                    }
                }

                if (best_idx < 0) {
                    init_candidate_missed_++;
                    if (init_candidate_missed_ > init_candidate_max_missed_) {
                        ROS_INFO("INIT candidate association failed (streak=%d), reset.",
                                 init_candidate_streak_);
                        resetInitCandidate();
                    }
                    return;
                }

                const auto& det = detections[best_idx];
                const cv::Rect2d det_rect_orig(det.x, det.y, det.w, det.h);
                const double alpha = std::max(
                    0.0, std::min(1.0, static_cast<double>(init_candidate_blend_alpha_)));
                init_candidate_box_ = cv::Rect2d(
                    init_candidate_box_.x + (det_rect_orig.x - init_candidate_box_.x) * alpha,
                    init_candidate_box_.y + (det_rect_orig.y - init_candidate_box_.y) * alpha,
                    init_candidate_box_.width + (det_rect_orig.width - init_candidate_box_.width) * alpha,
                    init_candidate_box_.height + (det_rect_orig.height - init_candidate_box_.height) * alpha);
                init_candidate_conf_ = std::max(init_candidate_conf_, det.confidence);
                init_candidate_streak_++;
                init_candidate_missed_ = 0;

            } else if (init_strategy_ == "center") {
                // 无候选：按策略选首个候选
                cv::Point2d img_center(msg->width / 2.0, msg->height / 2.0);
                double min_dist = 1e9;
                for (size_t i = 0; i < detections.size(); ++i) {
                    cv::Rect2d det_rect_scaled(detections[i].x * sx, detections[i].y * sy,
                                               detections[i].w * sx, detections[i].h * sy);
                    det_rect_scaled = sanitizeROI(det_rect_scaled, tracker_frame.size());
                    if (!isValidBox(det_rect_scaled)) continue;
                    double cx = detections[i].x + detections[i].w / 2.0;
                    double cy = detections[i].y + detections[i].h / 2.0;
                    double dist = std::sqrt(std::pow(cx - img_center.x, 2) + std::pow(cy - img_center.y, 2));
                    if (dist < min_dist) { min_dist = dist; best_idx = i; }
                }
            } else {
                float max_conf = -1.0f;
                for (size_t i = 0; i < detections.size(); ++i) {
                    cv::Rect2d det_rect_scaled(detections[i].x * sx, detections[i].y * sy,
                                               detections[i].w * sx, detections[i].h * sy);
                    det_rect_scaled = sanitizeROI(det_rect_scaled, tracker_frame.size());
                    if (!isValidBox(det_rect_scaled)) continue;
                    if (detections[i].confidence > max_conf) { 
                        max_conf = detections[i].confidence; 
                        best_idx = i; 
                    }
                }
            }

            if (!has_init_candidate_) {
                if (best_idx < 0) return;
                const auto& det = detections[best_idx];
                init_candidate_box_ = cv::Rect2d(det.x, det.y, det.w, det.h);
                init_candidate_conf_ = det.confidence;
                init_candidate_streak_ = 1;
                init_candidate_missed_ = 0;
                has_init_candidate_ = true;
            }

            if (init_candidate_streak_ < init_confirm_frames_) {
                ROS_INFO_THROTTLE(1, "INIT candidate confirming: %d/%d",
                                  init_candidate_streak_, init_confirm_frames_);
                return;
            }

            cv::Rect2d det_rect(init_candidate_box_.x * sx, init_candidate_box_.y * sy,
                                init_candidate_box_.width * sx, init_candidate_box_.height * sy);
            det_rect = sanitizeROI(det_rect, tracker_frame.size());
            if (!isValidBox(det_rect)) {
                ROS_WARN("YOLO Detection too small/invalid, skipping init. x=%f, y=%f, w=%f, h=%f", det_rect.x, det_rect.y, det_rect.width, det_rect.height);
                resetInitCandidate();
                return;
            }
            ROS_INFO("INIT confirmed (%d/%d). Initializing tracker.",
                     init_candidate_streak_, init_confirm_frames_);
            reinitTrackerFromDetection(det_rect, init_candidate_conf_, tracker_frame, sx, sy, true);

        } else {
            // LOST 模式：基于丢失前最后一帧的参考框 A 做约束匹配
            // 正常逻辑下 LOST 只能从 TRACKING 转入，此时 has_prev_tracker_center_ 必为 true
            if (!has_prev_tracker_center_) {
                ROS_WARN("LOST state reached without a previous tracker center, this should not happen.");
                return;
            }

            std::vector<kcf_csrt_track_dual::YoloDetection> detections;
            if (!getRawDetections(msg, detections)) {
                lost_search_r_ = std::min(lost_search_r_ + lost_search_r_increment_, lost_search_r_max_);
                ROS_WARN("######################################Searching without detections######################################################");
                return;
            }

            // 参考框 A（还原到原始图像坐标系）
            cv::Rect2d A;
            A.x      = single_tracker_.box.x      / sx;
            A.y      = single_tracker_.box.y      / sy;
            A.width  = single_tracker_.box.width  / sx;
            A.height = single_tracker_.box.height / sy;

            double d    = (A.width + A.height) / 2.0; // 平均尺寸，作为距离参考
            double s    = A.width * A.height;          // 面积参考
            double comp_ox = 0.0, comp_oy = 0.0;
            servoCompensationOrig(comp_ox, comp_oy);
            A.x += comp_ox;
            A.y += comp_oy;
            double cx_A = A.x + A.width  / 2.0;
            double cy_A = A.y + A.height / 2.0;
            float  r    = lost_search_r_;

            int    best_idx = -1;
            double best_iou = -1.0;
            double best_diou = -2.0;

            for (size_t i = 0; i < detections.size(); ++i) {
                cv::Rect2d B(detections[i].x, detections[i].y,
                             detections[i].w, detections[i].h);
                double cx_B  = B.x + B.width  / 2.0;
                double cy_B  = B.y + B.height / 2.0;
                double dist  = std::sqrt(std::pow(cx_B - cx_A, 2) + std::pow(cy_B - cy_A, 2));
                double areaB = B.width * B.height;

                // 距离约束：[(1-r)*d, (1+r)*d]，下界不低于 0
                double dist_lo = std::max(0.0, (1.0 - r) * d);
                double dist_hi = (1.0 + r) * d;
                //if (dist > dist_hi) continue;

                // 面积约束：[(1-r)*s, (1+r)*s]，下界不低于 0
                double area_lo = std::max(0.0, (1.0 - r) * s);
                double area_hi = (1.0 + r) * s;
                //if (areaB < area_lo || areaB > area_hi) continue;

                // 在满足约束的候选中，取与 A 的 IoU 最大者
                double iou = calculateIoU(A, B);
                double diou = calculateDIoU(A, B);
                if (iou > best_iou || (std::abs(iou - best_iou) <= 1e-9 && diou > best_diou)) {
                    best_iou = iou;
                    best_diou = diou;
                    best_idx = i;
                }
            }

            if (best_idx == -1) {
                // 本帧未找到，渐进扩大 r，下帧搜索范围更宽
                lost_search_r_ = std::min(lost_search_r_ + lost_search_r_increment_, lost_search_r_max_);
                ROS_INFO_THROTTLE(1, "LOST: No match found (r=%.2f). Expanding to r=%.2f",
                                  r, lost_search_r_);
                ROS_WARN("######################################Searching No Match######################################################");
                return;
            }

            bool pass_gate = (best_iou >= iou_threshold_);
            if (!pass_gate && enable_diou_fallback_) {
                pass_gate = (best_diou >= diou_threshold_lost_);
            }
            if (!pass_gate) {
                lost_search_r_ = std::min(lost_search_r_ + lost_search_r_increment_, lost_search_r_max_);
                ROS_INFO_THROTTLE(1,
                                  "LOST: IoU gate failed (IoU=%.3f<th=%.3f), DIOU=%.3f<th=%.3f, r=%.2f->%.2f",
                                  best_iou, iou_threshold_, best_diou, diou_threshold_lost_,
                                  r, lost_search_r_);
                return;
            }

            cv::Rect2d det_rect;
            det_rect.x      = detections[best_idx].x * sx;
            det_rect.y      = detections[best_idx].y * sy;
            det_rect.width  = detections[best_idx].w * sx;
            det_rect.height = detections[best_idx].h * sy;
            det_rect = sanitizeROI(det_rect, tracker_frame.size());
            if (!isValidBox(det_rect)) {
                ROS_ERROR("InVailid BOX: (%f, %f, %f, %f)", det_rect.x, det_rect.y, det_rect.width, det_rect.height);
                return;
            }
            ROS_INFO("LOST: Target recovered! IoU=%.2f, DIOU=%.2f, r=%.2f", best_iou, best_diou, r);
            reinitTrackerFromDetection(det_rect, detections[best_idx].confidence, tracker_frame, sx, sy, true);
        }
    }

    // TRACKING 状态校准：双参考框策略
    // 1) 主参考 = 当前 CSRT 跟踪框（正常运行时 CSRT 与 YOLO 应该重叠）
    // 2) 备用参考 = 上次 YOLO 确认框（防止 CSRT 漂移后主参考失效）
    // 连续失败 max_missed_calibrations_ 次后主动切 LOST。
    void tryCalibrateWithYolo(const sensor_msgs::ImageConstPtr& msg,
                               double sx, double sy, const cv::Mat& tracker_frame) {
        if (!detection_enabled_) {
            return;
        }

        auto on_fail = [this](const char* reason) {
            consecutive_missed_calibrations_++;
            ROS_WARN("YOLO calibration miss (%s), consecutive=%d/%d",
                              reason, consecutive_missed_calibrations_, max_missed_calibrations_);
            if (consecutive_missed_calibrations_ >= max_missed_calibrations_) {
                if (use_mobilenet_ && mobilenet_is_drone_) {
                    ROS_WARN("YOLO calibration failed %d consecutive times, but MobileNet says DRONE -> continue tracking",
                             max_missed_calibrations_);
                    consecutive_missed_calibrations_ = 0;
                } else {
                    ROS_WARN("YOLO calibration failed %d consecutive times AND MobileNet non-drone -> LOST (CSRT may have drifted)",
                             max_missed_calibrations_);
                    current_state_ = TrackerState::LOST;
                    single_tracker_.missed_frames = 1;
                    consecutive_missed_calibrations_ = 0;
                }
            }
        };

        std::vector<kcf_csrt_track_dual::YoloDetection> detections;
        if (!getRawDetections(msg, detections)) {
            on_fail("no detections from YOLO");
            ROS_WARN("@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@Tracking without detections@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@");
            return;
        }

        // 主参考框 A = 当前 CSRT 跟踪框（原始图像坐标系）
        cv::Rect2d A;
        A.x      = single_tracker_.box.x      / sx;
        A.y      = single_tracker_.box.y      / sy;
        A.width  = single_tracker_.box.width  / sx;
        A.height = single_tracker_.box.height / sy;

        //{
        //    double comp_ox = 0.0, comp_oy = 0.0;
        //    servoCompensationOrig(comp_ox, comp_oy);
        //    A.x += comp_ox;
        //    A.y += comp_oy;
        //}

        float  r    = lost_search_r_initial_;

        // 尝试用主参考框 A 做匹配
        double best_match_iou = -1.0;
        double best_match_diou = -2.0;
        int best_idx = matchDetectionToRef(A, detections, r, &best_match_iou, &best_match_diou);

        if (best_idx >= 0) {
            // 主参考匹配成功 → 校验 IoU 并重置
            cv::Rect2d det_rect(detections[best_idx].x * sx, detections[best_idx].y * sy,
                                detections[best_idx].w * sx, detections[best_idx].h * sy);
            float det_conf = detections[best_idx].confidence;
            det_rect = sanitizeROI(det_rect, tracker_frame.size());
            if (!isValidBox(det_rect)) { 
                on_fail("degenerate detection box"); 
                ROS_ERROR("InVailid BOX: (%f, %f, %f, %f)", det_rect.x, det_rect.y, det_rect.width, det_rect.height);
                return; 
            }

            double iou = calculateIoU(single_tracker_.box, det_rect);
            double diou = calculateDIoU(single_tracker_.box, det_rect);
            bool pass_gate = (iou >= iou_threshold_);
            if (!pass_gate && enable_diou_fallback_) {
                pass_gate = (diou >= diou_threshold_track_);
            }
            if (!pass_gate) {
                on_fail("IoU/DIOU gate failed");
                ROS_ERROR("Tracking gate failed, iou=%f<th=%f, diou=%f<th=%f, T(%f, %f, %f, %f), D(%f, %f, %f, %f)",
                          iou, iou_threshold_, diou, diou_threshold_track_,
                          single_tracker_.box.x, single_tracker_.box.y,
                          single_tracker_.box.width, single_tracker_.box.height,
                          det_rect.x, det_rect.y, det_rect.width, det_rect.height);
                return;
            }

            if (iou >= yolo_soft_correction_iou_threshold_) {
                ROS_INFO("YOLO confirmed tracker (IoU=%.2f, DIOU=%.2f). Applying soft calibration.", iou, diou);
                applySoftYoloCalibration(det_rect, det_conf, tracker_frame, sx, sy);
            } else {
                ROS_INFO("YOLO confirmed tracker (IoU=%.2f, DIOU=%.2f). Reinitializing tracker.", iou, diou);
                reinitTrackerFromDetection(det_rect, det_conf, tracker_frame, sx, sy, false);
            }
            return;
        }else{
            ROS_WARN("@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@Tracking No Match (best iou=%.3f, best diou=%.3f)@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@",
                     best_match_iou, best_match_diou);
        }

        // 主参考匹配失败 → 尝试用上次 YOLO 确认框做备用匹配（抗漂移）
        //if (has_yolo_confirmed_box_ && consecutive_missed_calibrations_ >= 2) {
        //    int fallback_idx = matchDetectionToRef(last_yolo_confirmed_box_, detections, r * 1.5);
        //    if (fallback_idx >= 0) {
        //        cv::Rect2d det_rect(detections[fallback_idx].x * sx, detections[fallback_idx].y * sy,
        //                            detections[fallback_idx].w * sx, detections[fallback_idx].h * sy);
        //        float det_conf = detections[fallback_idx].confidence;
        //        det_rect = sanitizeROI(det_rect, tracker_frame.size());
        //       if (isValidBox(det_rect)) {
        //            ROS_WARN("CSRT drifted! Fallback to last YOLO-confirmed box. Reinitializing.");
                    //reinitTrackerFromDetection(det_rect, det_conf, tracker_frame, sx, sy, false);
        //            return;
        //        }
        //    }
        //}

        on_fail("no candidate within constraints (both primary & fallback)");
    }

    // 辅助：在检测结果中匹配与参考框 ref 最接近的检测框
    int matchDetectionToRef(const cv::Rect2d& ref,
                            const std::vector<kcf_csrt_track_dual::YoloDetection>& detections,
                            float r,
                            double* out_best_iou = nullptr,
                            double* out_best_diou = nullptr) {
        double d    = (ref.width + ref.height) / 2.0;
        double s    = ref.width * ref.height;
        double cx_R = ref.x + ref.width  / 2.0;
        double cy_R = ref.y + ref.height / 2.0;

        int    best_idx = -1;
        double best_iou = -1.0;
        double best_diou = -2.0;

        for (size_t i = 0; i < detections.size(); ++i) {
            cv::Rect2d B(detections[i].x, detections[i].y,
                         detections[i].w, detections[i].h);
            double cx_B  = B.x + B.width  / 2.0;
            double cy_B  = B.y + B.height / 2.0;
            double dist  = std::sqrt(std::pow(cx_B - cx_R, 2) + std::pow(cy_B - cy_R, 2));
            double areaB = B.width * B.height;

            double dist_hi = (1.5 + r) * d;
            //if (dist > dist_hi) continue;

            double area_lo = std::max(0.0, 1.0 - r) * std::max(0.0, 1.0 - r)  * s;
            double area_hi = (1.0 + r) * (1.0 + r) * s;
            //if (areaB < area_lo || areaB > area_hi) continue;

            double iou = calculateIoU(ref, B);
            double diou = calculateDIoU(ref, B);
            if (iou > best_iou || (std::abs(iou - best_iou) <= 1e-9 && diou > best_diou)) {
                best_iou = iou;
                best_diou = diou;
                best_idx = (int)i;
            }
        }
        if (out_best_iou) *out_best_iou = best_iou;
        if (out_best_diou) *out_best_diou = best_diou;
        return best_idx;
    }

    // TRACKING 状态：KF 预测 + ROI Crop + 自适应缩放 + CSRT 更新 + KF 修正
    // enable_crop_track_=true 时基于预测位置裁剪子图跟踪，否则回退到全图 warpAffine
    // 成功返回 true 并保持 TRACKING，失败返回 false 并切换至 LOST
    bool runTrackerUpdate(double dt, const cv::Mat& tracker_frame, double sx, double sy) {
        double servo_dx = 0.0, servo_dy = 0.0;
        servoCompensationScaled(sx, sy, servo_dx, servo_dy);

        cv::Rect2d pred_box = single_tracker_.predictKF(dt);
        cv::Rect2d roi = single_tracker_.box;

        bool update_success = false;
        try {
            if (enable_crop_track_) {
                cv::Rect2d crop_ref;
                bool use_pred = use_kf_predict_ && (single_tracker_.tracker->getTypeName() != "dsst");
                crop_ref = use_pred ? pred_box : roi;
                crop_ref.x += servo_dx;
                crop_ref.y += servo_dy;

                const double roi_cx = roi.x + roi.width / 2.0;
                const double roi_cy = roi.y + roi.height / 2.0;
                const double pred_cx = pred_box.x + pred_box.width / 2.0;
                const double pred_cy = pred_box.y + pred_box.height / 2.0;
                double motion_dx = last_track_motion_x_;
                double motion_dy = last_track_motion_y_;
                if (use_pred) {
                    const double pred_motion_x = pred_cx - roi_cx;
                    const double pred_motion_y = pred_cy - roi_cy;
                    if (std::abs(pred_motion_x) > std::abs(motion_dx)) motion_dx = pred_motion_x;
                    if (std::abs(pred_motion_y) > std::abs(motion_dy)) motion_dy = pred_motion_y;
                }

                CropContext crop_ctx = computeCropContext(
                    crop_ref, tracker_frame.size(), motion_dx, motion_dy, computeCropUncertainty());
                cv::Mat track_img = getCroppedFrame(tracker_frame, crop_ctx);

                cv::Rect2d local_roi = crop_ctx.toCropLocal(roi);
                local_roi = sanitizeROI(local_roi, track_img.size());

                update_success = single_tracker_.tracker->update(track_img, local_roi);

                if (update_success) {
                    // Layer 1: 在 local 坐标下修正 CSRT 因 crop scale 变化导致的尺寸偏差
                    // CSRT 内部模型在上一帧的像素分辨率下学习，当 crop scale 变化时，
                    // 同一目标在 local 图中的像素尺寸改变，CSRT 会产生尺度滞后。
                    // 用 "期望 local 尺寸" 锚定，只信任 CSRT 尺度变化的一小部分。
                    {
                        double expected_local_w = single_tracker_.box.width  * crop_ctx.scale;
                        double expected_local_h = single_tracker_.box.height * crop_ctx.scale;
                        double alpha = static_cast<double>(
                            std::max(0.0f, std::min(1.0f, crop_scale_size_trust_)));
                        double lcx = local_roi.x + local_roi.width  / 2.0;
                        double lcy = local_roi.y + local_roi.height / 2.0;
                        local_roi.width  = expected_local_w + alpha * (local_roi.width  - expected_local_w);
                        local_roi.height = expected_local_h + alpha * (local_roi.height - expected_local_h);
                        local_roi.x = lcx - local_roi.width  / 2.0;
                        local_roi.y = lcy - local_roi.height / 2.0;
                    }

                    roi = crop_ctx.toGlobal(local_roi);

                    // Layer 2: 安全网 — 限制每帧全局尺寸变化幅度，防止正反馈发散
                    {
                        double prev_w = single_tracker_.box.width;
                        double prev_h = single_tracker_.box.height;
                        if (prev_w > 2 && prev_h > 2) {
                            double max_r = static_cast<double>(
                                std::max(0.01f, max_box_scale_change_per_frame_));
                            double w_ratio = std::max(1.0 - max_r,
                                             std::min(1.0 + max_r, roi.width  / prev_w));
                            double h_ratio = std::max(1.0 - max_r,
                                             std::min(1.0 + max_r, roi.height / prev_h));
                            double cx = roi.x + roi.width  / 2.0;
                            double cy = roi.y + roi.height / 2.0;
                            roi.width  = prev_w * w_ratio;
                            roi.height = prev_h * h_ratio;
                            roi.x = cx - roi.width  / 2.0;
                            roi.y = cy - roi.height / 2.0;
                        }
                    }
                }
                prev_crop_scale_ = crop_ctx.scale;
                ROS_DEBUG_THROTTLE(0.5, "Crop: [%d,%d %dx%d] scale=%.3f img=%dx%d",
                    crop_ctx.crop_rect.x, crop_ctx.crop_rect.y,
                    crop_ctx.crop_rect.width, crop_ctx.crop_rect.height,
                    crop_ctx.scale, track_img.cols, track_img.rows);
            } else {
                if (single_tracker_.tracker->getTypeName() == "dsst") {
                    roi.x += servo_dx;
                    roi.y += servo_dy;
                    roi = sanitizeROI(roi, tracker_frame.size());
                    update_success = single_tracker_.tracker->update(tracker_frame, roi);
                } else {
                    if (use_kf_predict_) {
                        double shift_x = (roi.x + roi.width / 2.0) - (pred_box.x + pred_box.width / 2.0);
                        double shift_y = (roi.y + roi.height / 2.0) - (pred_box.y + pred_box.height / 2.0);
                        shift_x += servo_dx;
                        shift_y += servo_dy;
                        cv::Mat M = (cv::Mat_<double>(2, 3) << 1, 0, shift_x, 0, 1, shift_y);
                        cv::Mat shifted_frame;
                        cv::warpAffine(tracker_frame, shifted_frame, M, tracker_frame.size(),
                                       cv::INTER_LINEAR, cv::BORDER_REPLICATE);
                        update_success = single_tracker_.tracker->update(shifted_frame, roi);
                        roi.x -= shift_x;
                        roi.y -= shift_y;
                    } else {
                        roi.x += servo_dx;
                        roi.y += servo_dy;
                        roi = sanitizeROI(roi, tracker_frame.size());
                        update_success = single_tracker_.tracker->update(tracker_frame, roi);
                    }
                }
            }
        } catch (cv::Exception& e) {
            ROS_WARN_THROTTLE(1, "Tracker Update Error: %s", e.what());
        }

        if (update_success) {
            cv::Rect2d kf_corrected = single_tracker_.correctKF(roi);
            ROS_DEBUG_THROTTLE(0.5, "KF delta: dx=%.1f dy=%.1f dw=%.1f dh=%.1f",
                kf_corrected.x - roi.x, kf_corrected.y - roi.y,
                kf_corrected.width - roi.width, kf_corrected.height - roi.height);
            single_tracker_.box = sanitizeROI(
                use_kalman_filter_ ? kf_corrected : roi, tracker_frame.size());
            single_tracker_.missed_frames = 0;
            current_state_ = TrackerState::TRACKING;

            const double new_center_x = roi.x + roi.width / 2.0;
            const double new_center_y = roi.y + roi.height / 2.0;
            if (has_prev_tracker_center_) {
                last_track_motion_x_ = new_center_x - prev_tracker_center_x_;
                last_track_motion_y_ = new_center_y - prev_tracker_center_y_;
            } else {
                last_track_motion_x_ = 0.0;
                last_track_motion_y_ = 0.0;
            }
            prev_tracker_center_x_ = new_center_x;
            prev_tracker_center_y_ = new_center_y;
            has_prev_tracker_center_ = true;
            return true;
        } else {
            // 跟踪失败 -> LOST，保留 KF 惯性框作为最后已知位置
            current_state_ = TrackerState::LOST;
            single_tracker_.missed_frames = 1;
            ROS_WARN("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!Tracker failed!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
            return false;
        }
    }

    void imageCallback(const sensor_msgs::ImageConstPtr& msg) {
        // 未启用时仍允许透传原始画面到结果图，保证地面站不断流
        bool need_visual = view_image_ || (publish_result_image_ && result_image_pub_.getNumSubscribers() > 0);
        if (!is_enabled_ && !need_visual) return;

        double current_time = ros::Time::now().toSec();
        double dt = (last_time_ > 0) ? (current_time - last_time_) : 0.033;
        last_time_ = current_time;
        processing_frame_count_++;

        cv::Mat image;
        try {
             if (msg->encoding == "bgr8") {
                 image = cv::Mat(msg->height, msg->width, CV_8UC3, const_cast<uint8_t*>(&msg->data[0]), msg->step);
             } else if (msg->encoding == "rgb8") {
                 cv::Mat rgb(msg->height, msg->width, CV_8UC3, const_cast<uint8_t*>(&msg->data[0]), msg->step);
                 cv::cvtColor(rgb, image, cv::COLOR_RGB2BGR);
             } else {
                 image = cv::Mat(msg->height, msg->width, CV_8UC3, const_cast<uint8_t*>(&msg->data[0]), msg->step);
             }
        } catch (cv::Exception& e) { return; }
        
        if (image.empty()) return;

        if (!is_enabled_) {
            PendingVisualFrame pf;
            pf.base_img = image;
            pf.msg_keep_alive = msg;
            pf.header = msg->header;
            pf.should_draw = false;
            if (detection_enabled_ && shouldDrawDetectionOverlayForThisRoute()) {
                std::vector<kcf_csrt_track_dual::YoloDetection> detections;
                if (getRawDetections(msg, detections)) {
                    pf.detection_boxes.reserve(detections.size());
                    for (const auto& det : detections) {
                        if (!isDetectionBoxReasonable(det, image.cols, image.rows)) {
                            continue;
                        }
                        int x = std::max(0, det.x);
                        int y = std::max(0, det.y);
                        int w = std::max(0, det.w);
                        int h = std::max(0, det.h);
                        if (x >= image.cols || y >= image.rows) continue;
                        if (x + w > image.cols) w = image.cols - x;
                        if (y + h > image.rows) h = image.rows - y;
                        if (w > 1 && h > 1) {
                            pf.detection_boxes.emplace_back(x, y, w, h);
                        }
                    }
                    pf.draw_detections = !pf.detection_boxes.empty();
                }
            }

            PendingVisualFrame discarded;
            {
                std::lock_guard<std::mutex> lock(publish_mutex_);
                discarded = std::move(pending_frame_);
                pending_frame_ = std::move(pf);
                has_pending_frame_ = true;
            }
            publish_cv_.notify_one();
            return;
        }

        double scale_factor_x = 1.0, scale_factor_y = 1.0;
        if (processing_width_ > 0 && image.cols > processing_width_) {
            scale_factor_x = (double)processing_width_ / image.cols;
            scale_factor_y = (double)processing_width_ / image.rows;
            cv::Size dst_size(processing_width_, (int)(image.rows * scale_factor_y));
            cv::resize(image, img_buffer_, dst_size);
        } else {
            image.copyTo(img_buffer_);
        }

        if (use_gray_) cv::cvtColor(img_buffer_, gray_buffer_, cv::COLOR_BGR2GRAY);
        else img_buffer_.copyTo(gray_buffer_);
        
        cv::Mat& tracker_frame = gray_buffer_;

        // ==========================================
        // 状态机主体：按 current_state_ 分派逻辑
        // ==========================================
        if (current_state_ == TrackerState::INITIALIZING) {
            // 等待 YOLO 首次找到目标，成功后进入 TRACKING
            tryDetectAndReinit(msg, scale_factor_x, scale_factor_y, tracker_frame, true);

        } else if (current_state_ == TrackerState::TRACKING) {
            tracking_lifetime_frames_++;
            frames_since_last_reinit_++;
            if (detection_enabled_) {
                frames_since_last_successful_calibration_++;
            }
            if (detection_enabled_ &&
                max_frames_without_detection_ > 0 &&
                frames_since_last_successful_calibration_ >= max_frames_without_detection_) {
                if (use_mobilenet_ && mobilenet_is_drone_) {
                    ROS_WARN_THROTTLE(1, "No YOLO for %d frames (limit=%d), but MobileNet says DRONE -> continue tracking",
                             frames_since_last_successful_calibration_, max_frames_without_detection_);
                } else {
                    ROS_WARN("No YOLO confirmation for %d frames (limit=%d) AND MobileNet non-drone -> forcing LOST",
                             frames_since_last_successful_calibration_, max_frames_without_detection_);
                    current_state_ = TrackerState::LOST;
                    single_tracker_.missed_frames = 1;
                }
            } else {
                bool track_ok = runTrackerUpdate(dt, tracker_frame, scale_factor_x, scale_factor_y);

                // 判断是否需要 YOLO 校准：
                // - 初始化后前 stable_track_frames_threshold_ 帧内每帧都校准（早期快速验证）
                // - 之后按 detect_interval_ 周期校准
                bool need_calibrate = false;
                if (track_ok && detection_enabled_ && detect_interval_ > 0) {
                    if (tracking_lifetime_frames_ <= yolo_fast_calibration_frames_) {
                        need_calibrate = true;  // 早期快速校准
                    } else if (processing_frame_count_ % detect_interval_ == 0) {
                        need_calibrate = true;  // 常规周期校准
                    }
                }
                if (need_calibrate && frames_since_last_reinit_ >= yolo_reinit_cooldown_frames_) {
                    ROS_INFO("YOLO correction trigger (Frame %lld, lifetime=%d, since_reinit=%d)",
                             processing_frame_count_, tracking_lifetime_frames_, frames_since_last_reinit_);
                    tryCalibrateWithYolo(msg, scale_factor_x, scale_factor_y, tracker_frame);
                }
            }

        } else if (current_state_ == TrackerState::LOST) {
            // 每帧计数，超时则彻底放弃并重新初始化；否则让 YOLO 尝试找回目标
            if (single_tracker_.missed_frames > max_lost_search_frames_) {
                ROS_INFO("Lost for too long (%d frames). Re-entering INITIALIZING state.",
                         single_tracker_.missed_frames);
                current_state_ = TrackerState::INITIALIZING;
                //sendGimbalHome();
                single_tracker_.is_initialized = false;
                has_prev_tracker_center_ = false;
                last_track_motion_x_ = 0.0;
                last_track_motion_y_ = 0.0;
                has_yolo_confirmed_box_ = false;
                continuous_stable_frames_ = 0;
                tracking_lifetime_frames_ = 0;
                frames_since_last_reinit_ = 0;
                has_filtered_error_ = false;
                resetInitCandidate();
            } else {
                ROS_INFO_THROTTLE(1, "Target lost. Requesting YOLO for recovery...");
                tryDetectAndReinit(msg, scale_factor_x, scale_factor_y, tracker_frame, false);
                if(current_state_ == TrackerState::LOST)
                    single_tracker_.missed_frames++;
            }
        }

        // ==========================================
        // 4. 统计连续稳定跟踪帧数
        // ==========================================
        if (current_state_ == TrackerState::TRACKING) {
            continuous_stable_frames_++;
        } else {
            continuous_stable_frames_ = 0;
        }

        // ==========================================
        // 5a. 发布脱靶量（所有状态都发布）：
        //     - TRACKING 且达到稳定帧阈值：发布真实脱靶量
        //     - TRACKING 暖机窗口（刚初始化后的前 N 帧）：也发布真实脱靶量
        //     - 其他状态：发布 (0,0) 作为心跳
        // ==========================================
        double img_center_x = img_buffer_.cols / 2.0;
        double img_center_y = img_buffer_.rows / 2.0;
        cv::Rect2d scaled_box = single_tracker_.box;
        double target_center_x = scaled_box.x + scaled_box.width / 2.0;
        double target_center_y = scaled_box.y + scaled_box.height / 2.0;

        // [新增] 定义固定分辨率 1920x1080 的映射比例
        const double FIXED_WIDTH = 1920.0;
        const double FIXED_HEIGHT = 1080.0;
        double fixed_scale_x = img_buffer_.cols / FIXED_WIDTH;
        double fixed_scale_y = img_buffer_.rows / FIXED_HEIGHT;

        bool is_tracking = (current_state_ == TrackerState::TRACKING);
        bool in_stable_window = is_tracking && (continuous_stable_frames_ >= stable_track_frames_threshold_);
        bool in_warmup_window = is_tracking && (tracking_lifetime_frames_ <= warmup_real_error_frames_);
        bool publish_real_error = in_stable_window || (publish_error_in_warmup_ && in_warmup_window);

        if (publish_real_error) {
            //float raw_x = static_cast<float>((target_center_x - img_center_x) / scale_factor_x);
            //float raw_y = static_cast<float>((target_center_y - img_center_y) / scale_factor_y);
            // [修改] 除以 fixed_scale，强制映射到 1920x1080 坐标系
            float raw_x = static_cast<float>((target_center_x - img_center_x) / fixed_scale_x);
            float raw_y = static_cast<float>((target_center_y - img_center_y) / fixed_scale_y);
            bool out_of_range = raw_x < -900 || raw_x > 900 || raw_y < -500 || raw_y > 500;
            if (out_of_range) {
                raw_x = 0.0f;
                raw_y = 0.0f;
            }

            // 误差限速：约束相邻帧误差变化，抑制检测框瞬跳直接打到云台
            float step_limited_x = raw_x;
            float step_limited_y = raw_y;
            if (has_filtered_error_ && max_error_step_per_frame_ > 0.0f) {
                float dx = raw_x - filtered_error_x_;
                float dy = raw_y - filtered_error_y_;
                dx = std::max(-max_error_step_per_frame_, std::min(max_error_step_per_frame_, dx));
                dy = std::max(-max_error_step_per_frame_, std::min(max_error_step_per_frame_, dy));
                step_limited_x = filtered_error_x_ + dx;
                step_limited_y = filtered_error_y_ + dy;
            }

            // 一阶低通：平滑误差信号，减少初始化识别抖动
            float alpha = std::max(0.0f, std::min(1.0f, error_lpf_alpha_));
            if (!has_filtered_error_) {
                filtered_error_x_ = step_limited_x;
                filtered_error_y_ = step_limited_y;
                has_filtered_error_ = true;
            } else {
                filtered_error_x_ = filtered_error_x_ + alpha * (step_limited_x - filtered_error_x_);
                filtered_error_y_ = filtered_error_y_ + alpha * (step_limited_y - filtered_error_y_);
            }

            geometry_msgs::Point err_msg;
            const float output_scale_start = 0.05f;
            const float output_scale_settle_frames = 50.0f;
            float t = std::max(
                0.0f,
                std::min(static_cast<float>(continuous_stable_frames_) / output_scale_settle_frames, 1.0f));
            // smoothstep: starts and ends gently, reaches 1.0x at frame 50
            float smooth_t = t * t * (3.0f - 2.0f * t);
            float output_scale = output_scale_start + (1.0f - output_scale_start) * smooth_t;
            err_msg.x = filtered_error_x_ * output_scale;
            err_msg.y = filtered_error_y_ * output_scale;
            err_msg.z = (float)camera_type_;
            if (use_fixed_rate_publish_) {
                // 缓存给定时器，由定时器以固定频率发布
                cached_error_x_       = err_msg.x;
                cached_error_y_       = err_msg.y;
                has_valid_cached_error_ = true;
            } else {
                last_published_cmd_x_ = err_msg.x;
                last_published_cmd_y_ = err_msg.y;
                error_pub_.publish(err_msg);
            }
        } else {
            has_valid_cached_error_ = false;
            geometry_msgs::Point err_msg;
            err_msg.x = 0;
            err_msg.y = 0;
            err_msg.z = (float)camera_type_;
            error_pub_.publish(err_msg);
            has_filtered_error_ = false;
            filtered_error_x_ = 0.0f;
            filtered_error_y_ = 0.0f;
        }

        // ==========================================
        // 5b. 发布框信息给 Manager，始终发布（含跟踪器状态）
        //     [x, y, w, h, confidence, state]
        //     state: 0=INITIALIZING, 1=TRACKING, 2=LOST
        // ==========================================
        {
            std_msgs::Float32MultiArray box_msg;
            box_msg.data.resize(6);
            if (current_state_ != TrackerState::INITIALIZING) {
                box_msg.data[0] = single_tracker_.box.x / scale_factor_x;
                box_msg.data[1] = single_tracker_.box.y / scale_factor_y;
                box_msg.data[2] = single_tracker_.box.width / scale_factor_x;
                box_msg.data[3] = single_tracker_.box.height / scale_factor_y;
                box_msg.data[4] = single_tracker_.confidence;
            } else {
                for (int i = 0; i < 5; i++) box_msg.data[i] = 0.0f;
            }
            box_msg.data[5] = static_cast<float>(static_cast<int>(current_state_));
            box_info_pub_.publish(box_msg);
        }

        // ==========================================
        // 5c. 裁剪当前跟踪 ROI 并发布，供 MobileNet 分类器使用
        //     仅在 TRACKING 状态且有订阅者时执行，使用原始图像坐标系裁剪
        // ==========================================
        if (use_mobilenet_ && current_state_ == TrackerState::TRACKING && roi_image_pub_.getNumSubscribers() > 0) {
            cv::Rect roi_orig;
            roi_orig.x      = cvRound(single_tracker_.box.x      / scale_factor_x);
            roi_orig.y      = cvRound(single_tracker_.box.y      / scale_factor_y);
            roi_orig.width  = cvRound(single_tracker_.box.width  / scale_factor_x);
            roi_orig.height = cvRound(single_tracker_.box.height / scale_factor_y);
            // 将坐标限制在原始图像范围内
            roi_orig.x      = std::max(0, roi_orig.x);
            roi_orig.y      = std::max(0, roi_orig.y);
            roi_orig.width  = std::min(roi_orig.width,  image.cols - roi_orig.x);
            roi_orig.height = std::min(roi_orig.height, image.rows - roi_orig.y);
            if (roi_orig.width > 2 && roi_orig.height > 2) {
                cv::Mat roi_img = image(roi_orig).clone();
                sensor_msgs::ImagePtr roi_msg(new sensor_msgs::Image);
                roi_msg->header   = msg->header;
                roi_msg->height   = roi_img.rows;
                roi_msg->width    = roi_img.cols;
                roi_msg->encoding = "bgr8";
                roi_msg->step     = roi_img.cols * 3;
                roi_msg->data.resize(roi_msg->step * roi_msg->height);
                memcpy(roi_msg->data.data(), roi_img.data, roi_msg->data.size());
                roi_image_pub_.publish(roi_msg);
            }
        }

        // ==========================================
        // 6. 异步提交可视化帧：深拷贝/画框/imshow/publish 全部由 publishThreadFunc 完成
        //    callback 仅做 O(1) 浅拷贝 + 参数打包，立即返回
        // ==========================================
        if (need_visual) {
            PendingVisualFrame pf;
            // 浅拷贝：对 bgr8 是 msg 缓冲区的零拷贝视图，msg_keep_alive 持有 shared_ptr 防止释放
            // 对 rgb8 则是 cvtColor 产生的独立副本，本身安全
            pf.base_img        = image;
            pf.msg_keep_alive  = msg;
            pf.header          = msg->header;

            if (current_state_ != TrackerState::INITIALIZING) {
                bool is_stable = (current_state_ == TrackerState::TRACKING);
                pf.should_draw      = true;
                pf.draw_box.x       = single_tracker_.box.x / scale_factor_x;
                pf.draw_box.y       = single_tracker_.box.y / scale_factor_y;
                pf.draw_box.width   = single_tracker_.box.width / scale_factor_x;
                pf.draw_box.height  = single_tracker_.box.height / scale_factor_y;
                pf.draw_color       = is_stable ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
                if (current_state_ == TrackerState::TRACKING)   pf.state_str = "Tracking";
                else if (current_state_ == TrackerState::LOST)  pf.state_str = "Lost";
                else                                            pf.state_str = "Unknown";
            }

            PendingVisualFrame discarded;  // 接收被覆盖的旧帧，确保其析构在锁外执行
            {
                std::lock_guard<std::mutex> lock(publish_mutex_);
                discarded          = std::move(pending_frame_);
                pending_frame_     = std::move(pf);
                has_pending_frame_ = true;
            }
            publish_cv_.notify_one();
            // discarded 在此处析构：锁已释放，旧帧 msg_keep_alive/cv::Mat 的内存释放不占用锁
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "cpp_tracker_node");
    CppTrackerNode tracker_node;
    ros::spin();
    return 0;
}
