/**
 * @file video_manual_track.cpp
 * @brief 视频输入 + 手动框选初始化，无YOLO
 *
 * 功能：
 * - 从视频文件读取帧
 * - 首帧或按 'r' 键时，通过 cv::selectROI 手动框选目标
 * - 使用 KCF/CSRT 跟踪器 + 卡尔曼滤波（与原有逻辑完全一致）
 */

#include <ros/ros.h>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <vector>
#include <string>
#include <memory>
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <sstream>

#include "kcf_csrt_track_dual/tracker_base.hpp"
#include "kcf_csrt_track_dual/tracker_kcf.hpp"
#include "kcf_csrt_track_dual/tracker_csrt.hpp"

struct SingleTracker {
    cv::Rect2d box;
    std::unique_ptr<kcf_csrt_track_dual::TrackerBase> tracker;
    cv::KalmanFilter kf;
    cv::Mat kf_meas;

    bool is_initialized;
    int missed_frames;
    float confidence;

    SingleTracker() : is_initialized(false), missed_frames(0), confidence(0.0) {
        initKalmanFilter();
    }

    void initKalmanFilter() {
        int stateNum = 8;
        int measureNum = 4;
        kf = cv::KalmanFilter(stateNum, measureNum, 0);
        kf.transitionMatrix = cv::Mat::eye(stateNum, stateNum, CV_32F);
        kf.measurementMatrix = cv::Mat::zeros(measureNum, stateNum, CV_32F);
        cv::setIdentity(kf.measurementMatrix);
        cv::setIdentity(kf.processNoiseCov, cv::Scalar::all(1e-2));
        cv::setIdentity(kf.measurementNoiseCov, cv::Scalar::all(1e-2));
        cv::setIdentity(kf.errorCovPost, cv::Scalar::all(1));
        kf_meas = cv::Mat::zeros(measureNum, 1, CV_32F);
    }

    void resetKalman(const cv::Rect2d& init_box) {
        kf.statePost.at<float>(0) = init_box.x;
        kf.statePost.at<float>(1) = init_box.y;
        kf.statePost.at<float>(2) = init_box.width;
        kf.statePost.at<float>(3) = init_box.height;
        kf.statePost.at<float>(4) = 0;
        kf.statePost.at<float>(5) = 0;
        kf.statePost.at<float>(6) = 0;
        kf.statePost.at<float>(7) = 0;
        kf.transitionMatrix = cv::Mat::eye(8, 8, CV_32F);
    }

    cv::Rect2d predictKF(double dt) {
        kf.transitionMatrix.at<float>(0, 4) = dt;
        kf.transitionMatrix.at<float>(1, 5) = dt;
        kf.transitionMatrix.at<float>(2, 6) = dt;
        kf.transitionMatrix.at<float>(3, 7) = dt;
        cv::Mat prediction = kf.predict();
        return cv::Rect2d(prediction.at<float>(0), prediction.at<float>(1),
                          prediction.at<float>(2), prediction.at<float>(3));
    }

    cv::Rect2d correctKF(const cv::Rect2d& meas_box) {
        kf_meas.at<float>(0) = meas_box.x;
        kf_meas.at<float>(1) = meas_box.y;
        kf_meas.at<float>(2) = meas_box.width;
        kf_meas.at<float>(3) = meas_box.height;
        cv::Mat estimated = kf.correct(kf_meas);
        return cv::Rect2d(estimated.at<float>(0), estimated.at<float>(1),
                          estimated.at<float>(2), estimated.at<float>(3));
    }
};

class VideoManualTrackApp {
public:
    VideoManualTrackApp() : processing_frame_count_(0) {
        ros::NodeHandle pnh("~");
        pnh.param<std::string>("tracker_type", tracker_type_, "csrt");
        pnh.param<bool>("use_kalman_filter", use_kalman_filter_, true);
        pnh.param<int>("processing_width", processing_width_, 640);
        pnh.param<bool>("view_image", view_image_, true);
        pnh.param<bool>("use_gray", use_gray_, true);
        pnh.param<int>("max_missed_frames", max_missed_frames_, 30);
        pnh.param<std::string>("video_path", video_path_, "");
        pnh.param<std::string>("init_bbox", init_bbox_param_, "");

        // 无 DISPLAY 时自动禁用图形界面（无头模式）
        if (!std::getenv("DISPLAY") || std::string(std::getenv("DISPLAY")).empty()) {
            view_image_ = false;
            ROS_WARN("No DISPLAY. Running headless. Use init_bbox param (x,y,w,h) for initial box.");
        }
        if (video_path_.empty()) {
            ROS_ERROR("Please set video_path parameter, e.g. rosrun ... _video_path:=/path/to/video.mp4");
        }
    }

    std::unique_ptr<kcf_csrt_track_dual::TrackerBase> createTracker() {
        std::string lower = tracker_type_;
        std::transform(lower.begin(), lower.end(), lower.begin(),
                       [](unsigned char c) { return std::tolower(c); });

        if (lower == "kcf") {
            return std::make_unique<kcf_csrt_track_dual::TrackerKCF>();
        }
        if (lower == "csrt") {
            return std::make_unique<kcf_csrt_track_dual::TrackerCSRT>();
        }
        ROS_WARN("Unknown tracker '%s', using csrt", tracker_type_.c_str());
        return std::make_unique<kcf_csrt_track_dual::TrackerCSRT>();
    }

    cv::Rect2d sanitizeROI(cv::Rect2d box, cv::Size size) {
        if (box.x < 0) box.x = 0;
        if (box.y < 0) box.y = 0;
        if (box.x + box.width > size.width) box.width = size.width - box.x;
        if (box.y + box.height > size.height) box.height = size.height - box.y;
        if (box.width < 2) box.width = 2;
        if (box.height < 2) box.height = 2;
        if (box.x >= size.width - 1) box.x = size.width - 3;
        if (box.y >= size.height - 1) box.y = size.height - 3;
        return box;
    }

    bool isValidBox(const cv::Rect2d& box) {
        return (box.width > 2 && box.height > 2 && box.x >= 0 && box.y >= 0);
    }

    bool parseInitBbox(const std::string& s, cv::Rect2d& out_box) {
        std::istringstream iss(s);
        double x, y, w, h;
        char c1, c2, c3;
        if (iss >> x >> c1 >> y >> c2 >> w >> c3 >> h && c1 == ',' && c2 == ',' && c3 == ',') {
            out_box = cv::Rect2d(x, y, w, h);
            return w > 2 && h > 2;
        }
        return false;
    }

    bool selectROI(cv::Mat& frame, cv::Rect2d& out_box) {
        if (!std::getenv("DISPLAY") || std::string(std::getenv("DISPLAY")).empty())
            return false;
        cv::Rect roi = cv::selectROI("Select Target (then press Enter/Space)", frame, false, false);
        if (roi.width < 2 || roi.height < 2) return false;
        out_box = cv::Rect2d(roi);
        return true;
    }

    void run() {
        if (!ros::ok()) {
            ROS_ERROR("ROS not ready. Please run 'roscore' first in another terminal.");
            return;
        }
        cv::VideoCapture cap(video_path_);
        if (!cap.isOpened()) {
            ROS_ERROR("Failed to open video: %s", video_path_.c_str());
            return;
        }
        cv::Mat frame;
        double last_time = 0;
        const double dt_default = 0.033;

        while (ros::ok()) {
            if (!cap.read(frame)) break;

            double current_time = ros::Time::now().toSec();
            double dt = (last_time > 0) ? (current_time - last_time) : dt_default;
            last_time = current_time;
            processing_frame_count_++;

            if (frame.empty()) continue;

            double scale_factor_x = 1.0, scale_factor_y = 1.0;
            cv::Mat img_buffer, gray_buffer;
            if (processing_width_ > 0 && frame.cols > processing_width_) {
                scale_factor_x = (double)processing_width_ / frame.cols;
                scale_factor_y = (double)processing_width_ / frame.rows;
                cv::resize(frame, img_buffer, cv::Size(processing_width_, (int)(frame.rows * scale_factor_y)));
            } else {
                frame.copyTo(img_buffer);
            }

            if (use_gray_) cv::cvtColor(img_buffer, gray_buffer, cv::COLOR_BGR2GRAY);
            else img_buffer.copyTo(gray_buffer);
            cv::Mat& tracker_frame = gray_buffer;

            // --- 需要手动初始化 ---
            if (!single_tracker_.is_initialized) {
                cv::Rect2d init_box;
                bool got_box = false;
                if (!init_bbox_param_.empty() && parseInitBbox(init_bbox_param_, init_box)) {
                    got_box = true;
                } else if (selectROI(frame, init_box)) {
                    got_box = true;
                }
                if (got_box) {
                    init_box.x *= scale_factor_x;
                    init_box.y *= scale_factor_y;
                    init_box.width *= scale_factor_x;
                    init_box.height *= scale_factor_y;
                    init_box = sanitizeROI(init_box, tracker_frame.size());

                    if (isValidBox(init_box)) {
                        single_tracker_.box = init_box;
                        single_tracker_.tracker = createTracker();
                        if (single_tracker_.tracker) {
                            try {
                                single_tracker_.tracker->init(tracker_frame, init_box);
                                single_tracker_.resetKalman(init_box);
                                single_tracker_.is_initialized = true;
                                single_tracker_.missed_frames = 0;
                                ROS_INFO("Manual init success. Tracking started.");
                            } catch (cv::Exception& e) {
                                ROS_ERROR("Tracker init error: %s", e.what());
                            }
                        }
                    }
                } else if (!std::getenv("DISPLAY") || std::string(std::getenv("DISPLAY")).empty()) {
                    ROS_ERROR_THROTTLE(5, "No DISPLAY. Set init_bbox: _init_bbox:=\"x,y,w,h\" (frame size %dx%d)", frame.cols, frame.rows);
                } else {
                    ROS_WARN("Invalid selection, please try again.");
                }
                continue;
            }

            // --- 常规跟踪 ---
            bool tracker_ok = false;
            cv::Rect2d pred_box = single_tracker_.predictKF(dt);
            cv::Rect2d roi = single_tracker_.box;

            bool update_success = false;
            if (isValidBox(roi) && !tracker_frame.empty()) {
                try {
                    update_success = single_tracker_.tracker->update(tracker_frame, roi);
                } catch (cv::Exception& e) {
                    ROS_WARN_THROTTLE(1, "Tracker update error: %s", e.what());
                }
            }

            if (update_success) {
                cv::Rect2d kf_corrected = single_tracker_.correctKF(roi);
                if (use_kalman_filter_) {
                    single_tracker_.box = kf_corrected;
                } else {
                    single_tracker_.box = roi;
                }
                single_tracker_.box = sanitizeROI(single_tracker_.box, tracker_frame.size());
                single_tracker_.missed_frames = 0;
                tracker_ok = true;
            } else {
                if (use_kalman_filter_) {
                    single_tracker_.box = sanitizeROI(pred_box, tracker_frame.size());
                }
                single_tracker_.missed_frames++;
            }

            if (single_tracker_.missed_frames > max_missed_frames_) {
                ROS_WARN("Target lost. Press 'r' to re-select, or 'q' to quit.");
                single_tracker_.is_initialized = false;
            }

            // --- 可视化 ---
            cv::Mat visual_img;
            frame.copyTo(visual_img);
            if (single_tracker_.is_initialized && tracker_ok) {
                cv::Rect2d orig_box;
                orig_box.x = single_tracker_.box.x / scale_factor_x;
                orig_box.y = single_tracker_.box.y / scale_factor_y;
                orig_box.width = single_tracker_.box.width / scale_factor_x;
                orig_box.height = single_tracker_.box.height / scale_factor_y;
                cv::rectangle(visual_img, orig_box, cv::Scalar(0, 255, 0), 3);
                cv::putText(visual_img, "Tracking", cv::Point(orig_box.x, orig_box.y - 10),
                            cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);
            }

            if (view_image_ && !visual_img.empty()) {
                cv::namedWindow("Video Manual Track", cv::WINDOW_NORMAL);
                cv::imshow("Video Manual Track", visual_img);
                int key = cv::waitKey(1) & 0xFF;
                if (key == 'q' || key == 'Q') break;
                if (key == 'r' || key == 'R') {
                    single_tracker_.is_initialized = false;
                    cv::destroyWindow("Video Manual Track");
                }
            }

            ros::spinOnce();
        }

        cv::destroyAllWindows();
    }

private:
    std::string tracker_type_;
    int processing_width_;
    bool use_kalman_filter_;
    bool view_image_;
    bool use_gray_;
    int max_missed_frames_;
    std::string video_path_;
    std::string init_bbox_param_;
    long long processing_frame_count_;
    SingleTracker single_tracker_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "video_manual_track");
    VideoManualTrackApp app;
    app.run();
    return 0;
}
