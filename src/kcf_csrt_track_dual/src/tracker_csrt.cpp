/**
 * @file tracker_csrt.cpp
 * @brief CSRT 跟踪算法实现
 */

#include "kcf_csrt_track_dual/tracker_csrt.hpp"

namespace kcf_csrt_track_dual {

TrackerCSRT::TrackerCSRT() : tracker_(cv::TrackerCSRT::create()) {}

TrackerCSRT::TrackerCSRT(const cv::TrackerCSRT::Params& params) : tracker_(cv::TrackerCSRT::create(params)) {}

bool TrackerCSRT::init(const cv::Mat& frame, const cv::Rect2d& roi) {
    cv::Rect roi_int(static_cast<int>(roi.x), static_cast<int>(roi.y),
                     static_cast<int>(roi.width), static_cast<int>(roi.height));
    tracker_->init(frame, roi_int);
    return true;
}

bool TrackerCSRT::update(const cv::Mat& frame, cv::Rect2d& roi) {
    cv::Rect roi_int;
    bool ok = tracker_->update(frame, roi_int);
    roi = cv::Rect2d(roi_int);
    return ok;
}

}  // namespace kcf_csrt_track_dual
