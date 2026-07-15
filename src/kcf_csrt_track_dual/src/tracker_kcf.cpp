/**
 * @file tracker_kcf.cpp
 * @brief KCF 跟踪算法实现
 */

#include "kcf_csrt_track_dual/tracker_kcf.hpp"

namespace kcf_csrt_track_dual {

TrackerKCF::TrackerKCF() : tracker_(cv::TrackerKCF::create()) {}

TrackerKCF::TrackerKCF(const cv::TrackerKCF::Params& params) : tracker_(cv::TrackerKCF::create(params)) {}

bool TrackerKCF::init(const cv::Mat& frame, const cv::Rect2d& roi) {
    cv::Rect roi_int(static_cast<int>(roi.x), static_cast<int>(roi.y),
                     static_cast<int>(roi.width), static_cast<int>(roi.height));
    tracker_->init(frame, roi_int);
    return true;
}

bool TrackerKCF::update(const cv::Mat& frame, cv::Rect2d& roi) {
    cv::Rect roi_int;
    bool ok = tracker_->update(frame, roi_int);
    roi = cv::Rect2d(roi_int);
    return ok;
}

}  // namespace kcf_csrt_track_dual
