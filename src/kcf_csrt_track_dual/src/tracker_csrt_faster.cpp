/**
 * @file tracker_csrt_faster.cpp
 */

#include "kcf_csrt_track_dual/tracker_csrt_faster.hpp"

#include "kcf_csrt_track_dual/embedded_csrt/tracker_csrt_engine.hpp"

namespace kcf_csrt_track_dual {

TrackerCSRTFaster::TrackerCSRTFaster() : engine_(std::make_unique<csrt_faster_impl::CsrtFasterEngine>()) {}

TrackerCSRTFaster::TrackerCSRTFaster(const cv::TrackerCSRT::Params& params)
    : engine_(std::make_unique<csrt_faster_impl::CsrtFasterEngine>(params)) {}

TrackerCSRTFaster::~TrackerCSRTFaster() = default;

bool TrackerCSRTFaster::init(const cv::Mat& frame, const cv::Rect2d& roi) {
    cv::Rect roi_int(static_cast<int>(roi.x), static_cast<int>(roi.y), static_cast<int>(roi.width),
                     static_cast<int>(roi.height));
    engine_->init(frame, roi_int);
    return true;
}

bool TrackerCSRTFaster::update(const cv::Mat& frame, cv::Rect2d& roi) {
    cv::Rect roi_int;
    const bool ok = engine_->update(frame, roi_int);
    roi = cv::Rect2d(roi_int);
    return ok;
}

}  // namespace kcf_csrt_track_dual
