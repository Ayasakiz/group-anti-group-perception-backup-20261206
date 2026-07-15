/**
 * @file tracker_csrt.hpp
 * @brief CSRT 跟踪算法实现
 */

#ifndef KCF_CSRT_TRACK_DUAL_TRACKER_CSRT_HPP
#define KCF_CSRT_TRACK_DUAL_TRACKER_CSRT_HPP

#include "tracker_base.hpp"
#include <opencv2/tracking.hpp>

namespace kcf_csrt_track_dual {

/**
 * @class TrackerCSRT
 * @brief CSRT (Discriminative Correlation Filter with Channel and Spatial Reliability) 跟踪算法
 */
class TrackerCSRT : public TrackerBase {
public:
    TrackerCSRT();
    TrackerCSRT(const cv::TrackerCSRT::Params& params);
    bool init(const cv::Mat& frame, const cv::Rect2d& roi) override;
    bool update(const cv::Mat& frame, cv::Rect2d& roi) override;
    std::string getTypeName() const override { return "csrt"; }

private:
    cv::Ptr<cv::Tracker> tracker_;
};

}  // namespace kcf_csrt_track_dual

#endif  // KCF_CSRT_TRACK_DUAL_TRACKER_CSRT_HPP
