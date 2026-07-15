/**
 * @file tracker_kcf.hpp
 * @brief KCF 跟踪算法实现
 */

#ifndef KCF_CSRT_TRACK_DUAL_TRACKER_KCF_HPP
#define KCF_CSRT_TRACK_DUAL_TRACKER_KCF_HPP

#include "tracker_base.hpp"
#include <opencv2/tracking.hpp>

namespace kcf_csrt_track_dual {

/**
 * @class TrackerKCF
 * @brief KCF (Kernelized Correlation Filters) 跟踪算法
 */
class TrackerKCF : public TrackerBase {
public:
    TrackerKCF();
    TrackerKCF(const cv::TrackerKCF::Params& params);
    bool init(const cv::Mat& frame, const cv::Rect2d& roi) override;
    bool update(const cv::Mat& frame, cv::Rect2d& roi) override;
    std::string getTypeName() const override { return "kcf"; }

private:
    cv::Ptr<cv::Tracker> tracker_;
};

}  // namespace kcf_csrt_track_dual

#endif  // KCF_CSRT_TRACK_DUAL_TRACKER_KCF_HPP
