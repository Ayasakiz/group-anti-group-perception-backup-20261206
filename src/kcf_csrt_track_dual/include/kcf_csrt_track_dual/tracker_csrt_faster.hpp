/**
 * @file tracker_csrt_faster.hpp
 * @brief 使用包内嵌入式 CSRT（与官方 cv::TrackerCSRT 分离的一份实现）。
 *
 * 实现文件位于：
 *   include/kcf_csrt_track_dual/embedded_csrt/
 *   src/embedded_csrt/
 * 若你在 opencv_contrib 的 tracking 里改了 CSRT，可把对应 .cpp/.hpp 覆盖到上述目录即可
 * （ColorNames 大表在 src/embedded_csrt/csrt_color_names_data.cpp）。
 */

#ifndef KCF_CSRT_TRACK_DUAL_TRACKER_CSRT_FASTER_HPP
#define KCF_CSRT_TRACK_DUAL_TRACKER_CSRT_FASTER_HPP

#include "kcf_csrt_track_dual/tracker_base.hpp"
#include <opencv2/tracking.hpp>
#include <memory>

namespace kcf_csrt_track_dual {

namespace csrt_faster_impl {
class CsrtFasterEngine;
}

class TrackerCSRTFaster : public TrackerBase {
public:
    TrackerCSRTFaster();
    explicit TrackerCSRTFaster(const cv::TrackerCSRT::Params& params);
    ~TrackerCSRTFaster() override;

    bool init(const cv::Mat& frame, const cv::Rect2d& roi) override;
    bool update(const cv::Mat& frame, cv::Rect2d& roi) override;
    std::string getTypeName() const override { return "csrt_faster"; }

private:
    std::unique_ptr<csrt_faster_impl::CsrtFasterEngine> engine_;
};

}  // namespace kcf_csrt_track_dual

#endif
