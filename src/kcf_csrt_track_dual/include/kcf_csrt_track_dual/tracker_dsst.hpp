/**
 * @file tracker_dsst.hpp
 * @brief DSST 跟踪算法适配器，将 dsst::DSSTTracker 封装为 TrackerBase 接口
 */

#ifndef KCF_CSRT_TRACK_DUAL_TRACKER_DSST_HPP
#define KCF_CSRT_TRACK_DUAL_TRACKER_DSST_HPP

#include "tracker_base.hpp"
#include "dsst_tracker.h"
#include <memory>

namespace kcf_csrt_track_dual {

class TrackerDSST : public TrackerBase {
public:
    struct Params {
        float lambdar = 0.0001f;
        float padding = 2.5f;
        float output_sigma_factor = 0.125f;
        float interp_factor = 0.012f;
        float sigma = 0.6f;
        int cell_size = 4;
        float min_peak_for_model_update = 0.02f;

        bool use_gray = true;
        bool use_cn = true;
        bool multi_scale = true;
        int n_scales = 41;
        float scale_step = 1.03f;
        int scale_update_interval = 1;
        int scale_max_area = 512;
        bool use_gray_for_scale = false;
        float max_scale_step_per_frame = 1.03f;
        float scale_damping = 0.6f;
        float scale_lr = 0.04f;
        float scale_lambda = 0.01f;
        float scale_sigma_factor = 0.25f;
        int template_size = 96;
        float scale_padding = 1.0f;

        // Small-target adaptive (0 = disabled)
        float small_target_area_thresh = 0.0f;
        int   small_target_cell_size = 1;
        int   small_target_template_size = 200;
        float small_target_padding = 3.0f;
        float small_target_output_sigma_factor = 0.2f;
        float small_target_min_peak = 0.005f;
    };

    TrackerDSST();
    explicit TrackerDSST(const Params& params);
    bool init(const cv::Mat& frame, const cv::Rect2d& roi) override;
    bool update(const cv::Mat& frame, cv::Rect2d& roi) override;
    std::string getTypeName() const override { return "dsst"; }

    double lastPeakValue() const;
    const dsst::TrackerInfo& lastInfo() const;

private:
    Params params_;
    std::unique_ptr<dsst::DSSTTracker> tracker_;
    bool initialized_ = false;
    int consecutive_low_peak_ = 0;
    static constexpr int kLostPeakFrames = 5;
    static constexpr double kLostPeakThresh = 0.03;
};

}  // namespace kcf_csrt_track_dual

#endif  // KCF_CSRT_TRACK_DUAL_TRACKER_DSST_HPP
