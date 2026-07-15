/**
 * @file tracker_dsst.cpp
 * @brief DSST 跟踪算法适配器实现
 */

#include "kcf_csrt_track_dual/tracker_dsst.hpp"

namespace kcf_csrt_track_dual {

static dsst::DSSTParams convertParams(const TrackerDSST::Params& p)
{
    dsst::DSSTParams dp;
    dp.lambdar = p.lambdar;
    dp.padding = p.padding;
    dp.output_sigma_factor = p.output_sigma_factor;
    dp.interp_factor = p.interp_factor;
    dp.sigma = p.sigma;
    dp.cell_size = p.cell_size;
    dp.template_size = p.template_size;
    dp.min_peak_for_model_update = p.min_peak_for_model_update;
    dp.use_gray = p.use_gray;
    dp.use_cn = p.use_cn;
    dp.multi_scale = p.multi_scale;
    dp.n_scales = p.n_scales;
    dp.scale_step = p.scale_step;
    dp.scale_update_interval = p.scale_update_interval;
    dp.scale_max_area = p.scale_max_area;
    dp.use_gray_for_scale = p.use_gray_for_scale;
    dp.max_scale_step_per_frame = p.max_scale_step_per_frame;
    dp.scale_damping = p.scale_damping;
    dp.scale_lr = p.scale_lr;
    dp.scale_lambda = p.scale_lambda;
    dp.scale_sigma_factor = p.scale_sigma_factor;
    dp.scale_padding = p.scale_padding;
    dp.small_target_area_thresh = p.small_target_area_thresh;
    dp.small_target_cell_size = p.small_target_cell_size;
    dp.small_target_template_size = p.small_target_template_size;
    dp.small_target_padding = p.small_target_padding;
    dp.small_target_output_sigma_factor = p.small_target_output_sigma_factor;
    dp.small_target_min_peak = p.small_target_min_peak;
    return dp;
}

TrackerDSST::TrackerDSST() : params_(), tracker_(std::make_unique<dsst::DSSTTracker>(convertParams(params_))) {}

TrackerDSST::TrackerDSST(const Params& params)
    : params_(params), tracker_(std::make_unique<dsst::DSSTTracker>(convertParams(params))) {}

bool TrackerDSST::init(const cv::Mat& frame, const cv::Rect2d& roi)
{
    tracker_ = std::make_unique<dsst::DSSTTracker>(convertParams(params_));
    initialized_ = tracker_->init(frame, roi);
    consecutive_low_peak_ = 0;
    return initialized_;
}

bool TrackerDSST::update(const cv::Mat& frame, cv::Rect2d& roi)
{
    if (!initialized_) return false;
    bool ok = tracker_->update(frame, roi);
    if (!ok) return false;

    double peak = tracker_->lastInfo().peak_value;
    if (peak < kLostPeakThresh) {
        consecutive_low_peak_++;
    } else {
        consecutive_low_peak_ = 0;
    }

    if (consecutive_low_peak_ >= kLostPeakFrames) {
        return false;
    }
    return true;
}

double TrackerDSST::lastPeakValue() const
{
    if (!tracker_) return 0.0;
    return tracker_->lastInfo().peak_value;
}

const dsst::TrackerInfo& TrackerDSST::lastInfo() const
{
    return tracker_->lastInfo();
}

}  // namespace kcf_csrt_track_dual
