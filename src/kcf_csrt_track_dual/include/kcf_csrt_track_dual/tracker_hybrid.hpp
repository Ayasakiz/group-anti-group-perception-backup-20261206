/**
 * @file tracker_hybrid.hpp
 * @brief DSST/CSRT_FASTER 混合跟踪器（ROS 版）
 *
 * 策略：大目标 → DSST（速度快）；小目标 → CSRT_FASTER（精度高）。
 * 带滞后切换 + 确认帧 + 冷却期，防止在临界面积附近振荡。
 *
 * 面积阈值说明（面积 = width * height，单位像素²）：
 *   面积 > area_thresh_to_dsst → 切 DSST
 *   面积 < area_thresh_to_csrt → 切 CSRT
 *   设 area_thresh_to_dsst=0, area_thresh_to_csrt=0 → 强制全程 DSST
 *   设 area_thresh_to_dsst=999999, area_thresh_to_csrt=999999 → 强制全程 CSRT
 */

#ifndef KCF_CSRT_TRACK_DUAL_TRACKER_HYBRID_HPP
#define KCF_CSRT_TRACK_DUAL_TRACKER_HYBRID_HPP

#include "tracker_base.hpp"
#include "tracker_csrt_faster.hpp"
#include "tracker_dsst.hpp"
#include <memory>
#include <string>
#include <ros/ros.h>

namespace kcf_csrt_track_dual {

class TrackerHybrid : public TrackerBase {
public:
    struct Params {
        double area_thresh_to_dsst = 360.0;
        double area_thresh_to_csrt = 300.0;
        int switch_confirm_frames  = 5;
        int switch_cooldown_frames = 20;

        cv::TrackerCSRT::Params csrt_params;
        TrackerDSST::Params dsst_params;
    };

    TrackerHybrid() : params_() {}
    explicit TrackerHybrid(const Params& params) : params_(params) {}

    bool init(const cv::Mat& frame, const cv::Rect2d& roi) override {
        double area = roi.width * roi.height;
        active_ = decideTracker(area);

        bool ok = false;
        if (active_ == Active::CSRT) {
            csrt_ = std::make_unique<TrackerCSRTFaster>(params_.csrt_params);
            ok = csrt_->init(frame, roi);
        } else {
            dsst_ = std::make_unique<TrackerDSST>(params_.dsst_params);
            ok = dsst_->init(frame, roi);
        }

        if (ok) {
            initialized_ = true;
            last_roi_ = roi;
            pending_switch_frames_ = 0;
            cooldown_remaining_ = 0;
            just_switched_ = false;
            ROS_INFO("[Hybrid] init with %s (area=%.0f)", activeTypeName(), area);
        }
        return ok;
    }

    bool update(const cv::Mat& frame, cv::Rect2d& roi) override {
        if (!initialized_) return false;
        just_switched_ = false;

        bool ok = activePtr()->update(frame, roi);

        if (!ok) {
            Active other = (active_ == Active::CSRT) ? Active::DSST : Active::CSRT;
            ROS_WARN("[Hybrid] %s failed, try reinit as %s",
                     activeTypeName(),
                     (other == Active::CSRT) ? "csrt_faster" : "dsst");
            if (switchTo(other, frame, last_roi_)) {
                roi = last_roi_;
                return true;
            }
            return false;
        }

        last_roi_ = roi;

        if (cooldown_remaining_ > 0) {
            cooldown_remaining_--;
        } else {
            double area = roi.width * roi.height;
            Active desired = decideTracker(area);

            if (desired != active_) {
                if (pending_target_ == desired) {
                    pending_switch_frames_++;
                } else {
                    pending_target_ = desired;
                    pending_switch_frames_ = 1;
                }

                if (pending_switch_frames_ >= params_.switch_confirm_frames) {
                    ROS_INFO("[Hybrid] switch %s -> %s (area=%.0f, confirmed %d frames)",
                             activeTypeName(),
                             (desired == Active::CSRT) ? "csrt_faster" : "dsst",
                             area, pending_switch_frames_);
                    switchTo(desired, frame, roi);
                    pending_switch_frames_ = 0;
                }
            } else {
                pending_switch_frames_ = 0;
            }
        }
        return true;
    }

    std::string getTypeName() const override {
        if (active_ == Active::CSRT) return "csrt_faster";
        return "dsst";
    }

    const char* activeTypeName() const {
        return (active_ == Active::CSRT) ? "csrt_faster" : "dsst";
    }

    bool didSwitch() const { return just_switched_; }

    bool reinit(const cv::Mat& frame, const cv::Rect2d& roi) {
        if (!initialized_) return init(frame, roi);
        double area = roi.width * roi.height;
        Active desired = decideTracker(area);

        bool ok = false;
        if (desired == Active::CSRT) {
            csrt_ = std::make_unique<TrackerCSRTFaster>(params_.csrt_params);
            ok = csrt_->init(frame, roi);
        } else {
            dsst_ = std::make_unique<TrackerDSST>(params_.dsst_params);
            ok = dsst_->init(frame, roi);
        }

        if (ok) {
            active_ = desired;
            last_roi_ = roi;
            pending_switch_frames_ = 0;
            cooldown_remaining_ = 0;
            just_switched_ = false;
            ROS_INFO("[Hybrid] reinit with %s (area=%.0f)", activeTypeName(), area);
        }
        return ok;
    }

private:
    enum class Active { CSRT, DSST };

    Params params_;
    Active active_ = Active::CSRT;
    std::unique_ptr<TrackerCSRTFaster> csrt_;
    std::unique_ptr<TrackerDSST> dsst_;
    bool initialized_ = false;

    int pending_switch_frames_ = 0;
    Active pending_target_ = Active::CSRT;
    int cooldown_remaining_ = 0;
    bool just_switched_ = false;
    cv::Rect2d last_roi_;

    TrackerBase* activePtr() {
        return (active_ == Active::CSRT) ? static_cast<TrackerBase*>(csrt_.get())
                                         : static_cast<TrackerBase*>(dsst_.get());
    }

    bool switchTo(Active target, const cv::Mat& frame, const cv::Rect2d& roi) {
        bool ok = false;
        if (target == Active::CSRT) {
            csrt_ = std::make_unique<TrackerCSRTFaster>(params_.csrt_params);
            ok = csrt_->init(frame, roi);
        } else {
            dsst_ = std::make_unique<TrackerDSST>(params_.dsst_params);
            ok = dsst_->init(frame, roi);
        }
        if (ok) {
            active_ = target;
            cooldown_remaining_ = params_.switch_cooldown_frames;
            just_switched_ = true;
            ROS_INFO("[Hybrid] switched -> %s", activeTypeName());
        } else {
            ROS_WARN("[Hybrid] switch to %s FAILED, staying with %s",
                     (target == Active::CSRT) ? "csrt_faster" : "dsst",
                     activeTypeName());
            cooldown_remaining_ = params_.switch_cooldown_frames;
        }
        return ok;
    }

    Active decideTracker(double area) const {
        if (active_ == Active::CSRT) {
            return (area > params_.area_thresh_to_dsst) ? Active::DSST : Active::CSRT;
        } else {
            return (area < params_.area_thresh_to_csrt) ? Active::CSRT : Active::DSST;
        }
    }
};

}  // namespace kcf_csrt_track_dual

#endif  // KCF_CSRT_TRACK_DUAL_TRACKER_HYBRID_HPP
