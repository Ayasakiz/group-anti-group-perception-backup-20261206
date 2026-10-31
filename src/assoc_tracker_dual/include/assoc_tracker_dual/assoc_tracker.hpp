#pragma once

#include <algorithm>
#include <array>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace assoc_tracker_dual {

enum class TrackerState : int {
  INITIALIZING = 0,
  TRACKING = 1,
  LOST = 2,
};

inline bool tracking_measurement_is_valid(TrackerState state,
                                          bool last_step_hit,
                                          int missed_streak,
                                          int miss_stop_frames,
                                          bool switch_pending = false) {
  if (state != TrackerState::TRACKING || switch_pending) return false;
  if (last_step_hit) return true;
  return missed_streak < std::max(1, miss_stop_frames);
}

struct Detection {
  float xmin = 0.0f;
  float ymin = 0.0f;
  float xmax = 0.0f;
  float ymax = 0.0f;
  float confidence = 1.0f;
  int cls = 0;

  float cx() const { return 0.5f * (xmin + xmax); }
  float cy() const { return 0.5f * (ymin + ymax); }
  float w() const { return std::max(1.0f, xmax - xmin); }
  float h() const { return std::max(1.0f, ymax - ymin); }
  float area() const { return w() * h(); }
  std::array<float, 4> as_xywh() const { return {xmin, ymin, w(), h()}; }
};

struct AssocParams {
  int hist_h_bins = 16;
  int hist_s_bins = 16;
  float hist_inner_ratio = 0.7f;
  int s_min = 20;
  int v_min = 20;
  int v_max = 240;

  float gate_dist_ratio = 2.5f;
  float gate_dist_abs_min = 60.0f;
  float gate_area_ratio_min = 0.3f;
  float gate_area_ratio_max = 3.5f;
  float gate_iou_min = 0.0f;
  float gate_hist_dist = 0.85f;

  float w_dist = 0.5f;
  float w_area = 0.2f;
  float w_hist = 0.3f;
  float w_iou = 0.25f;

  float box_blend_alpha = 0.7f;
  float hist_blend_beta = 0.08f;
  float hist_update_cost_th = 0.35f;

  int init_confirm_frames = 4;
  int init_window_size = 12;
  int init_required_hits = 6;
  int max_missed_tracking = 12;
  int max_lost_frames = 40;
  float lost_gate_inflate = 1.25f;
  float lost_gate_iou_min = 0.0f;
  int lost_reacquire_confirm_frames = 8;
  float lost_reacquire_iou_min = 0.05f;
  float miss_retry_inflate = 1.25f;

  int tracking_switch_confirm_frames = 12;
  float tracking_switch_dist_ratio = 1.4f;
  float tracking_switch_dist_abs_min = 35.0f;
  float tracking_switch_iou_min = 0.01f;
  float tracking_switch_candidate_iou_min = 0.03f;
  float tracking_switch_candidate_dist_ratio = 6.0f;
  float tracking_switch_candidate_dist_abs_min = 120.0f;
  bool tracking_far_candidate_enable = false;
  float tracking_far_candidate_conf_min = 0.5f;
  float tracking_far_candidate_hist_dist = 0.95f;

  std::string init_strategy = "confidence";
  float init_conf_threshold = 0.3f;
  int init_candidate_max_missed = 2;

  bool use_velocity = false;
  float velocity_lr = 0.3f;

  bool iff_temporal_enable = false;
  int iff_temporal_window = 30;
  int iff_temporal_min_obs = 5;
};

struct TrackerStepResult {
  TrackerState state = TrackerState::INITIALIZING;
  bool has_box = false;
  std::array<float, 4> box{{0.0f, 0.0f, 0.0f, 0.0f}};
  float confidence = 0.0f;
};

class AssocTracker {
 public:
  explicit AssocTracker(const AssocParams& params = AssocParams());

  void reset();
  TrackerStepResult step(const cv::Mat& bgr_img,
                         const std::vector<Detection>& detections,
                         const cv::Point2f* image_center = nullptr);

  bool has_box() const { return has_box_; }
  std::array<float, 4> current_box_xywh() const { return box_; }
  cv::Point2f current_box_center() const;
  bool tracking_candidate_pending() const {
    return tracking_candidate_valid_ && tracking_candidate_hits_ > 0;
  }
  int init_window_hits() const;
  int init_window_len() const {
    return static_cast<int>(init_hit_history_.size());
  }

  // These fields intentionally mirror the Python tracker because the ROS
  // node reads them for identical visualisation and control semantics.
  AssocParams p;
  TrackerState state = TrackerState::INITIALIZING;
  bool has_box_ = false;
  std::array<float, 4> box_{{0.0f, 0.0f, 0.0f, 0.0f}};
  cv::Mat hist_;
  cv::Point2f velocity_{0.0f, 0.0f};
  float confidence = 0.0f;

  int consecutive_hits = 0;
  int init_missed_streak = 0;
  int missed_streak = 0;
  int lost_frames = 0;

  int last_match_idx = -1;
  float last_cost = std::numeric_limits<float>::infinity();
  bool last_step_hit = false;
  float last_inflate = 1.0f;

 private:
  struct CostBreak {
    float total = std::numeric_limits<float>::infinity();
    float d = 0.0f;
    float s = 0.0f;
    float h = 0.0f;
    float iou = 0.0f;
  };

  std::vector<bool> init_hit_history_;

  bool lost_candidate_valid_ = false;
  std::array<float, 4> lost_candidate_box_{{0.0f, 0.0f, 0.0f, 0.0f}};
  int lost_candidate_hits_ = 0;
  cv::Point2f lost_candidate_velocity_{0.0f, 0.0f};

  bool tracking_candidate_valid_ = false;
  std::array<float, 4> tracking_candidate_box_{{0.0f, 0.0f, 0.0f, 0.0f}};
  int tracking_candidate_hits_ = 0;
  cv::Point2f tracking_candidate_velocity_{0.0f, 0.0f};

  static float bbox_iou_xywh(const std::array<float, 4>& a,
                             const std::array<float, 4>& b);
  static bool candidate_boxes_are_stable(const std::array<float, 4>& old_box,
                                         const std::array<float, 4>& new_box,
                                         float iou_min,
                                         float dist_ratio = 2.0f,
                                         float dist_abs_min = 12.0f);
  static cv::Point2f updated_candidate_velocity(const cv::Point2f& previous,
                                                const std::array<float, 4>& old_box,
                                                const std::array<float, 4>& new_box,
                                                float velocity_lr);
  static cv::Mat compute_hs_hist(const cv::Mat& bgr_img,
                                 const std::array<float, 4>& bbox,
                                 const AssocParams& params);
  static float hist_distance(const cv::Mat& a, const cv::Mat& b);

  void record_init_frame(bool hit);
  bool init_graduation_ready() const;
  void clear_lost_candidate();
  void clear_tracking_candidate();

  bool note_lost_candidate(const Detection& det, bool allow_far_motion);
  bool note_tracking_candidate(const Detection& det);
  bool far_candidate_is_plausible(const cv::Mat& bgr_img,
                                  const Detection& det,
                                  const std::array<float, 4>& reference) const;
  int select_far_candidate(const cv::Mat& bgr_img,
                           const std::vector<Detection>& detections,
                           const std::array<float, 4>* pending_box) const;
  int find_stable_tracking_candidate(const cv::Mat& bgr_img,
                                     const std::vector<Detection>& detections) const;
  void install_tracking_candidate(const cv::Mat& bgr_img,
                                  const Detection& det,
                                  int det_idx,
                                  float used_inflate);
  bool is_tracking_switch_like(const Detection& det) const;

  int pick_initial(const std::vector<Detection>& detections,
                   const cv::Point2f* image_center) const;
  void step_init(const cv::Mat& bgr_img,
                 const std::vector<Detection>& detections,
                 const cv::Point2f* image_center);
  void note_init_miss();
  void step_tracking(const cv::Mat& bgr_img,
                     const std::vector<Detection>& detections);
  void record_tracking_miss(float cost, float used_inflate);
  void step_lost(const cv::Mat& bgr_img,
                 const std::vector<Detection>& detections);
  CostBreak associate(const cv::Mat& bgr_img,
                      const std::vector<Detection>& detections,
                      float inflate,
                      int* best_idx) const;
  void apply_update(const cv::Mat& bgr_img,
                    const Detection& det,
                    float cost,
                    bool blend_box = true);
  void coast_box();
};

}  // namespace assoc_tracker_dual

