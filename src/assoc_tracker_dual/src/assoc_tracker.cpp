#include "assoc_tracker_dual/assoc_tracker.hpp"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <numeric>

#include <opencv2/imgproc.hpp>

namespace assoc_tracker_dual {
namespace {

constexpr float kEpsilon = 1.0e-6f;

float box_area(const std::array<float, 4>& b) {
  return std::max(0.0f, b[2]) * std::max(0.0f, b[3]);
}

float box_cx(const std::array<float, 4>& b) { return b[0] + 0.5f * b[2]; }
float box_cy(const std::array<float, 4>& b) { return b[1] + 0.5f * b[3]; }

float box_diag(const std::array<float, 4>& b) {
  return std::hypot(b[2], b[3]);
}

}  // namespace

AssocTracker::AssocTracker(const AssocParams& params) : p(params) { reset(); }

void AssocTracker::reset() {
  state = TrackerState::INITIALIZING;
  has_box_ = false;
  box_ = {0.0f, 0.0f, 0.0f, 0.0f};
  hist_.release();
  velocity_ = cv::Point2f(0.0f, 0.0f);
  confidence = 0.0f;
  consecutive_hits = 0;
  init_missed_streak = 0;
  missed_streak = 0;
  lost_frames = 0;
  last_match_idx = -1;
  last_cost = std::numeric_limits<float>::infinity();
  last_step_hit = false;
  last_inflate = 1.0f;
  init_hit_history_.clear();
  clear_lost_candidate();
  clear_tracking_candidate();
}

cv::Point2f AssocTracker::current_box_center() const {
  if (!has_box_) return cv::Point2f(0.0f, 0.0f);
  return cv::Point2f(box_cx(box_), box_cy(box_));
}

int AssocTracker::init_window_hits() const {
  return static_cast<int>(std::count(init_hit_history_.begin(),
                                     init_hit_history_.end(), true));
}

float AssocTracker::bbox_iou_xywh(const std::array<float, 4>& a,
                                  const std::array<float, 4>& b) {
  const float ax2 = a[0] + std::max(0.0f, a[2]);
  const float ay2 = a[1] + std::max(0.0f, a[3]);
  const float bx2 = b[0] + std::max(0.0f, b[2]);
  const float by2 = b[1] + std::max(0.0f, b[3]);
  const float ix1 = std::max(a[0], b[0]);
  const float iy1 = std::max(a[1], b[1]);
  const float ix2 = std::min(ax2, bx2);
  const float iy2 = std::min(ay2, by2);
  const float inter = std::max(0.0f, ix2 - ix1) * std::max(0.0f, iy2 - iy1);
  if (inter <= 0.0f) return 0.0f;
  const float union_area = box_area(a) + box_area(b) - inter;
  return union_area <= kEpsilon ? 0.0f : inter / union_area;
}

bool AssocTracker::candidate_boxes_are_stable(
    const std::array<float, 4>& old_box,
    const std::array<float, 4>& new_box,
    float iou_min,
    float dist_ratio,
    float dist_abs_min) {
  const float iou = bbox_iou_xywh(old_box, new_box);
  const float dx = box_cx(new_box) - box_cx(old_box);
  const float dy = box_cy(new_box) - box_cy(old_box);
  const float center_dist = std::hypot(dx, dy);
  const float max_step = std::max(dist_abs_min,
                                  dist_ratio * std::max(box_diag(old_box), box_diag(new_box)));
  const float old_area = std::max(1.0f, box_area(old_box));
  const float new_area = std::max(1.0f, box_area(new_box));
  const float area_ratio = new_area / old_area;
  const bool area_ok = area_ratio >= 0.4f && area_ratio <= 2.5f;
  const float min_iou = std::max(0.0f, iou_min);
  const bool iou_ok = min_iou <= 0.0f ? iou > 0.0f : iou >= min_iou;
  return iou_ok || (area_ok && center_dist <= max_step);
}

cv::Point2f AssocTracker::updated_candidate_velocity(
    const cv::Point2f& previous,
    const std::array<float, 4>& old_box,
    const std::array<float, 4>& new_box,
    float velocity_lr) {
  const float lr = std::min(1.0f, std::max(0.0f, velocity_lr));
  const cv::Point2f instant(box_cx(new_box) - box_cx(old_box),
                            box_cy(new_box) - box_cy(old_box));
  return previous * (1.0f - lr) + instant * lr;
}

cv::Mat AssocTracker::compute_hs_hist(const cv::Mat& bgr_img,
                                      const std::array<float, 4>& bbox,
                                      const AssocParams& params) {
  if (bgr_img.empty() || bbox[2] <= 2.0f || bbox[3] <= 2.0f) return cv::Mat();

  const int width = bgr_img.cols;
  const int height = bgr_img.rows;
  const float cx = bbox[0] + 0.5f * bbox[2];
  const float cy = bbox[1] + 0.5f * bbox[3];
  const float iw = std::max(2.0f, bbox[2] * params.hist_inner_ratio);
  const float ih = std::max(2.0f, bbox[3] * params.hist_inner_ratio);
  int x0 = static_cast<int>(std::lround(cx - 0.5f * iw));
  int y0 = static_cast<int>(std::lround(cy - 0.5f * ih));
  int x1 = static_cast<int>(std::lround(cx + 0.5f * iw));
  int y1 = static_cast<int>(std::lround(cy + 0.5f * ih));
  x0 = std::max(0, std::min(width - 1, x0));
  y0 = std::max(0, std::min(height - 1, y0));
  x1 = std::max(x0 + 1, std::min(width, x1));
  y1 = std::max(y0 + 1, std::min(height, y1));
  if (x1 <= x0 || y1 <= y0) return cv::Mat();

  const cv::Mat roi = bgr_img(cv::Rect(x0, y0, x1 - x0, y1 - y0));
  cv::Mat hsv;
  cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);
  cv::Mat mask;
  std::vector<cv::Mat> channels;
  cv::split(hsv, channels);
  cv::inRange(channels[1], cv::Scalar(params.s_min), cv::Scalar(255), mask);
  cv::Mat v_mask;
  cv::inRange(channels[2], cv::Scalar(params.v_min), cv::Scalar(params.v_max), v_mask);
  cv::bitwise_and(mask, v_mask, mask);
  if (cv::countNonZero(mask) < 50) mask.release();

  const int hist_size[] = {std::max(1, params.hist_h_bins),
                           std::max(1, params.hist_s_bins)};
  const float h_ranges[] = {0.0f, 180.0f};
  const float s_ranges[] = {0.0f, 256.0f};
  const float* ranges[] = {h_ranges, s_ranges};
  const int channels_idx[] = {0, 1};
  cv::Mat hist;
  cv::calcHist(&hsv, 1, channels_idx, mask, hist, 2, hist_size, ranges, true, false);
  if (hist.empty()) return cv::Mat();
  cv::normalize(hist, hist, 1.0, 0.0, cv::NORM_L1);
  hist.convertTo(hist, CV_32F);
  return hist;
}

float AssocTracker::hist_distance(const cv::Mat& a, const cv::Mat& b) {
  if (a.empty() || b.empty()) return 1.0f;
  return static_cast<float>(cv::compareHist(a, b, cv::HISTCMP_BHATTACHARYYA));
}

void AssocTracker::record_init_frame(bool hit) {
  const int win = std::max(1, p.init_window_size);
  init_hit_history_.push_back(hit);
  if (static_cast<int>(init_hit_history_.size()) > win) {
    init_hit_history_.erase(init_hit_history_.begin(),
                            init_hit_history_.begin() +
                                (init_hit_history_.size() - static_cast<std::size_t>(win)));
  }
}

bool AssocTracker::init_graduation_ready() const {
  if (p.init_required_hits > 0) return init_window_hits() >= p.init_required_hits;
  return consecutive_hits >= p.init_confirm_frames;
}

void AssocTracker::clear_lost_candidate() {
  lost_candidate_valid_ = false;
  lost_candidate_box_ = {0.0f, 0.0f, 0.0f, 0.0f};
  lost_candidate_hits_ = 0;
  lost_candidate_velocity_ = cv::Point2f(0.0f, 0.0f);
}

void AssocTracker::clear_tracking_candidate() {
  tracking_candidate_valid_ = false;
  tracking_candidate_box_ = {0.0f, 0.0f, 0.0f, 0.0f};
  tracking_candidate_hits_ = 0;
  tracking_candidate_velocity_ = cv::Point2f(0.0f, 0.0f);
}

bool AssocTracker::note_lost_candidate(const Detection& det, bool allow_far_motion) {
  const int confirm_frames = std::max(1, p.lost_reacquire_confirm_frames);
  const auto det_box = det.as_xywh();
  if (confirm_frames <= 1) {
    lost_candidate_valid_ = true;
    lost_candidate_box_ = det_box;
    lost_candidate_hits_ = 1;
    lost_candidate_velocity_ = cv::Point2f(0.0f, 0.0f);
    return true;
  }
  if (!lost_candidate_valid_) {
    lost_candidate_valid_ = true;
    lost_candidate_box_ = det_box;
    lost_candidate_hits_ = 1;
    lost_candidate_velocity_ = cv::Point2f(0.0f, 0.0f);
    return false;
  }
  const bool same = candidate_boxes_are_stable(
      lost_candidate_box_, det_box, p.lost_reacquire_iou_min,
      allow_far_motion ? p.tracking_switch_candidate_dist_ratio : 2.0f,
      allow_far_motion ? p.tracking_switch_candidate_dist_abs_min : 12.0f);
  if (same) {
    ++lost_candidate_hits_;
    lost_candidate_velocity_ = updated_candidate_velocity(
        lost_candidate_velocity_, lost_candidate_box_, det_box, p.velocity_lr);
  } else {
    lost_candidate_hits_ = 1;
    lost_candidate_velocity_ = cv::Point2f(0.0f, 0.0f);
  }
  lost_candidate_box_ = det_box;
  return lost_candidate_hits_ >= confirm_frames;
}

bool AssocTracker::note_tracking_candidate(const Detection& det) {
  const int confirm_frames = std::max(1, p.tracking_switch_confirm_frames);
  const auto det_box = det.as_xywh();
  if (confirm_frames <= 1) {
    tracking_candidate_valid_ = true;
    tracking_candidate_box_ = det_box;
    tracking_candidate_hits_ = 1;
    tracking_candidate_velocity_ = cv::Point2f(0.0f, 0.0f);
    return true;
  }
  if (!tracking_candidate_valid_) {
    tracking_candidate_valid_ = true;
    tracking_candidate_box_ = det_box;
    tracking_candidate_hits_ = 1;
    tracking_candidate_velocity_ = cv::Point2f(0.0f, 0.0f);
    return false;
  }
  const bool same = candidate_boxes_are_stable(
      tracking_candidate_box_, det_box, p.tracking_switch_candidate_iou_min,
      p.tracking_switch_candidate_dist_ratio,
      p.tracking_switch_candidate_dist_abs_min);
  if (same) {
    ++tracking_candidate_hits_;
    tracking_candidate_velocity_ = updated_candidate_velocity(
        tracking_candidate_velocity_, tracking_candidate_box_, det_box, p.velocity_lr);
  } else {
    tracking_candidate_hits_ = 1;
    tracking_candidate_velocity_ = cv::Point2f(0.0f, 0.0f);
  }
  tracking_candidate_box_ = det_box;
  return tracking_candidate_hits_ >= confirm_frames;
}

bool AssocTracker::far_candidate_is_plausible(
    const cv::Mat& bgr_img,
    const Detection& det,
    const std::array<float, 4>& reference) const {
  if (!has_box_ || hist_.empty()) return false;
  if (det.confidence < p.tracking_far_candidate_conf_min) return false;
  const float area_ratio = det.area() / std::max(1.0f, box_area(reference));
  if (area_ratio < 0.4f || area_ratio > 2.5f) return false;
  const cv::Mat det_hist = compute_hs_hist(bgr_img, det.as_xywh(), p);
  return !det_hist.empty() && hist_distance(hist_, det_hist) <= p.tracking_far_candidate_hist_dist;
}

int AssocTracker::select_far_candidate(
    const cv::Mat& bgr_img,
    const std::vector<Detection>& detections,
    const std::array<float, 4>* pending_box) const {
  if (!p.tracking_far_candidate_enable || detections.size() != 1) return -1;
  const std::array<float, 4>* reference = pending_box;
  if (reference == nullptr) reference = has_box_ ? &box_ : nullptr;
  if (reference == nullptr || !far_candidate_is_plausible(bgr_img, detections[0], *reference)) {
    return -1;
  }
  return 0;
}

int AssocTracker::find_stable_tracking_candidate(
    const cv::Mat& bgr_img,
    const std::vector<Detection>& detections) const {
  if (!tracking_candidate_valid_ || detections.empty()) return -1;
  std::vector<std::pair<float, int>> plausible;
  const float old_cx = box_cx(tracking_candidate_box_);
  const float old_cy = box_cy(tracking_candidate_box_);
  const float old_diag = std::max(1.0f, box_diag(tracking_candidate_box_));
  const float old_area = std::max(1.0f, box_area(tracking_candidate_box_));
  for (std::size_t i = 0; i < detections.size(); ++i) {
    const auto candidate = detections[i].as_xywh();
    if (!candidate_boxes_are_stable(
            tracking_candidate_box_, candidate,
            p.tracking_switch_candidate_iou_min,
            p.tracking_switch_candidate_dist_ratio,
            p.tracking_switch_candidate_dist_abs_min)) {
      continue;
    }
    if (!far_candidate_is_plausible(bgr_img, detections[i], tracking_candidate_box_)) {
      continue;
    }
    const float center_dist = std::hypot(detections[i].cx() - old_cx,
                                         detections[i].cy() - old_cy);
    const float area_ratio = std::max(kEpsilon, detections[i].area() / old_area);
    const float score = center_dist / old_diag + 0.25f * std::fabs(std::log(area_ratio));
    plausible.emplace_back(score, static_cast<int>(i));
  }
  if (plausible.size() != 1) return -1;
  return plausible.front().second;
}

void AssocTracker::install_tracking_candidate(const cv::Mat& bgr_img,
                                              const Detection& det,
                                              int det_idx,
                                              float used_inflate) {
  const cv::Point2f candidate_velocity = tracking_candidate_velocity_;
  apply_update(bgr_img, det, std::numeric_limits<float>::infinity(), false);
  if (p.use_velocity) velocity_ = candidate_velocity;
  missed_streak = 0;
  clear_lost_candidate();
  clear_tracking_candidate();
  last_match_idx = det_idx;
  last_cost = std::numeric_limits<float>::infinity();
  last_step_hit = true;
  last_inflate = used_inflate;
}

bool AssocTracker::is_tracking_switch_like(const Detection& /*det*/) const {
  // The Python implementation currently returns False before its historical
  // switch detector body. Preserve that observable behavior byte-for-byte.
  return false;
}

int AssocTracker::pick_initial(const std::vector<Detection>& detections,
                               const cv::Point2f* image_center) const {
  int best = -1;
  const float threshold = p.init_conf_threshold;
  if (p.init_strategy == "center" && image_center != nullptr) {
    float best_dist = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < detections.size(); ++i) {
      if (detections[i].confidence < threshold) continue;
      const float dx = detections[i].cx() - image_center->x;
      const float dy = detections[i].cy() - image_center->y;
      const float dist = dx * dx + dy * dy;
      if (dist < best_dist) {
        best_dist = dist;
        best = static_cast<int>(i);
      }
    }
    return best;
  }
  float best_conf = -std::numeric_limits<float>::infinity();
  for (std::size_t i = 0; i < detections.size(); ++i) {
    if (detections[i].confidence >= threshold && detections[i].confidence > best_conf) {
      best_conf = detections[i].confidence;
      best = static_cast<int>(i);
    }
  }
  return best;
}

void AssocTracker::step_init(const cv::Mat& bgr_img,
                             const std::vector<Detection>& detections,
                             const cv::Point2f* image_center) {
  if (detections.empty()) {
    note_init_miss();
    record_init_frame(false);
    return;
  }
  const int idx = pick_initial(detections, image_center);
  if (idx < 0) {
    note_init_miss();
    record_init_frame(false);
    return;
  }
  const Detection& initial = detections[static_cast<std::size_t>(idx)];
  if (!has_box_) {
    box_ = initial.as_xywh();
    has_box_ = true;
    hist_ = compute_hs_hist(bgr_img, box_, p);
    confidence = initial.confidence;
    consecutive_hits = 1;
    init_missed_streak = 0;
    last_match_idx = idx;
    last_cost = 0.0f;
    last_step_hit = true;
    record_init_frame(true);
    if (!hist_.empty() && init_graduation_ready()) {
      state = TrackerState::TRACKING;
      missed_streak = 0;
      init_hit_history_.clear();
      clear_lost_candidate();
      clear_tracking_candidate();
    }
    return;
  }

  int best_idx = -1;
  const CostBreak cost = associate(bgr_img, detections, 1.2f, &best_idx);
  if (best_idx < 0) {
    box_ = initial.as_xywh();
    has_box_ = true;
    hist_ = compute_hs_hist(bgr_img, box_, p);
    consecutive_hits = 1;
    init_missed_streak = 0;
    last_match_idx = idx;
    last_step_hit = false;
    init_hit_history_.clear();
    clear_tracking_candidate();
    record_init_frame(true);
    return;
  }

  apply_update(bgr_img, detections[static_cast<std::size_t>(best_idx)], cost.total);
  ++consecutive_hits;
  init_missed_streak = 0;
  last_match_idx = best_idx;
  last_cost = cost.total;
  last_step_hit = true;
  record_init_frame(true);
  if (!hist_.empty() && init_graduation_ready()) {
    state = TrackerState::TRACKING;
    missed_streak = 0;
    init_hit_history_.clear();
    clear_lost_candidate();
    clear_tracking_candidate();
  }
}

void AssocTracker::note_init_miss() {
  last_match_idx = -1;
  last_cost = std::numeric_limits<float>::infinity();
  last_step_hit = false;
  if (!has_box_) {
    consecutive_hits = 0;
    init_missed_streak = 0;
    return;
  }
  ++init_missed_streak;
  if (init_missed_streak > p.init_candidate_max_missed) {
    has_box_ = false;
    box_ = {0.0f, 0.0f, 0.0f, 0.0f};
    hist_.release();
    confidence = 0.0f;
    consecutive_hits = 0;
    init_missed_streak = 0;
    init_hit_history_.clear();
    clear_tracking_candidate();
  }
}

void AssocTracker::step_tracking(const cv::Mat& bgr_img,
                                 const std::vector<Detection>& detections) {
  int best_idx = -1;
  CostBreak cost = associate(bgr_img, detections, 1.0f, &best_idx);
  float used_inflate = 1.0f;
  if (best_idx < 0 && !detections.empty() && p.miss_retry_inflate > 1.0f) {
    cost = associate(bgr_img, detections, p.miss_retry_inflate, &best_idx);
    used_inflate = p.miss_retry_inflate;
  }

  const bool had_pending = tracking_candidate_pending();
  const int pending_idx = find_stable_tracking_candidate(bgr_img, detections);
  if (had_pending && pending_idx < 0) clear_tracking_candidate();
  if (pending_idx >= 0 &&
      (best_idx < 0 || is_tracking_switch_like(detections[static_cast<std::size_t>(best_idx)]))) {
    const Detection& det = detections[static_cast<std::size_t>(pending_idx)];
    if (!note_tracking_candidate(det)) {
      record_tracking_miss(std::numeric_limits<float>::infinity(), used_inflate);
      return;
    }
    install_tracking_candidate(bgr_img, det, pending_idx, used_inflate);
    return;
  }

  if (best_idx < 0) {
    const int far_idx = select_far_candidate(
        bgr_img, detections, tracking_candidate_valid_ ? &tracking_candidate_box_ : nullptr);
    if (far_idx >= 0) {
      const Detection& det = detections[static_cast<std::size_t>(far_idx)];
      if (!note_tracking_candidate(det)) {
        record_tracking_miss(std::numeric_limits<float>::infinity(), used_inflate);
        return;
      }
      install_tracking_candidate(bgr_img, det, far_idx, used_inflate);
      return;
    }
    clear_tracking_candidate();
    record_tracking_miss(std::numeric_limits<float>::infinity(), used_inflate);
    return;
  }

  const Detection& det = detections[static_cast<std::size_t>(best_idx)];
  bool confirmed_switch = false;
  if (is_tracking_switch_like(det)) {
    if (!has_box_ || !far_candidate_is_plausible(bgr_img, det, box_)) {
      clear_tracking_candidate();
      record_tracking_miss(cost.total, used_inflate);
      return;
    }
    if (!note_tracking_candidate(det)) {
      record_tracking_miss(cost.total, used_inflate);
      return;
    }
    confirmed_switch = true;
  } else {
    clear_tracking_candidate();
  }
  apply_update(bgr_img, det, cost.total, !confirmed_switch);
  missed_streak = 0;
  clear_lost_candidate();
  clear_tracking_candidate();
  last_match_idx = best_idx;
  last_cost = cost.total;
  last_step_hit = true;
  last_inflate = used_inflate;
}

void AssocTracker::record_tracking_miss(float cost, float used_inflate) {
  ++missed_streak;
  coast_box();
  last_match_idx = -1;
  last_cost = cost;
  last_step_hit = false;
  last_inflate = used_inflate;
  if (missed_streak >= p.max_missed_tracking) {
    state = TrackerState::LOST;
    lost_frames = 0;
    clear_lost_candidate();
    clear_tracking_candidate();
  }
}

void AssocTracker::step_lost(const cv::Mat& bgr_img,
                             const std::vector<Detection>& detections) {
  ++lost_frames;
  int best_idx = -1;
  CostBreak cost = associate(bgr_img, detections, p.lost_gate_inflate, &best_idx);
  bool far_candidate = false;
  if (best_idx < 0) {
    best_idx = select_far_candidate(
        bgr_img, detections, lost_candidate_valid_ ? &lost_candidate_box_ : nullptr);
    if (best_idx >= 0) {
      cost = CostBreak();
      far_candidate = true;
    }
  }
  if (best_idx >= 0) {
    const Detection& det = detections[static_cast<std::size_t>(best_idx)];
    if (!note_lost_candidate(det, far_candidate)) {
      last_match_idx = -1;
      last_cost = cost.total;
      last_step_hit = false;
      last_inflate = p.lost_gate_inflate;
      if (lost_frames >= p.max_lost_frames) reset();
      return;
    }
    const cv::Point2f candidate_velocity = lost_candidate_velocity_;
    apply_update(bgr_img, det, cost.total, false);
    if (p.use_velocity) velocity_ = candidate_velocity;
    state = TrackerState::TRACKING;
    missed_streak = 0;
    lost_frames = 0;
    clear_lost_candidate();
    clear_tracking_candidate();
    last_match_idx = best_idx;
    last_cost = cost.total;
    last_step_hit = true;
    last_inflate = p.lost_gate_inflate;
    return;
  }
  last_match_idx = -1;
  last_cost = std::numeric_limits<float>::infinity();
  last_step_hit = false;
  last_inflate = p.lost_gate_inflate;
  clear_lost_candidate();
  clear_tracking_candidate();
  if (lost_frames >= p.max_lost_frames) reset();
}

AssocTracker::CostBreak AssocTracker::associate(
    const cv::Mat& bgr_img,
    const std::vector<Detection>& detections,
    float inflate,
    int* best_idx) const {
  if (best_idx != nullptr) *best_idx = -1;
  CostBreak best;
  if (detections.empty() || !has_box_ || hist_.empty()) return best;

  float px = box_[0];
  float py = box_[1];
  const float pw = box_[2];
  const float ph = box_[3];
  if (p.use_velocity) {
    px += velocity_.x;
    py += velocity_.y;
  }
  const std::array<float, 4> pred_box{{px, py, pw, ph}};
  const float pcx = box_cx(pred_box);
  const float pcy = box_cy(pred_box);
  const float diag = std::max(1.0f, box_diag(pred_box));
  const float gate_dist = std::max(p.gate_dist_ratio * inflate * diag,
                                   p.gate_dist_abs_min * inflate);
  const float gate_area_min = p.gate_area_ratio_min / std::max(inflate, kEpsilon);
  const float gate_area_max = p.gate_area_ratio_max * inflate;
  const float gate_hist = std::min(1.0f, p.gate_hist_dist * inflate);
  const float gate_iou = state == TrackerState::LOST
                             ? std::max(0.0f, p.lost_gate_iou_min)
                             : std::max(0.0f, p.gate_iou_min / std::max(1.0f, inflate));
  const float area_self = std::max(1.0f, pw * ph);

  for (std::size_t i = 0; i < detections.size(); ++i) {
    const Detection& det = detections[i];
    const float dist = std::hypot(det.cx() - pcx, det.cy() - pcy);
    if (dist > gate_dist) continue;
    const float area_ratio = det.area() / area_self;
    if (area_ratio < gate_area_min || area_ratio > gate_area_max) continue;
    const auto det_box = det.as_xywh();
    const float iou = bbox_iou_xywh(pred_box, det_box);
    if (gate_iou > 0.0f && iou < gate_iou) continue;
    const cv::Mat det_hist = compute_hs_hist(bgr_img, det_box, p);
    if (det_hist.empty()) continue;
    const float h_dist = hist_distance(hist_, det_hist);
    if (h_dist > gate_hist) continue;

    const float d_cost = dist / std::max(1.0e-3f, gate_dist);
    const float denom = std::log(std::max(1.0f + kEpsilon, p.gate_area_ratio_max));
    const float s_cost = std::min(1.0f, std::fabs(std::log(std::max(kEpsilon, area_ratio))) /
                                                   std::max(1.0e-3f, denom));
    const float h_cost = std::min(1.0f, h_dist / std::max(1.0e-3f, p.gate_hist_dist));
    const float iou_cost = 1.0f - std::min(1.0f, std::max(0.0f, iou));
    const float total = p.w_dist * d_cost + p.w_area * s_cost +
                        p.w_hist * h_cost + p.w_iou * iou_cost;
    if (total < best.total) {
      best = CostBreak{total, d_cost, s_cost, h_cost, iou_cost};
      if (best_idx != nullptr) *best_idx = static_cast<int>(i);
    }
  }
  return best;
}

void AssocTracker::apply_update(const cv::Mat& bgr_img,
                                const Detection& det,
                                float cost,
                                bool blend_box) {
  const auto new_box = det.as_xywh();
  if (blend_box && has_box_) {
    const float old_cx = box_cx(box_);
    const float old_cy = box_cy(box_);
    const float new_cx = box_cx(new_box);
    const float new_cy = box_cy(new_box);
    const float lr = p.velocity_lr;
    const cv::Point2f instant(new_cx - old_cx, new_cy - old_cy);
    velocity_ = velocity_ * (1.0f - lr) + instant * lr;
    const float a = p.box_blend_alpha;
    for (int i = 0; i < 4; ++i) box_[i] = a * new_box[i] + (1.0f - a) * box_[i];
  } else {
    box_ = new_box;
    has_box_ = true;
    velocity_ = cv::Point2f(0.0f, 0.0f);
  }

  if (cost <= p.hist_update_cost_th) {
    const cv::Mat det_hist = compute_hs_hist(bgr_img, new_box, p);
    if (!det_hist.empty()) {
      if (hist_.empty()) {
        hist_ = det_hist;
      } else {
        const float beta = p.hist_blend_beta;
        hist_ = (1.0f - beta) * hist_ + beta * det_hist;
        const double sum = cv::sum(hist_)[0];
        if (sum > 1.0e-6) hist_ /= static_cast<float>(sum);
      }
    }
  }
  confidence = det.confidence;
}

void AssocTracker::coast_box() {
  if (!has_box_ || !p.use_velocity) return;
  box_[0] += velocity_.x;
  box_[1] += velocity_.y;
  velocity_ *= 0.9f;
}

TrackerStepResult AssocTracker::step(const cv::Mat& bgr_img,
                                     const std::vector<Detection>& detections,
                                     const cv::Point2f* image_center) {
  last_step_hit = false;
  last_inflate = 1.0f;
  if (state == TrackerState::INITIALIZING) {
    step_init(bgr_img, detections, image_center);
  } else if (state == TrackerState::TRACKING) {
    step_tracking(bgr_img, detections);
  } else {
    step_lost(bgr_img, detections);
  }
  TrackerStepResult result;
  result.state = state;
  result.has_box = has_box_;
  result.box = box_;
  result.confidence = confidence;
  return result;
}

}  // namespace assoc_tracker_dual

