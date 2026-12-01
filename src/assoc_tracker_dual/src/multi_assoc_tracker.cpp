#include "assoc_tracker_dual/multi_assoc_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numeric>
#include <stdexcept>

#include <opencv2/imgproc.hpp>

namespace assoc_tracker_dual {
namespace {

constexpr float kEpsilon = 1.0e-6f;
constexpr double kInfCost = std::numeric_limits<double>::infinity();

float box_area(const std::array<float, 4>& b) {
  return std::max(0.0f, b[2]) * std::max(0.0f, b[3]);
}
float box_cx(const std::array<float, 4>& b) { return b[0] + 0.5f * b[2]; }
float box_cy(const std::array<float, 4>& b) { return b[1] + 0.5f * b[3]; }
float box_diag(const std::array<float, 4>& b) { return std::hypot(b[2], b[3]); }

float bbox_iou_xywh(const std::array<float, 4>& a,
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
  const float uni = box_area(a) + box_area(b) - inter;
  return uni <= kEpsilon ? 0.0f : inter / uni;
}

// Mirrors assoc_tracker_core.candidate_boxes_are_stable().
bool candidate_boxes_are_stable(const std::array<float, 4>& old_box,
                                const std::array<float, 4>& new_box,
                                float iou_min, float dist_ratio = 2.0f,
                                float dist_abs_min = 12.0f) {
  const float iou = bbox_iou_xywh(old_box, new_box);
  const float dx = box_cx(new_box) - box_cx(old_box);
  const float dy = box_cy(new_box) - box_cy(old_box);
  const float center_dist = std::hypot(dx, dy);
  const float max_step =
      std::max(dist_abs_min,
               dist_ratio * std::max(box_diag(old_box), box_diag(new_box)));
  const float area_ratio = std::max(1.0f, box_area(new_box)) /
                           std::max(1.0f, box_area(old_box));
  const bool area_ok = area_ratio >= 0.4f && area_ratio <= 2.5f;
  const float min_iou = std::max(0.0f, iou_min);
  const bool iou_ok = min_iou <= 0.0f ? iou > 0.0f : iou >= min_iou;
  return iou_ok || (area_ok && center_dist <= max_step);
}

cv::Point2f updated_candidate_velocity(const cv::Point2f& previous,
                                       const std::array<float, 4>& old_box,
                                       const std::array<float, 4>& new_box,
                                       float velocity_lr) {
  const float lr = std::min(1.0f, std::max(0.0f, velocity_lr));
  const cv::Point2f instant(box_cx(new_box) - box_cx(old_box),
                            box_cy(new_box) - box_cy(old_box));
  return previous * (1.0f - lr) + instant * lr;
}

// Same HSV H-S histogram as the single-target tracker (assoc_tracker.cpp).
cv::Mat compute_hs_hist(const cv::Mat& bgr_img,
                        const std::array<float, 4>& bbox,
                        const AssocParams& params) {
  if (bgr_img.empty() || bbox[2] <= 2.0f || bbox[3] <= 2.0f) return cv::Mat();

  const int width = bgr_img.cols;
  const int height = bgr_img.rows;
  const float cx = bbox[0] + 0.5f * bbox[2];
  const float cy = bbox[1] + 0.5f * bbox[3];
  const float iw = std::max(2.0f, bbox[2] * params.hist_inner_ratio);
  const float ih = std::max(2.0f, bbox[3] * params.hist_inner_ratio);
  // Python uses int(round(...)), i.e. ties-to-even; nearbyint matches that with
  // the default FE_TONEAREST mode. lround would round .5 away from zero and
  // shift the ROI by one pixel on small targets, changing the histogram.
  int x0 = static_cast<int>(std::nearbyint(cx - 0.5f * iw));
  int y0 = static_cast<int>(std::nearbyint(cy - 0.5f * ih));
  int x1 = static_cast<int>(std::nearbyint(cx + 0.5f * iw));
  int y1 = static_cast<int>(std::nearbyint(cy + 0.5f * ih));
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
  cv::inRange(channels[2], cv::Scalar(params.v_min), cv::Scalar(params.v_max),
              v_mask);
  cv::bitwise_and(mask, v_mask, mask);
  if (cv::countNonZero(mask) < 50) mask.release();

  const int hist_size[] = {std::max(1, params.hist_h_bins),
                           std::max(1, params.hist_s_bins)};
  const float h_ranges[] = {0.0f, 180.0f};
  const float s_ranges[] = {0.0f, 256.0f};
  const float* ranges[] = {h_ranges, s_ranges};
  const int channels_idx[] = {0, 1};
  cv::Mat hist;
  cv::calcHist(&hsv, 1, channels_idx, mask, hist, 2, hist_size, ranges, true,
               false);
  if (hist.empty()) return cv::Mat();
  cv::normalize(hist, hist, 1.0, 0.0, cv::NORM_L1);
  hist.convertTo(hist, CV_32F);
  return hist;
}

float hist_distance(const cv::Mat& a, const cv::Mat& b) {
  if (a.empty() || b.empty()) return 1.0f;
  return static_cast<float>(cv::compareHist(a, b, cv::HISTCMP_BHATTACHARYYA));
}

// Mirrors multi_assoc_tracker_core._area_log_cost().
float area_log_cost(float area_ratio, float area_ratio_max) {
  const float denom = std::abs(std::log(std::max(area_ratio_max, 1.000001f)));
  return std::min(1.0f, std::abs(std::log(std::max(area_ratio, 1e-6f))) /
                            std::max(denom, 1e-6f));
}

cv::Mat normalize_hist(const cv::Mat& hist) {
  const double total = cv::sum(hist)[0];
  if (total > 1e-6) return hist / static_cast<float>(total);
  return hist.clone();
}

std::array<float, 4> det_xywh(const Detection& d) { return d.as_xywh(); }

// ---------------------------------------------------------------------------
// Hungarian assignment (shortest augmenting path with potentials).
// The Python module uses scipy.optimize.linear_sum_assignment; the objective
// is identical (maximise finite matches, then minimise total cost) but exact
// tie-breaking may differ.
// ---------------------------------------------------------------------------
void solve_square(const std::vector<double>& a, int n,
                  std::vector<int>* row_to_col) {
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> u(n + 1, 0.0), v(n + 1, 0.0);
  std::vector<int> p(n + 1, 0), way(n + 1, 0);
  for (int i = 1; i <= n; ++i) {
    p[0] = i;
    int j0 = 0;
    std::vector<double> minv(n + 1, inf);
    std::vector<char> used(n + 1, 0);
    do {
      used[j0] = 1;
      const int i0 = p[j0];
      double delta = inf;
      int j1 = -1;
      for (int j = 1; j <= n; ++j) {
        if (used[j]) continue;
        const double cur = a[static_cast<size_t>(i0 - 1) * n + (j - 1)] - u[i0] -
                           v[j];
        if (cur < minv[j]) {
          minv[j] = cur;
          way[j] = j0;
        }
        if (minv[j] < delta) {
          delta = minv[j];
          j1 = j;
        }
      }
      for (int j = 0; j <= n; ++j) {
        if (used[j]) {
          u[p[j]] += delta;
          v[j] -= delta;
        } else {
          minv[j] -= delta;
        }
      }
      j0 = j1;
      if (j0 < 0) break;
    } while (p[j0] != 0);
    do {
      const int j1 = way[j0];
      p[j0] = p[j1];
      j0 = j1;
    } while (j0);
  }
  row_to_col->assign(n, -1);
  for (int j = 1; j <= n; ++j) {
    if (p[j] > 0) (*row_to_col)[static_cast<size_t>(p[j] - 1)] = j - 1;
  }
}

struct MatchRow {
  int row = -1;
  int col = -1;
  double cost = 0.0;
};

void hungarian_assign(const std::vector<double>& cost, int cols_total,
                      const std::vector<int>& rows,
                      const std::vector<int>& cols,
                      std::vector<MatchRow>* matches,
                      std::vector<int>* unmatched_rows,
                      std::vector<int>* unmatched_cols) {
  matches->clear();
  unmatched_rows->clear();
  unmatched_cols->clear();
  if (rows.empty() || cols.empty()) {
    *unmatched_rows = rows;
    *unmatched_cols = cols;
    return;
  }

  const int r = static_cast<int>(rows.size());
  const int c = static_cast<int>(cols.size());
  std::vector<double> sub(static_cast<size_t>(r) * c, kInfCost);
  double max_valid = -1e18;
  bool any_valid = false;
  for (int i = 0; i < r; ++i) {
    for (int j = 0; j < c; ++j) {
      const double v =
          cost[static_cast<size_t>(rows[i]) * cols_total + cols[j]];
      if (std::isfinite(v)) {
        sub[static_cast<size_t>(i) * c + j] = v;
        max_valid = std::max(max_valid, v);
        any_valid = true;
      }
    }
  }
  if (!any_valid) {
    *unmatched_rows = rows;
    *unmatched_cols = cols;
    return;
  }

  const double invalid_cost = std::max(1.0e6, max_valid * 1000.0 + 1.0);
  const int n = std::max(r, c);
  std::vector<double> work(static_cast<size_t>(n) * n, invalid_cost);
  for (int i = 0; i < r; ++i)
    for (int j = 0; j < c; ++j) {
      const double v = sub[static_cast<size_t>(i) * c + j];
      if (std::isfinite(v)) work[static_cast<size_t>(i) * n + j] = v;
    }

  std::vector<int> assignment;
  solve_square(work, n, &assignment);

  std::vector<char> used_rows(r, 0), used_cols(c, 0);
  for (int i = 0; i < r; ++i) {
    const int j = assignment[static_cast<size_t>(i)];
    if (j < 0 || j >= c) continue;
    const double v = sub[static_cast<size_t>(i) * c + j];
    if (!std::isfinite(v)) continue;
    matches->push_back(
        MatchRow{rows[i], cols[j],
                 cost[static_cast<size_t>(rows[i]) * cols_total + cols[j]]});
    used_rows[i] = 1;
    used_cols[j] = 1;
  }
  for (int i = 0; i < r; ++i)
    if (!used_rows[i]) unmatched_rows->push_back(rows[i]);
  for (int j = 0; j < c; ++j)
    if (!used_cols[j]) unmatched_cols->push_back(cols[j]);
}

}  // namespace

// ---------------------------------------------------------------------------
// IffAccumulator
// ---------------------------------------------------------------------------
void IffAccumulator::observe(int cls_value) {
  const int cls = cls_value;
  if (cls != 0) last = cls;
  if (!enable) return;
  if (cls == 0) return;
  const double decay = 1.0 - 1.0 / std::max(1, window);
  ours *= decay;
  baji *= decay;
  if (cls == 2) {
    ours += 1.0;
  } else if (cls == 1) {
    baji += 1.0;
  }
  total = static_cast<int>(ours + baji);
}

std::pair<int, float> IffAccumulator::vote() const {
  if (!enable || total < min_obs) return {last, 0.0f};
  const double valid = ours + baji;
  if (valid < 1e-6) return {last, 0.0f};
  if (ours >= baji) return {2, static_cast<float>(ours / valid)};
  return {1, static_cast<float>(baji / valid)};
}

void IffAccumulator::reset() {
  ours = 0.0;
  baji = 0.0;
  total = 0;
  last = 0;
}

void IffAccumulator::merge(const IffAccumulator& other) {
  ours = other.ours;
  baji = other.baji;
  total = other.total;
  last = other.last;
}

void IffAccumulator::configure(int window_, int min_obs_, bool enable_) {
  window = std::max(1, window_);
  min_obs = std::max(1, min_obs_);
  enable = enable_;
}

// ---------------------------------------------------------------------------
// DetHistCache
// ---------------------------------------------------------------------------
const cv::Mat& DetHistCache::get(int idx) const {
  static const cv::Mat kEmpty;
  const auto it = entries.find(idx);
  return it == entries.end() ? kEmpty : it->second;
}

void DetHistCache::set(int idx, cv::Mat value) { entries[idx] = std::move(value); }

// ---------------------------------------------------------------------------
// MultiTrack
// ---------------------------------------------------------------------------
MultiTrack::MultiTrack(const MultiAssocParams& params, int track_id)
    : p(params), id(track_id) {
  iff = IffAccumulator(p.iff_temporal_window, p.iff_temporal_min_obs,
                       p.iff_temporal_enable);
}

float MultiTrack::area() const {
  if (!has_box_) return 0.0f;
  return std::max(0.0f, box_[2]) * std::max(0.0f, box_[3]);
}

std::array<float, 4> MultiTrack::predicted_box() const {
  std::array<float, 4> out = box_;
  if (p.use_velocity) {
    out[0] += velocity_.x;
    out[1] += velocity_.y;
  }
  return out;
}

void MultiTrack::record_init_frame(bool hit) {
  const int win = std::max(1, p.init_window_size);
  init_hit_history.push_back(hit);
  if (static_cast<int>(init_hit_history.size()) > win) {
    init_hit_history.erase(init_hit_history.begin(),
                           init_hit_history.begin() +
                               (init_hit_history.size() - win));
  }
}

int MultiTrack::init_window_hits() const {
  return static_cast<int>(
      std::count(init_hit_history.begin(), init_hit_history.end(), true));
}

bool MultiTrack::init_graduation_ready() const {
  if (p.init_required_hits > 0) return init_window_hits() >= p.init_required_hits;
  return consecutive_hits >= p.init_confirm_frames;
}

void MultiTrack::clear_lost_candidate() {
  const bool had = lost_cand_valid;
  lost_cand_valid = false;
  lost_cand_hits = 0;
  if (had) lost_cand_velocity_ = cv::Point2f(0.0f, 0.0f);
}

void MultiTrack::clear_tracking_candidate() {
  const bool had = track_cand_valid;
  track_cand_valid = false;
  track_cand_hits = 0;
  if (had) track_cand_velocity_ = cv::Point2f(0.0f, 0.0f);
}

bool MultiTrack::note_lost_candidate(const Detection& det) {
  const int confirm_frames = std::max(1, p.lost_reacquire_confirm_frames);
  const auto det_box = det.as_xywh();
  if (confirm_frames <= 1) {
    lost_cand_valid = true;
    lost_cand_box_ = det_box;
    lost_cand_hits = 1;
    lost_cand_velocity_ = cv::Point2f(0.0f, 0.0f);
    return true;
  }
  if (!lost_cand_valid) {
    lost_cand_valid = true;
    lost_cand_box_ = det_box;
    lost_cand_hits = 1;
    lost_cand_velocity_ = cv::Point2f(0.0f, 0.0f);
    return false;
  }
  if (candidate_boxes_are_stable(lost_cand_box_, det_box,
                                 p.lost_reacquire_iou_min)) {
    ++lost_cand_hits;
    lost_cand_velocity_ = updated_candidate_velocity(
        lost_cand_velocity_, lost_cand_box_, det_box, p.velocity_lr);
  } else {
    lost_cand_hits = 1;
    lost_cand_velocity_ = cv::Point2f(0.0f, 0.0f);
  }
  lost_cand_box_ = det_box;
  return lost_cand_hits >= confirm_frames;
}

bool MultiTrack::note_tracking_candidate(const Detection& det) {
  const int confirm_frames = std::max(1, p.tracking_switch_confirm_frames);
  const auto det_box = det.as_xywh();
  if (confirm_frames <= 1) {
    track_cand_valid = true;
    track_cand_box_ = det_box;
    track_cand_hits = 1;
    track_cand_velocity_ = cv::Point2f(0.0f, 0.0f);
    return true;
  }
  if (!track_cand_valid) {
    track_cand_valid = true;
    track_cand_box_ = det_box;
    track_cand_hits = 1;
    track_cand_velocity_ = cv::Point2f(0.0f, 0.0f);
    return false;
  }
  if (candidate_boxes_are_stable(track_cand_box_, det_box,
                                 p.tracking_switch_candidate_iou_min,
                                 p.tracking_switch_candidate_dist_ratio,
                                 p.tracking_switch_candidate_dist_abs_min)) {
    ++track_cand_hits;
    track_cand_velocity_ = updated_candidate_velocity(
        track_cand_velocity_, track_cand_box_, det_box, p.velocity_lr);
  } else {
    track_cand_hits = 1;
    track_cand_velocity_ = cv::Point2f(0.0f, 0.0f);
  }
  track_cand_box_ = det_box;
  return track_cand_hits >= confirm_frames;
}

bool MultiTrack::is_tracking_switch_like(const Detection& det) const {
  if (!has_box_) return false;
  const float bx = box_[0], by = box_[1], bw = box_[2], bh = box_[3];
  float pred_x = bx, pred_y = by;
  if (p.use_velocity) {
    pred_x += velocity_.x;
    pred_y += velocity_.y;
  }
  const std::array<float, 4> cur_box{{bx, by, bw, bh}};
  const std::array<float, 4> pred_box{{pred_x, pred_y, bw, bh}};
  const auto det_box = det.as_xywh();
  const float diag = std::max(1.0f, std::hypot(bw, bh));
  const float dist_gate =
      std::max(p.tracking_switch_dist_abs_min, p.tracking_switch_dist_ratio * diag);
  const float cur_cx = bx + 0.5f * bw, cur_cy = by + 0.5f * bh;
  const float pred_cx = pred_x + 0.5f * bw, pred_cy = pred_y + 0.5f * bh;
  const float det_cx = det_box[0] + 0.5f * det_box[2];
  const float det_cy = det_box[1] + 0.5f * det_box[3];
  const float dist_cur = std::hypot(det_cx - cur_cx, det_cy - cur_cy);
  const float dist_pred = std::hypot(det_cx - pred_cx, det_cy - pred_cy);
  const float iou_cur = bbox_iou_xywh(cur_box, det_box);
  const float iou_pred = bbox_iou_xywh(pred_box, det_box);
  const float iou_min = std::max(0.0f, p.tracking_switch_iou_min);
  return dist_cur > dist_gate && dist_pred > dist_gate && iou_cur < iou_min &&
         iou_pred < iou_min;
}

std::pair<bool, bool> MultiTrack::prepare_match(const Detection& det) {
  if (state == TrackerState::LOST) {
    return {note_lost_candidate(det), true};
  }
  if (state == TrackerState::TRACKING) {
    if (is_tracking_switch_like(det)) {
      return {note_tracking_candidate(det), true};
    }
    clear_tracking_candidate();
  }
  return {true, false};
}

bool MultiTrack::cost_for_det(const cv::Mat& bgr, const Detection& det,
                              float inflate, DetHistCache* hist_cache,
                              int det_idx, CostBreak* out) const {
  if (!has_box_ || hist_.empty()) return false;

  const std::array<float, 4> pred_box = predicted_box();
  const float px = pred_box[0], py = pred_box[1];
  const float pw = pred_box[2], ph = pred_box[3];
  const float pcx = px + 0.5f * pw;
  const float pcy = py + 0.5f * ph;
  const float diag = std::max(1.0f, std::hypot(pw, ph));

  const float gate_dist = std::max(p.gate_dist_ratio * inflate * diag,
                                   p.gate_dist_abs_min * inflate);
  const float gate_area_min = p.gate_area_ratio_min / std::max(1e-6f, inflate);
  const float gate_area_max = p.gate_area_ratio_max * inflate;
  const float gate_hist = std::min(1.0f, p.gate_hist_dist * inflate);
  const float gate_iou =
      state == TrackerState::LOST
          ? std::max(0.0f, p.lost_gate_iou_min)
          : std::max(0.0f, p.gate_iou_min / std::max(1.0f, inflate));

  const float dist = std::hypot(det.cx() - pcx, det.cy() - pcy);
  if (dist > gate_dist) return false;

  const float area_self = std::max(1.0f, box_[2] * box_[3]);
  const float area_ratio = det.area() / area_self;
  if (area_ratio < gate_area_min || area_ratio > gate_area_max) return false;

  const auto det_box = det.as_xywh();
  const float iou = bbox_iou_xywh(pred_box, det_box);
  if (gate_iou > 0.0f && iou < gate_iou) return false;

  cv::Mat det_hist;
  if (hist_cache != nullptr && det_idx >= 0 && hist_cache->contains(det_idx)) {
    det_hist = hist_cache->get(det_idx);
  } else {
    det_hist = compute_hs_hist(bgr, det_box, p);
    if (hist_cache != nullptr && det_idx >= 0)
      hist_cache->set(det_idx, det_hist);
  }
  if (det_hist.empty()) return false;
  const float h_dist = hist_distance(hist_, det_hist);
  if (h_dist > gate_hist) return false;

  out->d = dist / std::max(1e-3f, gate_dist);
  out->s = area_log_cost(area_ratio, p.gate_area_ratio_max);
  out->h = std::min(1.0f, h_dist / std::max(1e-3f, p.gate_hist_dist));
  out->iou = 1.0f - std::min(1.0f, std::max(0.0f, iou));
  out->total = p.w_dist * out->d + p.w_area * out->s + p.w_hist * out->h +
               p.w_iou * out->iou;
  return true;
}

void MultiTrack::apply_match(const cv::Mat& bgr, const Detection& det,
                             int det_idx, float cost, float inflate,
                             bool replace_box) {
  const bool was_lost = state == TrackerState::LOST;
  cv::Point2f candidate_velocity(0.0f, 0.0f);
  bool has_candidate_velocity = false;
  if (was_lost) {
    candidate_velocity = lost_cand_velocity_;
    has_candidate_velocity = true;
  } else if (replace_box) {
    candidate_velocity = track_cand_velocity_;
    has_candidate_velocity = true;
  }

  apply_update(bgr, det, cost, !was_lost && !replace_box);
  if (p.use_velocity && has_candidate_velocity) velocity_ = candidate_velocity;

  cls = det.cls;
  iff.observe(cls);
  last_match_idx = det_idx;
  last_cost = cost;
  last_step_hit = true;
  last_inflate = inflate;
  ++hits;
  ++consecutive_hits;

  if (was_lost) {
    state = TrackerState::TRACKING;
    missed_streak = 0;
    lost_frames = 0;
    init_hit_history.clear();
  } else if (state == TrackerState::INITIALIZING) {
    record_init_frame(true);
    if (!hist_.empty() && init_graduation_ready()) {
      state = TrackerState::TRACKING;
      missed_streak = 0;
      init_hit_history.clear();
    }
  } else {
    missed_streak = 0;
  }

  clear_lost_candidate();
  clear_tracking_candidate();

  if (state == TrackerState::TRACKING) ++tracked_frames;
}

bool MultiTrack::notify_unmatched() {
  last_match_idx = -1;
  last_cost = std::numeric_limits<float>::infinity();
  last_step_hit = false;
  consecutive_hits = 0;

  if (state == TrackerState::INITIALIZING) {
    record_init_frame(false);
    return true;
  }
  if (state == TrackerState::TRACKING) {
    ++missed_streak;
    coast_box();
    if (missed_streak >= p.max_missed_tracking) {
      state = TrackerState::LOST;
      lost_frames = 0;
      clear_lost_candidate();
      clear_tracking_candidate();
    }
    return true;
  }
  ++lost_frames;
  coast_box();
  return lost_frames < p.max_lost_frames;
}

void MultiTrack::apply_update(const cv::Mat& bgr, const Detection& det,
                              float cost, bool blend_box) {
  const auto new_box = det.as_xywh();
  if (blend_box && has_box_) {
    const float alpha = p.box_blend_alpha;
    const float old_cx = box_cx(box_), old_cy = box_cy(box_);
    const float new_cx = box_cx(new_box), new_cy = box_cy(new_box);
    const cv::Point2f instant(new_cx - old_cx, new_cy - old_cy);
    const float lr = p.velocity_lr;
    velocity_ = velocity_ * (1.0f - lr) + instant * lr;
    for (int i = 0; i < 4; ++i) box_[i] = alpha * new_box[i] + (1.0f - alpha) * box_[i];
  } else {
    box_ = new_box;
    has_box_ = true;
    velocity_ = cv::Point2f(0.0f, 0.0f);
  }

  if (cost <= p.hist_update_cost_th || hist_.empty()) {
    const cv::Mat det_hist = compute_hs_hist(bgr, new_box, p);
    if (!det_hist.empty()) {
      if (hist_.empty()) {
        hist_ = det_hist;
      } else {
        const float beta = p.hist_blend_beta;
        hist_ = normalize_hist((1.0f - beta) * hist_ + beta * det_hist);
      }
    }
  }
  confidence_ = det.confidence;
}

void MultiTrack::coast_box() {
  if (!has_box_ || !p.use_velocity) return;
  box_[0] += velocity_.x;
  box_[1] += velocity_.y;
  velocity_ *= 0.9f;
}

// ---------------------------------------------------------------------------
// MultiAssocTracker
// ---------------------------------------------------------------------------
MultiAssocTracker::MultiAssocTracker(const MultiAssocParams& params) : p(params) {}

MultiTrack MultiAssocTracker::make_track(int track_id) const {
  return MultiTrack(p, track_id);
}

void MultiAssocTracker::reset() {
  tracks_.clear();
  candidates_.clear();
  frame_idx = 0;
}

MultiTrack* MultiAssocTracker::track_by_id(int track_id) {
  for (auto& track : tracks_)
    if (track.id == track_id) return &track;
  return nullptr;
}

const MultiTrack* MultiAssocTracker::track_by_id(int track_id) const {
  for (const auto& track : tracks_)
    if (track.id == track_id) return &track;
  return nullptr;
}

MultiTrack* MultiAssocTracker::primary_track(int selected_track_id,
                                             bool strict_selected) {
  if (selected_track_id > 0) {
    MultiTrack* selected = track_by_id(selected_track_id);
    if (selected != nullptr && selected->has_box()) return selected;
    if (strict_selected) return nullptr;
  }
  std::vector<MultiTrack*> pool;
  for (auto& t : tracks_)
    if (t.state == TrackerState::TRACKING && t.has_box()) pool.push_back(&t);
  if (pool.empty())
    for (auto& t : tracks_)
      if (t.has_box()) pool.push_back(&t);
  if (pool.empty()) return nullptr;

  std::string strategy = p.primary_strategy;
  std::transform(strategy.begin(), strategy.end(), strategy.begin(), ::tolower);

  MultiTrack* best = nullptr;
  double best_a = 0, best_b = 0;
  for (MultiTrack* t : pool) {
    double a = 0, b = 0;
    if (strategy == "area") {
      a = t->area();
      b = t->confidence_;
    } else if (strategy == "oldest") {
      a = t->tracked_frames;
      b = t->hits;
    } else {
      a = t->confidence_;
      b = t->hits;
    }
    if (best == nullptr || a > best_a || (a == best_a && b > best_b)) {
      best = t;
      best_a = a;
      best_b = b;
    }
  }
  return best;
}

std::array<int, 4> MultiAssocTracker::counts() const {
  int tracking = 0, initializing = 0, lost = 0;
  for (const auto& t : tracks_) {
    if (t.state == TrackerState::TRACKING) ++tracking;
    else if (t.state == TrackerState::INITIALIZING) ++initializing;
    else ++lost;
  }
  return {{static_cast<int>(tracks_.size()), tracking, initializing, lost}};
}

std::vector<MultiTrackSnapshot> MultiAssocTracker::snapshot(
    int selected_track_id) const {
  std::vector<const MultiTrack*> ordered;
  ordered.reserve(tracks_.size());
  for (const auto& t : tracks_) ordered.push_back(&t);
  std::sort(ordered.begin(), ordered.end(),
            [](const MultiTrack* a, const MultiTrack* b) { return a->id < b->id; });

  std::vector<MultiTrackSnapshot> out;
  out.reserve(ordered.size());
  for (const MultiTrack* t : ordered) {
    MultiTrackSnapshot s;
    s.id = t->id;
    s.state = t->state;
    s.has_box = t->has_box();
    s.box = t->current_box_xywh();
    s.confidence = t->confidence_;
    s.cls = t->cls;
    s.iff_cls = t->iff.temporal_cls();
    s.iff_conf = t->iff.confidence();
    s.age = t->age;
    s.hits = t->hits;
    s.tracked_frames = t->tracked_frames;
    s.missed_streak = t->missed_streak;
    s.lost_frames = t->lost_frames;
    s.last_match_idx = t->last_match_idx;
    s.last_cost = t->last_cost;
    s.selected = t->id == selected_track_id;
    out.push_back(s);
  }
  return out;
}

float MultiAssocTracker::inflate_for_track(const MultiTrack& track) const {
  if (track.state == TrackerState::LOST) return p.lost_gate_inflate;
  if (track.state == TrackerState::INITIALIZING) return p.candidate_assoc_inflate;
  return 1.0f;
}

void MultiAssocTracker::step(const cv::Mat& bgr,
                             const std::vector<Detection>& detections) {
  ++frame_idx;
  for (auto& t : tracks_) ++t.age;

  const int track_count = static_cast<int>(tracks_.size());
  const int det_count = static_cast<int>(detections.size());
  DetHistCache hist_cache;

  std::vector<MatchRow> matches;
  std::vector<int> unmatched_rows, unmatched_cols;
  for (int i = 0; i < track_count; ++i) unmatched_rows.push_back(i);
  for (int j = 0; j < det_count; ++j) unmatched_cols.push_back(j);
  std::vector<float> track_inflates(static_cast<size_t>(std::max(track_count, 1)),
                                    1.0f);

  if (track_count > 0 && det_count > 0) {
    std::vector<double> cost(static_cast<size_t>(track_count) * det_count,
                             kInfCost);
    for (int ti = 0; ti < track_count; ++ti) {
      const float inflate = inflate_for_track(tracks_[ti]);
      track_inflates[ti] = inflate;
      for (int di = 0; di < det_count; ++di) {
        CostBreak br;
        if (tracks_[ti].cost_for_det(bgr, detections[di], inflate, &hist_cache,
                                     di, &br)) {
          cost[static_cast<size_t>(ti) * det_count + di] = br.total;
        }
      }
    }
    std::vector<int> all_rows(track_count), all_cols(det_count);
    std::iota(all_rows.begin(), all_rows.end(), 0);
    std::iota(all_cols.begin(), all_cols.end(), 0);
    hungarian_assign(cost, det_count, all_rows, all_cols, &matches,
                     &unmatched_rows, &unmatched_cols);

    const float retry_inflate = p.miss_retry_inflate;
    if (retry_inflate > 1.0f && !unmatched_rows.empty() &&
        !unmatched_cols.empty()) {
      std::vector<int> retry_rows;
      for (int row : unmatched_rows)
        if (tracks_[row].state == TrackerState::TRACKING)
          retry_rows.push_back(row);
      if (!retry_rows.empty()) {
        std::vector<double> retry_cost(
            static_cast<size_t>(track_count) * det_count, kInfCost);
        for (int ti : retry_rows) {
          for (int di : unmatched_cols) {
            CostBreak br;
            if (tracks_[ti].cost_for_det(bgr, detections[di], retry_inflate,
                                         &hist_cache, di, &br)) {
              retry_cost[static_cast<size_t>(ti) * det_count + di] = br.total;
            }
          }
        }
        std::vector<MatchRow> retry_matches;
        std::vector<int> retry_unmatched_rows, retry_unmatched_cols;
        hungarian_assign(retry_cost, det_count, retry_rows, unmatched_cols,
                         &retry_matches, &retry_unmatched_rows,
                         &retry_unmatched_cols);
        if (!retry_matches.empty()) {
          std::vector<char> used_row(track_count, 0), used_col(det_count, 0);
          for (const auto& m : retry_matches) {
            used_row[m.row] = 1;
            used_col[m.col] = 1;
          }
          std::vector<int> kept_rows, kept_cols;
          for (int row : unmatched_rows)
            if (!used_row[row]) kept_rows.push_back(row);
          for (int col : unmatched_cols)
            if (!used_col[col]) kept_cols.push_back(col);
          unmatched_rows.swap(kept_rows);
          unmatched_cols.swap(kept_cols);
          for (const auto& m : retry_matches) track_inflates[m.row] = retry_inflate;
          matches.insert(matches.end(), retry_matches.begin(), retry_matches.end());
        }
      }
    }
  }

  std::vector<char> matched_track(track_count, 0), rejected_track(track_count, 0),
      matched_det(det_count, 0);
  for (const auto& m : matches) {
    const auto decision = tracks_[m.row].prepare_match(detections[m.col]);
    if (!decision.first) {
      rejected_track[m.row] = 1;
      continue;
    }
    tracks_[m.row].apply_match(bgr, detections[m.col], m.col,
                               static_cast<float>(m.cost),
                               track_inflates[m.row], decision.second);
    matched_track[m.row] = 1;
    matched_det[m.col] = 1;
  }

  std::vector<MultiTrack> kept;
  kept.reserve(tracks_.size());
  for (int ti = 0; ti < track_count; ++ti) {
    if (matched_track[ti]) {
      kept.push_back(std::move(tracks_[ti]));
      continue;
    }
    if (tracks_[ti].state == TrackerState::LOST && !rejected_track[ti]) {
      tracks_[ti].clear_lost_candidate();
    }
    if (tracks_[ti].notify_unmatched()) kept.push_back(std::move(tracks_[ti]));
  }
  tracks_.swap(kept);

  std::vector<std::pair<int, Detection>> unmatched_dets;
  for (int di : unmatched_cols)
    if (!matched_det[di]) unmatched_dets.emplace_back(di, detections[di]);
  update_candidate_pool(bgr, unmatched_dets, &hist_cache);
  promote_candidates();
}

bool MultiAssocTracker::candidate_cost(const cv::Mat& bgr,
                                       const TrackCandidate& cand,
                                       const Detection& det, int det_idx,
                                       DetHistCache* hist_cache,
                                       CostBreak* out) const {
  if (cand.hist.empty()) return false;

  const float inflate = p.candidate_assoc_inflate;
  float px = cand.box[0], py = cand.box[1];
  const float pw = cand.box[2], ph = cand.box[3];
  if (p.use_velocity) {
    px += cand.velocity.x;
    py += cand.velocity.y;
  }
  const std::array<float, 4> pred_box{{px, py, pw, ph}};
  const float pcx = px + 0.5f * pw;
  const float pcy = py + 0.5f * ph;
  const float diag = std::max(1.0f, std::hypot(pw, ph));

  const float gate_dist =
      std::max(p.gate_dist_ratio * inflate * diag, p.gate_dist_abs_min * inflate);
  const float gate_area_min = p.gate_area_ratio_min / std::max(1e-6f, inflate);
  const float gate_area_max = p.gate_area_ratio_max * inflate;
  const float gate_hist = std::min(1.0f, p.gate_hist_dist * inflate);
  const float gate_iou = std::max(0.0f, p.gate_iou_min / std::max(1.0f, inflate));

  const float dist = std::hypot(det.cx() - pcx, det.cy() - pcy);
  if (dist > gate_dist) return false;

  const float area_ratio = det.area() / std::max(1.0f, cand.box[2] * cand.box[3]);
  if (area_ratio < gate_area_min || area_ratio > gate_area_max) return false;

  const auto det_box = det.as_xywh();
  const float iou = bbox_iou_xywh(pred_box, det_box);
  if (gate_iou > 0.0f && iou < gate_iou) return false;

  cv::Mat det_hist;
  if (hist_cache != nullptr && det_idx >= 0 && hist_cache->contains(det_idx)) {
    det_hist = hist_cache->get(det_idx);
  } else {
    det_hist = compute_hs_hist(bgr, det_box, p);
    if (hist_cache != nullptr && det_idx >= 0)
      hist_cache->set(det_idx, det_hist);
  }
  if (det_hist.empty()) return false;
  const float h_dist = hist_distance(cand.hist, det_hist);
  if (h_dist > gate_hist) return false;

  out->d = dist / std::max(1e-3f, gate_dist);
  out->s = area_log_cost(area_ratio, p.gate_area_ratio_max);
  out->h = std::min(1.0f, h_dist / std::max(1e-3f, p.gate_hist_dist));
  out->iou = 1.0f - std::min(1.0f, std::max(0.0f, iou));
  out->total = p.w_dist * out->d + p.w_area * out->s + p.w_hist * out->h +
               p.w_iou * out->iou;
  return true;
}

void MultiAssocTracker::candidate_apply_update(const cv::Mat& bgr,
                                               TrackCandidate* cand,
                                               const Detection& det) {
  const auto new_box = det.as_xywh();
  const float old_cx = box_cx(cand->box), old_cy = box_cy(cand->box);
  const float new_cx = box_cx(new_box), new_cy = box_cy(new_box);
  const cv::Point2f instant(new_cx - old_cx, new_cy - old_cy);
  const float lr = p.velocity_lr;
  const float alpha = p.box_blend_alpha;
  cand->velocity = cand->velocity * (1.0f - lr) + instant * lr;
  for (int i = 0; i < 4; ++i)
    cand->box[i] = alpha * new_box[i] + (1.0f - alpha) * cand->box[i];

  const cv::Mat det_hist = compute_hs_hist(bgr, new_box, p);
  if (!det_hist.empty()) {
    if (cand->hist.empty()) {
      cand->hist = det_hist;
    } else {
      const float beta = p.hist_blend_beta;
      cand->hist = normalize_hist((1.0f - beta) * cand->hist + beta * det_hist);
    }
  }

  cand->confidence = det.confidence;
  cand->cls = det.cls;
  cand->iff.observe(cand->cls);
  ++cand->consecutive_hits;
  cand->idle_frames = 0;
  cand->hit_history.push_back(true);
  trim_candidate_history(cand);
}

void MultiAssocTracker::candidate_mark_missed(TrackCandidate* cand) {
  if (p.use_velocity) {
    cand->box[0] += cand->velocity.x;
    cand->box[1] += cand->velocity.y;
    cand->velocity *= 0.9f;
  }
  ++cand->idle_frames;
  cand->consecutive_hits = 0;
  cand->hit_history.push_back(false);
  trim_candidate_history(cand);
}

void MultiAssocTracker::trim_candidate_history(TrackCandidate* cand) {
  const int win = std::max(1, p.init_window_size);
  if (static_cast<int>(cand->hit_history.size()) > win) {
    cand->hit_history.erase(
        cand->hit_history.begin(),
        cand->hit_history.begin() + (cand->hit_history.size() - win));
  }
}

bool MultiAssocTracker::candidate_ready(const TrackCandidate& cand) const {
  if (cand.hist.empty()) return false;
  if (p.init_required_hits > 0) {
    return static_cast<int>(
               std::count(cand.hit_history.begin(), cand.hit_history.end(), true)) >=
           p.init_required_hits;
  }
  return cand.consecutive_hits >= p.init_confirm_frames;
}

bool MultiAssocTracker::box_conflicts_with_existing(
    const std::array<float, 4>& box) const {
  const float threshold = std::max(0.0f, p.new_track_iou_thresh);
  if (threshold <= 0.0f) return false;
  for (const auto& track : tracks_) {
    if (!track.has_box()) continue;
    if (bbox_iou_xywh(box, track.current_box_xywh()) >= threshold) return true;
  }
  return false;
}

void MultiAssocTracker::update_candidate_pool(
    const cv::Mat& bgr,
    const std::vector<std::pair<int, Detection>>& unmatched_dets,
    DetHistCache* hist_cache) {
  std::vector<int> det_indices;
  det_indices.reserve(unmatched_dets.size());
  for (const auto& item : unmatched_dets) det_indices.push_back(item.first);

  const int cand_count = static_cast<int>(candidates_.size());
  std::vector<char> consumed(det_indices.size(), 0);

  if (cand_count > 0 && !det_indices.empty()) {
    const int det_slots = static_cast<int>(det_indices.size());
    std::vector<double> cost(static_cast<size_t>(cand_count) * det_slots,
                             kInfCost);
    for (int ci = 0; ci < cand_count; ++ci) {
      for (int slot = 0; slot < det_slots; ++slot) {
        CostBreak br;
        if (candidate_cost(bgr, candidates_[ci], unmatched_dets[slot].second,
                           det_indices[slot], hist_cache, &br)) {
          cost[static_cast<size_t>(ci) * det_slots + slot] = br.total;
        }
      }
    }
    std::vector<int> cand_rows(cand_count), det_cols(det_slots);
    std::iota(cand_rows.begin(), cand_rows.end(), 0);
    std::iota(det_cols.begin(), det_cols.end(), 0);
    std::vector<MatchRow> matches;
    std::vector<int> unmatched_cands, unused_cols;
    hungarian_assign(cost, det_slots, cand_rows, det_cols, &matches,
                     &unmatched_cands, &unused_cols);
    for (const auto& m : matches) {
      candidate_apply_update(bgr, &candidates_[m.row],
                             unmatched_dets[m.col].second);
      consumed[m.col] = 1;
    }
    for (int ci : unmatched_cands) candidate_mark_missed(&candidates_[ci]);
  } else {
    for (auto& cand : candidates_) candidate_mark_missed(&cand);
  }

  const int max_candidates = std::max(1, p.max_candidates);
  for (int slot = 0; slot < static_cast<int>(det_indices.size()); ++slot) {
    if (consumed[slot]) continue;
    if (static_cast<int>(candidates_.size()) >= max_candidates) break;
    const int di = det_indices[slot];
    const Detection& det = unmatched_dets[slot].second;
    if (det.confidence < p.init_conf_threshold) continue;
    if (box_conflicts_with_existing(det.as_xywh())) continue;
    cv::Mat det_hist;
    if (hist_cache != nullptr && hist_cache->contains(di)) {
      det_hist = hist_cache->get(di);
    } else {
      det_hist = compute_hs_hist(bgr, det.as_xywh(), p);
      if (hist_cache != nullptr) hist_cache->set(di, det_hist);
    }
    if (det_hist.empty()) continue;

    TrackCandidate cand;
    cand.box = det.as_xywh();
    cand.hist = det_hist;
    cand.confidence = det.confidence;
    cand.cls = det.cls;
    cand.consecutive_hits = 1;
    cand.idle_frames = 0;
    cand.hit_history = {true};
    cand.iff = IffAccumulator(p.iff_temporal_window, p.iff_temporal_min_obs,
                              p.iff_temporal_enable);
    cand.iff.observe(det.cls);
    candidates_.push_back(std::move(cand));
  }

  std::vector<TrackCandidate> kept_cands;
  kept_cands.reserve(candidates_.size());
  for (auto& cand : candidates_)
    if (cand.idle_frames <= p.candidate_max_idle)
      kept_cands.push_back(std::move(cand));
  candidates_.swap(kept_cands);
}

void MultiAssocTracker::promote_candidates() {
  if (candidates_.empty()) return;

  std::vector<int> order(candidates_.size());
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [this](int a, int b) {
    const int hits_a = static_cast<int>(
        std::count(candidates_[a].hit_history.begin(),
                   candidates_[a].hit_history.end(), true));
    const int hits_b = static_cast<int>(
        std::count(candidates_[b].hit_history.begin(),
                   candidates_[b].hit_history.end(), true));
    if (hits_a != hits_b) return hits_a > hits_b;
    return candidates_[a].confidence > candidates_[b].confidence;
  });

  std::vector<TrackCandidate> kept;
  kept.reserve(candidates_.size());
  for (int idx : order) {
    const TrackCandidate& cand = candidates_[idx];
    if (static_cast<int>(tracks_.size()) >= p.max_tracks) {
      kept.push_back(cand);
      continue;
    }
    if (!candidate_ready(cand)) {
      kept.push_back(cand);
      continue;
    }
    if (box_conflicts_with_existing(cand.box)) continue;

    MultiTrack track = make_track(next_id_);
    ++next_id_;
    track.state = TrackerState::TRACKING;
    track.has_box_ = true;
    track.box_ = cand.box;
    track.hist_ = cand.hist.empty() ? cv::Mat() : cand.hist.clone();
    track.velocity_ = cand.velocity;
    track.confidence_ = cand.confidence;
    track.cls = cand.cls;
    track.iff.merge(cand.iff);
    track.hits = static_cast<int>(
        std::count(cand.hit_history.begin(), cand.hit_history.end(), true));
    track.consecutive_hits = cand.consecutive_hits;
    track.tracked_frames = 1;
    tracks_.push_back(std::move(track));
  }
  candidates_.swap(kept);
}

}  // namespace assoc_tracker_dual
