#pragma once

// C++ port of scripts/multi_assoc_tracker_core.py.
//
// Keep the Python module as the reference implementation: the single-target
// detection representation, histogram appearance model, gates and costs are
// reused, and a multi-target manager is layered on top (per-track state,
// Hungarian association, candidate pool before a stable id is assigned).
//
// Deliberate, documented differences from the Python module:
//   * assignment uses an in-process Hungarian solver instead of SciPy; the
//     objective (max finite matches, then min total cost) is the same, but
//     exact tie-breaking may differ from SciPy's implementation;
//   * tracks hold a copy of the parameter struct instead of a shared
//     reference, so changing tracker parameters after construction does not
//     retroactively affect existing tracks (the ROS node never does this).

#include <array>
#include <limits>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

#include "assoc_tracker_dual/assoc_tracker.hpp"

namespace assoc_tracker_dual {

// Mirrors scripts/iff_accumulator.py (counter based, skip-frame friendly).
struct IffAccumulator {
  int window = 30;
  int min_obs = 5;
  bool enable = false;
  double ours = 0.0;
  double baji = 0.0;
  int total = 0;
  int last = 0;

  IffAccumulator() = default;
  IffAccumulator(int window_, int min_obs_, bool enable_)
      : window(std::max(1, window_)),
        min_obs(std::max(1, min_obs_)),
        enable(enable_) {}

  void observe(int cls);
  std::pair<int, float> vote() const;
  int temporal_cls() const { return vote().first; }
  float confidence() const { return vote().second; }
  void reset();
  void merge(const IffAccumulator& other);
  void configure(int window_, int min_obs_, bool enable_);
};

struct MultiAssocParams : AssocParams {
  int max_tracks = 16;
  int max_candidates = 32;
  float new_track_iou_thresh = 0.3f;
  int candidate_max_idle = 6;
  float candidate_assoc_inflate = 1.2f;
  std::string primary_strategy = "confidence";  // confidence / area / oldest

  // Multi-target defaults differ from the single-target tracker.
  MultiAssocParams() {
    tracking_switch_candidate_dist_ratio = 2.0f;
    tracking_switch_candidate_dist_abs_min = 12.0f;
  }
};

struct CostBreak {
  float total = std::numeric_limits<float>::infinity();
  float d = 0.0f;
  float s = 0.0f;
  float h = 0.0f;
  float iou = 0.0f;
};

// Per-frame detection histogram cache shared by every track and candidate.
// An entry with an empty Mat means "computed and invalid (None)".
struct DetHistCache {
  std::unordered_map<int, cv::Mat> entries;
  bool contains(int idx) const { return entries.count(idx) != 0; }
  const cv::Mat& get(int idx) const;
  void set(int idx, cv::Mat value);
};

struct MultiTrack {
  explicit MultiTrack(const MultiAssocParams& params = MultiAssocParams(),
                      int track_id = 0);

  MultiAssocParams p;
  int id = 0;

  TrackerState state = TrackerState::INITIALIZING;
  bool has_box_ = false;
  std::array<float, 4> box_{{0.0f, 0.0f, 0.0f, 0.0f}};
  cv::Mat hist_;  // 2D CV_32F, L1 normalised; empty until the first update
  cv::Point2f velocity_{0.0f, 0.0f};
  float confidence_ = 0.0f;
  int cls = 0;
  IffAccumulator iff;

  int age = 0;
  int hits = 0;
  int consecutive_hits = 0;
  int tracked_frames = 0;
  int missed_streak = 0;
  int lost_frames = 0;
  std::vector<bool> init_hit_history;

  int last_match_idx = -1;
  float last_cost = std::numeric_limits<float>::infinity();
  bool last_step_hit = false;
  float last_inflate = 1.0f;

  bool lost_cand_valid = false;
  std::array<float, 4> lost_cand_box_{{0.0f, 0.0f, 0.0f, 0.0f}};
  int lost_cand_hits = 0;
  cv::Point2f lost_cand_velocity_{0.0f, 0.0f};

  bool track_cand_valid = false;
  std::array<float, 4> track_cand_box_{{0.0f, 0.0f, 0.0f, 0.0f}};
  int track_cand_hits = 0;
  cv::Point2f track_cand_velocity_{0.0f, 0.0f};

  bool has_box() const { return has_box_; }
  bool tracking_candidate_pending() const {
    return track_cand_valid && track_cand_hits > 0;
  }
  std::array<float, 4> current_box_xywh() const { return box_; }
  float area() const;
  std::array<float, 4> predicted_box() const;

  int init_window_hits() const;
  void record_init_frame(bool hit);
  bool init_graduation_ready() const;

  void clear_lost_candidate();
  void clear_tracking_candidate();

  // Returns (accepted, replace_box); mirrors the Python method of the same
  // name. A rejected match stays consumed for this frame so it cannot create a
  // duplicate target id immediately.
  std::pair<bool, bool> prepare_match(const Detection& det);

  bool cost_for_det(const cv::Mat& bgr, const Detection& det, float inflate,
                    DetHistCache* hist_cache, int det_idx,
                    CostBreak* out) const;

  void apply_match(const cv::Mat& bgr, const Detection& det, int det_idx,
                   float cost, float inflate, bool replace_box);

  // Returns false when the track should be dropped.
  bool notify_unmatched();

 private:
  bool note_lost_candidate(const Detection& det);
  bool note_tracking_candidate(const Detection& det);
  bool is_tracking_switch_like(const Detection& det) const;
  void apply_update(const cv::Mat& bgr, const Detection& det, float cost,
                    bool blend_box);
  void coast_box();
};

struct TrackCandidate {
  std::array<float, 4> box{{0.0f, 0.0f, 0.0f, 0.0f}};
  cv::Mat hist;
  cv::Point2f velocity{0.0f, 0.0f};
  float confidence = 0.0f;
  int cls = 0;
  int consecutive_hits = 1;
  int idle_frames = 0;
  std::vector<bool> hit_history{true};
  IffAccumulator iff;
};

struct MultiTrackSnapshot {
  int id = 0;
  TrackerState state = TrackerState::INITIALIZING;
  bool has_box = false;
  std::array<float, 4> box{{0.0f, 0.0f, 0.0f, 0.0f}};
  float confidence = 0.0f;
  int cls = 0;
  int iff_cls = 0;
  float iff_conf = 0.0f;
  int age = 0;
  int hits = 0;
  int tracked_frames = 0;
  int missed_streak = 0;
  int lost_frames = 0;
  int last_match_idx = -1;
  float last_cost = 0.0f;
  bool selected = false;
};

// Association-based multi-target tracker (mirrors MultiAssocTracker).
class MultiAssocTracker {
 public:
  explicit MultiAssocTracker(const MultiAssocParams& params = MultiAssocParams());

  void reset();
  void step(const cv::Mat& bgr, const std::vector<Detection>& detections);

  std::vector<MultiTrackSnapshot> snapshot(int selected_track_id = 0) const;
  MultiTrack* track_by_id(int track_id);
  const MultiTrack* track_by_id(int track_id) const;
  MultiTrack* primary_track(int selected_track_id = 0,
                            bool strict_selected = false);
  int num_tracks() const { return static_cast<int>(tracks_.size()); }
  std::array<int, 4> counts() const;  // total, tracking, initializing, lost

  const MultiAssocParams& params() const { return p; }
  void set_params(const MultiAssocParams& params) { p = params; }

  std::vector<MultiTrack>& tracks() { return tracks_; }
  const std::vector<MultiTrack>& tracks() const { return tracks_; }

  MultiAssocParams p;
  std::vector<MultiTrack> tracks_;
  std::vector<TrackCandidate> candidates_;
  int frame_idx = 0;

 private:
  float inflate_for_track(const MultiTrack& track) const;
  bool candidate_cost(const cv::Mat& bgr, const TrackCandidate& cand,
                      const Detection& det, int det_idx,
                      DetHistCache* hist_cache, CostBreak* out) const;
  void update_candidate_pool(const cv::Mat& bgr,
                             const std::vector<std::pair<int, Detection>>& unmatched,
                             DetHistCache* hist_cache);
  void candidate_apply_update(const cv::Mat& bgr, TrackCandidate* cand,
                              const Detection& det);
  void candidate_mark_missed(TrackCandidate* cand);
  void trim_candidate_history(TrackCandidate* cand);
  bool candidate_ready(const TrackCandidate& cand) const;
  bool box_conflicts_with_existing(const std::array<float, 4>& box) const;
  void promote_candidates();
  MultiTrack make_track(int track_id) const;

  int next_id_ = 1;
};

}  // namespace assoc_tracker_dual
