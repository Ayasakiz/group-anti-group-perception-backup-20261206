// pybind11 binding for the C++ multi-target association tracker.
//
// The surface intentionally mirrors scripts/multi_assoc_tracker_core.py so the
// ROS node can switch backends without touching its frame logic:
//   tracker.step(bgr, detections, image_center=...)
//   tracker.snapshot(selected_track_id=...)
//   tracker.track_by_id(id) / tracker.tracks / tracker.counts()

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "assoc_tracker_dual/assoc_tracker.hpp"
#include "assoc_tracker_dual/multi_assoc_tracker.hpp"

namespace py = pybind11;
using assoc_tracker_dual::Detection;
using assoc_tracker_dual::IffAccumulator;
using assoc_tracker_dual::MultiAssocParams;
using assoc_tracker_dual::MultiAssocTracker;
using assoc_tracker_dual::MultiTrack;
using assoc_tracker_dual::MultiTrackSnapshot;
using assoc_tracker_dual::TrackerState;

namespace {

template <typename T>
void set_if_present(const py::handle& object, const char* name, T* destination) {
  if (!py::hasattr(object, name)) return;
  try {
    *destination = object.attr(name).cast<T>();
  } catch (const py::cast_error&) {
    throw py::type_error(std::string("invalid tracker parameter: ") + name);
  }
}

void set_if_present(const py::handle& object, const char* name,
                    std::string* destination) {
  if (!py::hasattr(object, name)) return;
  try {
    *destination = object.attr(name).cast<std::string>();
  } catch (const py::cast_error&) {
    throw py::type_error(std::string("invalid tracker parameter: ") + name);
  }
}

MultiAssocParams params_from_object(const py::object& object) {
  MultiAssocParams params;
  if (object.is_none()) return params;

  const auto set_int = [&object](const char* n, int* v) { set_if_present(object, n, v); };
  const auto set_float = [&object](const char* n, float* v) { set_if_present(object, n, v); };
  const auto set_bool = [&object](const char* n, bool* v) { set_if_present(object, n, v); };
  const auto set_string = [&object](const char* n, std::string* v) { set_if_present(object, n, v); };

  if (py::isinstance<py::dict>(object)) {
    const py::dict dictionary = object.cast<py::dict>();
    const auto put = [&dictionary](const char* n, auto* value) {
      const py::str key(n);
      if (!dictionary.contains(key)) return;
      *value = dictionary[key].cast<std::decay_t<decltype(*value)>>();
    };
    put("max_tracks", &params.max_tracks);
    put("max_candidates", &params.max_candidates);
    put("new_track_iou_thresh", &params.new_track_iou_thresh);
    put("candidate_max_idle", &params.candidate_max_idle);
    put("candidate_assoc_inflate", &params.candidate_assoc_inflate);
    put("primary_strategy", &params.primary_strategy);
    put("hist_h_bins", &params.hist_h_bins);
    put("hist_s_bins", &params.hist_s_bins);
    put("hist_inner_ratio", &params.hist_inner_ratio);
    put("s_min", &params.s_min);
    put("v_min", &params.v_min);
    put("v_max", &params.v_max);
    put("gate_dist_ratio", &params.gate_dist_ratio);
    put("gate_dist_abs_min", &params.gate_dist_abs_min);
    put("gate_area_ratio_min", &params.gate_area_ratio_min);
    put("gate_area_ratio_max", &params.gate_area_ratio_max);
    put("gate_iou_min", &params.gate_iou_min);
    put("gate_hist_dist", &params.gate_hist_dist);
    put("w_dist", &params.w_dist);
    put("w_area", &params.w_area);
    put("w_hist", &params.w_hist);
    put("w_iou", &params.w_iou);
    put("box_blend_alpha", &params.box_blend_alpha);
    put("hist_blend_beta", &params.hist_blend_beta);
    put("hist_update_cost_th", &params.hist_update_cost_th);
    put("init_confirm_frames", &params.init_confirm_frames);
    put("init_window_size", &params.init_window_size);
    put("init_required_hits", &params.init_required_hits);
    put("max_missed_tracking", &params.max_missed_tracking);
    put("max_lost_frames", &params.max_lost_frames);
    put("lost_gate_inflate", &params.lost_gate_inflate);
    put("lost_gate_iou_min", &params.lost_gate_iou_min);
    put("lost_reacquire_confirm_frames", &params.lost_reacquire_confirm_frames);
    put("lost_reacquire_iou_min", &params.lost_reacquire_iou_min);
    put("miss_retry_inflate", &params.miss_retry_inflate);
    put("tracking_switch_confirm_frames", &params.tracking_switch_confirm_frames);
    put("tracking_switch_dist_ratio", &params.tracking_switch_dist_ratio);
    put("tracking_switch_dist_abs_min", &params.tracking_switch_dist_abs_min);
    put("tracking_switch_iou_min", &params.tracking_switch_iou_min);
    put("tracking_switch_candidate_iou_min", &params.tracking_switch_candidate_iou_min);
    put("tracking_switch_candidate_dist_ratio", &params.tracking_switch_candidate_dist_ratio);
    put("tracking_switch_candidate_dist_abs_min", &params.tracking_switch_candidate_dist_abs_min);
    put("tracking_far_candidate_enable", &params.tracking_far_candidate_enable);
    put("tracking_far_candidate_conf_min", &params.tracking_far_candidate_conf_min);
    put("tracking_far_candidate_hist_dist", &params.tracking_far_candidate_hist_dist);
    put("init_strategy", &params.init_strategy);
    put("init_conf_threshold", &params.init_conf_threshold);
    put("init_candidate_max_missed", &params.init_candidate_max_missed);
    put("use_velocity", &params.use_velocity);
    put("velocity_lr", &params.velocity_lr);
    put("iff_temporal_enable", &params.iff_temporal_enable);
    put("iff_temporal_window", &params.iff_temporal_window);
    put("iff_temporal_min_obs", &params.iff_temporal_min_obs);
    return params;
  }

  set_int("max_tracks", &params.max_tracks);
  set_int("max_candidates", &params.max_candidates);
  set_float("new_track_iou_thresh", &params.new_track_iou_thresh);
  set_int("candidate_max_idle", &params.candidate_max_idle);
  set_float("candidate_assoc_inflate", &params.candidate_assoc_inflate);
  set_string("primary_strategy", &params.primary_strategy);
  set_int("hist_h_bins", &params.hist_h_bins);
  set_int("hist_s_bins", &params.hist_s_bins);
  set_float("hist_inner_ratio", &params.hist_inner_ratio);
  set_int("s_min", &params.s_min);
  set_int("v_min", &params.v_min);
  set_int("v_max", &params.v_max);
  set_float("gate_dist_ratio", &params.gate_dist_ratio);
  set_float("gate_dist_abs_min", &params.gate_dist_abs_min);
  set_float("gate_area_ratio_min", &params.gate_area_ratio_min);
  set_float("gate_area_ratio_max", &params.gate_area_ratio_max);
  set_float("gate_iou_min", &params.gate_iou_min);
  set_float("gate_hist_dist", &params.gate_hist_dist);
  set_float("w_dist", &params.w_dist);
  set_float("w_area", &params.w_area);
  set_float("w_hist", &params.w_hist);
  set_float("w_iou", &params.w_iou);
  set_float("box_blend_alpha", &params.box_blend_alpha);
  set_float("hist_blend_beta", &params.hist_blend_beta);
  set_float("hist_update_cost_th", &params.hist_update_cost_th);
  set_int("init_confirm_frames", &params.init_confirm_frames);
  set_int("init_window_size", &params.init_window_size);
  set_int("init_required_hits", &params.init_required_hits);
  set_int("max_missed_tracking", &params.max_missed_tracking);
  set_int("max_lost_frames", &params.max_lost_frames);
  set_float("lost_gate_inflate", &params.lost_gate_inflate);
  set_float("lost_gate_iou_min", &params.lost_gate_iou_min);
  set_int("lost_reacquire_confirm_frames", &params.lost_reacquire_confirm_frames);
  set_float("lost_reacquire_iou_min", &params.lost_reacquire_iou_min);
  set_float("miss_retry_inflate", &params.miss_retry_inflate);
  set_int("tracking_switch_confirm_frames", &params.tracking_switch_confirm_frames);
  set_float("tracking_switch_dist_ratio", &params.tracking_switch_dist_ratio);
  set_float("tracking_switch_dist_abs_min", &params.tracking_switch_dist_abs_min);
  set_float("tracking_switch_iou_min", &params.tracking_switch_iou_min);
  set_float("tracking_switch_candidate_iou_min", &params.tracking_switch_candidate_iou_min);
  set_float("tracking_switch_candidate_dist_ratio", &params.tracking_switch_candidate_dist_ratio);
  set_float("tracking_switch_candidate_dist_abs_min", &params.tracking_switch_candidate_dist_abs_min);
  set_bool("tracking_far_candidate_enable", &params.tracking_far_candidate_enable);
  set_float("tracking_far_candidate_conf_min", &params.tracking_far_candidate_conf_min);
  set_float("tracking_far_candidate_hist_dist", &params.tracking_far_candidate_hist_dist);
  set_string("init_strategy", &params.init_strategy);
  set_float("init_conf_threshold", &params.init_conf_threshold);
  set_int("init_candidate_max_missed", &params.init_candidate_max_missed);
  set_bool("use_velocity", &params.use_velocity);
  set_float("velocity_lr", &params.velocity_lr);
  set_bool("iff_temporal_enable", &params.iff_temporal_enable);
  set_int("iff_temporal_window", &params.iff_temporal_window);
  set_int("iff_temporal_min_obs", &params.iff_temporal_min_obs);
  return params;
}

template <typename T>
T sequence_value(const py::handle& object, ssize_t index, const char* name) {
  try {
    return py::reinterpret_borrow<py::sequence>(object)[index].cast<T>();
  } catch (const py::cast_error&) {
    throw py::type_error(std::string("invalid detection field: ") + name);
  }
}

Detection detection_from_object(const py::handle& object) {
  if (py::isinstance<Detection>(object)) return object.cast<Detection>();
  if (py::hasattr(object, "xmin")) {
    Detection detection;
    detection.xmin = object.attr("xmin").cast<float>();
    detection.ymin = object.attr("ymin").cast<float>();
    detection.xmax = object.attr("xmax").cast<float>();
    detection.ymax = object.attr("ymax").cast<float>();
    if (py::hasattr(object, "confidence"))
      detection.confidence = object.attr("confidence").cast<float>();
    if (py::hasattr(object, "cls"))
      detection.cls = object.attr("cls").cast<int>();
    return detection;
  }
  if (py::isinstance<py::dict>(object)) {
    const py::dict d = object.cast<py::dict>();
    Detection detection;
    detection.xmin = d["xmin"].cast<float>();
    detection.ymin = d["ymin"].cast<float>();
    detection.xmax = d["xmax"].cast<float>();
    detection.ymax = d["ymax"].cast<float>();
    if (d.contains("confidence")) detection.confidence = d["confidence"].cast<float>();
    if (d.contains("cls")) detection.cls = d["cls"].cast<int>();
    return detection;
  }
  const py::sequence seq = object.cast<py::sequence>();
  if (py::len(seq) < 4)
    throw py::value_error("each detection must contain xmin,ymin,xmax,ymax");
  Detection detection;
  detection.xmin = sequence_value<float>(seq, 0, "xmin");
  detection.ymin = sequence_value<float>(seq, 1, "ymin");
  detection.xmax = sequence_value<float>(seq, 2, "xmax");
  detection.ymax = sequence_value<float>(seq, 3, "ymax");
  if (py::len(seq) > 4) detection.confidence = sequence_value<float>(seq, 4, "confidence");
  if (py::len(seq) > 5) detection.cls = sequence_value<int>(seq, 5, "cls");
  return detection;
}

std::vector<Detection> detections_from_iterable(const py::iterable& iterable) {
  std::vector<Detection> detections;
  for (const py::handle item : iterable)
    detections.push_back(detection_from_object(item));
  return detections;
}

// Return the Python TrackerState enum so `track.state == TrackerState.TRACKING`
// keeps working; fall back to a plain int when the module is unavailable.
py::object tracker_state_object(int value) {
  static py::object* enum_cls = nullptr;
  if (enum_cls == nullptr) {
    try {
      enum_cls = new py::object(
          py::module::import("assoc_tracker_core").attr("TrackerState"));
    } catch (const py::error_already_set&) {
      PyErr_Clear();
      return py::int_(value);
    }
  }
  return (*enum_cls)(value);
}

py::array_t<float> mat_to_numpy(const cv::Mat& mat) {
  py::array_t<float> array({mat.rows, mat.cols});
  auto buffer = array.request();
  for (int y = 0; y < mat.rows; ++y) {
    std::memcpy(static_cast<float*>(buffer.ptr) +
                    static_cast<size_t>(y) * mat.cols,
                mat.ptr<float>(y), sizeof(float) * mat.cols);
  }
  return array;
}

py::object box_tuple(const MultiTrack& track) {
  if (!track.has_box()) return py::none();
  const auto box = track.current_box_xywh();
  return py::make_tuple(box[0], box[1], box[2], box[3]);
}

py::dict snapshot_item(const MultiTrackSnapshot& s) {
  py::dict item;
  item["id"] = s.id;
  item["state"] = static_cast<int>(s.state);
  const char* name = s.state == TrackerState::TRACKING
                         ? "TRACKING"
                         : (s.state == TrackerState::LOST ? "LOST" : "INITIALIZING");
  item["state_name"] = name;
  item["box"] = s.has_box ? py::object(py::make_tuple(s.box[0], s.box[1], s.box[2], s.box[3]))
                          : py::object(py::none());
  item["confidence"] = s.confidence;
  item["cls"] = s.cls;
  item["iff_cls"] = s.iff_cls;
  item["iff_conf"] = s.iff_conf;
  item["age"] = s.age;
  item["hits"] = s.hits;
  item["tracked_frames"] = s.tracked_frames;
  item["missed_streak"] = s.missed_streak;
  item["lost_frames"] = s.lost_frames;
  item["last_match_idx"] = s.last_match_idx;
  item["last_cost"] = s.last_cost;
  item["selected"] = s.selected;
  return item;
}

py::list snapshot_list(const MultiAssocTracker& tracker, int selected_track_id) {
  py::list out;
  for (const auto& item : tracker.snapshot(selected_track_id))
    out.append(snapshot_item(item));
  return out;
}

py::object tracker_step(MultiAssocTracker& tracker, const py::array& image,
                        const py::iterable& detections,
                        const py::object& image_center) {
  py::array_t<std::uint8_t, py::array::c_style | py::array::forcecast> image_u8(image);
  const py::buffer_info info = image_u8.request();
  if (info.ndim != 3 || info.shape[2] != 3)
    throw py::value_error("BGR image must have shape (height, width, 3)");
  if (info.shape[0] <= 0 || info.shape[1] <= 0)
    throw py::value_error("BGR image must not be empty");

  cv::Mat bgr(static_cast<int>(info.shape[0]), static_cast<int>(info.shape[1]),
              CV_8UC3, info.ptr, static_cast<size_t>(info.strides[0]));
  const std::vector<Detection> parsed = detections_from_iterable(detections);
  (void)image_center;  // kept for API symmetry with AssocTracker.step()

  {
    py::gil_scoped_release release;
    tracker.step(bgr, parsed);
  }
  return snapshot_list(tracker, 0);
}

}  // namespace

PYBIND11_MODULE(multi_assoc_tracker_cpp, module) {
  module.doc() = "Optional C++ implementation of the multi-target association tracker.";

  py::class_<IffAccumulator>(module, "IffAccumulator")
      .def(py::init<>())
      .def_property("_ours", [](const IffAccumulator& i) { return i.ours; },
                    [](IffAccumulator& i, double v) { i.ours = v; })
      .def_property("_baji", [](const IffAccumulator& i) { return i.baji; },
                    [](IffAccumulator& i, double v) { i.baji = v; })
      .def_property("_total", [](const IffAccumulator& i) { return i.total; },
                    [](IffAccumulator& i, int v) { i.total = v; })
      .def_property("_last", [](const IffAccumulator& i) { return i.last; },
                    [](IffAccumulator& i, int v) { i.last = v; })
      .def_property_readonly("enabled", [](const IffAccumulator& i) { return i.enable; })
      .def("observe", &IffAccumulator::observe)
      .def("vote", &IffAccumulator::vote)
      .def("temporal_cls", &IffAccumulator::temporal_cls)
      .def("confidence", &IffAccumulator::confidence)
      .def("merge", &IffAccumulator::merge)
      .def("reset", &IffAccumulator::reset);

  py::class_<MultiTrack>(module, "MultiTrack")
      .def_property_readonly("id", [](const MultiTrack& t) { return t.id; })
      .def_property_readonly("state", [](const MultiTrack& t) {
        return tracker_state_object(static_cast<int>(t.state));
      })
      .def_property_readonly("has_box", [](const MultiTrack& t) { return t.has_box(); })
      .def_property_readonly("box", [](const MultiTrack& t) { return box_tuple(t); })
      .def_property_readonly("hist", [](const MultiTrack& t) -> py::object {
        if (t.hist_.empty()) return py::none();
        return mat_to_numpy(t.hist_);
      })
      .def_property_readonly("velocity", [](const MultiTrack& t) {
        return py::make_tuple(t.velocity_.x, t.velocity_.y);
      })
      .def_property_readonly("confidence", [](const MultiTrack& t) { return t.confidence_; })
      .def_property_readonly("cls", [](const MultiTrack& t) { return t.cls; })
      .def_property_readonly("age", [](const MultiTrack& t) { return t.age; })
      .def_property_readonly("hits", [](const MultiTrack& t) { return t.hits; })
      .def_property_readonly("consecutive_hits", [](const MultiTrack& t) { return t.consecutive_hits; })
      .def_property_readonly("tracked_frames", [](const MultiTrack& t) { return t.tracked_frames; })
      .def_property_readonly("missed_streak", [](const MultiTrack& t) { return t.missed_streak; })
      .def_property_readonly("lost_frames", [](const MultiTrack& t) { return t.lost_frames; })
      .def_property_readonly("last_match_idx", [](const MultiTrack& t) { return t.last_match_idx; })
      .def_property_readonly("last_cost", [](const MultiTrack& t) { return t.last_cost; })
      .def_property_readonly("last_step_hit", [](const MultiTrack& t) { return t.last_step_hit; })
      .def_property_readonly("last_inflate", [](const MultiTrack& t) { return t.last_inflate; })
      .def_property_readonly("tracking_candidate_pending",
                             [](const MultiTrack& t) { return t.tracking_candidate_pending(); })
      .def("current_box_xywh", [](const MultiTrack& t) { return box_tuple(t); })
      .def_property_readonly("iff", [](MultiTrack& t) -> IffAccumulator& { return t.iff; },
                             py::return_value_policy::reference_internal);

  py::class_<MultiAssocTracker>(module, "MultiAssocTracker")
      .def(py::init([](py::object params) {
             return new MultiAssocTracker(params_from_object(params));
           }),
           py::arg("params") = py::none())
      .def("reset", &MultiAssocTracker::reset)
      .def("step", &tracker_step, py::arg("bgr_img"), py::arg("detections"),
           py::arg("image_center") = py::none())
      .def("snapshot", &snapshot_list, py::arg("selected_track_id") = 0)
      .def("counts", [](const MultiAssocTracker& t) {
        const auto c = t.counts();
        return py::make_tuple(c[0], c[1], c[2], c[3]);
      })
      .def("track_by_id", [](const MultiAssocTracker& t, int track_id) -> py::object {
        const MultiTrack* track = t.track_by_id(track_id);
        if (track == nullptr) return py::none();
        return py::cast(*track);
      }, py::arg("track_id"))
      .def("primary_track", [](MultiAssocTracker& t, int selected_track_id,
                               bool strict_selected) -> py::object {
        MultiTrack* track = t.primary_track(selected_track_id, strict_selected);
        if (track == nullptr) return py::none();
        return py::cast(*track);
      }, py::arg("selected_track_id") = 0, py::arg("strict_selected") = false)
      .def_property_readonly("num_tracks", &MultiAssocTracker::num_tracks)
      .def_property_readonly("frame_idx", [](const MultiAssocTracker& t) { return t.frame_idx; })
      .def_property_readonly("tracks", [](const MultiAssocTracker& t) {
        py::list out;
        for (const auto& track : t.tracks()) out.append(py::cast(track));
        return out;
      })
      // Diagnostics for offline parity checks; not used by the ROS node.
      .def("_debug_candidates", [](const MultiAssocTracker& t) {
        py::list out;
        for (const auto& cand : t.candidates_) {
          py::dict item;
          item["box"] = py::make_tuple(cand.box[0], cand.box[1], cand.box[2], cand.box[3]);
          item["conf"] = cand.confidence;
          item["cls"] = cand.cls;
          item["idle"] = cand.idle_frames;
          item["consecutive_hits"] = cand.consecutive_hits;
          item["hits"] = static_cast<int>(std::count(
              cand.hit_history.begin(), cand.hit_history.end(), true));
          out.append(item);
        }
        return out;
      });
}
