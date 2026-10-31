#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "assoc_tracker_dual/assoc_tracker.hpp"

namespace py = pybind11;
using assoc_tracker_dual::AssocParams;
using assoc_tracker_dual::AssocTracker;
using assoc_tracker_dual::Detection;

namespace {

template <typename T>
void set_if_present(const py::handle& object, const char* name, T* destination) {
  if (!py::hasattr(object, name)) {
    return;
  }
  try {
    *destination = object.attr(name).cast<T>();
  } catch (const py::cast_error&) {
    throw py::type_error(std::string("invalid tracker parameter: ") + name);
  }
}

void set_if_present(const py::handle& object, const char* name, std::string* destination) {
  if (!py::hasattr(object, name)) {
    return;
  }
  try {
    *destination = object.attr(name).cast<std::string>();
  } catch (const py::cast_error&) {
    throw py::type_error(std::string("invalid tracker parameter: ") + name);
  }
}

AssocParams params_from_object(const py::object& object) {
  AssocParams params;
  if (object.is_none()) {
    return params;
  }

  const auto set_int = [&object](const char* n, int* v) { set_if_present(object, n, v); };
  const auto set_float = [&object](const char* n, float* v) { set_if_present(object, n, v); };
  const auto set_bool = [&object](const char* n, bool* v) { set_if_present(object, n, v); };
  const auto set_string = [&object](const char* n, std::string* v) {
    set_if_present(object, n, v);
  };

  if (py::isinstance<py::dict>(object)) {
    const py::dict dictionary = object.cast<py::dict>();
    const auto set_dict = [&dictionary](const char* n, auto* value) {
      py::str key(n);
      if (dictionary.contains(key)) {
        *value = dictionary[key].cast<std::decay_t<decltype(*value)>>();
      }
    };
    set_dict("hist_h_bins", &params.hist_h_bins);
    set_dict("hist_s_bins", &params.hist_s_bins);
    set_dict("hist_inner_ratio", &params.hist_inner_ratio);
    set_dict("s_min", &params.s_min);
    set_dict("v_min", &params.v_min);
    set_dict("v_max", &params.v_max);
    set_dict("gate_dist_ratio", &params.gate_dist_ratio);
    set_dict("gate_dist_abs_min", &params.gate_dist_abs_min);
    set_dict("gate_area_ratio_min", &params.gate_area_ratio_min);
    set_dict("gate_area_ratio_max", &params.gate_area_ratio_max);
    set_dict("gate_iou_min", &params.gate_iou_min);
    set_dict("gate_hist_dist", &params.gate_hist_dist);
    set_dict("w_dist", &params.w_dist);
    set_dict("w_area", &params.w_area);
    set_dict("w_hist", &params.w_hist);
    set_dict("w_iou", &params.w_iou);
    set_dict("box_blend_alpha", &params.box_blend_alpha);
    set_dict("hist_blend_beta", &params.hist_blend_beta);
    set_dict("hist_update_cost_th", &params.hist_update_cost_th);
    set_dict("init_confirm_frames", &params.init_confirm_frames);
    set_dict("init_window_size", &params.init_window_size);
    set_dict("init_required_hits", &params.init_required_hits);
    set_dict("max_missed_tracking", &params.max_missed_tracking);
    set_dict("max_lost_frames", &params.max_lost_frames);
    set_dict("lost_gate_inflate", &params.lost_gate_inflate);
    set_dict("lost_gate_iou_min", &params.lost_gate_iou_min);
    set_dict("lost_reacquire_confirm_frames", &params.lost_reacquire_confirm_frames);
    set_dict("lost_reacquire_iou_min", &params.lost_reacquire_iou_min);
    set_dict("miss_retry_inflate", &params.miss_retry_inflate);
    set_dict("tracking_switch_confirm_frames", &params.tracking_switch_confirm_frames);
    set_dict("tracking_switch_dist_ratio", &params.tracking_switch_dist_ratio);
    set_dict("tracking_switch_dist_abs_min", &params.tracking_switch_dist_abs_min);
    set_dict("tracking_switch_iou_min", &params.tracking_switch_iou_min);
    set_dict("tracking_switch_candidate_iou_min", &params.tracking_switch_candidate_iou_min);
    set_dict("tracking_switch_candidate_dist_ratio", &params.tracking_switch_candidate_dist_ratio);
    set_dict("tracking_switch_candidate_dist_abs_min", &params.tracking_switch_candidate_dist_abs_min);
    set_dict("tracking_far_candidate_enable", &params.tracking_far_candidate_enable);
    set_dict("tracking_far_candidate_conf_min", &params.tracking_far_candidate_conf_min);
    set_dict("tracking_far_candidate_hist_dist", &params.tracking_far_candidate_hist_dist);
    set_dict("init_strategy", &params.init_strategy);
    set_dict("init_conf_threshold", &params.init_conf_threshold);
    set_dict("init_candidate_max_missed", &params.init_candidate_max_missed);
    set_dict("use_velocity", &params.use_velocity);
    set_dict("velocity_lr", &params.velocity_lr);
    set_dict("iff_temporal_enable", &params.iff_temporal_enable);
    set_dict("iff_temporal_window", &params.iff_temporal_window);
    set_dict("iff_temporal_min_obs", &params.iff_temporal_min_obs);
    return params;
  }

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
  if (py::isinstance<Detection>(object)) {
    return object.cast<Detection>();
  }
  if (py::hasattr(object, "xmin")) {
    Detection detection;
    detection.xmin = object.attr("xmin").cast<float>();
    detection.ymin = object.attr("ymin").cast<float>();
    detection.xmax = object.attr("xmax").cast<float>();
    detection.ymax = object.attr("ymax").cast<float>();
    if (py::hasattr(object, "confidence")) {
      detection.confidence = object.attr("confidence").cast<float>();
    }
    if (py::hasattr(object, "cls")) {
      detection.cls = object.attr("cls").cast<int>();
    }
    return detection;
  }
  if (py::isinstance<py::dict>(object)) {
    const py::dict dictionary = object.cast<py::dict>();
    Detection detection;
    detection.xmin = dictionary["xmin"].cast<float>();
    detection.ymin = dictionary["ymin"].cast<float>();
    detection.xmax = dictionary["xmax"].cast<float>();
    detection.ymax = dictionary["ymax"].cast<float>();
    if (dictionary.contains("confidence")) {
      detection.confidence = dictionary["confidence"].cast<float>();
    }
    if (dictionary.contains("cls")) {
      detection.cls = dictionary["cls"].cast<int>();
    }
    return detection;
  }

  const py::sequence sequence = object.cast<py::sequence>();
  const ssize_t size = py::len(sequence);
  if (size < 4) {
    throw py::value_error("each detection must contain xmin,ymin,xmax,ymax");
  }
  Detection detection;
  detection.xmin = sequence_value<float>(sequence, 0, "xmin");
  detection.ymin = sequence_value<float>(sequence, 1, "ymin");
  detection.xmax = sequence_value<float>(sequence, 2, "xmax");
  detection.ymax = sequence_value<float>(sequence, 3, "ymax");
  if (size > 4) {
    detection.confidence = sequence_value<float>(sequence, 4, "confidence");
  }
  if (size > 5) {
    detection.cls = sequence_value<int>(sequence, 5, "cls");
  }
  return detection;
}

std::vector<Detection> detections_from_iterable(const py::iterable& iterable) {
  std::vector<Detection> detections;
  for (const py::handle item : iterable) {
    detections.push_back(detection_from_object(item));
  }
  return detections;
}

py::object box_to_python(const AssocTracker& tracker) {
  if (!tracker.has_box()) {
    return py::none();
  }
  const auto box = tracker.current_box_xywh();
  return py::make_tuple(box[0], box[1], box[2], box[3]);
}

py::tuple tracker_step(AssocTracker& tracker,
                       const py::array& image,
                       const py::iterable& detections,
                       const py::object& image_center) {
  py::array_t<std::uint8_t, py::array::c_style | py::array::forcecast> image_u8(image);
  const py::buffer_info info = image_u8.request();
  if (info.ndim != 3 || info.shape[2] != 3) {
    throw py::value_error("BGR image must have shape (height, width, 3)");
  }
  if (info.shape[0] <= 0 || info.shape[1] <= 0) {
    throw py::value_error("BGR image must not be empty");
  }

  cv::Mat bgr(static_cast<int>(info.shape[0]),
              static_cast<int>(info.shape[1]),
              CV_8UC3,
              info.ptr,
              static_cast<size_t>(info.strides[0]));
  const std::vector<Detection> parsed_detections = detections_from_iterable(detections);

  cv::Point2f center;
  const cv::Point2f* center_ptr = nullptr;
  if (!image_center.is_none()) {
    const py::sequence sequence = image_center.cast<py::sequence>();
    if (py::len(sequence) != 2) {
      throw py::value_error("image_center must contain (x, y)");
    }
    center.x = sequence_value<float>(sequence, 0, "center_x");
    center.y = sequence_value<float>(sequence, 1, "center_y");
    center_ptr = &center;
  }

  assoc_tracker_dual::TrackerStepResult result;
  {
    // The native tracker does not touch Python objects after conversion. Let
    // other Python callbacks run while OpenCV computes the association cost.
    py::gil_scoped_release release;
    result = tracker.step(bgr, parsed_detections, center_ptr);
  }
  py::object box = tracker.has_box() ? box_to_python(tracker) : py::none();
  // Return the same integer state contract consumed by the ROS wrapper.
  return py::make_tuple(static_cast<int>(result.state), box, result.confidence);
}

}  // namespace

PYBIND11_MODULE(assoc_tracker_cpp, module) {
  module.doc() = "Optional C++ implementation of assoc_tracker_dual's association tracker.";

  py::enum_<assoc_tracker_dual::TrackerState>(module, "TrackerState")
      .value("INITIALIZING", assoc_tracker_dual::TrackerState::INITIALIZING)
      .value("TRACKING", assoc_tracker_dual::TrackerState::TRACKING)
      .value("LOST", assoc_tracker_dual::TrackerState::LOST)
      .export_values();

  py::class_<Detection>(module, "Detection")
      .def(py::init<>())
      .def(py::init<float, float, float, float, float, int>(),
           py::arg("xmin"), py::arg("ymin"), py::arg("xmax"), py::arg("ymax"),
           py::arg("confidence") = 1.0f, py::arg("cls") = 0)
      .def_readwrite("xmin", &Detection::xmin)
      .def_readwrite("ymin", &Detection::ymin)
      .def_readwrite("xmax", &Detection::xmax)
      .def_readwrite("ymax", &Detection::ymax)
      .def_readwrite("confidence", &Detection::confidence)
      .def_readwrite("cls", &Detection::cls)
      .def_property_readonly("cx", &Detection::cx)
      .def_property_readonly("cy", &Detection::cy)
      .def_property_readonly("w", &Detection::w)
      .def_property_readonly("h", &Detection::h)
      .def_property_readonly("area", &Detection::area)
      .def("as_xywh", &Detection::as_xywh);

  py::class_<AssocParams>(module, "AssocParams")
      .def(py::init<>())
      .def_readwrite("hist_h_bins", &AssocParams::hist_h_bins)
      .def_readwrite("hist_s_bins", &AssocParams::hist_s_bins)
      .def_readwrite("hist_inner_ratio", &AssocParams::hist_inner_ratio)
      .def_readwrite("s_min", &AssocParams::s_min)
      .def_readwrite("v_min", &AssocParams::v_min)
      .def_readwrite("v_max", &AssocParams::v_max)
      .def_readwrite("gate_dist_ratio", &AssocParams::gate_dist_ratio)
      .def_readwrite("gate_dist_abs_min", &AssocParams::gate_dist_abs_min)
      .def_readwrite("gate_area_ratio_min", &AssocParams::gate_area_ratio_min)
      .def_readwrite("gate_area_ratio_max", &AssocParams::gate_area_ratio_max)
      .def_readwrite("gate_iou_min", &AssocParams::gate_iou_min)
      .def_readwrite("gate_hist_dist", &AssocParams::gate_hist_dist)
      .def_readwrite("w_dist", &AssocParams::w_dist)
      .def_readwrite("w_area", &AssocParams::w_area)
      .def_readwrite("w_hist", &AssocParams::w_hist)
      .def_readwrite("w_iou", &AssocParams::w_iou)
      .def_readwrite("box_blend_alpha", &AssocParams::box_blend_alpha)
      .def_readwrite("hist_blend_beta", &AssocParams::hist_blend_beta)
      .def_readwrite("hist_update_cost_th", &AssocParams::hist_update_cost_th)
      .def_readwrite("init_confirm_frames", &AssocParams::init_confirm_frames)
      .def_readwrite("init_window_size", &AssocParams::init_window_size)
      .def_readwrite("init_required_hits", &AssocParams::init_required_hits)
      .def_readwrite("max_missed_tracking", &AssocParams::max_missed_tracking)
      .def_readwrite("max_lost_frames", &AssocParams::max_lost_frames)
      .def_readwrite("lost_gate_inflate", &AssocParams::lost_gate_inflate)
      .def_readwrite("lost_gate_iou_min", &AssocParams::lost_gate_iou_min)
      .def_readwrite("lost_reacquire_confirm_frames", &AssocParams::lost_reacquire_confirm_frames)
      .def_readwrite("lost_reacquire_iou_min", &AssocParams::lost_reacquire_iou_min)
      .def_readwrite("miss_retry_inflate", &AssocParams::miss_retry_inflate)
      .def_readwrite("tracking_switch_confirm_frames", &AssocParams::tracking_switch_confirm_frames)
      .def_readwrite("tracking_switch_dist_ratio", &AssocParams::tracking_switch_dist_ratio)
      .def_readwrite("tracking_switch_dist_abs_min", &AssocParams::tracking_switch_dist_abs_min)
      .def_readwrite("tracking_switch_iou_min", &AssocParams::tracking_switch_iou_min)
      .def_readwrite("tracking_switch_candidate_iou_min", &AssocParams::tracking_switch_candidate_iou_min)
      .def_readwrite("tracking_switch_candidate_dist_ratio", &AssocParams::tracking_switch_candidate_dist_ratio)
      .def_readwrite("tracking_switch_candidate_dist_abs_min", &AssocParams::tracking_switch_candidate_dist_abs_min)
      .def_readwrite("tracking_far_candidate_enable", &AssocParams::tracking_far_candidate_enable)
      .def_readwrite("tracking_far_candidate_conf_min", &AssocParams::tracking_far_candidate_conf_min)
      .def_readwrite("tracking_far_candidate_hist_dist", &AssocParams::tracking_far_candidate_hist_dist)
      .def_readwrite("init_strategy", &AssocParams::init_strategy)
      .def_readwrite("init_conf_threshold", &AssocParams::init_conf_threshold)
      .def_readwrite("init_candidate_max_missed", &AssocParams::init_candidate_max_missed)
      .def_readwrite("use_velocity", &AssocParams::use_velocity)
      .def_readwrite("velocity_lr", &AssocParams::velocity_lr)
      .def_readwrite("iff_temporal_enable", &AssocParams::iff_temporal_enable)
      .def_readwrite("iff_temporal_window", &AssocParams::iff_temporal_window)
      .def_readwrite("iff_temporal_min_obs", &AssocParams::iff_temporal_min_obs);

  py::class_<AssocTracker>(module, "AssocTracker")
      .def(py::init([](py::object params) {
             return new AssocTracker(params_from_object(params));
           }),
           py::arg("params") = py::none())
      .def("reset", &AssocTracker::reset)
      .def("step", &tracker_step,
           py::arg("bgr_img"), py::arg("detections"), py::arg("image_center") = py::none())
      .def_property_readonly("state", [](const AssocTracker& tracker) {
        return static_cast<int>(tracker.state);
      })
      .def_property_readonly("has_box", &AssocTracker::has_box)
      .def_property_readonly("confidence", [](const AssocTracker& tracker) {
        return tracker.confidence;
      })
      .def_property_readonly("last_match_idx", [](const AssocTracker& tracker) {
        return tracker.last_match_idx;
      })
      .def_property_readonly("last_cost", [](const AssocTracker& tracker) {
        return tracker.last_cost;
      })
      .def_property_readonly("last_step_hit", [](const AssocTracker& tracker) {
        return tracker.last_step_hit;
      })
      .def_property_readonly("last_inflate", [](const AssocTracker& tracker) {
        return tracker.last_inflate;
      })
      .def_property_readonly("missed_streak", [](const AssocTracker& tracker) {
        return tracker.missed_streak;
      })
      .def_property_readonly("lost_frames", [](const AssocTracker& tracker) {
        return tracker.lost_frames;
      })
      .def_property_readonly("consecutive_hits", [](const AssocTracker& tracker) {
        return tracker.consecutive_hits;
      })
      .def_property_readonly("init_missed_streak", [](const AssocTracker& tracker) {
        return tracker.init_missed_streak;
      })
      .def_property_readonly("tracking_candidate_pending", &AssocTracker::tracking_candidate_pending)
      .def("current_box_xywh", [](const AssocTracker& tracker) -> py::object {
        return box_to_python(tracker);
      })
      .def("current_box_center", [](const AssocTracker& tracker) -> py::object {
        if (!tracker.has_box()) {
          return py::none();
        }
        const auto center = tracker.current_box_center();
        return py::make_tuple(center.x, center.y);
      })
      .def("init_window_hits", &AssocTracker::init_window_hits)
      .def("init_window_len", &AssocTracker::init_window_len);
}
